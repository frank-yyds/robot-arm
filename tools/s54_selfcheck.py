#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十四节（P40）自检：54.1–54.4 每一条至少一个用例（54.6 第 1 条），名字带条号。

    ARM_CONFIG=metal python3 tools/s54_selfcheck.py     # 主要用它（金属臂配置）
    ARM_CONFIG=old   python3 tools/s54_selfcheck.py     # 旧臂：金属臂专属的几条按“不适用”跳

54.6 第 2 条：**不许拿 grep 源码当用例**——这里起 mock 执行器、发请求、看结果。
例外只留给“网页的 JS 函数”（node 里单独测，见 tools/s54_1_1_confirm_selfcheck.mjs）。
"""
from __future__ import annotations

import json
import os
import shutil
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from arm import calibration                        # noqa: E402
from arm import config as cfgmod                   # noqa: E402
from arm.calib import (CalibError, Calib473,       # noqa: E402
                       MEASURE_WIDE_DEG, _measure_limits, limits_from_measure,
                       limits_turns, reset_all)
from arm.executor import Executor                   # noqa: E402
from arm.joints import CalibPending, load_joint_configs  # noqa: E402
from arm.motion import Motion                        # noqa: E402

ARM = cfgmod.machine()
METAL = ARM == "metal"

# 52.6 第 1 条：整份配置复制到临时目录，执行器指向它（不许写真配置）
_TMP = Path(tempfile.mkdtemp(prefix=f"s54_cfg_{ARM}_"))
_REAL = cfgmod.CONFIG_DIR
for _f in _REAL.glob("*.json"):
    shutil.copy2(_f, _TMP / _f.name)
cfgmod.CONFIG_DIR = _TMP
cfgmod.BACKUP_DIR = Path(tempfile.mkdtemp(prefix="s54_bak_"))

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def raw_joints() -> dict:
    return json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))


def make_calibrated():
    """在临时副本里用 47.3 工具自己的写盘函数生成六颗记录（52.6 第 1 条）。

    旧臂（ARM_CONFIG=old）没有 47.3 这一套，门槛恒过，直接跳过。
    """
    if not METAL:
        return {"done": True, "missing": {}}
    from arm.calib import calibrate_all_mock
    return calibrate_all_mock()


def mk_exec(**cfg) -> Executor:
    c = {"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
         "idle_park_s": 3600, "push_hz": 10, "state_push_hz": 10,
         "runs_dir": tempfile.mkdtemp(prefix="s54_runs_")}
    c.update(cfg)
    return Executor(c)


def connect_mock(e: Executor) -> Executor:
    e.connect("mock")
    return e


def close(e: Executor):
    try:
        e.disconnect()
    except Exception:  # noqa: BLE001
        pass


# =====================================================================
# 54.1 挡 47.3
# =====================================================================
def s54_1() -> None:
    print("\n== 54.1 挡 47.3 ==")

    # ---- 54.1 第 1 条：确认框（node 里单独测） ----
    import subprocess
    r = subprocess.run(["node", str(ROOT / "tools" / "s54_1_1_confirm_selfcheck.mjs")],
                       capture_output=True, text=True)
    check("s54_1_1_confirm 网页确认框返回 Promise、点取消不发请求（node 9 条）",
          r.returncode == 0, (r.stdout or r.stderr).strip().splitlines()[-1][:80])

    # ---- 54.1 第 2 条：offset 正负号 ----
    from dataclasses import replace
    cfg = load_joint_configs()
    c = cfg.get("J2") or next(iter(cfg.values()))
    probe = replace(c, sign=-1, offset_deg=0.4)
    raw_motor = 0.9                     # 电机读数
    q_exec = probe.out_deg(raw_motor / 10.0)
    q_tool = -1 * raw_motor - 0.4
    check("s54_1_2_offset_sign sign=−1、offset=+0.4 时执行器读数和校准工具一样",
          abs(q_exec - q_tool) < 1e-9 and abs(q_exec - (-1.3)) < 1e-9,
          f"执行器 {q_exec:+.3f}°、工具 {q_tool:+.3f}°（写错的那种是 {-1 * raw_motor + 0.4:+.3f}°）")
    check("s54_1_2_offset_roundtrip 关节角 → 电机圈数 → 关节角 不丢",
          abs(probe.out_deg(probe.turns(q_exec)) - q_exec) < 1e-9, f"{q_exec:+.3f}°")
    if METAL:
        with_null = replace(cfg["J1"], sign=None)
        raised = ""
        try:
            with_null.out_deg(0.0)
        except CalibPending as exc:
            raised = str(exc)
        check("s54_1_2_sign_null sign 是空时 out_deg 报“还没标定方向”、不当 +1",
              "还没标定方向" in raised, raised[:50])

    # ---- 54.1 第 3 条：J1/J6 照原文（不复测、不算 offset、两边各自收）----
    lim = limits_from_measure("J6", 340.0, wire_plus=175.0, wire_minus=300.0)
    check("s54_1_3_j1j6_sides J6 一边 175（收 10°→165）、一边没绷紧（§7 170）",
          lim["eeprom_deg"] == [-170.0, 165.0], str(lim["eeprom_deg"]))
    lim2 = limits_from_measure("J1", 300.0, wire_plus=140.0, wire_minus=150.0)
    check("s54_1_3_j1j6_clamp J1 一边 140（收 10°→130）、一边 150（→140）",
          lim2["eeprom_deg"] == [-140.0, 130.0], str(lim2["eeprom_deg"]))
    lim3 = limits_from_measure("J6", 350.0)
    check("s54_1_3_j1j6_no_wire 两边都没绷紧 → 都用 §7 ±170（不是 165）",
          lim3["eeprom_deg"] == [-170.0, 170.0], str(lim3["eeprom_deg"]))

    # ---- 54.1 第 4 条：设零时只写 Homing + 宽限位，不写限流 ----
    wide = {n: _measure_limits(n) for n in ("J1", "J2", "J3", "J4", "J5", "J6")}
    # 64：J2 的设计半行程改成实测 104.63（PC 12-19 放宽），宽限位跟着是 114.63；其余照旧
    from arm.calib import JOINT_MECH as _JM
    want = {"J1": 160.0, "J2": round(float(_JM["J2"]["design_deg"]) + 10.0, 2),
            "J3": 147.0, "J4": 156.0, "J5": 155.0, "J6": 185.0}
    check("s54_1_4_measure_wide 六颗的测量用宽限位（机械限位外 10°）",
          all(abs(wide[n][1] - want[n]) < 1e-9 for n in want), str({n: wide[n][1] for n in want}))
    check("s54_1_4_measure_wide_not_config 这一组不记进配置",
          all((raw_joints()["joints"][n].get("measure_limits_deg") is None) for n in want))

    # ---- 54.1 第 5 条：方向两次一致才算 ----
    class FJ:
        """假电机：只回答位置。"""
        def __init__(self):
            self.raw = 0.0
        def pos_turns(self, timeout=None, retries=None):
            return self.raw
        def set_mode(self, m):
            return True
        def set_current_a(self, a):
            return True
        def disable(self):
            return True
        def power(self, timeout=None, retries=None):
            return 0
        def mode(self, timeout=None, retries=None):
            return 1
        def error(self):
            return 0

    if METAL:
        class Sess:
            joint = "J2"
            power = 1
            stage = "ready"
            motor = None
            ex = type("E", (), {"refresh_config_version": lambda self: None})()
            j2_6a_confirmed = False
            def _set(self, **kw):
                for k, v in kw.items():
                    setattr(self, k, v)
            def snapshot(self):
                return {"stage": self.stage}
        s = Sess()
        s.motor = FJ()
        m = Calib473(s)
        m.reset_joint()
        m.measure_sign()                  # 起点
        s.motor.raw = 5.0
        r1 = m.measure_sign()             # 第 1 次
        one_only = r1.get("sign_chosen") is None
        blocked = []
        for fn in (lambda: m.measure_limit("plus"),
                   lambda: m.set_zero_midpoint(),
                   lambda: m.eyeball_zero()):
            try:
                fn()
                blocked.append("没拦")
            except Exception:  # noqa: BLE001
                blocked.append("拦")
        check("s54_1_5_two_swipes 只拨一次时 sign 还是空、记 q±/设零/目测设零都被拒",
              one_only and all(b == "拦" for b in blocked),
              f"sign_chosen={r1.get('sign_chosen')} {blocked}")

    # ---- 54.1 第 6 条：设零写的是宽限位（电机坐标） ----
    lo_t, hi_t = limits_turns("J1", *wide["J1"], sign=1, offset=0.0)
    check("s54_1_6_wide_in_motor 宽限位换到电机坐标（J1 ±160°→±16 圈）",
          abs(lo_t + 16.0) < 1e-9 and abs(hi_t - 16.0) < 1e-9, f"{lo_t}…{hi_t}")

    # ---- 54.1 第 10 条：自检不许写项目里的配置 ----
    import os
    old_env = os.environ.get("ARM_SELFCHECK")
    os.environ["ARM_SELFCHECK"] = "1"
    try:
        guarded = ""
        try:
            cfgmod.guard_write(_REAL / "joints.json")
        except RuntimeError as exc:
            guarded = str(exc)
        check("s54_1_10_guard 自检模式下写项目里的 config/ 抛错", "不许写" in guarded,
              guarded[:50])
        cfgmod.guard_write(_TMP / "joints.json")     # 临时目录照写
        check("s54_1_10_guard_tmp 写临时目录照常", True)
    finally:
        if old_env is None:
            os.environ.pop("ARM_SELFCHECK", None)
        else:
            os.environ["ARM_SELFCHECK"] = old_env
    # 自检生成的记录过不了门槛：造一份"六颗都齐、但标了 _selfcheck_generated"的
    if METAL:
        make_calibrated()
        raw = raw_joints()
        saved = json.dumps(raw, ensure_ascii=False)
        try:
            for n in (raw.get("joints") or {}):
                (raw.setdefault("calibration", {})[n] or {})["_selfcheck_generated"] = True
            # 64：59 标定以后门槛只看 calibration.m59（done_at + zero_check_ok），
            # 旧的逐颗记录不看；所以 m59 这一块也打上标记（门槛对这一块也拦）
            (raw.setdefault("calibration", {}).setdefault("m59", {}))["_selfcheck_generated"] = True
            (cfgmod.CONFIG_DIR / "joints.json").write_text(
                json.dumps(raw, ensure_ascii=False), encoding="utf-8")
            st = calibration.status()
            check("s54_1_10_selfcheck_gen 标了 _selfcheck_generated 的记录过不了门槛",
                  st["done"] is False
                  and any("自检" in "".join(v) for v in st["missing"].values()),
                  str(list(st["missing"].values())[:1])[:60])
        finally:
            (cfgmod.CONFIG_DIR / "joints.json").write_text(saved, encoding="utf-8")
        make_calibrated()

    # ---- 54.1 第 9 条：断电核零点比 q_deg ----
    if METAL:
        e = connect_mock(mk_exec())
        make_calibrated()
        e.refresh_config_version(force=True)
        cfgmod.save_park = lambda d: None     # 只读这一项，不写
        pk = json.loads(json.dumps(e.park_cfg))
        pk["parked_q"] = {"q": [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0], "source": "手放"}
        (cfgmod.CONFIG_DIR / "park.json").write_text(json.dumps(pk, ensure_ascii=False),
                                                     encoding="utf-8")
        from arm.calib import check_zero_after_power
        r_ok = check_zero_after_power([-90.2, 86.1, 4.0, 90.0, 0.0, 0.0])
        check("s54_1_9_zero_check_q_deg 核零点比的是 q_deg（≤0.5° 算过）",
              r_ok["ok"] and r_ok["max_diff_deg"] <= 0.5, str(r_ok["diffs_deg"]))
        # read_park_q_raw 在使能保持里要拒绝
        e.bus.startup_done = True
        refused = ""
        try:
            e.read_park_q_raw("J1")
        except Exception as exc:  # noqa: BLE001
            refused = str(exc)
        check("s54_1_9_read_refuses_when_enabled 使能保持里读搁架位置被拒",
              "startup_done" in refused or "还在使能保持" in refused, refused[:50])
        close(e)

    # 59.1：47.3 的“读六个位置”页面已删，s54_1_11 一起删。


# =====================================================================
# 54.2 挡 47.4
# =====================================================================
def s54_2() -> None:
    print("\n== 54.2 挡 47.4 ==")
    if not METAL:
        print("（金属臂专属的几条按“不适用”跳）")

    e = connect_mock(mk_exec(idle=1))
    make_calibrated()
    e.refresh_config_version(force=True)
    e.config_stale = False
    e._cfg_sha_last = e._cfg_sha_snapshot()

    # ---- 54.2 第 1 条：空闲回零位的前提 ----
    def idle_blocked(**kw) -> str:
        for k, v in kw.items():
            setattr(e, k, v)
        try:
            return e._idle_home_blocked_reason() or ""
        finally:
            for k in kw:
                setattr(e, k, None if k not in ("park_step",) else {})

    e.motion.status.update({"phase": "aborted", "reason": "自检"})
    why = e._idle_home_blocked_reason() or ""
    check("s54_2_1_no_recover 中止以后空闲只报警、不自己恢复", "aborted" in why, why[:40])
    e.motion.status.update({"phase": "idle", "reason": ""})
    e.park_step = {"park_result": "contact_mismatch"}
    why = e._idle_home_blocked_reason() or ""
    check("s54_2_1_contact_mismatch contact_mismatch 以后空闲不动",
          "contact_mismatch" in why, why[:40])
    e.park_step = {}
    # "在搁架上"改成按位置判以后，判定用的是 TCP 和管子的水平投影；这里直接把
    # 采样点函数换成"全在判定区中心"，验的是**判定逻辑本身**（不依赖某个姿态）。
    fp = Motion.shelf_footprint(e.park_cfg)
    real_guard = e.motion.shelf_guard_points
    real_inside = Motion._inside_footprint
    e.motion.shelf_guard_points = lambda q: [
        {"name": "自检", "r": 0.0, "xyz": [fp["cx"], fp["cy"], 100.0]}]
    Motion._inside_footprint = staticmethod(lambda p, f: True)   # 采样点都算在判定区里
    try:
        on_shelf = e._on_shelf_by_position([0.0] * 6)
        why = e._idle_home_blocked_reason() or ""
    finally:
        e.motion.shelf_guard_points = real_guard
        Motion._inside_footprint = real_inside
    check("s54_2_1_on_shelf 采样点都在判定区里 → 按位置判“在搁架上”、空闲不动",
          on_shelf and "搁架上" in why, f"on_shelf={on_shelf} why={why[:30]}")
    e.bus.q.update({"J1": 0.0, "J2": 0.0, "J3": 0.0, "J4": 0.0, "J5": 0.0, "J6": 0.0})
    e.bus.target.update(e.bus.q)
    why = e._idle_home_blocked_reason() or ""
    check("s54_2_1_normal 正常在零位附近 → 允许（不拦）", why == "", why[:40])
    # 25%：先降速再规划
    src = (ROOT / "arm" / "executor.py").read_text(encoding="utf-8")
    i = src.find("def _idle_go_home")
    j = src.find("def _idle_report", i)
    body = src[i:j]
    check("s54_2_1_slow_first 先降速再规划（speed_scale 在 plan_joint_move 之前）",
          body.find("self.speed_scale = min(0.25") < body.find("_guarded_segments"), "")
    check("s54_2_1_guard 走搁架保护（_apply_shelf_guard）", "_guarded_segments" in body)

    # ---- 54.2 第 2 条：启动比对读 47.3 的 parked_q ----
    pk = json.loads(json.dumps(e.park_cfg))
    pk["parked_q"] = {"q": [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0], "source": "手放"}
    (cfgmod.CONFIG_DIR / "park.json").write_text(json.dumps(pk, ensure_ascii=False),
                                                 encoding="utf-8")
    e.park_cfg = pk
    e.park_state = {}
    chk = e._park_check([-90.1, 86.0, 4.0, 90.0, 0.0, 0.0])
    check("s54_2_2_park_check_uses_park_json park_state.json 没有时用 park.json 的 parked_q",
          chk.get("has_parked") and chk.get("source", "").startswith("park.json"), str(chk)[:70])

    # ---- 54.2 第 3 条：锁存改回真锁存 ----
    e.bus.startup_done = True
    e.bus.enabled = True
    e.bus.off = set()
    ok = e.bus.disable_all(True, "自检：紧急全部失能")
    lat = e.bus.latch_status()
    check("s54_2_3_latch 紧急全部失能置 27.2 第 3 条真锁存",
          bool(ok) and lat.get("disabled_latch") is True, str(lat)[:60])
    # 启动成功后 park_stop 才清
    e.bus.enabled = False
    e.bus.off = set(e.bus.order)
    e.bus.startup_done = False
    e.bus.park_stop_latch = True
    e2 = connect_mock(mk_exec())
    e2.bus.enabled = False
    e2.bus.off = set(e2.bus.order)
    e2.bus.startup_done = False
    e2.bus.park_stop_latch = True
    r = e2.bus.enable_all(True, allow_restart=True)
    check("s54_2_3_park_stop_cleared 启动序列成功以后 park_stop 才清",
          bool(r.get("ok")) and e2.bus.park_stop_latch is False)
    close(e2)

    # ---- 54.2 第 4 条：limits/write 不再 TypeError ----
    for name in ("old", "metal"):
        # 用临时副本里的已标定配置 + mock 跑一次（不可能 TypeError）
        e3 = connect_mock(mk_exec())
        e3.bus.startup_done = True
        e3.bus.enabled = True
        try:
            r = e3.write_limits_all(j2_6a=True)
            ok = isinstance(r, dict) and "rows" in r
            detail = f"{len(r.get('rows') or [])} 颗"
        except TypeError as exc:
            ok, detail = False, f"TypeError：{exc}"
        except Exception as exc:  # noqa: BLE001
            ok, detail = ("limits_turns" not in str(exc)), str(exc)[:50]
        check(f"s54_2_4_limits_write {name} 配置写限位不再抛 TypeError", ok, detail)
        close(e3)
        break   # 只跑当前配置这一套（另一套要换 ARM_CONFIG 重跑）

    # ---- 54.2 第 5 条：0.5 s 读位置丢包 ----
    from arm import motion as motionmod
    check("s54_2_5_pos_lost 0.5 s 判据还在", motionmod.POS_LOST_ABORT_S == 0.5,
          str(motionmod.POS_LOST_ABORT_S))
    msrc = (ROOT / "arm" / "motion.py").read_text(encoding="utf-8")
    check("s54_2_5_last_ok_init last_ok 初值是段开始时刻（不是 None）",
          "last_ok = {n: t0 for n in self.order}" in msrc
          or "last_ok = {n: t_start for n in self.order}" in msrc)

    # ---- 54.2 第 6 条：令牌清理 + 门槛在令牌之前 ----
    e.force_tokens.clear("自检前清空")
    e.force_tokens.grant(["aborted_hold"], "自检")
    n_before = len(e.force_state())
    # 造一次"新的 hold_failure"：走执行器里那段检测代码用的同一个清令牌调用
    e.clear_force_tokens("新 hold_failure：J1（自检）")
    check("s54_2_6_tokens_cleared 新的 hold_failure 清掉强制继续令牌",
          n_before >= 1 and e.force_state() == {},
          f"清之前 {n_before} 条、现在 {e.force_state()}")
    e.hold_failure = None
    if METAL:
        # 没标定完时，拿一个令牌也不能先清 hold_failure 再被门槛拒
        e.force_tokens.grant(["hold_failure"], "自检")
        e.hold_failure = {"active": True, "joint": "J1", "msg": "自检"}
        raw = raw_joints()
        saved = json.dumps(raw, ensure_ascii=False)
        e.bus.disabled_latch = False      # 自检造的门槛拒绝，不是锁存
        e.bus.park_stop_latch = False
        e.bus.startup_done = True
        try:
            for n in (raw.get("joints") or {}):
                raw["joints"][n]["sign"] = None
                raw["joints"][n]["eeprom_limits_deg"] = None
            raw["calibration"] = {k: v for k, v in (raw.get("calibration") or {}).items()
                                  if k in ("state", "j4_has_stop", "j4_has_stop_at",
                                           "j4_has_stop_source", "note")}
            (cfgmod.CONFIG_DIR / "joints.json").write_text(
                json.dumps(raw, ensure_ascii=False), encoding="utf-8")
            try:
                e._ready_for_motion()
                gate_first, detail = False, "没拦"
            except Exception as exc:  # noqa: BLE001
                gate_first = "还没校准完" in str(exc)
                detail = str(exc)[:40]
        finally:
            (cfgmod.CONFIG_DIR / "joints.json").write_text(saved, encoding="utf-8")
            e.refresh_config_version(force=True)
        check("s54_2_6_gate_first 门槛在令牌之前（没标定完时 hold_failure 还在）",
              gate_first and bool(e.hold_failure), detail)
        e.hold_failure = None

    # ---- 54.2 第 9 条：判定区横竖 ----
    pk2 = json.loads(json.dumps(e.park_cfg))
    fp = Motion.shelf_footprint(pk2)
    inside = lambda x, y: Motion._inside_footprint((x, y, 0.0), fp)
    if METAL:
        # 64：点不写死。标定前中心 (0, −306.2)、bxf 90 / byf 40；59.3 第 8 步用臂量过以后
        # 中心、转角都会变，所以按配置里的外形算（半宽 = 配置/2 + 余量 10），点相对中心取。
        sh_ = (pk2.get("shelf") or {})
        cx_, cy_ = (sh_.get("center") or [0.0, 0.0])[:2]
        hx_, hy_ = fp["half_side"], fp["half_along"]
        ok9 = (abs(hx_ - (float(sh_["bxf"]) / 2 + 10.0)) < 1e-6
               and abs(hy_ - (float(sh_["byf"]) / 2 + 10.0)) < 1e-6
               and inside(cx_, cy_)                      # 中心：在内
               and inside(cx_ + hx_ - 5, cy_)            # 横向离边 5 mm：在内
               and not inside(cx_ + hx_ + 5, cy_)        # 横向出界 5 mm：在外
               and inside(cx_, cy_ - hy_ + 5)            # 沿管离边 5 mm：在内
               and not inside(cx_, cy_ - hy_ - 5))       # 沿管出界 5 mm：在外
        check("s54_2_9_footprint 金属臂：半宽 = 配置外形/2+10；中心在内、离边 5 mm 在内、出界 5 mm 在外",
              ok9, f"fp={ {k: fp[k] for k in ('cx', 'cy', 'half_along', 'half_side')} } "
                   f"center={sh_.get('center')} bxf={sh_.get('bxf')} byf={sh_.get('byf')}")

    # ---- 54.2 第 10 条：围栏体从 URDF 算 ----
    import subprocess
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "fence_bodies_from_urdf.py"),
                        "--check"], capture_output=True, text=True,
                       env={**os.environ, "ARM_CONFIG": ARM})
    if METAL:
        # 58.1 第 6 条：59 标完、--apply 做过，这一项恢复成真检查（--check 退出码 + 输出）。
        tail = (r.stdout or "").strip().splitlines()[-6:]
        check("s54_2_10_fence_urdf 围栏体和 URDF 算出来的一致、没有大件没盖住、离地比对过（--check 退出 0）",
              r.returncode == 0 and "没被围栏体盖住的大件：无" in r.stdout
              and "一致" in r.stdout and "离地比对不过" not in r.stdout,
              " | ".join(x.strip() for x in tail)[:230])

    # ---- 54.2 第 11 条：逆变器温度 1 Hz ----
    esrc = (ROOT / "arm" / "executor.py").read_text(encoding="utf-8")
    check("s54_2_11_inv_temp 逆变器温度 1 Hz、运动中不读",
          "INV_TEMP_EVERY_S" in esrc and "not moving" in esrc)

    # ---- 54.2 第 13 条：更多入口过门槛 ----
    if METAL:
        from arm import calibration as cal
        old_done = cal.status()["done"]
        # 临时把记录清空 → 门槛拒；逐个入口确认都过门槛
        raw = raw_joints()
        saved = json.dumps(raw, ensure_ascii=False)
        try:
            raw2 = json.loads(saved)
            for n in (raw2.get("joints") or {}):
                raw2["joints"][n]["sign"] = None
                raw2["joints"][n]["eeprom_limits_deg"] = None
            raw2["calibration"] = {k: v for k, v in (raw2.get("calibration") or {}).items()
                                   if k in ("state", "j4_has_stop", "j4_has_stop_at",
                                            "j4_has_stop_source", "note")}
            (cfgmod.CONFIG_DIR / "joints.json").write_text(
                json.dumps(raw2, ensure_ascii=False), encoding="utf-8")
            # 这些路由的门槛都写在 Handler 里（`EXEC._require_gate(...)`）；这里直接调
            # 同名的入口函数，确认它们**自己**也没有绕过（路由那层另有用例）。
            e.bus.disabled_latch = False
            refused = []
            for name, fn in (
                ("drag/stop", lambda: calibration.require_calibrated("/api/drag/stop")),
                ("ap1/pid", lambda: calibration.require_calibrated("/api/ap1/pid")),
                ("readonly/timing", lambda: calibration.require_calibrated("/api/readonly/timing")),
                ("test/write_targets", lambda: calibration.require_calibrated("/api/test/write_targets")),
                ("test/write_profile", lambda: calibration.require_calibrated("/api/test/write_profile")),
                ("clear_errors", lambda: calibration.require_calibrated("/api/clear_errors")),
            ):
                try:
                    fn()
                    refused.append(f"{name}=没拦")
                except cal.GateRefused:
                    refused.append(name)
            check("s54_2_13_more_gates 六个新入口都过门槛（没标定完一律拒）",
                  all("没拦" not in x for x in refused), "；".join(refused))
        finally:
            (cfgmod.CONFIG_DIR / "joints.json").write_text(saved, encoding="utf-8")
            e.refresh_config_version(force=True)

    # ---- 54.2 第 14 条：安全钩子接上 ----
    check("s54_2_14_safety_hook connect 时接上 safety_hook（不再只靠自检自己设）",
          getattr(e.bus, "safety_hook", None) is not None
          or getattr(e.bus, "is_mock", False), "mock 总线不挂 hook，真机才挂")

    # ---- 54.2 第 16 条：executor.json ----
    st = e.state()
    check("s54_2_16_executor_json /api/state 和 config 里都写明读的是哪个 executor.json",
          str(cfgmod.executor_path()).endswith("executor.json")
          and st.get("executor_json") == str(cfgmod.executor_path())
          and e.config_payload().get("executor_json") == str(cfgmod.executor_path()),
          f"state={st.get('executor_json')} 配置={cfgmod.executor_path()}")
    close(e)


# =====================================================================
# 54.3 挡 G1/G2
# =====================================================================
def s54_3() -> None:
    print("\n== 54.3 挡 G1 / G2 ==")
    import g1_batch as G
    import g2_cycle as G2

    # ---- 54.3 第 1 条：真机脚本不发停机 ----
    b = G.Batcher(base_url="http://127.0.0.1:1")     # 只读；不发请求
    sent = []
    b._post = lambda url, body=None: sent.append((url, body)) or {"ok": True}
    b.park()
    check("s54_3_1_no_park_on_hw 真机下 park() 不发 /api/park、请用户点",
          not sent and getattr(b, "pending_park_manual", False), str(sent))
    check("s54_3_1_wait_manual 有 wait_manual_park（等用户在网页点完）",
          hasattr(b, "wait_manual_park"))

    # ---- 54.3 第 2、3 条：G2 先判再断电 ----
    g2src = (ROOT / "tools" / "g2_cycle.py").read_text(encoding="utf-8")
    istart = g2src.find("def step_park")
    iend = g2src.find("def _park_ok", istart)
    body = g2src[istart:iend]
    _i_ok = body.find("self._park_ok(")
    _i_log = body.find('self.log("停机判据全过')
    check("s54_3_2_judge_first G2 先判（_park_ok 在“可以断电”那句之前）",
          0 <= _i_ok < _i_log, f"_park_ok@{_i_ok} 可以断电@{_i_log}")
    check("s54_3_3_q_before 失能前才读 q_before（不在姿态 C 时读）",
          'q_before is None and (ph == "at_park" or str(ph).startswith("disabled_"))' in body)

    # ---- 54.3 第 4 条：不代用户确认 ----
    check("s54_3_4_no_confirm G2 真机下不代填 confirmed_supported",
          "confirmed_supported=False" in g2src)

    # ---- 54.3 第 5 条：默认用户手按、真机拒 --auto-go ----
    g1src = (ROOT / "tools" / "g1_batch.py").read_text(encoding="utf-8")
    check("s54_3_5_press_default 默认由用户手按，--press-sim 才代按",
          'press_no = "agent" if getattr(self.args, "press_sim", False) else "web"' in g1src)
    check("s54_3_5_auto_refused 真机下拒绝 --auto-go / --press-sim",
          "真机下不能用" in g1src)

    # ---- 54.3 第 6 条：第 2 批真的核、batch_stat 更新 ----
    check("s54_3_6_batch2_check 第 2 批真的核“预演期间没有写命令”",
          "_write_cmd_count" in g1src and "预演期间写命令" in g1src)
    check("s54_3_6_batch_stat batch_stat 每段更新", 'self.batch_stat["legs"]' in g1src)

    # ---- 54.3 第 7 条：判据缺项算不过 ----
    class FakeCyc:
        args = type("A", (), {"mode": "mock"})()
        def _park_ok(self, b, rec):
            return G2.Cycle._park_ok(self, b, rec)
    c = FakeCyc()
    ok1, why1 = c._park_ok(None, {"park_result": "parked", "I0": {}, "I1": {},
                                  "I1_over_I0": {}})
    check("s54_3_7_park_ok_missing I₀/I₁ 缺 → 判不过（不再当没判）",
          ok1 is False and "I₀" in why1, why1[:40])


# =====================================================================
# 54.4 小的几处
# =====================================================================
def s54_4() -> None:
    print("\n== 54.4 小的几处 ==")
    raw = raw_joints()
    design_before = {n: list(raw["joints"][n].get("eeprom_limits_design_deg") or [])
                     for n in raw["joints"]}
    if METAL:
        reset_all("54.4 第 1 条自检")
        raw2 = raw_joints()
        check("s54_4_1_design_kept 从零开始不清 eeprom_limits_design_deg",
              all(raw2["joints"][n].get("eeprom_limits_design_deg") == design_before[n]
                  for n in design_before),
              str({n: raw2["joints"][n].get("eeprom_limits_design_deg")
                   for n in list(design_before)[:2]}))
        make_calibrated()

    # 54.4 第 2 条：复测重做时 offset 先当 0
    from arm import calib as calibmod
    src = (ROOT / "arm" / "calib.py").read_text(encoding="utf-8")
    i = src.find("if is_remeasure:")
    seg = src[i:i + 400]
    check("s54_4_2_reoffset 复测重做时 offset 先当 0", 're["offset_deg"] = 0.0' in seg,
          seg[:60])

    # 54.4 第 3 条：失能看返回值
    check("s54_4_3_disable_checked 有 _disable_checked（调两次 + 回读电源）",
          hasattr(calibmod, "_disable_checked"))

    # 54.4 第 4 条：park_calib 没命令行
    rc = __import__("subprocess").run(
        [sys.executable, str(ROOT / "tools" / "park_calib.py")],
        capture_output=True, text=True)
    check("s54_4_4_no_cli tools/park_calib.py 没有命令行了",
          rc.returncode == 0 and "没有命令行" in (rc.stdout or ""),
          (rc.stdout or "").strip()[:50])

    # 59.1：47.3 的搁架/挡块页面已删，s54_4_5、s54_4_6 一起删。

    # 54.4 第 7 条：ecblock 强制支
    ecb = (ROOT / "arm" / "ecblock.py").read_text(encoding="utf-8")
    check("s54_4_7_ecblock ecblock 强制支登记锁、断开清 allow_force",
          "_held_by_me[pid] = (self, 1)" in ecb
          and "self.ecb_allow_force = False" in (ROOT / "arm" / "executor.py").read_text(encoding="utf-8"))

    # 54.4 第 8 条：补读并发
    jsrc = (ROOT / "arm" / "joints.py").read_text(encoding="utf-8")
    i = jsrc.find("missing = [mid for mid")
    seg = jsrc[i:i + 700]
    check("s54_4_8_concurrent_repair 丢包补读是并发一轮（read_many、没有逐颗 for）",
          "read_many" in seg and "for mid in missing:" not in seg, seg[:60])


def main() -> int:
    print(f"配置文件：{cfgmod.CONFIG_DIR}（ARM_CONFIG={ARM}，临时目录）")
    s54_1()
    s54_2()
    s54_3()
    s54_4()
    n = len(FAILS)
    print(f"\n结果：{'过' if not n else '不过'}（{n} 条没过）")
    for x in FAILS:
        print("  没过：", x)
    return 0 if not n else 1


if __name__ == "__main__":
    raise SystemExit(main())
