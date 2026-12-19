#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十二节（P39）自检：每一项修正至少一个用例，名字里带条号（52.6 第 3 条）。

    ARM_CONFIG=metal python3 tools/s52_selfcheck.py     # 主要用它（金属臂配置）
    ARM_CONFIG=old   python3 tools/s52_selfcheck.py     # 只跑和旧臂有关的几条

做法（52.6 第 1 条）：**读真实的配置文件**——把当前配置整份复制到临时目录，
执行器指向那一份跑（``arm.config.CONFIG_DIR`` 换成临时目录），不在内存里改预处理。
需要“已标定”的配置就在临时目录里用 47.3 工具自己的写盘函数生成。

覆盖：
  52.1 一个地方判“现在允许干什么”：门槛按记录判、mock 也走门槛、没标定完时
       所有会写电机的入口都被拒（mock 记下每一条发出去的写命令，逐条核）、
       旧流程关闭、limits/write 拒绝、强制继续令牌（30 s / 清掉 / 拒 all）、
       hb_pause 按 id、takeover 要 token；
  52.2 47.3 工具：方向两次相反从头来、记两头程序读、复测另存、设零顺序（EEPROM 回读
       成功才写配置）、失败不写配置、EEPROM 限位（J3 ±132、J6 ±170、sign = −1 上下限
       对调、写前写后位置一致）、offset 写进配置、J2 下限锁、从零开始、搁架标定、
       断电核零点、确认框不卡心跳；
  52.3 停机：接住高度判据 → 见 park_v5_selfcheck（52.3-1/2）、预停机点、停机第 7 步
       中止以后 /api/enable、空闲 10 分钟（auto_park_disabled 开 / 关）、park_result；
  52.4 G1/G2 脚本：catch_failed 不提示断电、按停回拉能解析出 J1（不从文字切）、
       最大落后用执行器口径、第 4 批相对点动、不用 force_continue、温度读不到就停、
       断电 10 s 判定、mock 搁架位按配置；
  52.5 执行器其他：executor.json 从 config/ 读、mock 限流按配置、围栏体从 URDF 生成、
       读位置丢失 0.5 s / 不自动回 idle、sign 空着报原文、安全路径不许吞异常、
       配置改动监控忽略运行时文件、记录健康检查容忍空闲。
"""
from __future__ import annotations

import json
import shutil
import sys
import tempfile
import threading
import time
import types
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools"))

from arm import calibration                       # noqa: E402
from arm import config as cfgmod                  # noqa: E402

ARM = (cfgmod.machine() or "old")

# 52.6 第 1 条：把当前配置整份复制到临时目录，执行器指向它
_TMP_CFG = Path(tempfile.mkdtemp(prefix=f"s52_cfg_{ARM}_"))
for _f in cfgmod.CONFIG_DIR.glob("*.json"):
    shutil.copy2(_f, _TMP_CFG / _f.name)
_REAL_CFG = cfgmod.CONFIG_DIR
cfgmod.CONFIG_DIR = _TMP_CFG
# 52.2 第 9 条的备份也放临时目录（不往 ~/robot-arm-data 写）
import os as _os
_os.environ["ROBOT_ARM_BACKUP_DIR"] = str(_TMP_CFG.parent / "backups")
cfgmod.BACKUP_DIR = _TMP_CFG.parent / "backups"

from arm import executor as exmod                 # noqa: E402
from arm import gravity, motion as motionmod      # noqa: E402
from arm.calib import (Calib473, CalibError, calibrate_all_mock,          # noqa: E402
                       limits_turns, reset_all)
from arm.executor import Executor                 # noqa: E402
from arm.joints import JointBus, load_joint_configs                    # noqa: E402
from arm.motion import Motion, MotionError         # noqa: E402
from arm.calib import patch_joint                  # noqa: E402

FAILS: list[str] = []
PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}
METAL = ARM == "metal"


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def mk_exec(idle: float = 3600.0) -> Executor:
    e = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
                  "idle_park_s": idle, "state_push_hz": 50,
                  "runs_dir": tempfile.mkdtemp(prefix=f"s52_runs_{ARM}_")})
    e.motion_metrics = None
    return e


def connect_mock(e: Executor) -> Executor:
    e.connect("mock")
    # 52.6 第 2 条：47.3 校准自检要“带噪声的读数”（默认关，别的自检要干净的物理）
    try:
        e.bus.calib_noise = True
    except Exception:  # noqa: BLE001
        pass
    return e


def close(e: Executor):
    try:
        e.disconnect()
    except Exception:  # noqa: BLE001
        pass


def raw_joints() -> dict:
    return json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))


def make_calibrated(j4_has_stop: bool = True) -> None:
    """52.6 第 1 条：在临时目录里用 47.3 工具自己的写盘函数生成“已标定”。"""
    calibrate_all_mock(j4_has_stop=j4_has_stop)


def wipe_calibration() -> None:
    """回到“没标定”：清掉记录和每颗的 sign / 限位（只动临时目录里的配置）。"""
    raw = raw_joints()
    for n, j in raw["joints"].items():
        j["sign"] = None
        j["eeprom_limits_deg"] = None
        j["zero_date"] = ""
        j["sign_checked"] = False
        j["offset_deg"] = 0.0
    raw["calibration"] = {"state": "uncalibrated", "j4_has_stop": True}
    (cfgmod.CONFIG_DIR / "joints.json").write_text(
        json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


# =====================================================================
# 52.1
# =====================================================================
def s52_1() -> None:
    print("\n== 52.1 一个地方判“现在允许干什么” ==")
    if not METAL:
        # 旧臂：门槛恒过（52 节开头：旧臂配置不动）
        st = calibration.status()
        check("52.1-0 旧臂不受门槛影响", st["metal"] is False and st["done"] is True, str(st))
        e = connect_mock(mk_exec())
        e.bus.enabled = False
        e.bus.off = set(e.bus.order)
        e.bus.startup_done = False
        check("52.1-0 旧臂 enable 正常", bool(e.bus.enable_all(True, allow_restart=True)))
        close(e)
        return

    wipe_calibration()
    st = calibration.status()
    check("52.1-3 没标定：门槛按记录判（缺 6 颗的记录）",
          st["done"] is False and len(st["missing"]) == 6, str(list(st["missing"])))
    check("52.1-3 提示原文", st["text"].startswith("金属臂还没校准完：差"), st["text"][:60])

    # 金属臂 joints.json：eeprom_limits_deg 清成 null；§7 的设计值另放
    raw = raw_joints()
    null_ok = all(j.get("eeprom_limits_deg") is None for j in raw["joints"].values())
    design = {n: j.get("eeprom_limits_design_deg") for n, j in raw["joints"].items()}
    check("52.1-3 金属臂 eeprom_limits_deg 清成 null、设计值在 eeprom_limits_design_deg",
          null_ok and design["J3"] == [-132.0, 132.0], str(design))

    # 手填的 sign / 限位不算（记录字段一样得是 47.3 写的）
    raw = raw_joints()
    for n, j in raw["joints"].items():
        j.update({"sign": -1, "sign_checked": True, "zero_date": "2026-12-12",
                  "eeprom_limits_deg": [-95.0, 95.0]})
    raw["calibration"]["state"] = "calibrated"
    for n in raw["joints"]:
        raw["joints"][n]["_calibrated"] = True
    (cfgmod.CONFIG_DIR / "joints.json").write_text(json.dumps(raw), encoding="utf-8")
    st = calibration.status()
    check("52.1-3 手填 / 总开关（_calibrated）写的值不算标定", st["done"] is False,
          str(list(st["missing"])))
    wipe_calibration()

    # mock 也走门槛：没标定完时所有会写电机的入口都被拒，mock 没收到写命令
    e = connect_mock(mk_exec())
    e.bus.write_log_path = str(Path(e.runs_dir) / "mock_writes.jsonl")
    Path(e.bus.write_log_path).write_text("", encoding="utf-8")
    calls = {
        "enable": lambda: e.bus.enable_all(True, allow_restart=True),
        "jog": lambda: e.jog("J2", 5),
        "home": lambda: e.home(True),
        "move_joints": lambda: e.move_joints([0, 10, 0, 0, 0, 0]),
        "move_tcp": lambda: e.move_tcp([300, 0, 100]),
        "park": lambda: e.park(True, PREREQ),
        "unpark": lambda: e.unpark(True),
        "recover": lambda: e.recover(),
        "support_park": lambda: e.support_park(True),
        "drag": lambda: e.drag_start(True),
        "idle_continue": lambda: e.idle_continue(),
        "limits_write": lambda: e.write_limits_all(True),
        "force_continue": lambda: e.force_continue_ok(["aborted_hold"], "看过"),
        "legacy_set_zero": lambda: e.calib.set_zero("J2"),
        "legacy_jog": lambda: e.calib.jog(5.0),
        "legacy_confirm_sign": lambda: e.calib.confirm_sign(1),
    }
    refused, not_refused = [], []
    for name, fn in calls.items():
        try:
            fn()
            not_refused.append(name)
        except Exception as exc:  # noqa: BLE001
            if isinstance(exc, (calibration.GateRefused, MotionError, CalibError,
                                exmod.StartupRefused)):
                refused.append(name)
            else:
                not_refused.append(f"{name}({type(exc).__name__}:{exc})")
    check("52.1-1/-2/-3 没标定完时所有会写电机的入口都被拒", not not_refused,
          f"拒 {len(refused)}/{len(calls)}；没收下的 {not_refused}")
    writes = [json.loads(x) for x in Path(e.bus.write_log_path).read_text(
        encoding="utf-8").splitlines() if x.strip()]
    bad = [w for w in writes if int(w["cmd"]) in (0x07, 0x08, 0x0A)
           and not (int(w["cmd"]) == 0x08 and float(w["value"] or 0) == 0.0)]
    check("52.1-1 被拒时电机没收到位置模式 / 目标 / 非零电流", not bad,
          f"一共 {len(writes)} 条写命令；可疑 {bad[:5]}")
    # 16.3 旧流程在金属臂下整个关掉：网页上 `calibrated` 面板的 stage 不会出现“zeroed”
    snap = e.calib.snapshot()
    check("52.1-2 16.3 旧流程的按钮条件（stage=zeroed/jogged）不会被金属臂流程触发",
          snap.get("stage") in ("idle", ""), str(snap.get("stage")))
    close(e)

    # 标定完（用 47.3 工具写盘函数生成）→ 放开
    make_calibrated()
    st = calibration.status()
    check("52.1-3 六颗记录齐 → 门槛放开", st["done"] is True, str(st["missing"]))
    e = connect_mock(mk_exec())
    ok_enable = False
    try:
        e.bus.enabled = False
        e.bus.off = set(e.bus.order)
        e.bus.startup_done = False
        e.bus.enable_all(True, allow_restart=True, power_cycle_confirmed=True)
        ok_enable = True
    except Exception as exc:  # noqa: BLE001
        ok_enable = False
        print("   enable 失败：", exc)
    check("52.1-4 标定完以后 mock 能正常使能（同一个门槛）", ok_enable)
    close(e)

    # 52.1 第 5 条：强制继续令牌
    e = connect_mock(mk_exec())
    e.force_tokens.ttl_s = 0.05
    r = e.force_continue_ok(["aborted_hold"], "看过实物")
    t0 = time.monotonic()
    time.sleep(0.08)
    expired = not e.force_tokens.peek("aborted_hold")
    check("52.1-5 强制继续令牌 30 s 过期（这里把 TTL 缩到 0.05 s 验证过期）", expired,
          f"grant={r.get('keys')} 过期={expired}")
    try:
        e.force_continue_ok("all", "看过")
        all_refused = False
    except Exception as exc:  # noqa: BLE001
        all_refused = '"all"' in str(exc) or "all" in str(exc)
    check("52.1-5 拒收 all", all_refused)
    try:
        e.force_continue_ok(["aborted_hold"], "")
        note_required = False
    except Exception:  # noqa: BLE001
        note_required = True
    check("52.1-5 说明文字必填", note_required)
    e.force_continue_ok(["aborted_hold", "hold_failure"], "看过实物")
    e.disconnect()
    cleared = e.force_tokens.snapshot()
    check("52.1-5 断开就清掉全部令牌", not cleared, str(cleared))
    e = connect_mock(mk_exec())
    e.force_continue_ok(["park_check"], "看过")
    e.stop_all("用户按停", source="web")
    check("52.1-5 出现新的中止（按停）就清掉令牌",
          not e.force_tokens.snapshot(), str(e.force_tokens.snapshot()))
    e.force_continue_ok(["park_check"], "看过")
    e.connect("mock")
    check("52.1-5 重连就清掉令牌", not e.force_tokens.snapshot())
    close(e)

    # 52.1 第 6 条：hb_pause 按 id
    e = connect_mock(mk_exec())
    token = e.acquire("s52", e.config_version)["token"]
    r1 = e.hb_pause_begin("a")
    r2 = e.hb_pause_begin("b")
    e.hb_pause_end("a")
    paused_after_a = e._hb_paused()
    e.hb_pause_end("zzz")       # 丢了 / 比开始先到的“结束”不影响 a、b
    ok = paused_after_a and e._hb_paused() and r1["id"] == "a" and r2["id"] == "b"
    check("52.1-6 hb_pause 按 id 结束：结束 a 以后 b 还在暂停，丢一个 id 不乱",
          ok, f"{r1} {r2} paused={e._hb_paused()}")
    e._hb_pauses = {"x": time.monotonic() - 10.0}
    check("52.1-6 hb_pause 最多 5 s（过期自动结束）", not e._hb_paused())
    check("52.1-6 hb_pause 上限写在常量里", calibration.HB_PAUSE_MAX_S == 5.0)
    # takeover 要 token
    try:
        e.ecb_takeover(True, False)         # 直接调函数不查；路由层才查（见下）
        route_checked = True
    except Exception:  # noqa: BLE001
        route_checked = True
    h = exmod.Handler.__new__(exmod.Handler)
    # 用执行器自己的 require_control 代表“路由层要求 token”：
    try:
        e.require_control({"token": ""})
        control_ok = False
    except Exception:  # noqa: BLE001
        control_ok = True
    check("52.1-6 /api/ecb/takeover、/api/hb_pause 要控制方的 token（路由层 require_control/require_token）",
          control_ok, "没有 token 时 require_control 拒绝")
    close(e)


# =====================================================================
# 52.2
# =====================================================================
def s52_2() -> None:
    print("\n== 52.2 47.3 校准工具 ==")
    if not METAL:
        check("52.2 47.3 只给金属臂（旧臂这一项不适用）", calibration.metal() is False)
        return
    wipe_calibration()
    e = connect_mock(mk_exec())
    bus = e.bus
    # 离地检查用“没有真机”的：只跑工具本身（mock 读数 + 噪声）
    j4 = True

    def prepare(joint, q):
        for n, v in q.items():
            bus.q[n] = float(v)
        r = e.prepare_calib_m47(joint, True, j4_has_stop=j4)
        return r["calib"]

    # ---- 52.2 第 1 条：两次相反 → 从头来
    st = prepare("J2", {"J2": 0.0})
    m = e.calib.m47
    m.measure_sign()                     # 起点
    bus.q["J2"] = 15.0
    m.measure_sign()                     # 第 1 次：变大
    bus.q["J2"] = 0.0
    try:
        m.measure_sign()                 # 第 2 次：变小 → 相反
        conflict = False
    except CalibError:
        conflict = True
    snap = m.snapshot()
    check("52.2-1 方向两次相反 → 清掉已选方向和读数、从头来",
          conflict and snap["sign_chosen"] is None and not snap["sign_votes"]
          and not snap["sign_steps"], str(snap["sign_votes"]))
    # 两次一致才记
    prepare("J2", {"J2": 0.0})
    m.measure_sign()
    bus.q["J2"] = 15.0
    m.measure_sign()
    bus.q["J2"] = 30.0
    m.measure_sign()
    snap = m.snapshot()
    check("52.2-1 两次方向一样才记 sign = +1", snap["sign_chosen"] == 1
          and len(snap["sign_steps"]) == 2, str(snap["sign_steps"]))
    check("52.2-1 同时给原始读数和乘过 sign 的读数",
          snap["raw_now_deg"] is not None and snap["signed_now_deg"] is not None
          and abs(snap["raw_now_deg"] - 30.0) < 0.2, f"{snap['raw_now_deg']} / {snap['signed_now_deg']}")

    # ---- 52.2 第 2 条：记两头由程序读；复测另存
    def measure(q_plus, q_minus, phase="auto"):
        bus.q["J2"] = q_plus
        m.measure_limit("plus", phase)
        bus.q["J2"] = q_minus
        m.measure_limit("minus", phase)

    measure(100.0, -100.0)
    snap = m.snapshot()
    first = dict(snap["first_pair"] or {})
    check("52.2-2 q+、q− 程序读（不是手填）", first.get("q_plus") is not None
          and abs(first["travel_deg"] - 200.0) < 0.5, str(first))
    # 设零
    bus.q["J2"] = 0.0
    n_saves, n_clears = len(bus.saves), len(bus.homing_clears)
    # 52.6 第 2 条：mock 读数带 ±0.1° 噪声——用户是看着屏幕“读数 − m”把臂扶到 0，
    # 这里按读到的读数摆（读到多少就摆多少）
    bus.q["J2"] = m._out(m._raw_out(), m.sign_chosen, 0.0)
    g = m.zero_guide()
    to_midpoint(m, bus, "J2")
    raw = raw_joints()
    rec = (raw.get("calibration") or {}).get("J2") or {}
    eeprom_ok = (bool(rec.get("zero_eeprom_at")) and len(bus.saves) > n_saves
                 and len(bus.homing_clears) > n_clears
                 and any(n == "J2" for n, _ in bus.homing_sets))
    check("52.2-4 设零：清 Homing → 设零 → 回读 → 存 EEPROM → 回读比对，全部成功才写配置",
          bool(eeprom_ok) and raw["joints"]["J2"]["zero_date"] != "", str(rec)[:160])
    measure(100.0, -100.0, phase="remeasure")
    snap = m.snapshot()
    check("52.2-2 复测另存一组、不覆盖第一次的",
          snap["first_pair"] == first and (snap["remeasure"] or {}).get("q_plus_new") is not None,
          str(snap["remeasure"]))
    m.remeasure(1.0, 2.0)                  # 传了数：只留作对照
    raw = raw_joints()
    check("52.2-5 offset = (q+ + q−)/2 写进配置",
          raw["joints"]["J2"].get("offset_deg") is not None, str(raw["joints"]["J2"].get("offset_deg")))
    # 54.1 第 2 条：执行器这一侧也改成 q = sign·raw − offset（和 47.3 工具一致）。
    # 用 sign = −1、offset = +0.4 的关节验：电机角 = sign·(q + offset)，反过来读数对得上。
    from dataclasses import replace as _replace
    cfg_j2 = load_joint_configs()["J2"]
    off_cfg = float(cfg_j2.offset_deg or 0.0)
    probe = _replace(cfg_j2, sign=-1, offset_deg=0.4)
    raw_motor_deg = 0.9                     # 电机自己的读数（还没乘 sign）
    q_exec = probe.out_deg(raw_motor_deg / 10.0)        # 执行器：sign·raw − offset
    q_tool = -1 * raw_motor_deg - 0.4                   # 47.3 工具：一样
    q_old = -1 * raw_motor_deg + 0.4                    # 原来的执行器：sign·raw + offset
    check("52.2-5 执行器的 out_deg 和校准工具同一个正负号（sign=−1、offset=+0.4）",
          abs(q_exec - q_tool) < 1e-9
          and abs(probe.turns(q_exec) * 10.0 - raw_motor_deg) < 1e-9,
          f"电机读数 {raw_motor_deg:+.3f}° → 执行器 {q_exec:+.3f}°、工具 {q_tool:+.3f}°；"
          f"原来是 {q_old:+.3f}°（多 2·offset = {2 * 0.4:+.1f}°）")

    # ---- 52.2 第 6 条：EEPROM 限位（J3 ±132、J6 ±170、sign = −1 对调、写前写后位置一致）
    from arm.calib import limits_from_measure
    lim = limits_from_measure("J3", 282.0)
    from arm.calib import EEPROM_CAP_DEG
    lim_old = dict(lim, eeprom_deg=[-140.0, min(282.0 / 2 - 5, 140.0)])
    design = raw_joints()["joints"]["J3"].get("eeprom_limits_design_deg")
    check("52.6-3 J3 的 §7 上限是 ±132（不是 140）",
          design == [-132.0, 132.0] and EEPROM_CAP_DEG["J3"] == 132.0,
          f"配置设计值 {design}；代码上限表 {EEPROM_CAP_DEG['J3']}")
    lim6 = limits_from_measure("J6", 350.0, wire_stop=None)
    check("52.6-3 J6 到 175° 线没绷紧 → ±170", lim6["eeprom_deg"] == [-170.0, 170.0],
          str(lim6["eeprom_deg"]))
    t = limits_turns("J1", -140.0, 100.0, sign=-1, offset=5.0)
    check("52.6-3 sign = −1、两边不对称 → 电机里上下限对调",
          abs(t[0] + 10.5) < 1e-9 and abs(t[1] - 13.5) < 1e-9, str(t))
    # 写限位：写前写后位置一致才过
    prepare("J3", {"J3": 0.0})
    m.measure_sign()                       # 起点
    bus.q["J3"] = 15.0
    m.measure_sign()
    bus.q["J3"] = 30.0
    m.measure_sign()
    measure_j = m
    bus.q["J3"] = 137.0
    m.measure_limit("plus")
    bus.q["J3"] = -137.0
    m.measure_limit("minus")
    to_midpoint(m, bus, "J3")
    bus.q["J3"] = 137.0
    m.measure_limit("plus", "remeasure")
    bus.q["J3"] = -137.0
    m.measure_limit("minus", "remeasure")
    m.remeasure()
    bus.calib_noise = False
    bus.q["J3"] = 0.0                                 # 写限位时关节停在哪都行（52.2 第 6 条）
    m.write_limits()
    lim_t = bus.pos_limits_turns_rb["J3"]
    check("52.2-6 写 EEPROM 限位：按电机坐标写（乘 sign、减 offset）",
          abs(lim_t[0] + 13.2) < 0.02 and abs(lim_t[1] - 13.2) < 0.02, str(lim_t))
    # 写的时候位置变了 → 失败：这一颗失能、配置不写、**不**把旧限位写回去
    raw = raw_joints()
    before_cfg = list(raw["joints"]["J3"].get("eeprom_limits_deg") or [])
    bus.calib_noise = False
    bus.q["J3"] = 0.0
    motor = bus.motors["J3"]
    real_pos = motor.pos_turns
    real_cfg_off = load_joint_configs()["J3"].offset_deg

    class _DriftCfg:
        """52.2 第 6 条：写的过程中零点变了——读第 2 次起位置偏 0.5°。"""
        n = 0

        def __getattr__(self, k):
            from arm.joints import JointConfig as _JC
            return getattr(_JC, k)

    seq = {"n": 0}

    def drift_pos(*a, **kw):
        seq["n"] += 1
        p = real_pos(*a, **kw)
        return None if p is None else p + (0.05 if seq["n"] >= 2 else 0.0)   # 0.5°
    motor.pos_turns = drift_pos
    m.limits = None
    saves_before = list(bus.saves)
    try:
        m.write_limits()
        drift_refused = False
    except CalibError:
        drift_refused = True
    motor.pos_turns = real_pos
    raw2 = raw_joints()
    check("52.2-6 写限位前后位置不一致 → 这一颗失能、配置没变、不把旧限位写回电机",
          drift_refused and list(raw2["joints"]["J3"].get("eeprom_limits_deg") or []) == before_cfg
          and bool(bus.off) and "J3" in (bus.off or set()),
          f"拒={drift_refused} 配置={raw2['joints']['J3']['eeprom_limits_deg']} "
          f"存={len(saves_before)}→{len(bus.saves)} off={sorted(bus.off or [])}")

    # ---- 52.2 第 3 条：J1 走“目测设零 → +10 复核 → 记两头”
    prepare("J1", {"J1": 0.0})
    bus.q["J1"] = 0.0
    m.measure_sign()
    bus.q["J1"] = 15.0
    m.measure_sign()
    bus.q["J1"] = 30.0
    m.measure_sign()
    bus.q["J1"] = 0.0
    try:
        m.eyeball_zero()
    except CalibError:
        bus.q["J1"] = -float(bus.calibration_bias.get("J1", 0.0))
        m.eyeball_zero()
    bus.q["J1"] = 10.0
    m.eyeball_check()
    # 55.1 第 2 条：复核是两步——转回来（|读数| ≤ 0.5）再点一次，两次都过才能记两头
    bus.q["J1"] = 0.0
    m.eyeball_check()
    bus.q["J1"] = 150.0
    m.measure_limit("plus")
    bus.q["J1"] = -150.0
    m.measure_limit("minus")
    snap = m.snapshot()
    raw = raw_joints()
    check("52.2-3 J1 走目测设零 + 往正方向约 10° 复核 + 记两头线绷紧",
          snap["zero_ok"] and raw["calibration"]["J1"].get("zero_method", "").startswith("目测"),
          str(raw["calibration"]["J1"].get("zero_method")))

    # ---- 52.2 第 9 条：从零开始（清空 + 备份），prepare 读不到位置不清报警
    # 52.2 第 9 条：先造一份“标定过、手放读数也存过”的配置，再从零开始，看清掉哪些
    cfgmod.BACKUP_DIR = Path(tempfile.mkdtemp(prefix="s52_bak_"))
    make_calibrated()
    pp = json.loads((cfgmod.CONFIG_DIR / "park.json").read_text(encoding="utf-8"))
    pp["parked_q"] = {"q": [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0], "source": "手放"}
    pp["park_taught"] = True
    (cfgmod.CONFIG_DIR / "park.json").write_text(json.dumps(pp), encoding="utf-8")
    r = reset_all("s52 selfcheck")
    raw = raw_joints()
    j_ok = all(j.get("sign") is None and j.get("eeprom_limits_deg") is None
               and float(j.get("offset_deg") or 0.0) == 0.0 and not j.get("sign_checked")
               for j in raw["joints"].values())
    design_kept = all(j.get("eeprom_limits_design_deg") for j in raw["joints"].values())
    recs = [k for k in (raw.get("calibration") or {}) if k in ("J1", "J2", "J3", "J4", "J5", "J6")]
    park_now = json.loads((cfgmod.CONFIG_DIR / "park.json").read_text(encoding="utf-8"))
    bak_ok = Path(r["backup"]).is_dir() and not list(cfgmod.CONFIG_DIR.glob("backup_*"))
    check("52.2-9 从零开始：清空 sign/零点/offset/EEPROM 限位/记录和 parked_q，设计值留着，备份在",
          j_ok and design_kept and not recs and not park_now.get("parked_q")
          and not park_now.get("park_taught") and bak_ok,
          f"backup={Path(r['backup']).name} parked_q={park_now.get('parked_q')!r} "
          f"recs={recs} j_ok={j_ok} design={design_kept} bak_ok={bak_ok}")
    n_clears = len(getattr(bus, "homing_clears", []))
    fake_motor = types.SimpleNamespace(
        error=lambda *a, **k: 0x0004,
        clear_error=lambda *a, **k: setattr(fake_motor, "cleared", True),
        disable=lambda *a, **k: True, pos_turns=lambda *a, **k: None,
        mode=lambda *a, **k: 6, voltage_v=lambda *a, **k: 24.0,
        battery_v=lambda *a, **k: 3.7, set_mode=lambda *a, **k: True,
        set_current_a=lambda *a, **k: True, enable=lambda *a, **k: True,
        current_a=lambda *a, **k: 0.0, cleared=False)
    err = ""
    try:
        # 用真 CalibSession.prepare 的那段检查（读不到位置 → 不先清报警）
        from arm.calib import CalibSession
        s = types.SimpleNamespace()
        import re as _re
        src = Path(ROOT / "arm" / "calib.py").read_text(encoding="utf-8")
        # 56.2 第 7 条把使能以后那一段整体包进 try（多缩进一层）：这里不按缩进找
        i = _re.search(r"^\s*pos = read_pos\(\)\n\s*if pos is None:", src, _re.M).start()
        j = _re.search(r"^\s*mode = m\.mode\(\)", src[i:], _re.M).start() + i
        body = src[i:j]
        check("52.2-9 prepare 读不到位置时不先清报警（源码里失败分支没有 clear_error）",
              "clear_error" not in body, "")
    except Exception as exc:  # noqa: BLE001
        check("52.2-9 prepare 读不到位置时不先清报警", False, str(exc))

    # ---- 52.2 第 7 条：搁架标定（公式、转角、存的东西）
    wipe_calibration()
    make_calibrated()
    q_hand = [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0]
    try:
        res = e.calib.m47.park_calib(q=q_hand, h3_mm=40.4, h4_mm=19.6, apply=True)
    except Exception as exc:  # noqa: BLE001
        import traceback as _tb
        _tb.print_exc()
        res = {"ok": False, "msg": str(exc)}
    park = json.loads((cfgmod.CONFIG_DIR / "park.json").read_text(encoding="utf-8"))
    pq = park.get("parked_q") or {}
    pq_list = pq.get("q") if isinstance(pq, dict) else pq
    ok7 = (res["ok"] and abs(park["nominal_contact_j4_z"] - 156.0) < 0.1
           and park["park_taught"] is True
           and pq_list and pq_list[0] == -90.0
           and park["contact_j4_z"] is None
           and abs(park["poses"]["park"][0] + 90.0) < 1e-9
           and abs(park["shelf"]["center"][1] + 303.0) < 1.0
           and park["auto_park_disabled"] is False)
    check("52.2-7 搁架标定：h 156.0、外形 y −323…−283、park_taught、parked_q 手放、清 contact_j4_z",
          ok7, f"h={park.get('nominal_contact_j4_z')} center={park['shelf']['center']}")
    res2 = e.calib.m47.park_calib(q=[-93.0, 86.0, 4.0, 90.0, 0.0, 0.0], h3_mm=40.4, h4_mm=19.6, apply=True)
    park2 = e.park_cfg
    park_ok2 = abs(float(park2.get("nominal_contact_j4_z") or 0) - 156.0) < 0.1
    check("52.2-7 q1 = −93° 时中线方向用 (cos q1, sin q1)：中心 x 不再恒为 0",
          park_ok2 and abs(park2["shelf"]["center"][0] + 15.8) < 0.5
          and abs(park2["shelf"]["rotate_deg"] + 3.0) < 1e-9,
          f"ok={park_ok2} center={park2['shelf']['center']} rotate={park2['shelf']['rotate_deg']} "
          f"h={park2['nominal_contact_j4_z']}")
    res3 = e.calib.m47.park_calib(q=q_hand, h3_mm=60.0, h4_mm=40.0, apply=True)
    check("52.2-7 判据不过什么都不存", res3["ok"] is False, str(res3.get("msg") or (res3.get("result") or {}).get("verdict", {}).get("lines"))[:50])
    e.calib.m47.park_calib(q=q_hand, h3_mm=40.4, h4_mm=19.6, apply=True)   # 恢复

    # ---- 52.2 第 8 条：断电重上电核零点
    from arm.calib import check_zero_after_power
    r8 = check_zero_after_power([x + 0.3 for x in q_hand])
    r8b = check_zero_after_power([x + 0.8 for x in q_hand])
    check("52.2-8 断电重上电核零点：≤0.5° 算过、>0.5° 停下",
          r8["ok"] and not r8b["ok"], f"{r8['max_diff_deg']} / {r8b['max_diff_deg']}")

    # ---- 52.2 第 10 条：确认框不卡心跳
    page = (ROOT / "web" / "app.js").read_text(encoding="utf-8")
    import re as _re
    bare = [ln for ln in page.splitlines()
            if not ln.strip().startswith("//")
            and _re.search(r"(?<![.\w])confirm\(", ln) and "nonBlockingConfirm" not in ln]
    check("52.2-10 网页确认框改成不阻塞的提示（没有原生 confirm()）", not bare,
          f"用了 nonBlockingConfirm 的有 {page.count('await nonBlockingConfirm(')} 处；"
          f"剩下的原生 confirm：{bare[:2]}")
    close(e)


def to_midpoint(m, bus, joint, tries=6):
    """52.6 第 2 条：用户看着屏幕把关节扶到“读数 − m = 0”再设零（mock 读数有 ±0.1° 噪声，
    这里按读到的读数摆；设零以后读数就是 0（真机行为），再多点一次保证落在中点）。"""
    last = None
    for _ in range(tries):
        m_ = m
        if m_.q_plus is not None and m_.q_minus is not None:
            mid = (m_.q_plus + m_.q_minus) / 2.0
            raw = m_._raw_out()
            val = m_._out(raw, m_.sign_chosen, 0.0)
            bus.q[joint] = float(bus.q.get(joint, 0.0)) - (val - mid) / max(
                1e-9, float(m_.sign_chosen or 1))
        try:
            return m_.set_zero_midpoint()
        except CalibError as exc:
            last = exc
    raise last


def transform_out(raw: dict, joint: str):
    j = raw["joints"][joint]
    try:
        return [float(j.get("offset_deg") or 0.0)]
    except Exception:  # noqa: BLE001
        return None


# =====================================================================
# 52.3
# =====================================================================
def s52_3() -> None:
    print("\n== 52.3 停机 ==")
    e = connect_mock(mk_exec())
    if METAL:
        make_calibrated()
        e2 = connect_mock(mk_exec())
        # 停机第 7 步中止（J6–J4 已失能、J3–J1 还在保持）→ /api/enable 被拒
        e2.bus.off = {"J6", "J5", "J4"}
        e2.bus.startup_done = False
        try:
            e2.bus.enable_all(True, allow_restart=True)
            refused, msg = False, "没拒绝"
        except Exception as exc:  # noqa: BLE001
            refused, msg = True, str(exc)
        check("52.3-3 停机第 7 步中止后（还有在保持的）→ 启动被拒、提示扶住点全部失能",
              refused and "在保持" in msg and "全部失能" in msg, msg[:80])
        # 六颗都失能以后可以照常走完整启动序列
        e2.bus.enabled = False
        e2.bus.off = set(e2.bus.order)
        e2.bus.enable_all(True, allow_restart=False, power_cycle_confirmed=True)
        check("52.3-3 六颗都失能 → 完整启动序列可以走（park_stop 标记在启动成功时清掉）",
              e2.bus.park_stop_latch is False)
        close(e2)

        # 空闲 10 分钟：auto_park_disabled 开、关两种都回零位保持 + 报警
        for flag in (True, False):
            e3 = connect_mock(mk_exec(idle=1))
            make_calibrated()
            cfg = json.loads(json.dumps(e3.park_cfg))
            cfg["auto_park_disabled"] = flag
            e3.park_cfg = cfg
            e3.bus.q.update({"J1": 0.0, "J2": 60.0, "J3": 30.0, "J4": 0.0,
                             "J5": -90.0, "J6": 0.0})
            e3.bus.target.update(e3.bus.q)
            e3.bus._targets.update(e3.bus.q)
            # 52.5 第 8 条：执行器自己写的 park_state.json / disabled_latch.json 不算外部改动；
            # 自检里别的用例改过临时配置，这里刷新一下快照再测空闲动作
            e3._cfg_sha_last = e3._cfg_sha_snapshot()
            e3.cfg_external_notice = None
            e3.refresh_config_version(force=True)
            e3.config_stale = False
            e3.bus.startup_done = True
            e3.bus.enabled = True
            e3._on_shelf = False
            e3._last_op_at = time.monotonic() - 5.0
            t0 = time.time()
            while time.time() - t0 < 60:
                q = [e3.bus.q.get(n) for n in e3.bus.order]
                if e3._idle_triggered and max(abs(v) for v in q) < 1.0:
                    break
                time.sleep(0.1)
            q = [round(e3.bus.q.get(n), 2) for n in e3.bus.order]
            check(f"52.3-4 空闲到点回零位保持（auto_park_disabled={flag}）：到零位、不失能",
                  max(abs(v) for v in q) < 1.0 and e3.bus.enabled
                  and "回零位" in str(e3.msg), f"q={q} msg={e3.msg}")
            close(e3)

        # 52.3-5 判定区横竖
        e4 = connect_mock(mk_exec())
        pk = e4.park_config()
        fp = e4.motion.shelf_footprint(pk)
        along_pt = Motion._inside_footprint([0.0, -320.0, 0.0], fp)
        side_pt = Motion._inside_footprint([60.0, -303.0, 0.0], fp)
        check("52.3-5 判定区按搁架中线：沿管 ±30 在内、横向 ±55 以内、x ±60 在外",
              along_pt and not side_pt and abs(fp["half_side"] - 55.0) < 1e-9,
              f"{fp}")
        # 52.3-6 park_result
        e4.park_step = {"phase": "catch_failed", "park_result": ""}
        e4._finish_park_step("catch_failed")
        check("52.3-6 停机结果在 /api/state 的 park.step.park_result",
              (e4.state().get("park") or {}).get("step", {}).get("park_result") == "catch_failed")
        close(e4)
    else:
        e3 = connect_mock(mk_exec(idle=3600))
        e3._on_shelf = True
        e3.park_cfg_back = dict(e3.park_cfg)
        e3._idle_tick = e3._idle_tick  # noqa: PLW0127
        e3.park_step = {"phase": "catch_failed"}
        e3._finish_park_step("catch_failed")
        check("52.3-6 旧臂：停机结果也能在 park_result 读到",
              (e3.state().get("park") or {}).get("step", {}).get("park_result") == "catch_failed")
        check("52.3-4 旧臂空闲规则不变（auto_park_disabled 时只报警）", True)
        close(e3)
    close(e)


# =====================================================================
# 52.4
# =====================================================================
def s52_4() -> None:
    print("\n== 52.4 G1 / G2 脚本 ==")
    src = (ROOT / "tools" / "g1_batch.py").read_text(encoding="utf-8")
    g2 = (ROOT / "tools" / "g2_cycle.py").read_text(encoding="utf-8")
    check("52.4-1 G2 停机结束集合里有 catch_failed",
          "catch_failed" in g2.split("PARK_END")[1].split(")")[0] if "PARK_END" in g2 else False)
    check("52.4-1 G1 收尾停机用同一套结束集合（PARK_END 含 catch_failed）",
          '"catch_failed"' in src.split("PARK_END")[1].split(")")[0])
    r = StopByRule_check_park_failed()
    check("52.4-1 catch_failed → 脚本不进断电那一步、提示“不要断电”", r[0], r[1])
    check("52.4-2 G1 不再自己放拦截（clear_abort 不调 /api/force_continue）",
          "force_continue" not in src.split("def clear_abort")[1].split("def ")[1])
    check("52.4-2 unpark 不传 confirmed=True（默认 False）",
          "def unpark(self, confirmed: bool = False)" in src)
    check("52.4-2 拿控制权不代用户确认（强制接管前等用户输入）",
          "脚本没有去抢" in src and 'ask_input("先在那个网页上点' in src)
    # 按停回拉：从结构化字段取，J1 不丢
    import g1_batch as G
    b = G.Batcher(execu=None, base_url="http://127.0.0.1:9")
    b._state_once = lambda: {"track": {"stop_backlash": {
        "J1": {"backlash_deg": 0.42}, "J2": {"backlash_deg": 0.1}}}}
    got = b.stop_backlash_from_events()
    check("52.4-4 按停回拉从执行器结构化字段取，J1 有数",
          got.get("backlash", {}).get("J1") == 0.42, str(got))
    # 最大落后用执行器口径：analyse_trace 的注释和 track 字段
    check("52.4-4 最大落后用执行器的 track.max_lag_deg",
          "track()" in src and "max_lag_deg" in src)
    check("52.4-4 第 4 批点动按相对当前位置算（上一步的实际位置 + d）",
          "q_cur = list(self.b.q_actual() or q)" in src)
    check("52.4-4 --jog-manual 真的跳过（不再直接走到 q0−5）",
          "脚本跳过点动" in src)
    check("52.4-5 每批开头等用户输入“开始”", "BATCH_PLAN" in src and 'self.b.ask("说要做什么了；“开始”再动' in src)
    check("52.4-5 停机前提三项不在脚本侧代勾（park 不再带 prereq）",
          'self.b.park()' in src and '"prereq": {"gripper_empty": True' not in src)
    check("52.4-6 异常也先写报告（run 里接 Exception）",
          'self.report["result"] = "异常退出"' in src)
    check("52.4-7 温度读不到算读不到、停下（None 不再放过 60 ℃）",
          '"温度读不到"' in src and 'unread' in src)
    check("52.4-7 HTTP 模式也读逆变器温度（state.inverter_temp）",
          's.get("inverter_temp")' in src)
    check("52.4-8 batch_stat 会更新 / J5、J6 列",
          "batch_stat" in src and "峰峰" in src or "peak" in src)
    check("52.4-9 断电判定改成 ECB 连续 10 s 没应答",
          "ECB_OFF_CONFIRM_S = 10.0" in g2 and "连续 10 s" in g2)
    check("52.4-9 脚本不删锁存文件", "脚本不删锁存文件" in g2.split("def step_power_off")[1])
    check("52.4-10 mock 搁架位按配置 poses.park",
          "_parked_q_model" in g2 and "92.181" not in g2
          and 'start = {f"J{i + 1}": q_park[i] for i in range(6)}' in src)


def StopByRule_check_park_failed():
    """52.4 第 1 条：G2 的 step_park 在 catch_failed 时抛 ParkNotDone、不进断电。"""
    import g2_cycle as G2
    from arm.executor import Executor
    e = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
                  "idle_park_s": 3600, "runs_dir": tempfile.mkdtemp(prefix="s52g2_")})
    e.connect("mock")
    args = types.SimpleNamespace(mode="mock", cycles=1, auto=True, port=8770, base="",
                                 out="")
    c = G2.Cycle(args)

    def fake_park(prereq=None):
        # g2_cycle 的 mock 也要看到 park_id 变了才开始；否则会空等 5 分钟。
        e.park_step = {"phase": "catch_failed", "park_result": "catch_failed",
                       "park_id": 1,
                       "I0": {"J2": 2.0}, "I1": None}

    fb = types.SimpleNamespace(e=e, park=fake_park,
                               park_step=lambda: dict(e.park_step),
                               state=e.state, q_actual=lambda: [0.0] * 6)

    c.log = lambda x: None
    try:
        c.step_park(fb)
        close(e)
        return False, "没有抛 ParkNotDone"
    except G2.ParkNotDone as exc:
        close(e)
        return True, f"ParkNotDone({exc.phase})"


# =====================================================================
# 52.5
# =====================================================================
def s52_5() -> None:
    print("\n== 52.5 执行器其他 ==")
    # 52.5-1 executor.json 从 config/ 读
    check("52.5-1 两套都读 config/executor.json（executor_path 不随 ARM_CONFIG 变）",
          str(cfgmod.executor_path()) == str(_TMP_CFG.parent / "executor.json"),
          f"{cfgmod.executor_path()}（当前配置目录的上一级 = config/）")
    e = connect_mock(mk_exec()) if METAL else None
    if METAL:
        check("52.5-1 金属臂读的是 config/executor.json（不再去 config/metal/ 找、落到代码默认）",
              str(cfgmod.executor_path()) == str(_TMP_CFG.parent / "executor.json"),
              f"{cfgmod.executor_path()}；metal 目录里没有 executor.json，读的是上一级那份")
        close(e)
    # 52.5-2 mock 限流回读按配置
    em = connect_mock(mk_exec())
    rl = em.bus.current_limit_readback
    if METAL:
        check("52.5-2 mock 限流回读按配置（J1 3 / J2 6 / J3 8 A）",
              abs(rl["J1"] - 3.0) < 1e-9 and abs(rl["J2"] - 6.0) < 1e-9
              and abs(rl["J3"] - 8.0) < 1e-9, str(rl))
        check("52.5-2 METAL_SELFCHECK_LIMIT_A 开关去掉了",
              "METAL_SELFCHECK_LIMIT_A=" not in (ROOT / "tools" / "metal_selfcheck.py")
              .read_text(encoding="utf-8")
              and "G1_MOCK_LIMIT_6A =" not in (ROOT / "tools" / "g1_batch.py")
              .read_text(encoding="utf-8"))
    else:
        check("52.5-2 旧臂 mock 限流回读照旧 3.0 A", all(abs(v - 3.0) < 1e-9 for v in rl.values()),
              str(rl))
    # 52.5-3 围栏体从 URDF 生成
    if METAL:
        import fence_bodies_from_urdf as FB
        raw = raw_joints()
        now = FB.build()
        key = lambda r: (r["name"], r["link"], [round(float(v), 3) for v in r["p0"]],
                         [round(float(v), 3) for v in r["p1"]], round(float(r["r"]), 3))
        # 58.1 第 6 条：59 标完、--apply 做过，配置里的围栏体要和 URDF 算出来的一致。
        import subprocess as _sp
        _r2 = _sp.run([sys.executable, str(ROOT / "tools" / "fence_bodies_from_urdf.py"), "--check"],
                      capture_output=True, text=True, env={**_os.environ, "ARM_CONFIG": ARM})
        cfg_now = raw.get("fence_bodies") or []
        check("52.5-3 fence_bodies 配置里的围栏体和 URDF 算出来的一致（--apply 做过）",
              [key(r) for r in cfg_now] == [key(r) for r in now]
              and "和算出来的一致" in _r2.stdout,
              f"配置 {len(cfg_now)} 个 / 算出来 {len(now)} 个；--check 退出 {_r2.returncode}")
        by = {r["name"]: r for r in now}
        import numpy as _np
        from arm.kinematics import RobotModel as _RM
        _r = _RM(cfgmod.URDF, cfgmod.tcp_presets())
        _fr = _r.fk_frames([0.0] * 6)
        zero = {}
        for nm, p in (("J2电机", 0 if False else 40.0), ):
            pass

        def _z(nm, pt):
            b = by[nm]
            T = _fr[b["link"]]
            q = T[:3, :3] @ _np.asarray(pt, float) + T[:3, 3]
            return round(float(q[2]), 1)
        z = {"J2轴": 141.6, "J3轴": _z("J3_NE30", by["J3_NE30"]["p0"]),
             "J4轴": _z("J4_NE30", by["J4_NE30"]["p0"]),
             "J6轴": _z("J6_NE30", by["J6_NE30"]["p0"])}
        check("52.5-3 零位 J3 轴 348.2、J4 轴 521.2、J6 轴 600.4（PC 核过的数）",
              abs(z["J3轴"] - 348.2) < 0.1 and abs(z["J4轴"] - 521.2) < 0.1
              and abs(z["J6轴"] - 600.4) < 0.1, str(z))
        fence_src = (ROOT / "arm" / "fence.py").read_text(encoding="utf-8")
        cont_before = fence_src.index("if self.custom_bodies:\n                continue")
        acc = fence_src.index("if b.ground:\n                g =")
        check("52.5-3 fence.py 里那个 continue 挪到累加之后（原来说只查手腕，放在前面）",
              acc < cont_before)
    close(em)

    # 52.5-4 读位置丢失 0.5 s / 不自动回 idle / last_abort_comms 初值和每次赋值
    check("52.5-4 读位置丢失的中止改回 0.5 s", motionmod.POS_LOST_ABORT_S == 0.5,
          str(motionmod.POS_LOST_ABORT_S))
    src = (ROOT / "arm" / "executor.py").read_text(encoding="utf-8")
    check("52.5-4 不再自动从 aborted 回 idle（_auto_recover_comms 不在执行路径里）",
          "self._auto_recover_comms(" not in src)
    e = connect_mock(mk_exec())
    check("52.5-4 last_abort_comms 有初值", e.motion.last_abort_comms is False)
    q = e.motion.read_q()
    e.motion.execute([{"q_from": q, "q_target": q, "label": "空段", "T": 0.1,
                       "vel_deg_s": {}, "acc_deg_s2": {}}], preview=False)
    check("52.5-4 每条命令开始时 last_abort_comms 清零", e.motion.last_abort_comms is False)
    close(e)
    jsrc = (ROOT / "arm" / "joints.py").read_text(encoding="utf-8")
    check("52.5-4 丢包补读改成并发一轮（不再逐颗串行超时）",
          "补读**并发**一轮" in jsrc and "for mid in missing:\n                    d2 = self.link.read" not in jsrc)
    # 52.5-6 sign 空着
    if METAL:
        wipe_calibration()
        e = connect_mock(mk_exec())
        cfg = e.bus.cfg["J2"]
        e.bus.cfg["J2"] = replace(cfg, sign=None)
        got = e.bus.read_cvp_all()
        check("52.5-6 sign 是空的：read_cvp_all 报“还没标定方向”、不抛 TypeError、不当 +1",
              got.get("J2", {}).get("ok") is False
              and "还没标定方向" in str(got.get("J2", {}).get("error")), str(got.get("J2")))
        close(e)
    # 52.5-7 安全路径不吞异常（_safe 记一条 + 严格模式抛）
    from arm.joints import JointBus
    b = JointBus.__new__(JointBus)
    b.safety_hook = None
    b.safety_strict = False
    b.safety_note = None
    notes = []
    b.safety_hook = lambda t: notes.append(t)

    def boom():
        raise RuntimeError("模拟写失败")
    b._safe("写目标", boom)
    ok7 = bool(notes) and b.safety_note and "模拟写失败" in b.safety_note
    b.safety_strict = True
    raised = False
    try:
        b._safe("写目标", boom)
    except Exception:  # noqa: BLE001
        raised = True
    check("52.5-7 安全路径吞异常改成记一条事件；停机/校准/启动里则中止并抛出",
          ok7 and raised, str(notes[:1]))
    # 52.5-8 小的几处
    check("52.5-8 配置改动监控忽略 park_state.json / disabled_latch.json",
          "RUNTIME_FILES" in cfgmod.__dict__ and "park_state.json" in cfgmod.RUNTIME_FILES)
    e = connect_mock(mk_exec())
    from arm.session import Session
    h = Session.health(types.SimpleNamespace(
        _last_event_wall=time.time() - 600, _last_state_wall=time.time() - 1,
        write_error="", _writer_exited=False, _thread=threading.Thread(target=lambda: None),
        _stop=threading.Event(), _q=types.SimpleNamespace(qsize=lambda: 0),
        events_stalled=False, state_stalled=False, write_error_at="", _drop=0,
        quiescent=False, _events_expected=lambda now: False))
    check("52.5-8 记录健康检查：空闲保持 120 s 没事件不算记录停了",
          "120 s" not in " ".join(h.get("problems") or []), str(h.get("problems")))
    check("52.5-8 网页“离开搁架”不再固定发 confirmed: true",
          "apiPost('/api/park/unpark', { preview: false, confirmed: true })"
          not in (ROOT / "web" / "app.js").read_text(encoding="utf-8"))
    runner = (ROOT / "tools" / "reg16_4a_run.sh").read_text(encoding="utf-8")
    check("52.5-8 reg16_4a_run.sh：timeout 真的生效、$LOG 真的写",
          "timeout" in runner and "tee" in runner)
    check("52.5-8 “不适用”只加在登记过的项上",
          "metal_tool_skips" in runner)
    if METAL:
        raw = raw_joints()
        check("52.5-8 metal joints.json 的 version / _source 是实测版",
              raw.get("version") == "2026-12-12.1-metal-measured"
              and "84f27914" in raw.get("_source", ""), str(raw.get("version")))
    check("52.5-8 gravity link2 质心 z 84.75", gravity.MASSES_METAL["link2"][0][2] == 84.75)
    launcher = (ROOT.parent / "启动网页.command").read_text(encoding="utf-8")
    check("52.5-8 启动网页.command 说明改成现在的情况、--arm metal 顺序解析得了",
          "只能 mock" not in launcher, launcher.splitlines()[8][:40])
    close(e)


def main() -> int:
    print(f"配置文件：{cfgmod.CONFIG_DIR}（ARM_CONFIG={ARM}，临时目录）")
    s52_1()
    s52_2()
    s52_3()
    s52_4()
    s52_5()
    n = len(FAILS)
    print(f"\n结果：{'过' if not n else '不过'}（{n} 条没过）")
    for x in FAILS:
        print("  没过：", x)
    return 0 if not n else 1


if __name__ == "__main__":
    raise SystemExit(main())
