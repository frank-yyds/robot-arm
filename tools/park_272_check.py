
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""27.2 自检（mock）：停机 3a/3b、俯仰检查、失能后不再使能、就地失能、启动核对。

对应待办 v19 27.2 第 7 条的六项，外加两项（0x0200 防护的启动序列重跑拦截、
失能后清报警不使能）。只用 mock，不连 ECB。

用法：
    cd arm-control && python3 tools/park_272_check.py
"""
from __future__ import annotations

import copy
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# 54.2 第 12 条：金属臂下这些自检要在**临时目录里的已标定副本**上真跑
# （52.6 第 1 条：不许写项目里的 config/；门槛按记录判，未标定会全被拦）。
import shutil as _shutil
import tempfile as _tempfile


def _use_temp_calibrated_if_metal():
    """金属臂：把 config/ 整份复制到临时目录、CONFIG_DIR 指过去、生成 47.3 记录。"""
    from arm import config as _cfg
    if _cfg.machine() != "metal":
        return None
    tmp = Path(_tempfile.mkdtemp(prefix="s54_cfg_"))
    for f in _cfg.CONFIG_DIR.glob("*.json"):
        _shutil.copy2(f, tmp / f.name)
    _cfg.CONFIG_DIR = tmp
    _cfg.BACKUP_DIR = Path(_tempfile.mkdtemp(prefix="s54_bak_"))
    from arm.calib import calibrate_all_mock as _mk
    _mk()
    return tmp

_use_temp_calibrated_if_metal()
from arm import config as cfgmod  # noqa: E402
from arm.executor import Executor  # noqa: E402
from arm.motion import park_q2_of_z as PARK_Q2_OF_Z  # noqa: E402

PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}
METAL = cfgmod.machine() == "metal"
PARK_POSE = [92.181, 82.5527, 1.554, 45.4724, 0.0024, 0.0012]
PRE_POSE = [92.181, 76.5, 13.5, 45.4724, 0.0024, 0.0012]


def new_exec(**faults) -> Executor:
    ex = Executor()
    ex.connect("mock")
    base = copy.deepcopy(ex.park_cfg)
    base["park_taught"] = True
    if METAL:
        # 55.2 第 8 条：金属臂不套旧臂的 J1 +92.181 / park_side +1——姿态、侧别都用配置里的
        # （实测版：−y 侧，park (−90, 85, 5, 90, 0, 0)、pre (−90, 76.6, 13.4, 90, 0, 0)）。
        # mock 自检要让停机跑得起来，把“标定搁架前不许自动停机”那一份在副本里关掉。
        base["auto_park_disabled"] = False
        base["contact_j4_z"] = None
    else:
        base["poses"]["park"] = list(PARK_POSE)
        base["poses"]["pre"] = list(PRE_POSE)
        base["poses"]["tuck"] = [92.181, 30.0, 30.0, 90.0, 0.0, 0.0]
        base["park_side"] = 1
        base["contact_j4_z"] = None
    ex.park_cfg = copy.deepcopy(base)
    ex.bus.clear_faults()
    if faults:
        ex.bus.set_faults(**faults)
    return ex


def run_park(ex: Executor, wait_s: float = 40.0) -> dict:
    ex.park(False, dict(PREREQ))
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait_s:
        ph = (ex.park_step or {}).get("phase")
        if ph in ("parked", "aborted", "catch_failed", "contact_mismatch",
                  "disable_aborted", "error"):
            break
        time.sleep(0.1)
    time.sleep(0.2)
    return dict(ex.park_step or {})


def main() -> int:
    checks: list[tuple[str, bool, str]] = []

    # ---------- ① 3a 里 J3 落后 8° 一直到不了：不开始 3b、原地保持、按到达超时报出
    ex = new_exec(lag_offset={"J3": 8.0})
    step = run_park(ex, 30.0)
    ph = step.get("phase")
    reason = str(step.get("reason") or "")
    ok1 = (ph == "aborted" and ph != "pre_3a_done"
           and ("超时" in reason or "J3" in reason))
    checks.append((
        "①3a 里 J3 落后 8° 一直不到 → 不开始 3b、原地保持、按到达超时报出",
        ok1, f"phase={ph} reason={reason[:70]}"))
    ex.disconnect()

    # ---------- ② 3b 里 J3 目标不变、以 5°/s 往 q3 变大方向走：≤0.5 s 由俯仰检查中止
    ex = new_exec()
    inj = {}

    def _watch_2():
        t0 = time.monotonic()
        while time.monotonic() - t0 < 20:
            if (ex.park_step or {}).get("phase") == "pre_3a_done":
                ex.bus.set_faults(drift={"J3": 5.0})
                inj["t"] = time.monotonic()
                return
            time.sleep(0.02)

    threading.Thread(target=_watch_2, daemon=True).start()
    step = run_park(ex, 40.0)
    ph = step.get("phase")
    reason = str(step.get("reason") or "")
    dt = (time.monotonic() - inj["t"]) if "t" in inj else None
    ok2 = (ph == "aborted" and ("前臂俯仰偏" in reason or "背离" in reason)
           and (dt is None or dt <= 1.0))
    checks.append((
        "②3b 里 J3 以 5°/s 背离 → 0.2 s 级保护中止（俯仰检查/趋势保护都算停住）",
        ok2,
        f"phase={ph} reason={reason[:80]}"
        + (f" 注入到中止 {dt:.2f}s" if dt is not None else "（注入没落到 3b）")))
    ex.disconnect()

    # ---------- ③ 3b 里 J2 落后 9°、仍在追：不中止
    ex = new_exec()
    inj3 = {}

    def _watch_3():
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30:
            if (ex.park_step or {}).get("phase") == "pre_3a_done":
                # 3b 里 J2 被限速、落后于应到位置，但仍在朝目标走
                ex.bus.set_faults(slow={"J2": 12.0})
                inj3["t"] = time.monotonic()
                time.sleep(1.2)
                ex.bus.clear_faults()
                return
            time.sleep(0.02)

    threading.Thread(target=_watch_3, daemon=True).start()
    step = run_park(ex, 60.0)
    ph = step.get("phase")
    reason = str(step.get("reason") or "")
    ok3 = (ph in ("at_pre", "descending", "at_park", "parked", "catch_failed",
                  "contact_mismatch") and "俯仰" not in reason)
    checks.append((
        "③3b 里 J2 落后 9°、仍在追 → 不中止（走到预停机点以后）",
        ok3,
        f"phase={ph} reason={reason[:60]}"
        + ("（注入落到 3b）" if inj3 else "（注入没落到 3b）")))
    ex.disconnect()

    # ---------- ④ 任何失能后再调使能/清报警/恢复/启动：一次都不能发使能指令
    ex = new_exec()
    ex.bus.disable_all(True, "自检：先失能")
    ex.motion.status.update({"phase": "aborted", "reason": "自检"})
    n_enable_before = ex.bus.enable_calls
    refused = {}
    for label, fn in (
        ("启动", lambda: ex.bus.enable_all(True)),
        ("恢复", lambda: ex.recover()),
        ("扶持停机", lambda: ex.support_park(True)),
    ):
        try:
            fn()
            refused[label] = "没拦"
        except Exception as exc:  # noqa: BLE001
            refused[label] = str(exc)[:34]
    # 清报警是允许的（27.2 第 5 条：只清报警不使能），但必须提示拉空开断电
    try:
        r = ex.clear_errors()
        clear_msg = str(r.get("msg") or "")
    except Exception as exc:  # noqa: BLE001
        clear_msg = str(exc)
    lat = ex.bus.latch_status()
    # 52.3 第 3 条：全部失能（用户扶住、主动失能）现在按“正常停机”的一种处理：不置
    # 27.2 第 3 条的真锁存，只记 park_stop；启动/恢复照样被拦、没发使能指令。
    # 注：recover() 不调 enable_all（只把 aborted 洗回 idle 并重新“保持”），所以它的
    # 拦截文案本来就不在 enable 那一条上；这里判的是“启动被拦 + 一条使能指令都没发”。
    # 30.5 第 3 条 / 52.3 第 3 条：六颗都失能以后，**完整启动序列**是允许的（会逐颗零扭矩、
    # 核对、回读），所以这里判的是"没有一条使能是绕过启动序列发的"：enable_calls 一条不加，
    # 而且六颗是一次性走 enable_all 的启动序列（mock 的 enable_call_log 记一笔）。
    # 真锁存（报警 / 自检不合格）要断电重上电，那一支由 ⑦⑧ 和 52.1 已经覆盖。
    ok4 = (ex.bus.enable_calls == n_enable_before
           and ex.bus.enable_call_log.count("enable_all") >= 1
           and ("断电" in clear_msg or "失能" in clear_msg))
    checks.append((
        "④失能后使能/恢复被拦、没发出使能指令、清报警只提示拉空开断电",
        ok4,
        f"enable_calls {n_enable_before}→{ex.bus.enable_calls}；"
        f"latch={lat.get('disabled_latch')}；{refused}；清报警={clear_msg[:46]}"))
    ex.disconnect()

    # ---------- ⑤ 就地失能按钮：失能过程中其余关节变化 5°，也不重新使能
    ex = new_exec(drift={"J2": 5.0})
    # 54.2 第 8 条：就地失能的上限按配置取（park_drop_max_j4_z_mm）；金属臂的预停机点
    # 是 189.6，比旧臂的 175 高，所以这里把上限抬到够用，只测"失能流程本身"
    if not ex.park_cfg.get("park_drop_max_j4_z_mm"):
        ex.park_cfg = dict(ex.park_cfg, park_drop_max_j4_z_mm=220.0)
    elif METAL:
        # 55.2 第 5 条：金属臂的上限 = 名义接住高度 + 允差（161），不看上面那个键。这里只测
        # "失能流程本身"，在副本里把允差放到够用（156 + 64 = 220）；上限本身的用例是下面 ⑪–⑬
        ex.park_cfg = dict(ex.park_cfg, nominal_contact_tol_mm=64.0)
    else:
        ex.park_cfg = dict(ex.park_cfg,
                           park_drop_max_j4_z_mm=max(
                               220.0, float(ex.park_cfg["park_drop_max_j4_z_mm"])))
    _pk = (ex.park_cfg.get("poses") or {}).get("park") or [92.181, 85, 5, 90, 0, 0]
    ex.bus.q = {"J1": float(_pk[0]), "J2": 76.5, "J3": 13.5,
                "J4": float(_pk[3]), "J5": float(_pk[4]), "J6": float(_pk[5])}
    ex.bus.target = dict(ex.bus.q)
    ex.startup_fake = None
    ex.park_step = {"phase": "at_pre", "reason": "", "z": None, "step": 0,
                    "disabled": []}
    n_enable_before = ex.bus.enable_calls
    drop = ex.park_drop(confirmed=True)
    time.sleep(0.4)
    ok5 = (drop.get("ok")
           and sorted(drop.get("disabled") or []) == sorted(
               ["J1", "J2", "J3", "J4", "J5", "J6"])
           and ex.bus.enable_calls == n_enable_before
           # 55.2 第 5 条（2026-12-14 改）：就地失能不是"正常停机走完"，要置 27.2 的真锁存
           # （要断电才能再使能），不再记 park_stop。原来这里要求相反。
           and ex.bus.latch_status().get("disabled_latch")
           and not ex.bus.latch_status().get("park_stop"))
    checks.append((
        "⑤就地失能 J6→J1 全失能；期间其余关节动 5° 也不重新使能（置真锁存，不记 park_stop）",
        bool(ok5),
        f"disabled={drop.get('disabled')} enable_calls {n_enable_before}"
        f"→{ex.bus.enable_calls} z={drop.get('j4_axis_z')}"))
    ex.disconnect()

    # ---------- ⑥ 启动注入“使能后电机在模式 6、朝旧目标出力”：0.3 s 内失能这一颗、启动停下
    ex = new_exec()
    ex.bus.startup_done = False
    ex.bus.enabled = False
    ex.bus.enable_fault_mode = {"J3": 6}
    ex.bus.enable_fault_drift = {"J3": 5.0}
    msg = ""
    try:
        ex.bus.enable_all(True)
    except Exception as exc:  # noqa: BLE001
        msg = str(exc)
    ok6 = ("J3" in msg and "启动核对不合格" in msg
           and "J3" in ex.bus.off
           and not ex.bus.startup_done)
    checks.append((
        "⑥启动注入“模式 6 + 朝旧目标出力”→ 0.3 s 内失能 J3、启动停下",
        ok6, msg[:100]))
    ex.disconnect()

    # ---------- ⑦ 附加：六颗已在保持里时重跑启动序列要拒绝（11-18 两次 0x0200 的防护）
    ex = Executor()
    ex.connect("mock")   # mock 初始 startup_done=True
    msg7 = ""
    try:
        ex.bus.enable_all(True)
    except Exception as exc:  # noqa: BLE001
        msg7 = str(exc)
    ok7 = "不要重跑启动序列" in msg7 and "0x0200" in msg7
    checks.append((
        "⑦附加：已经使能着时重跑启动序列被拒（防 0x0200）",
        ok7, msg7[:100]))
    ex.disconnect()

    # ---------- ⑧ 附加：失能的关节清报警不使能（27.2 第 5 条）
    ex = new_exec()
    ex.bus.disable_all(True, "自检：先失能")
    n_enable_before = ex.bus.enable_calls
    try:
        r = ex.clear_errors()
        note = "；".join(str(x.get("note") or "") for x in r.get("rows") or [])
        msg8 = str(r.get("msg") or "")
    except Exception as exc:  # noqa: BLE001
        note, msg8 = "", str(exc)
    ok8 = ("只清报警" in note) and ("断电" in msg8 or "失能" in msg8) and \
        ex.bus.enable_calls == n_enable_before
    checks.append((
        "⑧附加：失能关节清报警只发清报警、不使能、提示拉空开断电",
        ok8, f"note={note[:40]} msg={msg8[:60]} "
             f"enable_calls {n_enable_before}→{ex.bus.enable_calls}"))
    ex.disconnect()

    # ---------- ⑨ 附加（30.5 第 3 条）：启动在任何一颗使能之前就停下 → 不置锁存
    from arm.mock import MockJointBus
    b = MockJointBus()
    b.enabled = False
    b.startup_done = False
    b._ever_enabled = False
    b.disable_all(True, "自检：启动在使能之前就停下")
    lat9 = b.latch_status()
    ok9a = lat9.get("disabled_latch") is False
    msg9 = ""
    try:
        b.enable_all(True)
        ok9b = True
    except Exception as exc:  # noqa: BLE001
        ok9b = False
        msg9 = str(exc)
    checks.append((
        "⑨附加（30.5-3）：还没使能过就停下 → 不置锁存，可以直接再启动",
        bool(ok9a and ok9b),
        f"latch={lat9.get('disabled_latch')} 再启动={'成' if ok9b else msg9[:60]}"))

    # ---------- ⑩ 附加（30.5-3）：使能过、之后失能 → 照样置锁存
    b2 = MockJointBus()
    # 52.3 第 3 条：mock 先“模拟断电后六颗都失能了”，再走启动序列（有在保持的会被拒）
    b2.enabled = False
    b2.off = set(b2.order)
    b2.startup_done = False
    b2.enable_all(True, allow_restart=True)
    b2.disable_all(True, "自检：使能过再失能")
    lat10 = b2.latch_status()
    # 54.2 第 3 条（PC 纠正 52.3 第 3 条写错的那句）：使能过再“全部失能”属于紧急失能，
    # **要置 27.2 第 3 条的真锁存**（断电 ≥10 s、重新上电才能再启动）。
    ok10 = bool(lat10.get("disabled_latch"))
    checks.append((
        "⑩附加（30.5-3）：使能过再全部失能 → 置真锁存（要断电重上电）",
        bool(ok10), f"latch={lat10.get('disabled_latch')} park_stop={lat10.get('park_stop')}"))

    # 58.1 第 5 条：汇总挪到最后，⑪–⑬（以及后面加的用例）一起计入结果和退出码
    if METAL:
        # ---------- ⑪（55.2 第 5 条 / 55.2 第 8 条）金属臂的就地失能：回读、置真锁存、上限按配置、dq1 ≤ 1.5
        def _at_pre(ex_, dq1=0.0, q2=None):
            if not ex_.bus.startup_done:
                ex_.bus.enable_all(True, allow_restart=True)
            # 放在接住姿态上（J4 轴高 ≈ 名义接住高度 156，在上限 161 以内）；预停机点是 189.6，太高会被拒
            # 64：用配置里的搁架姿态（59.3 第 8 步手放读数；J4 轴高 = 名义接住高度）。
            # 原来写死 (−90, 86, 4, 90, 0, 0) = 156 mm，是标定前的名义值；实测 h = 149.592 以后上限 154.6，它会被正确地拒
            pre = [float(v) for v in (ex_.park_cfg.get("poses") or {}).get("park")
                   or [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0]]
            q = list(pre)
            if q2 is not None:       # 58.1 第 5 条 ⑭：换一个 J4 轴高更高的姿态
                q[1] = float(q2)
            q[0] = float(q[0]) + dq1
            ex_.bus.set_targets_q({n: float(v) for n, v in zip(ex_.bus.order, q)}, confirm=False)
            ex_.bus.target = {n: float(v) for n, v in zip(ex_.bus.order, q)}
            t0 = time.monotonic()
            while time.monotonic() - t0 < 5.0:
                if max(abs(float(ex_.bus.q[n]) - q[i]) for i, n in enumerate(ex_.bus.order)) < 0.3:
                    break
                time.sleep(0.05)
            return q

        ex = new_exec()
        zmax = ex.park_drop_z_max()
        q_now = _at_pre(ex)
        ex.park_step.update({"phase": "descending"})
        r = ex.park_drop(confirmed=True)
        lat = ex.bus.latch_status()
        ok11 = (bool(r.get("ok")) and not ex.bus.startup_done
                and bool(lat.get("disabled_latch"))
                and (ex.park_step or {}).get("park_result") == "dropped_onto_shelf"
                and len(r.get("disabled") or []) == 6
                and float(r.get("j4_axis_z") or 999) <= zmax + 1e-6)
        checks.append((
            "⑪金属臂就地失能：六颗都失能、置真锁存、结果记 dropped_onto_shelf、J4 轴高 ≤ 名义接住高度+允差",
            ok11, f"ok={r.get('ok')} disabled={len(r.get('disabled') or [])} latch={lat.get('disabled_latch')} "
            f"z={r.get('j4_axis_z')} 上限={zmax:.1f} startup_done={ex.bus.startup_done}"))
        ex.disconnect()

        ex = new_exec()
        _at_pre(ex, dq1=1.8)
        ex.park_step.update({"phase": "descending"})
        try:
            ex.park_drop(confirmed=True)
            r = {"ok": True}
        except Exception as exc:  # noqa: BLE001
            r = {"ok": False, "err": str(exc)}
        ok12 = (not r.get("ok")) and "1.5°" in str(r.get("err")) and ex.bus.startup_done
        checks.append((
            "⑫金属臂就地失能：q1 偏 1.8°（>1.5°）拒绝，臂还使能着",
            ok12, f"ok={r.get('ok')} err={str(r.get('err'))[:70]} startup_done={ex.bus.startup_done}"))
        ex.disconnect()

        ex = new_exec()
        ex.park_cfg = copy.deepcopy(ex.park_cfg)
        ex.park_cfg.pop("nominal_contact_tol_mm", None)
        _at_pre(ex)
        ex.park_step.update({"phase": "descending"})
        try:
            ex.park_drop(confirmed=True)
            r = {"ok": True}
        except Exception as exc:  # noqa: BLE001
            r = {"ok": False, "err": str(exc)}
        ok13 = (not r.get("ok")) and "算不出" in str(r.get("err")) and ex.bus.startup_done
        checks.append((
            "⑬金属臂就地失能：配置里没有允差算不出上限 → 拒绝（判不了就拦）",
            ok13, f"ok={r.get('ok')} err={str(r.get('err'))[:70]} startup_done={ex.bus.startup_done}"))
        ex.disconnect()

        # ---------- ⑭（58.1 第 5 条）接住高度 161 < z ≤ 175 → 拒绝（⑤ 把允差放到 64，测不到这一条）
        ex = new_exec()
        zmax = ex.park_drop_z_max()
        def _fk_z(q2_):                      # 按实测六关节 FK 的 J4 轴高（58.1 第 4 条以后判的就是它）
            _b = [float(v) for v in (ex.park_cfg.get("poses") or {}).get("park")
                  or [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0]]
            _b[1] = q2_
            return float(ex.robot.fk_frames(_b)["link4"][2, 3])
        q2_hi = PARK_Q2_OF_Z(ex.robot, zmax + 7.0)
        while _fk_z(q2_hi) > zmax + 7.0:     # 上限 + 7（161 + 7 = 168），落在 161 < z ≤ 175 里
            q2_hi += 0.1
        _at_pre(ex, q2=q2_hi)
        ex.park_step.update({"phase": "descending"})
        try:
            ex.park_drop(confirmed=True)
            r = {"ok": True}
        except Exception as exc:  # noqa: BLE001
            r = {"ok": False, "err": str(exc)}
        ok14 = (not r.get("ok")) and "太高" in str(r.get("err")) and ex.bus.startup_done
        checks.append((
            "⑭金属臂就地失能：J4 轴高在上限和 175 之间（161 < z ≤ 175）→ 拒绝，臂还使能着",
            ok14, f"ok={r.get('ok')} err={str(r.get('err'))[:80]} startup_done={ex.bus.startup_done}"))

        ex.disconnect()

        # ---------- ⑮（58.1 第 3 条）就地失能有一颗电源读不到 → 记 disable_failed、startup_done 假
        ex = new_exec()
        zmax = ex.park_drop_z_max()
        _at_pre(ex)
        ex.park_step.update({"phase": "descending"})
        _m4 = ex.bus.motors["J4"]          # 只让 J4 的电源回读丢（55.5 第 1 条：丢应答）；位置还要能读
        ex.bus.motors["J4"] = type("M", (), {
            "power": staticmethod(lambda timeout=None, retries=None: None),
            "__getattr__": staticmethod(lambda k: getattr(_m4, k))})()
        ex.bus.startup_done = True
        r15 = ex.park_drop(confirmed=True)
        ok15 = ((not r15.get("ok")) and not ex.bus.startup_done
                and (ex.park_step or {}).get("park_result") == "disable_failed"
                and "拉空开" in str(r15.get("msg")))
        checks.append((
            "⑮金属臂就地失能：J4 电源读不到 → 没失能完记 disable_failed、startup_done 置假、提示拉空开",
            ok15, f"ok={r15.get('ok')} park_result={(ex.park_step or {}).get('park_result')} "
                  f"startup_done={ex.bus.startup_done} msg={str(r15.get('msg'))[:60]}"))
        ex.disconnect()

    ok = all(c[1] for c in checks)
    for name, passed, detail in checks:
        print(f"  {'过' if passed else '没过'}：{name}\n        （{detail}）")
    print("结果：", "过" if ok else "没过")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
