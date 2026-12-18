#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十九/六十节自检（59.4 第 1–7 条 + 60.3 新用例，mock，走真路径）。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s59_selfcheck.py

配置复制到临时目录（s55 的 H 一起做）；不碰真机。
"""
from __future__ import annotations

import json
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import s55_selfcheck as H          # noqa: E402
import arm.calib59 as C            # noqa: E402
from arm import calibration        # noqa: E402
from arm import config as cfgmod   # noqa: E402
from arm.mock import R_POWER       # noqa: E402
from arm.sca import MODE_CURRENT   # noqa: E402

check = H.check
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def setup(enable: bool = True):
    H.wipe_calibration()
    e = H.mk_exec()
    e.idle_park_s = 600.0
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    e.calib59.start(False)
    if enable:
        e.enable_calib59(True, True)
    return e, b


def wait_idle(e, timeout: float = 90.0) -> bool:
    t0 = time.monotonic()
    while e.calib59.moving or getattr(e.calib59, "_busy", False):
        if time.monotonic() - t0 > timeout:
            return False
        time.sleep(0.05)
    return True


def put(b, n, q):
    b.q[n] = float(q)
    b.target[n] = float(q)
    b._targets[n] = float(q)
    if hasattr(b, "_trust"):
        b._trust[n] = (float(q), time.monotonic())


def set_writelog(b, path: Path) -> None:
    b.write_log_path = str(path)
    try:
        path.unlink()
    except FileNotFoundError:
        pass
    b.write_log_count = 0


def read_writes(b, path: Path) -> list[dict]:
    try:
        return [json.loads(x) for x in path.read_text(encoding="utf-8").splitlines() if x.strip()]
    except FileNotFoundError:
        return []


def mark_all_directions(e) -> None:
    # 方向点动的行为单独测；测限位/写限位前只把“六颗都点过 ±10°”这个状态补齐。
    for n in JOINTS:
        e.calib59._record_direction(n, 1)
        e.calib59._record_direction(n, -1)


def zero_all(e) -> None:
    for n in JOINTS:
        e.calib59.record_zero(n)
    time.sleep(1.35)


def ready_measure(e, b) -> None:
    zero_all(e)
    mark_all_directions(e)
    e.calib59.confirm_signs()


def fake_limits():
    out = {}
    for n in JOINTS:
        if n == "J1":
            out[n] = {"eeprom": [-140, 140], "soft": [-135, 135], "safe": [-133, 133]}
        elif n == "J6":
            out[n] = {"eeprom": [-170, 170], "soft": [-165, 165], "safe": [-163, 163]}
        else:
            out[n] = {"eeprom": [-5, 5], "soft": [-4, 4], "safe": [-3, 3]}
    return out


def fake_meas(angle=10.0):
    return {n: {"plus": {"angle": angle, "current": 1.0},
                "minus": {"angle": -angle, "current": 1.0}}
            for n in ("J2", "J3", "J4", "J5")}


def do_write_limits(e, b) -> dict:
    b.enabled = False
    b.startup_done = False
    e.calib59.save_results(fake_meas(), fake_limits())
    return e.calib59.write_limits(True)


def mark_all_done(e) -> None:
    e.calib59._require_directions = lambda: None
    e.calib59._require_direction_ok = lambda: None


# ============================================================ 59.4 第 1 条
def s59_4_1_jog_only_one() -> None:
    print("\n== 59.4 第 1 条：标定模式点动 J1 只动 J1 ==")
    e, b = setup()
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    e.calib59.jog("J1", 5.0)
    wait_idle(e)
    rows = read_writes(b, logp)
    targets = [r for r in rows if int(r.get("cmd", -1)) == 0x0A]
    bad = [r for r in targets if r.get("joint") != "J1"]
    check("s59_4_1_only_j1_target", len(targets) > 0 and not bad,
          f"target_cmds={len(targets)} other={[(r.get('joint'), r.get('cmd')) for r in bad]}")
    check("s59_4_1_no_j2_guard", not any(r.get("joint") == "J2" for r in rows),
          f"writes={[(r.get('joint'), r.get('cmd')) for r in rows if r.get('joint') == 'J2']}")
    e.disconnect()


# ============================================================ 59.4 第 2 条
def s59_4_2_other_joint_moves() -> None:
    print("\n== 59.4 第 2 条：点动中另一颗自己慢慢漂 3° ==")
    e, b = setup()
    e.calib59.record_zero("J1")
    time.sleep(1.35)
    b.drift["J4"] = 2.0                 # 2°/s，不是一步跳 3°
    e.calib59.jog("J1", 10.0)
    wait_idle(e, 15)
    tgt = float(b._targets.get("J1", 999.0))
    check("s59_4_2_hold_and_name", "J4" in (e.calib59.msg or "") and "原地保持" in (e.calib59.msg or ""),
          f"msg={e.calib59.msg!r}")
    check("s59_4_2_j1_target_rewritten",
          abs(tgt - float(b.q["J1"])) <= 2.0,
          f"target={tgt} q={b.q['J1']}")
    e.disconnect()


# ============================================================ 59.4 第 3 条
def s59_4_3_zero_sign_no_write() -> None:
    print("\n== 59.4 第 3 条：记零、改 sign 不给电机写命令 ==")
    e, b = setup()
    put(b, "J4", 20.0)
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    e.calib59.record_zero("J4")
    wait_idle(e)
    n0 = len(read_writes(b, logp))
    check("s59_4_3_zero_no_write", n0 == 0, f"writes={n0}")
    check("s59_4_3_zero_q0", abs(b.q["J4"]) < 1e-6, f"q={b.q['J4']}")
    time.sleep(1.3)
    put(b, "J4", 10.0)
    # 让三层限位/EEPROM 限位不对称，才看得出改 sign 一起翻
    raw = e.calib59._raw()
    raw["joints"]["J4"]["eeprom_limits_deg"] = [-10.0, 20.0]
    raw["joints"]["J4"]["soft_limits_deg"] = [-10.0, 20.0]
    raw["joints"]["J4"]["safe_limits_deg"] = [-8.0, 18.0]
    e.calib59._save(raw, "59 自检：J4 不对称限位")
    set_writelog(b, logp)
    e.calib59.set_sign("J4", -1)
    n1 = len(read_writes(b, logp))
    check("s59_4_3_sign_no_write", n1 == 0, f"writes={n1}")
    cfg = e.joint_cfg["J4"]
    check("s59_4_3_sign_q_flips", abs(b.q["J4"] + 10.0) < 1e-6, f"q={b.q['J4']}")
    check("s59_4_3_three_limits_flip",
          list(cfg.eeprom_limits_deg) == [-20.0, 10.0]
          and list(cfg.soft_limits_deg) == [-20.0, 10.0]
          and list(cfg.safe_limits_deg) == [-18.0, 8.0],
          f"eeprom={cfg.eeprom_limits_deg} soft={cfg.soft_limits_deg} safe={cfg.safe_limits_deg}")
    # 60.3 第 2 条：改完 sign 等过 1 s，接着点动 ±10° 不跳。
    time.sleep(1.3)
    e.calib59.jog("J4", target=0)
    wait_idle(e, 20)
    e.calib59.jog("J4", 10.0)
    wait_idle(e, 20)
    e.calib59.jog("J4", target=0)
    wait_idle(e, 20)
    e.calib59.jog("J4", -10.0)
    wait_idle(e, 20)
    check("s59_4_3_jog_after_sign", abs(b.q["J4"] + 10.0) <= 1.0, f"q={b.q['J4']}")
    # 再记一次零，然后在 1 s 内让这一颗 drift 2°，看它触发原地保持。
    e.calib59.record_zero("J4")
    b.drift["J4"] = 2.0
    time.sleep(1.35)
    check("s59_4_3_move_after_change", "J4" in (e.calib59.msg or "")
          and "1 s 内" in (e.calib59.msg or "") and "原地保持" in (e.calib59.msg or ""),
          f"msg={e.calib59.msg!r}")
    e.disconnect()


# ============================================================ 59.4 第 4 条
def s59_4_4_measure() -> None:
    print("\n== 59.4 第 4 条：测限位（有挡块 / 没挡块 / 5°/s + 0.6 s 滞后） ==")
    e, b = setup()
    ready_measure(e, b)
    old_target = C.MEASURE_TARGET["J5"]
    C.MEASURE_TARGET["J5"] = 20.0
    try:
        b.block_hi["J5"] = 10.0
        b.block_lo["J5"] = -10.0
        calls = []
        orig = e.calib59._move_measure

        def wrapped(n, target, stop, detect_stall=False):
            calls.append((n, float(target), bool(detect_stall)))
            return orig(n, target, stop, detect_stall)
        e.calib59._move_measure = wrapped
        e.calib59.measure("J5")
        wait_idle(e, 120)
        meas = (e.calib59._block().get("measurements") or {}).get("J5") or {}
        plus = meas.get("plus") or {}
        minus = meas.get("minus") or {}
        check("s59_4_4_contact_10", abs(float(plus.get("angle", -999)) - 10.0) <= 2.5
              and abs(float(minus.get("angle", 999)) + 10.0) <= 2.5,
              f"plus={plus} minus={minus}")
        check("s59_4_4_retract_5", any(n == "J5" and abs(t - 5.0) <= 2.5 for n, t, _ in calls)
              and any(n == "J5" and abs(t + 5.0) <= 2.5 for n, t, _ in calls),
              f"targets={[t for n, t, _ in calls if n == 'J5'][:10]}")
        check("s59_4_4_back_to_zero", abs(b.q["J5"]) <= 1.5, f"q5={b.q['J5']}")
        # 60.3 第 2 条：STALL_IGNORE_S 改成 0，这条应判坏（不能记到 10°）。
        old_ignore = C.STALL_IGNORE_S
        C.STALL_IGNORE_S = 0.0
        try:
            e.calib59.measure("J5")
            wait_idle(e, 120)
            bad_meas = (e.calib59._block().get("measurements") or {}).get("J5") or {}
            bad_plus = bad_meas.get("plus") or {}
            check("s59_4_4_ignore_zero_would_fail",
                  abs(float(bad_plus.get("angle", 0.0)) - 10.0) > 2.5,
                  f"ignore=0 plus={bad_plus.get('angle')}")
        finally:
            C.STALL_IGNORE_S = old_ignore
        # 不放挡块：J5 到目标 20° 提示没碰到、这一头不记，然后按 60.1 第 1 条回 0。
        b.block_hi.clear(); b.block_lo.clear()
        e.calib59.measure("J5")
        wait_idle(e, 120)
        meas2 = (e.calib59._block().get("measurements") or {}).get("J5") or {}
        check("s59_4_4_no_contact_msg", "没碰到" in (e.calib59.msg or ""), f"msg={e.calib59.msg!r}")
        check("s59_4_4_no_contact_no_record", not meas2.get("plus") and not meas2.get("minus"),
              f"meas={meas2}")
        check("s59_4_4_no_contact_back_zero", abs(b.q["J5"]) <= 1.5, f"q5={b.q['J5']}")
    finally:
        C.MEASURE_TARGET["J5"] = old_target
    e.disconnect()


# ============================================================ 59.4 第 5 条
def s59_4_5_write_limits() -> None:
    print("\n== 59.4 第 5 条：写 EEPROM 前提 / 电源读不到 / sign+offset 换算 ==")
    e, b = setup()
    mark_all_done(e)
    put(b, "J4", 20.0)
    e.calib59.record_zero("J4")
    time.sleep(1.35)
    e.calib59.set_sign("J4", -1)
    time.sleep(1.35)
    b.enabled = False
    b.startup_done = False
    e.calib59.save_results(fake_meas(), fake_limits())
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    m0, c0 = b.mode_writes, len(read_writes(b, logp))
    try:
        e.calib59.write_limits(on_shelf=False)
        no_shelf = False
    except Exception as exc:
        no_shelf = "搁架" in str(exc)
    check("s59_4_5_reject_no_shelf", no_shelf, "没点臂在搁架上应拒")
    b.enabled = True
    b.startup_done = True
    try:
        e.calib59.write_limits(on_shelf=True)
        startup_rej = False
    except Exception as exc:
        startup_rej = "startup_done" in str(exc) or "使能保持" in str(exc)
    check("s59_4_5_reject_startup", startup_rej, "startup_done 真应拒")
    check("s59_4_5_reject_no_writes", b.mode_writes == m0
          and len(read_writes(b, logp)) == c0,
          f"mode_writes+={b.mode_writes - m0} writes+={len(read_writes(b, logp)) - c0}")
    b.startup_done = False
    # 60.1 第 11 条：电机还在保持（startup_done 假）也不能写。
    try:
        e.calib59.write_limits(on_shelf=True)
        power_rej = False
    except Exception as exc:
        power_rej = "在保持" in str(exc)
    check("s59_4_5_reject_power_on", power_rej, "电机还在保持应拒")
    b.enabled = False
    # 61 新增了“写限位前先读六颗电源”：那一下也消耗 delay_rounds，所以多给
    # 一轮；要测的是“写 J3 那一下两次电源回读都丢，照写并记”。
    b.delay_rounds[("J3", R_POWER)] = 5
    r = e.calib59.write_limits(on_shelf=True)
    rows = {x["name"]: x for x in r.get("rows", [])}
    check("s59_4_5_power_none_still_write", r.get("ok") and rows.get("J3", {}).get("ok")
          and "回读不到" in (rows.get("J3", {}).get("power_note") or ""),
          f"J3={rows.get('J3')}")
    check("s59_4_5_raw_to_joint", all(
        sorted([e.joint_cfg[n].out_deg(b.pos_limits_turns_rb[n][0]),
                e.joint_cfg[n].out_deg(b.pos_limits_turns_rb[n][1])])
        == sorted(fake_limits()[n]["eeprom"]) for n in JOINTS),
        f"J4 raw={b.pos_limits_turns_rb['J4']} sign={e.joint_cfg['J4'].sign} off={e.joint_cfg['J4'].offset_deg}")
    e.disconnect()


# ============================================================ 59.4 第 6 条
def s59_4_6_idle_11_minutes() -> None:
    print("\n== 59.4 第 6 条：标定模式 10 分钟不操作，只提醒 ==")
    e, b = setup()
    e.idle_park_s = 600.0
    e._last_op_at = time.monotonic() - 700.0
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    d0 = b.disable_calls
    e._idle_tick()
    check("s59_4_6_reminder", bool(e.calib59.idle_reminder) and "10 分钟" in (e.calib59.msg or ""),
          f"reminder={e.calib59.idle_reminder} msg={e.calib59.msg!r}")
    check("s59_4_6_no_auto_write_or_disable",
          len(read_writes(b, logp)) == 0 and b.disable_calls == d0,
          f"writes={len(read_writes(b, logp))} disable+={b.disable_calls - d0}")
    e.disconnect()


# ============================================================ 59.4 第 7 条
def s59_4_7_check_zero() -> None:
    print("\n== 59.4 第 7 条：断电核零点，一颗差 3° 不过；再改回能过 ==")
    e, b = setup()
    mark_all_done(e)
    do_write_limits(e, b)
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0,
                 "J5": 0.0, "J6": 0.0}.items():
        b.q[n] = v
    r = e.calib59.park_read(force=True)
    check("s59_4_7_park_saved", bool(r.get("saved")) and r.get("h") is not None,
          f"saved={r.get('saved')} h={r.get('h')}")
    # 60.1 第 10 条：第 8 步以后必须断开重连过，否则核零点拒。
    try:
        e.calib59.check_zero(True)
        no_reconnect = False
    except Exception as exc:
        no_reconnect = "没有看到总线断开重连" in str(exc)
    check("s59_4_7_need_reconnect", no_reconnect, "没重连应拒")
    e.disconnect()
    e.connect("mock")
    b2 = e.bus
    b2.enabled = False
    b2.startup_done = False
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0,
                 "J5": 0.0, "J6": 0.0}.items():
        b2.q[n] = v
    b2.q["J2"] += 3.0
    r2 = e.calib59.check_zero(True)
    check("s59_4_7_zero_fail", r2.get("ok") is False and r2.get("max_diff_deg", 0) > 2.0,
          f"ok={r2.get('ok')} max={r2.get('max_diff_deg')}")
    check("s59_4_7_gate_closed", calibration.status().get("done") is False,
          f"gate={calibration.status().get('done')}")
    # 改回原位，再过核零点
    b2.q["J2"] -= 3.0
    r3 = e.calib59.check_zero(True)
    check("s59_4_7_zero_pass", r3.get("ok") is True, f"ok={r3.get('ok')} max={r3.get('max_diff_deg')}")
    check("s59_4_7_done_active_false", e.calib59.active() is False and bool(e.calib59.snapshot().get("done_at")),
          f"active={e.calib59.active()} done={e.calib59.snapshot().get('done_at')}")
    # 60.1 第 9 条：第 9 步过了以后 m59 接口全拒。
    calls = {
        "jog": lambda: e.calib59.jog("J1", 1.0),
        "zero": lambda: e.calib59.record_zero("J1"),
        "sign": lambda: e.calib59.set_sign("J1", 1),
        "signs_ok": lambda: e.calib59.confirm_signs(),
        "measure": lambda: e.calib59.measure("J2"),
        "results": lambda: e.calib59.save_results(),
        "write": lambda: e.calib59.write_limits(True),
        "park": lambda: e.calib59.park_read(True),
        "check": lambda: e.calib59.check_zero(True),
        "enable": lambda: e.enable_calib59(True, True),
    }
    rejected = {}
    for label, fn in calls.items():
        try:
            fn()
            rejected[label] = False
        except Exception:  # noqa: BLE001
            rejected[label] = True
    check("s59_4_7_after_done_m59_rejects", all(rejected.values()), f"rejected={rejected}")
    # 空闲规则应回到正常分支，不再走标定模式的“只提醒”。
    e._idle_triggered = False
    e._idle_running = False
    e._idle_blocked_reason = None
    e.idle_park_s = 600.0
    e._last_op_at = time.monotonic() - 700.0
    e.calib59.idle_reminder = False
    e._idle_tick()
    check("s59_4_7_idle_rule_restored", e.calib59.idle_reminder is False,
          f"reminder={e.calib59.idle_reminder}")
    # 60.1 第 9 条：重新标定会清掉 done_at、回到第 0 步。
    e.calib59.start(False, restart=True)
    b3 = e.calib59._block()
    check("s59_4_7_restart_clears_done",
          e.calib59.active() and not b3.get("done_at")
          and not (b3.get("zero_check_ok") or False),
          f"active={e.calib59.active()} done={b3.get('done_at')}")
    e.disconnect()


# ============================================================ 60.3 新用例
def s60_3_j2_trajectory() -> None:
    print("\n== 60.3：测 J2 两个方向的 J3/J2 轨迹 ==")
    e, b = setup()
    ready_measure(e, b)
    old = C.MEASURE_TARGET["J2"]
    C.MEASURE_TARGET["J2"] = 20.0
    b.block_hi["J2"] = 10.0
    b.block_lo["J2"] = -10.0
    calls = []
    orig = e.calib59._move_measure

    def wrapped(n, target, stop, detect_stall=False):
        calls.append((n, round(float(target), 2)))
        return orig(n, target, stop, detect_stall)
    e.calib59._move_measure = wrapped
    try:
        e.calib59.measure("J2")
        wait_idle(e, 240)
        seq = [x for x in calls if x[0] in ("J2", "J3")]
        # 每个方向先 J3 预定位，测完 J3 回 0、J2 回 0，再换向；J2 在 ±90° 附近时 J3 不许换向。
        expected = [
            ("J3", -90.0), ("J2", 20.0), ("J2", 5.0), ("J2", 0.0),
            ("J3", 0.0), ("J3", 90.0), ("J2", -20.0), ("J2", -5.0),
            ("J2", 0.0), ("J3", 0.0),
        ]
        ok = len(seq) == len(expected) and all(
            a[0] == b_[0] and abs(a[1] - b_[1]) <= 2.5 for a, b_ in zip(seq, expected))
        check("s60_3_j2_j3_trajectory", ok, f"seq={seq}")
        meas = (e.calib59._block().get("measurements") or {}).get("J2") or {}
        check("s60_3_j2_contact", abs(float((meas.get("plus") or {}).get("angle", -99)) - 10.0) <= 2.5
              and abs(float((meas.get("minus") or {}).get("angle", 99)) + 10.0) <= 2.5,
              f"meas={meas}")
    finally:
        C.MEASURE_TARGET["J2"] = old
        e.disconnect()


def s60_3_measure_stop_and_disable() -> None:
    print("\n== 60.3：测限位中按停 / 全部失能 ==")
    e, b = setup()
    ready_measure(e, b)
    old = C.MEASURE_TARGET["J5"]
    C.MEASURE_TARGET["J5"] = 20.0
    try:
        e.calib59.measure("J5")
        time.sleep(1.5)
        e.stop_all("自检按停")
        wait_idle(e, 30)
        check("s60_3_measure_stop", (not e.calib59.moving) and ("按停" in (e.calib59.msg or "")),
              f"moving={e.calib59.moving} msg={e.calib59.msg!r}")
        e.disconnect()
        # 全部失能：先停线程，别把松掉当碰到。
        e, b = setup()
        ready_measure(e, b)
        e.calib59.measure("J5")
        time.sleep(1.5)
        e.calib59.stop_for_disable()
        b.disable_all(True, "自检全部失能")
        wait_idle(e, 30)
        meas = (e.calib59._block().get("measurements") or {}).get("J5") or {}
        check("s60_3_measure_disable_all", (not b.enabled) and (not e.calib59.moving)
              and not meas.get("plus") and not meas.get("minus"),
              f"enabled={b.enabled} moving={e.calib59.moving} meas={meas}")
    finally:
        C.MEASURE_TARGET["J5"] = old
    e.disconnect()


def s60_3_jog_outside_and_return() -> None:
    print("\n== 60.3：范围外点动 / 回 0 ==")
    e, b = setup()
    e.calib59.record_zero("J1")
    time.sleep(1.35)
    put(b, "J1", 40.0)
    try:
        e.calib59.jog("J1", 1.0)
        outside_rej = False
    except Exception as exc:
        outside_rej = "外面" in str(exc) or "往外" in str(exc)
    check("s60_3_jog_outside_refuse", outside_rej, "范围外继续往外应拒")
    e.calib59.jog("J1", -5.0)
    wait_idle(e, 20)
    check("s60_3_jog_outside_inward", abs(b.q["J1"] - 35.0) <= 1.0, f"q={b.q['J1']}")
    r = e.calib59.jog("J1", target=0)
    wait_idle(e, 30)
    check("s60_3_return_zero_speed", r.get("speed") == 5.0 and abs(b.q["J1"]) <= 1.0,
          f"speed={r.get('speed')} q={b.q['J1']}")
    e.disconnect()


def s60_3_stop_guard() -> None:
    print("\n== 60.3：倒数中按停（后端 6 s 内拒绝使能） ==")
    e, b = setup(enable=False)
    e.stop_all("自检按停")
    try:
        e.enable_calib59(True, True)
        rejected = False
    except Exception as exc:
        rejected = "6 秒" in str(exc) or "按过停" in str(exc)
    check("s60_3_enable_after_stop_rejected", rejected, "按停 6 s 内使能应拒")
    e.disconnect()


def s60_3_three_clicks() -> None:
    print("\n== 60.3：开始 → 读搁架位置 → 核零点（三下）要拒 ==")
    e, b = setup(enable=False)
    try:
        e.calib59.park_read(force=True)
        park_rej = False
    except Exception as exc:
        park_rej = "第 7 步" in str(exc) or "写限位" in str(exc) or "写成功" in str(exc)
    try:
        e.calib59.check_zero(True)
        zero_rej = False
        zero_msg = ""
    except Exception as exc:
        zero_msg = str(exc)
        zero_rej = "第 8 步" in zero_msg or "搁架位置" in zero_msg
    check("s60_3_three_clicks_refused", park_rej and (zero_rej or "第 7 步" in zero_msg)
          and calibration.status().get("done") is False,
          f"park={park_rej} zero={zero_rej} gate={calibration.status().get('done')}")
    e.disconnect()


def s60_3_http() -> None:
    print("\n== 60.3：HTTP 接口走真路径 ==")
    H.wipe_calibration()
    e = H.mk_exec()
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    srv = H._Srv(e)
    try:
        r = srv.post("/api/calib/m59/start", {"j2_6a": False})
        check("s60_3_http_start", r.get("status") == 200 and bool((r.get("calib59") or {}).get("active")),
              f"start={r.get('status')}")
        r = srv.post("/api/calib/m59/signs_ok", {})
        check("s60_3_http_signs_ok_before_dirs", r.get("status") != 200
              and ("记零" in json.dumps(r, ensure_ascii=False)
                   or "点过" in json.dumps(r, ensure_ascii=False)),
              f"r={r}")
        r = srv.post("/api/calib/m59/park_read", {})
        r2 = srv.post("/api/calib/m59/check_zero", {"power_cycle_confirmed": True})
        check("s60_3_http_three_clicks_refused",
              r.get("status") != 200 and r2.get("status") != 200,
              f"park={r.get('status')} zero={r2.get('status')}")
    finally:
        srv.close()
        e.disconnect()


def s60_2_normal_enable_conversion() -> None:
    print("\n== 60.2 第 1 条：正常使能按 sign/offset 换算回读限位（mock 也跑校验） ==")
    H.wipe_calibration()
    e = H.mk_exec()
    raw = e.calib59._raw()
    for n in JOINTS:
        j = raw["joints"][n]
        j["sign"] = -1
        j["offset_deg"] = 17.0
        j["eeprom_limits_deg"] = [-140.0, 140.0] if n not in ("J1", "J6") else (
            [-140.0, 140.0] if n == "J1" else [-170.0, 170.0])
    e.calib59._save(raw, "60.2 自检：sign=-1 offset=17 正常使能")
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    try:
        r = b.enable_all(True, allow_restart=True)
        ok = bool(r.get("ok"))
        err = ""
    except Exception as exc:  # noqa: BLE001
        ok = False
        err = str(exc)
    check("s60_2_normal_enable_conversion", ok, err[:160])
    e.disconnect()


def s60_3_mock_realism() -> None:
    print("\n== 60.3 第 1 条：mock 的梯形回读/0.6 s 滞后/读数合理性/重力 ==")
    e, b = setup()
    e.calib59._set_profile("J1", 5.0)
    prof = b.motors["J1"].profile()
    check("s60_3_mock_profile_readback",
          prof is not None and abs(float(prof[0]) * 10 / 60.0 - 5.0) <= 0.5,
          f"profile={prof}")
    b.q["J1"] = 50.0
    st = b.read_all(full=False)["J1"]
    check("s60_3_mock_plausible", st.pos_invalid is True and st.out_deg is None,
          f"pos_invalid={st.pos_invalid} out={st.out_deg}")
    b.enabled = False
    q2 = float(b.q["J2"])
    b.gravity_drop = True
    time.sleep(0.12)
    b._tick()
    check("s60_3_mock_gravity", float(b.q["J2"]) < q2, f"q2 {q2} -> {b.q['J2']}")
    e.disconnect()


def s60_3_reconnect_holding() -> None:
    print("\n== 60.3：重连以后电机还在保持时，第 7/8/9 步要拒 ==")
    e, b = setup()
    e.disconnect()
    e.connect("mock")
    b = e.bus
    # 重连后的 mock 默认 enabled/startup_done 真（模拟电机还在保持）
    check("s60_3_reconnect_holding_state", bool(b.enabled) and bool(b.startup_done),
          f"enabled={b.enabled} startup={b.startup_done}")
    msgs = {}
    for label, fn in (
        ("write", lambda: e.calib59.write_limits(True)),
        ("park", lambda: e.calib59.park_read(True)),
        ("zero", lambda: e.calib59.check_zero(True)),
    ):
        try:
            fn()
            msgs[label] = ""
        except Exception as exc:  # noqa: BLE001
            msgs[label] = str(exc)
    check("s60_3_reconnect_holding_refused",
          all(msgs.values()) and ("保持" in msgs.get("write", "") + msgs.get("park", "")
                                  or "使能" in msgs.get("write", "") + msgs.get("park", "")),
          f"msgs={msgs}")
    e.disconnect()


def s60_3_close_page_hold() -> None:
    print("\n== 60.3：关网页（release）时点动中原地保持 ==")
    e, b = setup()
    tok = e.acquire("s59_test", e.config_version)["token"]
    e.heartbeat(tok)
    e.calib59.jog("J1", 5.0)
    time.sleep(0.25)
    e.release(tok)
    wait_idle(e, 20)
    check("s60_3_release_hold",
          (not e.calib59.moving) and abs(float(b._targets.get("J1", 999.0)) - float(b.q["J1"])) <= 2.0,
          f"moving={e.calib59.moving} target={b._targets.get('J1')} q={b.q['J1']}")
    e.disconnect()


def s60_1_12_clear_measured() -> None:
    print("\n== 60.1 第 12 条：测过以后记零/改 sign 要先确认，确认才清 ==")
    e, b = setup()
    mark_all_done(e)
    e.calib59.save_results(fake_meas(), fake_limits())
    rejected = {}
    for label, fn in (
        ("zero", lambda: e.calib59.record_zero("J5")),
        ("sign", lambda: e.calib59.set_sign("J4", -1)),
    ):
        try:
            fn()
            rejected[label] = False
        except Exception as exc:
            rejected[label] = "清掉" in str(exc)
    check("s60_1_12_need_confirm", all(rejected.values()), f"rejected={rejected}")
    e.calib59.record_zero("J5", clear_measured=True)
    e.calib59.set_sign("J4", -1, clear_measured=True)
    m = e.calib59._block()
    check("s60_1_12_cleared",
          "J5" not in (m.get("measurements") or {})
          and "J4" not in (m.get("limits") or {}),
          f"meas={list((m.get('measurements') or {}).keys())} lims={list((m.get('limits') or {}).keys())}")
    e.disconnect()


def s60_1_13_validation() -> None:
    print("\n== 60.1 第 13 条：三层限位缺项/不包着，先核再存 ==")
    e, b = setup()
    mark_all_done(e)
    bad = fake_limits()
    bad["J4"].pop("soft")
    try:
        e.calib59.save_results(fake_meas(), bad)
        missing_rej = False
    except Exception as exc:
        missing_rej = "soft" in str(exc) or "三层" in str(exc) or "两个数" in str(exc)
    bad2 = fake_limits()
    bad2["J4"] = {"eeprom": [-5, 5], "soft": [-6, 6], "safe": [-3, 3]}
    try:
        e.calib59.save_results(fake_meas(), bad2)
        outer_rej = False
    except Exception as exc:
        outer_rej = "包着" in str(exc) or "三层" in str(exc)
    check("s60_1_13_validation", missing_rej and outer_rej,
          f"missing_rej={missing_rej} outer_rej={outer_rej}")
    e.disconnect()


def s60_1_13_auto_recalc() -> None:
    print("\n== 60.1 第 13 条：接触角改了、限位没手改时，存前自动重算 ==")
    e, b = setup()
    mark_all_done(e)
    e.calib59.save_results(fake_meas(10.0), fake_limits())
    old_lims = dict(e.calib59._block().get("limits") or {})
    e.calib59.save_results(fake_meas(30.0), old_lims)
    m = e.calib59._block()
    lim = (m.get("limits") or {}).get("J5") or {}
    check("s60_1_13_auto_recalc",
          abs(float((lim.get("eeprom") or [0, 0])[1]) - 25.0) <= 0.5
          and abs(float((lim.get("eeprom") or [0, 0])[0]) + 25.0) <= 0.5,
          f"J5 limit={lim}")
    e.disconnect()


def s60_2_calib_mode_eeprom_check() -> None:
    print("\n== 60.2 第 2 条：标定模式只跳过“比表宽”，缺配置/读不到照判 ==")
    e, b = setup(enable=False)
    raw = e.calib59._raw()
    raw["joints"]["J1"]["eeprom_limits_deg"] = None
    e.calib59._save(raw, "60.2 自检：拿掉 J1 EEPROM 限位")
    try:
        e.enable_calib59(True, True)
        rejected = False
    except Exception as exc:
        rejected = "配置里没有 EEPROM 限位" in str(exc)
    check("s60_2_calib_mode_eeprom_check", rejected, "标定模式缺配置应拒")
    e.disconnect()


def s60_2_3_hold_clear() -> None:
    print("\n== 60.2 第 3 条：继续保持：读六颗都可信才清 ==")
    e, b = setup()
    e.hold_failure = {"joint": "J1", "msg": "测试", "since": time.time(), "disabled": []}
    # 61.2 第 1 条：只有标定模式下走 hold_failure_clear_by_read 这路；正常模式必须拒。
    ok_calib = e.hold_failure_clear_by_read()
    check("s60_2_3_hold_clear", ok_calib.get("ok") and e.hold_failure is None,
          f"r={ok_calib} hf={e.hold_failure}")
    e.disconnect()
    # 正常（非标定）模式：HTTP 路由要拒
    H.wipe_calibration()
    e2 = H.mk_exec()
    e2.connect("mock")
    srv = H._Srv(e2)
    try:
        r = srv.post("/api/hold_failure/clear", {})
        check("s61_2_1_hold_clear_only_calib",
              r.get("status") != 200 and "标定模式" in (r.get("error") or ""),
              f"r={r}")
    finally:
        srv.close()
        e2.disconnect()


def s60_2_5_stall_error() -> None:
    print("\n== 60.2 第 5 条：测限位时 0x0004 堵转，提示扶住/全部失能/断电，步骤保留 ==")
    e, b = setup()
    b.error_bits["J5"] = 0x0004
    r = e.calib59._move_measure("J5", 20.0, e.calib59._stop)
    msg = str(r.get("reason") or "")
    check("s60_2_5_stall_error", r.get("stopped") and "0x0004" in msg
          and "扶住" in msg and "全部失能" in msg,
          f"r={r}")
    e.disconnect()


def s61_1_1_step0_fail_redo() -> None:
    print("\n== 61.1 第 1 条：第 0 步失败以后能重做 ==")
    H.wipe_calibration()
    e = H.mk_exec()
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    # 让第 3 颗回读不符：pos_limits_turns 永远返回旧值
    orig = b.motors["J3"].pos_limits_turns
    calls = {"n": 0}
    def wrong():
        calls["n"] += 1
        if calls["n"] >= 1:
            return (-14.0, 14.0)
        return orig()
    b.motors["J3"].pos_limits_turns = wrong
    b.q["J3"] = 0.0
    try:
        e.calib59.start(False)
        failed = False
    except Exception as exc:
        failed = "限位回读不符" in str(exc)
    check("s61_1_1_step0_fail", failed and not e.calib59.step0_done()
          and e.calib59.active(), f"failed={failed} step0={e.calib59.step0_done()}")
    # 页面看得到“重做第 0 步”
    src = (Path(__file__).resolve().parent.parent / "web" / "app.js").read_text(encoding="utf-8")
    check("s61_1_1_redo_button_in_page", "m59-redo0" in src and "重做第 0 步" in src)
    b.motors["J3"].pos_limits_turns = orig
    r = e.calib59.start(False, restart=True)
    check("s61_1_1_redo_ok", r.get("ok") and e.calib59.step0_done(),
          f"ok={r.get('ok')} step0={e.calib59.step0_done()}")
    e.disconnect()


def s61_1_3_gate_paths() -> None:
    print("\n== 61.1 第 3 条：绕过门槛的两条路 ==")
    e, b = setup()
    # 第 6 步存结果：没记零、没方向都对了 → 拒
    try:
        e.calib59.save_results(fake_meas(), fake_limits())
        save_rej = False
    except Exception as exc:
        save_rej = "记零" in str(exc) or "方向" in str(exc)
    check("s61_1_3_save_without_zero_rejected", save_rej, "没记零应拒")
    # 第 9 步：第 7 步没写成功 → 拒
    e.calib59._require_directions = lambda: None
    e.calib59._require_direction_ok = lambda: None
    e.calib59.save_results(fake_meas(), fake_limits())
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        b.q[n] = v
    e.calib59.park_read = lambda force=False: {"ok": True, "saved": True, "q": [0] * 6, "h": 156.0}
    try:
        e.calib59.check_zero(True)
        zero_rej = False
    except Exception as exc:
        zero_rej = "第 7 步" in str(exc)
    check("s61_1_3_check_without_write_rejected", zero_rej, "没写限位应拒")
    e.disconnect()


def s61_1_4_boot_id() -> None:
    print("\n== 61.1 第 4 条：执行器重启后第 9 步重连一次能过 ==")
    e, b = setup()
    mark_all_done(e)
    do_write_limits(e, b)
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        b.q[n] = v
    e.calib59.park_read(force=True)
    old_boot = e.boot_id
    e.boot_id = "restarted-boot"
    e.disconnect()
    e.connect("mock")
    nb = e.bus
    nb.enabled = False
    nb.startup_done = False
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        nb.q[n] = v
    r = e.calib59.check_zero(True)
    check("s61_1_4_restart_check", r.get("ok") is True, f"ok={r.get('ok')} msg={r.get('msg')}")
    e.disconnect()


def s61_1_5_connect_guard() -> None:
    print("\n== 61.1 第 5 条：使能着的时候 /api/connect 被拒 ==")
    H.wipe_calibration()
    e = H.mk_exec()
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    srv = H._Srv(e)
    try:
        srv.post("/api/calib/m59/start", {"j2_6a": False})
        srv.post("/api/calib/m59/enable", {"confirmed_supported": True})
        r = srv.post("/api/connect", {"mode": "mock"})
        check("s61_1_5_connect_refused", r.get("status") != 200
              and "使能保持" in (r.get("error") or ""),
              f"r={r}")
    finally:
        srv.close()
        e.disconnect()


def s61_1_7_jog_target() -> None:
    print("\n== 61.1 第 7 条：target 只接受 0 ==")
    e, b = setup()
    e.calib59.record_zero("J1")
    time.sleep(1.35)
    try:
        e.calib59.jog("J1", target=5.0)
        rej = False
    except Exception as exc:
        rej = "只接受 0" in str(exc)
    check("s61_1_7_target_only_zero", rej, "target=5 应拒")
    r = e.calib59.jog("J1", target=0)
    check("s61_1_7_target_zero_ok", bool(r.get("ok")), f"ok={r.get('ok')} msg={r.get('msg')}")
    e.disconnect()


def s61_1_3_zero_sign_invalidates() -> None:
    print("\n== 61.1 第 3 条：记零/改 sign 以后第 7、8 步结果作废 ==")
    e, b = setup()
    mark_all_done(e)
    do_write_limits(e, b)
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        b.q[n] = v
    e.calib59.park_read(force=True)
    e.calib59.set_sign("J6", -1, clear_measured=True)
    m = e.calib59._block()
    check("s61_1_3_zero_sign_clears_results",
          not m.get("write_limits_ok") and not (m.get("park_result") or {}).get("saved")
          and "从第 5 步重测" in (m.get("write_limits_invalid_note") or ""),
          f"write_ok={m.get('write_limits_ok')} park={m.get('park_result')} note={m.get('write_limits_invalid_note')}")
    e.disconnect()


def s61_1_7_measure_lost() -> None:
    print("\n== 61.1 第 7 条：测限位时连续 0.5 s 读不到就停 ==")
    e, b = setup()
    ready_measure(e, b)
    old = C.MEASURE_TARGET["J5"]
    C.MEASURE_TARGET["J5"] = 20.0
    # mock 的 delay_rounds 对 (J5, R_POSITION) 才生效，读位置时才丢。
    from arm.mock import R_POSITION as _RP
    try:
        # 走 _move_measure 真路径：先读到一个可信值，再让 J5 连续 0.5 s 读不到。
        calls = {"n": 0}
        orig_states = e.calib59._read_states
        def states_losing():
            st = orig_states()
            calls["n"] += 1
            if calls["n"] > 2 and st.get("J5") is not None:
                st["J5"].pos_invalid = True
            return st
        e.calib59._read_states = states_losing
        t0 = time.time()
        r = e.calib59._move_measure("J5", 20.0, e.calib59._stop)
        dt = time.time() - t0
        check("s61_1_7_measure_lost_aborts",
              r.get("stopped") and "超过 0.5 s" in str(r.get("reason") or "")
              and dt < 5.0,
              f"dt={dt:.1f} r={r}")
    finally:
        try:
            e.calib59._read_states = orig_states
        except Exception:  # noqa: BLE001
            pass
        C.MEASURE_TARGET["J5"] = old
        b.delay_rounds.pop(("J5", _RP), None)
    e.disconnect()


def s61_1_7_stop_no_hold_when_off() -> None:
    print("\n== 61.1 第 7 条：startup_done 假时按停不调 hold_all ==")
    H.wipe_calibration()
    e = H.mk_exec()
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    calls = {"n": 0}
    orig = b.hold_all
    def hold():
        calls["n"] += 1
        return orig()
    b.hold_all = hold
    # 标定模式活跃但第 0 步刚设（active 真、startup_done 假）
    e.calib59.start(False)
    e.stop_all("自检测按停")
    check("s61_1_7_stop_no_hold_when_off", calls["n"] == 0, f"hold_calls={calls['n']}")
    e.disconnect()


def s62_3_full_flow_with_sign_change() -> None:
    print("\n== 62.3 第 1 条：整套不用 mark_all_done（改 J5 sign 以后全流程过） ==")
    e, b = setup()
    # 不替换 _require_directions/_require_direction_ok：按真流程走。
    for n in JOINTS:
        e.calib59.record_zero(n)
    time.sleep(1.4)
    for n in JOINTS:
        for d in (10.0, -10.0):
            e.calib59.jog(n, d)
            wait_idle(e, 25)
        e.calib59.jog(n, target=0)
        wait_idle(e, 25)
    # 改 J5 的 sign，然后 J5 再 ±10°
    e.calib59.set_sign("J5", -1, clear_measured=True)
    time.sleep(1.4)
    for d in (10.0, -10.0):
        e.calib59.jog("J5", d)
        wait_idle(e, 25)
    e.calib59.jog("J5", target=0)
    wait_idle(e, 25)
    e.calib59.confirm_signs()
    # 手填结果存
    e.calib59.save_results(fake_meas(), fake_limits())
    b.enabled = False
    b.startup_done = False
    e.calib59.write_limits(on_shelf=True)
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        b.q[n] = v
    e.calib59.park_read(force=True)
    e.disconnect()
    e.connect("mock")
    nb = e.bus
    nb.enabled = False
    nb.startup_done = False
    for n, v in {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}.items():
        nb.q[n] = v
    r = e.calib59.check_zero(True)
    check("s62_3_full_flow", r.get("ok") is True and not e.calib59.active(),
          f"ok={r.get('ok')} active={e.calib59.active()} msg={r.get('msg')}")
    e.disconnect()


def s62_2_2_stop_during_step0() -> None:
    print("\n== 62.2 第 2 条：第 0 步正在写的时候按停（startup_done 假不 hold_all） ==")
    H.wipe_calibration()
    e = H.mk_exec()
    e.connect("mock")
    b = e.bus
    b.enabled = False
    b.startup_done = False
    calls = {"hold": 0}
    orig_hold = b.hold_all
    def hold():
        calls["hold"] += 1
        return orig_hold()
    b.hold_all = hold
    # 让第 3 颗的时序拖到能按停：把 pos_limits_turns 第一次调用时触发 stop
    orig_lim = b.motors["J3"].pos_limits_turns
    def slow():
        e.stop_all("自检按停")
        return orig_lim()
    b.motors["J3"].pos_limits_turns = slow
    try:
        e.calib59.start(False)
        stopped = False
    except Exception as exc:
        stopped = "按停" in str(exc)
    check("s62_2_2_stop_during_step0", stopped and calls["hold"] == 0
          and not e.calib59.step0_done(),
          f"stopped={stopped} hold={calls['hold']} step0={e.calib59.step0_done()}")
    e.disconnect()


def main() -> int:
    print(f"59 自检：ARM={cfgmod.machine()}")
    if not calibration.metal():
        print("59 标定只给金属臂用：ARM_CONFIG=old 下不适用")
        return 0
    s59_4_1_jog_only_one()
    s59_4_2_other_joint_moves()
    s59_4_3_zero_sign_no_write()
    s59_4_4_measure()
    s59_4_5_write_limits()
    s59_4_6_idle_11_minutes()
    s59_4_7_check_zero()
    s60_3_j2_trajectory()
    s60_3_measure_stop_and_disable()
    s60_3_jog_outside_and_return()
    s60_3_stop_guard()
    s60_3_three_clicks()
    s60_3_http()
    s60_2_normal_enable_conversion()
    s60_3_mock_realism()
    s60_3_reconnect_holding()
    s60_3_close_page_hold()
    s60_1_12_clear_measured()
    s60_1_13_validation()
    s60_1_13_auto_recalc()
    s60_2_calib_mode_eeprom_check()
    s60_2_3_hold_clear()
    s60_2_5_stall_error()
    s61_1_1_step0_fail_redo()
    s61_1_3_gate_paths()
    s61_1_4_boot_id()
    s61_1_5_connect_guard()
    s61_1_7_jog_target()
    s61_1_3_zero_sign_invalidates()
    s61_1_7_measure_lost()
    s61_1_7_stop_no_hold_when_off()
    s62_3_full_flow_with_sign_change()
    s62_2_2_stop_during_step0()
    if H.FAILS:
        print("\nFAILED:", len(H.FAILS))
        for f in H.FAILS:
            print("  -", f)
        return 1
    print("\nALL PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
