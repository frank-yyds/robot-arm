#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十九节自检（59.4 第 1–7 条，mock，起执行器走真路径）。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s59_selfcheck.py

配置复制到临时目录（s55 的 H 一起做）；不碰真机。
"""
from __future__ import annotations

import json
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import s55_selfcheck as H          # noqa: E402
from arm import config as cfgmod   # noqa: E402
from arm.mock import R_POWER       # noqa: E402
from arm.sca import MODE_CURRENT, MODE_PROFILE_POSITION  # noqa: E402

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


def wait_idle(e, timeout: float = 45.0) -> bool:
    t0 = time.monotonic()
    while e.calib59.moving or getattr(e.calib59, "_busy", False):
        if time.monotonic() - t0 > timeout:
            return False
        time.sleep(0.05)
    return True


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


# ============================================================ 59.4 第 1 条
def s59_4_1_jog_only_one() -> None:
    print("\n== 59.4 第 1 条：标定模式点动 J1 只动 J1 ==")
    e, b = setup()
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    e.calib59.jog("J1", 10.0)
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
    print("\n== 59.4 第 2 条：点动中另一颗自己动 3° ==")
    e, b = setup()
    b.vmax["J1"] = 2.0
    e.calib59.jog("J1", 15.0)
    b.q["J4"] += 3.0
    wait_idle(e)
    check("s59_4_2_hold_and_name", "J4" in (e.calib59.msg or "") and "原地保持" in (e.calib59.msg or ""),
          f"msg={e.calib59.msg!r}")
    e.disconnect()


# ============================================================ 59.4 第 3 条
def s59_4_3_zero_sign_no_write() -> None:
    print("\n== 59.4 第 3 条：记零、改 sign 不给电机写命令 ==")
    e, b = setup()
    b.q["J4"] = 20.0
    b.target["J4"] = 20.0
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    e.calib59.record_zero("J4")
    wait_idle(e)
    n0 = len(read_writes(b, logp))
    check("s59_4_3_zero_no_write", n0 == 0, f"writes={n0}")
    check("s59_4_3_zero_q0", abs(b.q["J4"]) < 1e-6, f"q={b.q['J4']}")
    time.sleep(1.15)           # 过了“改完 1 s 内动了 >1° 就保持”的窗口
    b.q["J4"] = 10.0
    b.target["J4"] = 10.0
    b._targets["J4"] = 10.0
    # 让三层限位不对称，才能看出改 sign 一起翻
    raw = e.calib59._raw()
    raw["joints"]["J4"]["soft_limits_deg"] = [-10.0, 20.0]
    raw["joints"]["J4"]["safe_limits_deg"] = [-8.0, 18.0]
    e.calib59._save(raw, "59 自检：J4 不对称限位")
    set_writelog(b, logp)
    e.calib59.set_sign("J4", -1)
    n1 = len(read_writes(b, logp))
    check("s59_4_3_sign_no_write", n1 == 0, f"writes={n1}")
    cfg = e.joint_cfg["J4"]
    check("s59_4_3_sign_q_flips", abs(b.q["J4"] + 10.0) < 1e-6, f"q={b.q['J4']}")
    check("s59_4_3_sign_offset_flips", abs(float(cfg.offset_deg) + 20.0) < 1e-6,
          f"offset={cfg.offset_deg}")
    check("s59_4_3_three_limits_flip",
          list(cfg.soft_limits_deg) == [-20.0, 10.0]
          and list(cfg.safe_limits_deg) == [-18.0, 8.0],
          f"soft={cfg.soft_limits_deg} safe={cfg.safe_limits_deg}")
    # 改完 1 s 内让这一颗动 2°（用 drift，poll 线程不会把它拉回目标）
    b.drift["J4"] = 2.0
    time.sleep(1.25)
    check("s59_4_3_move_after_change", "J4" in (e.calib59.msg or "")
          and "原地保持" in (e.calib59.msg or ""), f"msg={e.calib59.msg!r}")
    e.disconnect()


# ============================================================ 59.4 第 4 条
def s59_4_4_measure() -> None:
    print("\n== 59.4 第 4 条：测限位（有挡块 / 没挡块） ==")
    e, b = setup()
    e.calib59.confirm_signs()
    b.block_hi["J5"] = 100.0
    b.vmax["J5"] = 40.0
    calls = []
    orig = e.calib59._move_measure

    def wrapped(n, target, stop, detect_stall=False):
        calls.append((n, float(target), bool(detect_stall)))
        return orig(n, target, stop, detect_stall)
    e.calib59._move_measure = wrapped
    e.calib59.measure("J5")
    wait_idle(e)
    meas = (e.calib59._block().get("measurements") or {}).get("J5") or {}
    plus = meas.get("plus") or {}
    check("s59_4_4_contact_100", abs(float(plus.get("angle", -999)) - 100.0) <= 0.5,
          f"plus={plus}")
    check("s59_4_4_retract_5", any(n == "J5" and abs(t - 95.0) <= 0.6 for n, t, _ in calls),
          f"targets={[t for n, t, _ in calls if n == 'J5'][:6]}")
    e.disconnect()

    # 不放挡块：J2 目标 110°，停在 110，提示没碰到，这一头不记
    e, b = setup()
    e.calib59.confirm_signs()
    b.vmax["J2"] = 80.0
    b.vmax["J3"] = 80.0
    e.calib59.measure("J2")
    wait_idle(e)
    meas = (e.calib59._block().get("measurements") or {}).get("J2") or {}
    check("s59_4_4_no_contact_msg", "没碰到" in (e.calib59.msg or ""), f"msg={e.calib59.msg!r}")
    check("s59_4_4_no_contact_stop_110", abs(b.q["J2"] - 110.0) <= 0.5, f"q2={b.q['J2']}")
    check("s59_4_4_no_contact_no_record", not meas.get("plus") and not meas.get("minus"),
          f"meas={meas}")
    e.disconnect()


# ============================================================ 59.4 第 5 条
def s59_4_5_write_limits() -> None:
    print("\n== 59.4 第 5 条：写 EEPROM 前提 / 电源读不到 / sign+offset 换算 ==")
    e, b = setup()
    b.q["J4"] = 20.0
    b.target["J4"] = 20.0
    e.calib59.record_zero("J4")
    time.sleep(1.1)
    e.calib59.set_sign("J4", -1)
    time.sleep(1.1)
    b.enabled = False
    b.startup_done = False
    lims = {n: {"eeprom": [-40.0 + i, 35.0 + i], "soft": [-35.0 + i, 30.0 + i],
                "safe": [-33.0 + i, 28.0 + i]} for i, n in enumerate(JOINTS)}
    e.calib59.save_results(None, lims)
    logp = Path(tempfile.mktemp(prefix="s59_writes_", suffix=".jsonl"))
    set_writelog(b, logp)
    m0, c0 = b.mode_writes, len(read_writes(b, logp))
    try:
        e.calib59.write_limits(on_shelf=False)
        no_shelf = False
    except Exception:
        no_shelf = True
    check("s59_4_5_reject_no_shelf", no_shelf, "没点臂在搁架上应拒")
    b.enabled = True
    b.startup_done = True
    try:
        e.calib59.write_limits(on_shelf=True)
        startup_rej = False
    except Exception:
        startup_rej = True
    check("s59_4_5_reject_startup", startup_rej, "startup_done 真应拒")
    check("s59_4_5_reject_no_writes", b.mode_writes == m0
          and len(read_writes(b, logp)) == c0,
          f"mode_writes+={b.mode_writes - m0} writes+={len(read_writes(b, logp)) - c0}")
    b.enabled = False
    b.startup_done = False
    b.delay_rounds[("J3", R_POWER)] = 2       # J3 的 0x2B 读两次都丢
    r = e.calib59.write_limits(on_shelf=True)
    rows = {x["name"]: x for x in r.get("rows", [])}
    check("s59_4_5_power_none_still_write", r.get("ok") and rows.get("J3", {}).get("ok")
          and "回读不到" in (rows.get("J3", {}).get("power_note") or ""),
          f"J3={rows.get('J3')}")
    check("s59_4_5_raw_to_joint", all(
        sorted([e.joint_cfg[n].out_deg(b.pos_limits_turns_rb[n][0]),
                e.joint_cfg[n].out_deg(b.pos_limits_turns_rb[n][1])])
        == sorted(lims[n]["eeprom"]) for n in JOINTS),
        f"J4 raw={b.pos_limits_turns_rb['J4']} sign={e.joint_cfg['J4'].sign} off={e.joint_cfg['J4'].offset_deg}")
    e.disconnect()


# ============================================================ 59.4 第 6 条
def s59_4_6_idle_11_minutes() -> None:
    print("\n== 59.4 第 6 条：11 分钟不操作，只提醒 ==")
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
    print("\n== 59.4 第 7 条：断电核零点，一颗差 3° 不过 ==")
    e, b = setup(enable=False)
    b.enabled = False
    b.startup_done = False
    q = {"J1": -90.0, "J2": 86.0, "J3": 4.0, "J4": 90.0, "J5": 0.0, "J6": 0.0}
    for n, v in q.items():
        b.q[n] = v
    r = e.calib59.park_read(force=True)
    check("s59_4_7_park_saved", bool(r.get("saved")) and r.get("h") is not None,
          f"saved={r.get('saved')} h={r.get('h')}")
    b.q["J2"] += 3.0
    r2 = e.calib59.check_zero()
    from arm import calibration
    check("s59_4_7_zero_fail", r2.get("ok") is False and r2.get("max_diff_deg", 0) > 2.0,
          f"ok={r2.get('ok')} max={r2.get('max_diff_deg')}")
    check("s59_4_7_gate_closed", calibration.status().get("done") is False,
          f"gate={calibration.status().get('done')}")
    e.disconnect()


def main() -> int:
    print(f"59 自检：ARM={cfgmod.machine()}")
    s59_4_1_jog_only_one()
    s59_4_2_other_joint_moves()
    s59_4_3_zero_sign_no_write()
    s59_4_4_measure()
    s59_4_5_write_limits()
    s59_4_6_idle_11_minutes()
    s59_4_7_check_zero()
    if H.FAILS:
        print("\nFAILED:", len(H.FAILS))
        for f in H.FAILS:
            print("  -", f)
        return 1
    print("\nALL PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
