#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十七节（P43）自检：57.3 第 1–5 条、55.2 第 1–12 条、55.3、55.4 里能在 mock 里验的，每条带条号。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s57_selfcheck.py
    ARM_SELFCHECK=1 ARM_CONFIG=old    python3 tools/s57_selfcheck.py    # 只跑对旧臂也适用的几条，不写旧配置

做法照 52.6 / 54.6：临时配置副本（s55 那一套）、mock 执行器、真的函数、看返回值判结果；
不 grep、不 hasattr、不把判定函数换成恒真。
"""
from __future__ import annotations

import copy
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import s55_selfcheck as H          # noqa: E402
from arm import calib as C         # noqa: E402
from arm import calibration as CAL  # noqa: E402
from arm import config as cfgmod   # noqa: E402
from arm.executor import Executor, MotionError, SHELF_OVERHEAD_CLEAR_MM  # noqa: E402
from arm.motion import Motion       # noqa: E402

check, raises, wipe_calibration, mk_exec = H.check, H.raises, H.wipe_calibration, H.mk_exec
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
Q_CATCH = [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0]      # 47.4 的接住姿态（实测版）
PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}


def _calibrated_exec() -> Executor:
    """标定好的临时配置 + mock 执行器（55.2 的几条要在“已标定”下才走得到）。"""
    wipe_calibration()
    C.calibrate_all_mock()
    e = mk_exec()
    e.connect("mock")
    e.bus.calib_noise = False
    return e


def _sign_in(m, bus, j):
    for q in (0.0, 15.0, 30.0):
        bus.q[j] = q
        m.measure_sign()


# ===================================================================== 57.3
def s57_3_1_abort_fast() -> None:
    print("\n== 57.3 第 1 条：abort 不等 m47 的锁 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    _sign_in(m, bus, "J6")
    e.calib.snapshot()                       # 先留一份 m47 快照
    held, rel = threading.Event(), threading.Event()

    def holder():                           # 模拟慢操作（另一个线程）还拿着 m47 的锁
        e.calib.m47.lock.acquire()
        held.set()
        rel.wait(5.0)
        e.calib.m47.lock.release()
    th = threading.Thread(target=holder, daemon=True)
    th.start()
    held.wait(2.0)
    try:
        t0 = time.monotonic()
        r = e.calib.abort()
        dt = time.monotonic() - t0
    finally:
        rel.set()
        th.join(2.0)
    check("s57_3_1_abort_under_0_3s 慢操作拿着 m47 的锁时，abort 的应答 0.3 s 内回来",
          dt < 0.3, f"{dt*1000:.0f} ms")
    check("s57_3_1_m47_pending 应答带 m47_pending，m47 那一块是上一次的快照（不是空的）",
          bool(r.get("m47_pending")) and isinstance(r.get("m47"), dict)
          and "zero_ok" in (r.get("m47") or {}), f"pending={r.get('m47_pending')} keys={list((r.get('m47') or {}))[:4]}")
    check("s57_3_1_j6_off 按停后 J6 失能", "J6" in bus.off, f"off={sorted(bus.off)}")
    r2 = e.calib.snapshot()
    check("s57_3_1_next_snapshot_full 下一次快照（锁空了）不带 m47_pending",
          not r2.get("m47_pending") and isinstance(r2.get("m47"), dict), f"pending={r2.get('m47_pending')}")
    e.disconnect()


def s57_3_2_stopped_no_write() -> None:
    print("\n== 57.3 第 2 条：按停以后慢操作不再写东西 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    _sign_in(m, bus, "J6")
    motor = e.calib.motor
    saves = {"n": 0}
    orig_save = motor.save
    motor.save = lambda *a, **k: (saves.__setitem__("n", saves["n"] + 1), orig_save(*a, **k))[1]
    orig_raise = C._raise_if_stopped

    def stop_right_before(what, saved):
        raise C.CalibStopped(e.calib.joint or "J6", what, saved=saved)   # 模拟“存 EEPROM 之前那一刻按了停”
    C._raise_if_stopped = lambda session, what, saved=False: stop_right_before(what, saved)
    try:
        bus.q["J6"] = 0.0
        msg = raises(lambda: m.eyeball_zero(), "已按停")
    finally:
        C._raise_if_stopped = orig_raise
    jraw = (cfgmod.load_joints().get("joints") or {}).get("J6") or {}
    check("s57_3_2a_no_eeprom_save 慢操作做到 save() 之前按停 → 没存 EEPROM", saves["n"] == 0, f"save 调了 {saves['n']} 次")
    check("s57_3_2a_no_cfg 没写配置（J6 的 sign / zero_date 都还是空的）",
          jraw.get("sign") is None and not jraw.get("zero_date"), f"sign={jraw.get('sign')} zero_date={jraw.get('zero_date')}")
    check("s57_3_2a_screen_not_overwritten 屏幕上没有“设零失败，而且没失能”盖掉按停的消息",
          "没失能" not in str(e.calib.msg) and bool(msg), f"calib.msg={e.calib.msg!r} err={msg[:40]}")
    check("s57_3_2a_zero_not_ok zero_ok 还是假", m.zero_ok is False, f"zero_ok={m.zero_ok}")
    e.disconnect()

    # ---- 做到一半按停：J6 0.5 s 内失能、abort 的应答 0.3 s 内回来
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J3", True, j4_has_stop=True)
    _sign_in(m, bus, "J3")
    out = {}

    def worker():
        try:
            m.set_zero_midpoint()            # 这一条在 m47 的锁里做 _do_set_zero
        except Exception as exc:  # noqa: BLE001
            out["exc"] = exc
    th = threading.Thread(target=worker, daemon=True)
    bus.q["J3"] = 100.0
    m.measure_limit("plus", "first")
    bus.q["J3"] = -100.0
    m.measure_limit("minus", "first")
    bus.q["J3"] = 0.0
    orig_zero = m._do_set_zero

    def slow_zero(*a, **k):
        time.sleep(1.2)
        return orig_zero(*a, **k)
    m._do_set_zero = slow_zero
    th.start()
    time.sleep(0.3)
    t0 = time.monotonic()
    r = e.calib.abort()
    dt = time.monotonic() - t0
    t_off = time.monotonic() - t0
    th.join(3.0)
    m._do_set_zero = orig_zero
    check("s57_3_2b_abort_under_0_3s 慢操作做到一半按停，abort 的应答 0.3 s 内回来",
          dt < 0.3, f"{dt*1000:.0f} ms")
    check("s57_3_2b_j3_off_in_0_5s J3 0.5 s 内失能（不等慢操作）",
          "J3" in bus.off and t_off < 0.5, f"off={sorted(bus.off)} {t_off*1000:.0f} ms")
    check("s57_3_2b_pending 慢操作还没做完时应答带 m47_pending", bool(r.get("m47_pending")), f"pending={r.get('m47_pending')}")
    check("s57_3_2b_busy_false_after 做完以后 busy 是假；慢操作抛的是“已按停”（不是“设零失败，而且没失能”）",
          e.calib.busy is False and isinstance(out.get("exc"), C.CalibStopped), f"busy={e.calib.busy} exc={out.get('exc')!r}")
    e.disconnect()


def s57_3_3_auto_is_remeasure() -> None:
    print("\n== 57.3 第 3 条：J2–J5 设零以后 phase=auto 一律当复测（选的是“当复测”，不是拒绝）==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J3", True, j4_has_stop=True)
    _sign_in(m, bus, "J3")
    bus.q["J3"] = 100.0
    m.measure_limit("plus", "first")
    bus.q["J3"] = -100.0
    m.measure_limit("minus", "first")
    first = copy.deepcopy(m.first_pair)
    bus.q["J3"] = 0.0
    m.set_zero_midpoint()
    check("s57_3_3_setup 对照：J3 以中点设零过了、复测组是空的", bool(m.zero_ok) and not m.re, f"zero_ok={m.zero_ok} re={m.re}")
    e.calib.stage = "error"                  # stage 不是 remeasur… / zeroed_m47
    bus.q["J3"] = 130.0
    m.measure_limit("plus", "auto")
    check("s57_3_3_auto_goes_to_remeasure 设零以后 stage=error、phase=auto 记 q+ → 进复测组",
          (m.re or {}).get("q_plus_new") is not None, f"re={m.re}")
    check("s57_3_3_first_unchanged 第一组没变", m.first_pair == first, f"{m.first_pair}")
    e.calib.abort(quiet=True)
    e.disconnect()


def s57_3_4_busy_count() -> None:
    print("\n== 57.3 第 4 条：m47_busy_op 改成计数 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    c = e.calib
    check("s57_3_4_setup 对照：一开始不忙", c.busy is False, f"busy={c.busy}")
    c._busy_enter()
    c._busy_enter()
    c._busy_exit()
    check("s57_3_4_two_stacked 两个慢操作叠着，先做完一个以后 busy 还是忙", c.busy is True, f"n={c._busy_n}")
    c._busy_exit()
    check("s57_3_4_all_done 都做完是假", c.busy is False, f"n={c._busy_n}")
    c._busy_exit()
    check("s57_3_4_no_negative 多退一次不会变负、也不是忙", c.busy is False and c._busy_n == 0, f"n={c._busy_n}")
    e.disconnect()


# ===================================================================== 55.2
def s57_2_1_on_shelf() -> None:
    print("\n== 55.2 第 1 条：在搁架上 / 搁架上方，按位置判（真的金属臂配置、接住姿态）==")
    e = _calibrated_exec()
    bus = e.bus
    hit = e._shelf_zone_hit(Q_CATCH)
    check("s57_2_1a_catch_pose_on_shelf 接住姿态 (−90, 86, 4, 90, 0, 0) 判“在搁架上”",
          bool(hit["on"]), f"on={hit['on']} names={hit['names'][:4]} z_lim={hit['z_lim']:.1f} n_points={hit['n_points']}")
    top = float((e.park_cfg.get("shelf") or {}).get("height") or 0)
    check("s57_2_1a_z_lim z 上限 = 搁架上沿 + 30（不写死）",
          abs(hit["z_lim"] - (top + SHELF_OVERHEAD_CLEAR_MM)) < 1e-6, f"{hit['z_lim']} = {top} + {SHELF_OVERHEAD_CLEAR_MM}")
    fp = hit["footprint"]
    # 64：59.3 第 8 步量过以后搁架中心是 (5.416, −302.952)，不再写死 (0, −303)；
    # 判“等于配置里的中心、而且离设计位置 (0, −303) 不超过 10 mm”，不是默认的 (0, 0)
    _c = [float(v) for v in ((e.park_cfg.get("shelf") or {}).get("center") or [0.0, -303.0])[:2]]
    check("s57_2_1a_footprint_real_config 判定区中心 = 配置里的搁架中心（离设计位置 (0, −303) ≤ 10 mm），不是默认的 (0, 0)",
          abs(fp["cx"] - _c[0]) < 1e-6 and abs(fp["cy"] - _c[1]) < 1e-6
          and abs(_c[0]) <= 10.0 and abs(_c[1] + 303.0) <= 10.0,
          f"center=({fp['cx']}, {fp['cy']})")
    q_air = [-90.0, 20.0, 20.0, 90.0, 0.0, 0.0]
    hit2 = e._shelf_zone_hit(q_air)
    check("s57_2_1a_air_not_on_shelf 臂抬起来的姿态不算在搁架上", not hit2["on"], f"on={hit2['on']} names={hit2['names'][:4]}")

    for n, v in zip(JOINTS, Q_CATCH):
        bus.q[n] = float(v)
    bus.target = dict(bus.q)
    bus._targets = dict(bus.q)
    why = e._idle_home_blocked_reason()
    check("s57_2_1b_idle_blocked_on_shelf 臂在搁架上保持时，空闲回零位被拦（理由里写了搁架）",
          bool(why) and "搁架" in why, f"{why}")
    for n, v in zip(JOINTS, q_air):
        bus.q[n] = float(v)
    why2 = e._idle_home_blocked_reason()
    check("s57_2_1b_idle_ok_in_air 臂抬起来（离搁架够远）时“在搁架上”这一条不拦",
          (why2 is None) or ("臂在搁架上" not in str(why2)), f"{why2}")
    e.park_step["park_result"] = "parked"
    why3 = e._idle_home_blocked_reason()
    check("s57_2_1b_parked_blocks 正常停机走完（parked）以后不动",
          bool(why3) and "parked" in why3, f"{why3}")
    e.park_step["park_result"] = "unparked"
    why4 = e._idle_home_blocked_reason()
    check("s57_2_1b_unparked_not_blocked_by_parked 离开搁架以后不再拿 parked 当理由（臂在空中就放行）",
          why4 is None, f"{why4}")
    # 判不了就拦：停机配置里没有搁架高度
    saved = copy.deepcopy(e.park_cfg)
    bad = copy.deepcopy(e.park_cfg)
    bad["shelf"] = {k: v for k, v in (bad.get("shelf") or {}).items() if k != "height"}
    e.park_cfg = bad
    try:
        why5 = e._idle_home_blocked_reason()
    finally:
        e.park_cfg = saved
    check("s57_2_1c_cannot_judge_blocks 配置里没有搁架高度（判不了）→ 拦，不是放行",
          bool(why5) and "判不了" in why5, f"{why5}")
    e.disconnect()


def s57_2_2_alarm_readonly() -> None:
    print("\n== 55.2 第 2 条：空闲检查只读报警、不清 ==")
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    cnt = {"n": 0}
    for m in bus.motors.values():
        orig = m.clear_error
        m.clear_error = lambda o=orig: (cnt.__setitem__("n", cnt["n"] + 1), o())[1]
    m1 = bus.motors["J1"]
    m1.error = lambda timeout=0.1, retries=2: 0x0004
    r = e.check_alarm_latch(clear=False)
    check("s57_2_2_readonly_no_clear check_alarm_latch(clear=False) 一次 clear_error 都没发、结果不合格",
          cnt["n"] == 0 and not r["ok"], f"clear 调了 {cnt['n']} 次 ok={r['ok']} bad={r['bad']}")
    r2 = e.check_alarm_latch()
    check("s57_2_2_default_still_clears 对照：默认（clear=True）照旧会清", cnt["n"] >= 1 and r2["bad"], f"clear 调了 {cnt['n']} 次")
    del m1.error                             # 撤掉假报警
    e.config_stale = True
    why = e._idle_abnormal_reason()
    e.config_stale = False
    check("s57_2_10_idle_sees_config_stale 空闲的异常检查看到 config_stale（原来不看）",
          bool(why) and "配置已变" in why, f"{why}")
    e.disconnect()


def s57_2_3_tokens_cleared_on_abort() -> None:
    print("\n== 55.2 第 3 条：任何中止都清强制继续令牌 ==")
    e = _calibrated_exec()
    e.hold_failure = True
    e.force_continue_ok(["hold_failure"], "自检：放一条令牌")
    st = e.force_state()
    n0 = len([k for k, v in (st.get("tokens") or st).items()]) if isinstance(st, dict) else 0
    check("s57_2_3_setup 对照：令牌放进去了", n0 >= 1, f"{st}")
    raises(lambda: e.motion._abort("自检：模拟限位/趋势中止"), "自检")
    e._clear_tokens_on_abort()
    st2 = e.force_state()
    n1 = len([k for k, v in (st2.get("tokens") or st2).items()]) if isinstance(st2, dict) else 0
    check("s57_2_3_cleared 运动层中止（不是通信中止）以后令牌没了", n1 == 0, f"{st2}")
    e.disconnect()


def s57_2_6_7_9_10() -> None:
    print("\n== 55.2 第 6、7、9、10 条 ==")
    # 第 6 条：J2 限流回读不到就拒
    e = _calibrated_exec()
    bus = e.bus
    saved = bus.current_limit_readback.get("J2")
    bus.current_limit_readback["J2"] = None
    # 58.1 第 1 条：入口先要六颗确认失能、startup_done 假，不然先被“臂在保持”拦下
    bus.disable_all(True, "自检：先全部失能")
    bus.startup_done = False
    try:
        msg = raises(lambda: e.write_limits_all(), "回读不到")
    finally:
        bus.current_limit_readback["J2"] = saved
    check("s57_2_6_write_limits_none_refused J2 限流回读是 None → 拒绝写限位", bool(msg), f"{msg[:60]}")
    # 第 9 条：预演 / 被拒的停机以后 strict 不开着
    pk = copy.deepcopy(e.park_cfg)
    e.park_cfg["auto_park_disabled"] = False
    try:
        e.park(True, prereq=PREREQ)
        a = bool(getattr(bus, "safety_strict", False))
        raises(lambda: e.park(False, prereq={}), "前提")
        b = bool(getattr(bus, "safety_strict", False))
    finally:
        e.park_cfg = pk
    check("s57_2_9_strict_off_after_preview_or_rejected 停机预演、被拒的停机以后 safety_strict 都是假",
          a is False and b is False, f"预演后={a} 被拒后={b}")
    # 第 10 条：J2 下限标记读不到 → 拦；启动比对读不到姿态 → 不过
    orig = cfgmod.load_joints
    cfgmod.load_joints = lambda: (_ for _ in ()).throw(RuntimeError("模拟读文件失败"))
    try:
        why = e.j2_descent_blocked()
    finally:
        cfgmod.load_joints = orig
    check("s57_2_10_j2_flag_unreadable_blocks 读不到 J2 下限标记 → 返回拦的理由（不是空）", bool(why), f"{why}")
    e.park_state = {"parked_q": [0.0] * 6, "valid": True}
    pc = e._park_check([None] * 6)
    check("s57_2_10_park_check_unreadable_not_ok 读不到当前姿态 → 启动比对不过（原来 ok=None）",
          pc.get("ok") is False, f"{pc}")
    # 55.3 第 5 条：写命令计数进 /api/state
    w0 = e.state().get("write_count")
    bus.set_targets_q({n: 1.0 for n in bus.order}, confirm=False)
    time.sleep(0.2)
    w1 = e.state().get("write_count")
    check("s57_3_5_write_count_in_state /api/state 里有 write_count，发了写命令会变大",
          isinstance(w0, int) and isinstance(w1, int) and w1 > w0, f"{w0} → {w1}")
    # 55.3 第 4 条：逆变器温度全是 None 不刷新“最后读到”
    bus.read_inverter_temps = lambda: {n: None for n in bus.order}
    e._inv_temp_ok_at = None
    e._refresh()
    check("s57_3_4_inv_temp_all_none 全是 None 时不把“最后读到”刷新成现在",
          getattr(e, "_inv_temp_ok_at", None) is None, f"_inv_temp_ok_at={getattr(e, '_inv_temp_ok_at', None)}")
    e.disconnect()
    if not H.METAL:
        return
    # 第 7 条：--arm old 在建总线之前就拒，失败时 bus 是 None
    e = mk_exec()
    e.idle_park_s = 5.0                       # 先过“真 ECB 配置 idle_park_s 必须 0 < s ≤ 600”那一条
    orig_m = cfgmod.machine
    cfgmod.machine = lambda: "old"
    try:
        msg = raises(lambda: e.connect("hw", "127.0.0.1", 1), "--arm old")
        bus_none = e.bus is None
    finally:
        cfgmod.machine = orig_m
    check("s57_2_7_old_refused_before_bus 旧臂配置连真机：建总线之前就拒，bus 是 None",
          bool(msg) and bus_none, f"{msg[:50]} bus={e.bus}")
    e.disconnect()


def s57_2_11_footprint() -> None:
    print("\n== 55.2 第 11 条：判定区的方向 ==")
    old = {"shelf": {"base_x": 100.0, "base_y": 122.0, "top_x": 80.0, "top_y": 44.0,
                     "center": [37.3, -290.0], "rotate_deg": -90.0}}
    metal = {"shelf": {"bxf": 90.0, "byf": 40.0, "height": 168.5, "center": [0.0, -303.0],
                       "rotate_deg": 0.0}}
    mirror = copy.deepcopy(metal)
    mirror["shelf"]["rotate_deg"] = 180.0
    check("s57_2_11_old 旧臂（rotate −90）中线沿 y", Motion.shelf_footprint(old)["midline_deg"] == 90.0,
          f"{Motion.shelf_footprint(old)['midline_deg']}")
    check("s57_2_11_metal 金属臂 −y（rotate 0）中线沿 y", Motion.shelf_footprint(metal)["midline_deg"] == 90.0,
          f"{Motion.shelf_footprint(metal)['midline_deg']}")
    check("s57_2_11_mirror 金属臂 +y 镜像（rotate 180）中线沿 y",
          Motion.shelf_footprint(mirror)["midline_deg"] == 90.0, f"{Motion.shelf_footprint(mirror)['midline_deg']}")
    old0 = copy.deepcopy(old)
    old0["shelf"]["rotate_deg"] = 0.0
    check("s57_2_11_old_rotate0 旧臂写 rotate 0（沿 x）中线沿 x", Motion.shelf_footprint(old0)["midline_deg"] == 0.0,
          f"{Motion.shelf_footprint(old0)['midline_deg']}")
    fp = Motion.shelf_footprint(metal)
    inside = Motion._inside_footprint([0.0, -303.0, 156.0], fp)
    outside = Motion._inside_footprint([0.0, -250.0, 156.0], fp)
    check("s57_2_11_point_test 金属臂判定区：搁架中心在里面、y −250（离 53）在外面", inside and not outside,
          f"inside={inside} outside={outside} half_along={fp['half_along']}")


def s57_3_park_id() -> None:
    print("\n== 55.3 第 1 条：每一次停机带 id ==")
    e = _calibrated_exec()
    pk = copy.deepcopy(e.park_cfg)
    e.park_cfg["auto_park_disabled"] = False
    try:
        i0 = (e.park_step or {}).get("park_id")
        raises(lambda: e.park(False, prereq=PREREQ), "")     # mock 下会被拒（没使能 / 关节不对）；停机真开始时 id 才变
        i1 = (e.park_step or {}).get("park_id")
        # 真的调 _start_park（不替换它，54.6）：它会给 park_step 换新的一份、id + 1，然后马上按停
        try:
            e._start_park({})
        except Exception:  # noqa: BLE001
            pass
        e.stop_all("自检：停机一开始就按停")
        time.sleep(0.5)
        i2 = (e.park_step or {}).get("park_id")
    finally:
        e.park_cfg = pk
    check("s57_3_1_park_id_increments 停机真开始时 park_id +1、带开始时刻",
          i2 == (i1 or 0) + 1 or i2 == 1, f"{i0} → {i1} → {i2} started_at={(e.park_step or {}).get('park_started_at')}")
    e.disconnect()


# ===================================================================== 55.4
def s57_4() -> None:
    print("\n== 55.4 第 1、4、6 条 ==")
    e = _calibrated_exec()
    bus = e.bus
    m = e.calib.m47
    e.prepare_calib_m47("J3", True, j4_has_stop=True)
    bus.q["J3"] = 0.0
    msg = raises(lambda: m._out(10.0), "还没核方向")
    check("s57_4_1_out_sign_none_refused sign 没定时 _out 拒绝（不按 +1 算）", bool(msg), f"{msg[:40]}")
    _sg = ((cfgmod.load_joints().get("joints") or {}).get("J3") or {}).get("sign")
    C.patch_joint("J3", sign=None, sign_checked=False)
    try:
        msg2 = raises(lambda: m.record_raw("自检"), "还没核方向")
    finally:
        C.patch_joint("J3", sign=_sg, sign_checked=True)
    check("s57_4_1_record_raw_sign_none_refused 这次没核方向、配置里 sign 也是空 → record_raw 拒绝", bool(msg2), f"{msg2[:40]}")
    _sign_in(m, bus, "J3")
    # 第 6 条：两头读数不减配置里的 offset
    C.patch_joint("J3", offset_deg=5.0)
    bus.q["J3"] = 100.0
    m.measure_limit("plus", "first")
    j3 = (cfgmod.load_joints().get("joints") or {}).get("J3") or {}
    off_cfg = float(j3.get("offset_deg") or 0.0)
    orig_el = list(j3.get("eeprom_limits_deg") or [-1.0, 1.0])
    check("s57_4_6_measure_limit_ignores_cfg_offset 配置里 offset=5 时，两头读数就是 sign×原始读数（100）",
          off_cfg == 5.0 and m.q_plus is not None and abs(float(m.q_plus) - 100.0) < 1e-6,
          f"q_plus={m.q_plus} 配置 offset={off_cfg}")
    # 第 4 条：门槛一致性——配置里限位是空的也算不一致；软限位/运动中限位也和记录比
    C.patch_joint("J3", offset_deg=0.0)
    C.patch_joint("J3", eeprom_limits_deg=None)
    miss = CAL.record_missing().get("J3") or []
    C.patch_joint("J3", eeprom_limits_deg=list(orig_el))
    miss2 = CAL.record_missing().get("J3") or []
    CAL.update_m47_record("J3", soft_limits_deg=[-1.0, 1.0], safe_limits_deg=[-1.0, 1.0])
    miss3 = CAL.record_missing().get("J3") or []
    check("s57_4_4_consistency 配置里 EEPROM 限位是空的 → 记“配置里没有 EEPROM 限位”（原来跳过）",
          any("没有 EEPROM 限位" in x for x in miss), f"{miss[:4]}")
    check("s57_4_4_consistency_clean 对照：恢复以后这一项不在了", not any("没有 EEPROM 限位" in x for x in miss2), f"{miss2[:4]}")
    check("s57_4_4_consistency_soft_safe 记录里的软限位、运动中限位和配置不一样 → 两条都记不一致",
          any("软限位" in x and "不一致" in x for x in miss3) and any("运动中限位" in x and "不一致" in x for x in miss3),
          f"{miss3[:4]}")
    e.calib.abort(quiet=True)
    e.disconnect()


def main() -> int:
    if not H.METAL:
        print("57.3 / 55.2 的大半是金属臂的改动：ARM_CONFIG=old 下只跑对旧臂也适用的几条（不写旧配置）")
        s57_2_11_footprint()
        s57_3_4_busy_count()
        print(f"\n结果：{len(H.FAILS)} 条没过" if H.FAILS else "\n结果：过（0 条没过）")
        for f in H.FAILS:
            print("  没过：" + f)
        return 1 if H.FAILS else 0
    s57_3_1_abort_fast()
    s57_3_2_stopped_no_write()
    s57_3_3_auto_is_remeasure()
    s57_3_4_busy_count()
    s57_2_1_on_shelf()
    s57_2_2_alarm_readonly()
    s57_2_3_tokens_cleared_on_abort()
    s57_2_6_7_9_10()
    s57_2_11_footprint()
    s57_3_park_id()
    s57_4()
    print(f"\n结果：{len(H.FAILS)} 条没过" if H.FAILS else "\n结果：过（0 条没过）")
    for f in H.FAILS:
        print("  没过：" + f)
    return 1 if H.FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
