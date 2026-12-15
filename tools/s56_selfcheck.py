#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十六节（P42）56.2 自检：第 1–7 条每条都有用例，名字带条号（第 8 条是上电时看的，没有代码）。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s56_selfcheck.py

做法同 s55（临时配置副本、mock 执行器、真的 Server、假电机走真的 prepare）。
"""
from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import s55_selfcheck as H          # noqa: E402  复用它的临时配置、mk_exec、wipe_calibration、假电机
from arm import calib as C         # noqa: E402
from arm import config as cfgmod   # noqa: E402
from arm.executor import Executor, MotionError  # noqa: E402
from arm.sca import MODE_PROFILE_POSITION  # noqa: E402

check, raises, wipe_calibration, mk_exec, _Srv = H.check, H.raises, H.wipe_calibration, H.mk_exec, H._Srv
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def sign_in(m, bus, j):
    for q in (0.0, 15.0, 30.0):
        bus.q[j] = q
        m.measure_sign()


def eyeball(m, bus, j):
    H.eyeball(m, bus, j)


def s56_2_2() -> None:
    print("\n== 56.2 第 2 条：J2–J5 设零以后第一组的两头不能再记 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J2", True, j4_has_stop=True)
    sign_in(m, bus, "J2")
    bus.q["J2"] = 100.0
    m.measure_limit("plus", "first")
    bus.q["J2"] = -100.0
    m.measure_limit("minus", "first")
    first = dict(m.first_pair or {})
    bus.q["J2"] = 0.0
    m.set_zero_midpoint()
    check("s56_2_2_setup 对照：J2 以中点设零过了", bool(m.zero_ok), f"zero_ok={m.zero_ok}")
    bus.q["J2"] = 130.0                  # 新零点下的读数
    r = raises(lambda: m.measure_limit("plus", "first"), "已经设零")
    check("s56_2_2_first_after_zero_refused J2 设零以后 phase=first → 拒，第一组没被覆盖",
          bool(r) and (m.first_pair or {}) == first and m.q_plus == first.get("q_plus"),
          f"{r[:40]} 第一组 {m.first_pair}")
    m.measure_limit("plus", "auto")
    check("s56_2_2_auto_after_zero_goes_to_remeasure J2 设零以后不传 phase → 记进复测组（不是第一组）",
          (m.re or {}).get("q_plus_new") is not None and (m.first_pair or {}) == first,
          f"re={m.re} 第一组 {m.first_pair}")
    bus.q["J2"] = -130.0
    m.measure_limit("minus", "remeasure")
    check("s56_2_2_remeasure_ok J2 设零以后 phase=remeasure 两头都收",
          (m.re or {}).get("q_minus_new") is not None, str(m.re)[:80])
    e.calib.abort(quiet=True)
    e.disconnect()


def s56_2_3() -> None:
    print("\n== 56.2 第 3 条：“没绷紧”要转到头才收 ==")
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    for j, lo, hi in (("J6", 169.9, 175.0), ("J1", 144.9, 150.0)):
        e.prepare_calib_m47(j, True, j4_has_stop=True)
        sign_in(m, bus, j)
        eyeball(m, bus, j)
        for q, which in ((lo, "plus"), (-lo, "minus")):
            bus.q[j] = q
            r = raises(lambda which=which: m.measure_limit(which, "first", no_tension=True), "还没转到头")
            check(f"s56_2_3_{j}_too_small {j} 读数 {q:+.1f}°（不到 {hi - 5:g}°）勾“没绷紧”→ 拒",
                  bool(r) and not any(m.wire_none.values()), r[:46])
        bus.q[j] = hi
        m.measure_limit("plus", "first", no_tension=True)
        bus.q[j] = -hi
        m.measure_limit("minus", "first", no_tension=True)
        snap = m.snapshot()
        check(f"s56_2_3_{j}_at_end {j} 读数 ±{hi:g}° 勾“没绷紧”→ 收，两头都用 §7",
              snap["wire_none"] == {"plus": True, "minus": True}, str(snap["wire_none"]))
        # 不到头、不勾：照常按绷紧角记（不拒）
        bus.q[j] = 120.0
        m.measure_limit("plus", "first")
        check(f"s56_2_3_{j}_plain_still_ok {j} 读数 120° 不勾 → 按绷紧角记（120 − 10 = 110）",
              m.q_plus is not None and abs(m.q_plus - 120.0) < 0.3 and not m.wire_none["plus"],
              f"q+={m.q_plus}")
        e.calib.abort(quiet=True)
    e.disconnect()


def s56_2_4() -> None:
    print("\n== 56.2 第 4 条：J1、J6 不按中点设零 ==")
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    for j, plus, minus in (("J6", 175.0, -172.0), ("J1", 150.0, -150.0)):
        e.prepare_calib_m47(j, True, j4_has_stop=True)
        sign_in(m, bus, j)
        eyeball(m, bus, j)
        bus.q[j] = plus
        m.measure_limit("plus", "first", no_tension=True)
        bus.q[j] = minus
        m.measure_limit("minus", "first")
        before = (m.sign_chosen, m.q_plus, m.q_minus, len(m.eyeball_checks))
        bus.q[j] = 0.0
        r = raises(lambda: m.set_zero_midpoint(), "不按中点设零")
        after = (m.sign_chosen, m.q_plus, m.q_minus, len(m.eyeball_checks))
        zeroed = bus._homing_just_set & {j}
        check(f"s56_2_4_{j}_set_zero_midpoint_refused {j} 调 set_zero_midpoint（API）→ 拒；两头、复核都没动",
              bool(r) and before == after, f"{r[:44]} 前后一致={before == after}")
        bus.q[j] = 10.0
        snap = m.eyeball_check()          # 零点没被挪：+10 还是 +10
        check(f"s56_2_4_{j}_zero_not_moved {j} 零点没挪（转回 +10 复核还是对）",
              snap["eyeball_checks"][-1]["ok"] and abs(snap["eyeball_checks"][-1]["signed_deg"] - 10.0) < 0.5,
              str(snap["eyeball_checks"][-1]))
        e.calib.abort(quiet=True)
    e.disconnect()


def s56_2_5() -> None:
    print("\n== 56.2 第 5 条：慢操作置 calib.busy；看门狗等它；按停照旧马上失能 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    sign_in(m, bus, "J6")
    seen = {}
    orig = m._do_set_zero

    def slow_set_zero(*a, **k):
        seen["busy_during"] = e.calib.busy
        time.sleep(1.4)                  # 比心跳超时（0.5 s）长
        return orig(*a, **k)
    m._do_set_zero = slow_set_zero
    # 心跳新鲜的那一刻开始；操作 1.4 s 里不发心跳。看门狗要等它做完
    e.acquire("s56", e.config_version)
    e.start_watchdog()
    bus.q["J6"] = 0.0
    m.eyeball_zero()
    check("s56_2_5_busy_set 目测设零执行期间 calib.busy 是真、做完是假",
          seen.get("busy_during") is True and e.calib.busy is False, f"期间={seen.get('busy_during')} 之后={e.calib.busy}")
    check("s56_2_5_watchdog_waits 操作 1.4 s 里没心跳，做完那一刻会话还在、J6 还使能着（没被看门狗中途失能）",
          e.calib.active and "J6" not in bus.off and bool(m.zero_ok),
          f"active={e.calib.active} off={'J6' in bus.off} zero_ok={m.zero_ok}")
    e._watch_stop.set()
    time.sleep(0.2)

    # 出异常也要把 busy 放掉
    def boom(*a, **k):
        raise C.CalibError("模拟设零失败")
    m._do_set_zero = boom
    bus.q["J6"] = 0.0
    raises(lambda: m.eyeball_zero(), "模拟设零失败")
    check("s56_2_5_busy_cleared_on_error 操作抛异常以后 busy 也是假", e.calib.busy is False, f"busy={e.calib.busy}")
    m._do_set_zero = orig

    # 按停：操作做到一半，abort 照旧马上失能
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    sign_in(m, bus, "J6")
    bus.q["J6"] = 0.0
    m._do_set_zero = slow_set_zero
    t = threading.Thread(target=lambda: [m.eyeball_zero() for _ in range(1)], daemon=True)
    try:
        t.start()
        time.sleep(0.4)                  # 操作做到一半
        t0 = time.time()
        ta = threading.Thread(target=lambda: e.calib.abort(reason="用户按停"), daemon=True)
        ta.start()
        while "J6" not in bus.off and time.time() - t0 < 1.2:
            time.sleep(0.01)
        dt = time.time() - t0
        still_running = t.is_alive()
        check("s56_2_5_stop_not_delayed 操作做到一半按停：J6 马上被失能（操作还没做完就失能了，不等 busy）",
              "J6" in bus.off and dt < 0.5 and still_running,
              f"J6 失能={'J6' in bus.off} 用时 {dt:.2f} s，这时操作还在跑={still_running}")
        ta.join(5)
    finally:
        t.join(4)
    m._do_set_zero = orig
    e.disconnect()


def s56_2_6() -> None:
    print("\n== 56.2 第 6 条：零点换了，搁架读数清掉；带读的时刻 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = False
    m = e.calib.m47
    srv = _Srv(e)
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    sign_in(m, bus, "J6")
    m.set_park_reading("J1", {"q_deg": -90.0})
    m.set_park_reading("J2", {"q_deg": 86.0})
    pr = m.snapshot()["park_readings"]
    check("s56_2_6_ts 读数带着读的时刻（ts）", bool(pr["J1"].get("ts")) and pr["J2"]["q_deg"] == 86.0, str(pr))
    eyeball(m, bus, "J6")
    check("s56_2_6_eyeball_zero_drops J6 重新目测设零 → 搁架读数清空", m.park_readings is None, f"{m.park_readings}")
    m.set_park_reading("J1", {"q_deg": -90.0})
    bus.q["J6"] = 175.0
    m.measure_limit("plus", "first", no_tension=True)
    bus.q["J6"] = -172.0
    m.measure_limit("minus", "first")
    bus.q["J6"] = 0.0
    m.write_limits()
    check("s56_2_6_write_limits_drops J6 写了限位 → 搁架读数清空", m.park_readings is None, f"{m.park_readings}")
    # 以中点设零（J2）
    m.set_park_reading("J1", {"q_deg": -90.0})
    e.prepare_calib_m47("J2", True, j4_has_stop=True)
    sign_in(m, bus, "J2")
    bus.q["J2"] = 100.0
    m.measure_limit("plus", "first")
    bus.q["J2"] = -100.0
    m.measure_limit("minus", "first")
    bus.q["J2"] = 0.0
    m.set_zero_midpoint()
    check("s56_2_6_midpoint_zero_drops J2 以中点设零 → 搁架读数清空", m.park_readings is None, f"{m.park_readings}")
    e.calib.abort(quiet=True)
    # 从零开始（经 HTTP）
    bus.startup_done = False
    bus.off.add("J1")
    r0 = srv.post("/api/calib/m47/start_reading", {"joint": "J1"})
    check("s56_2_6_setup 对照：经 HTTP 读一颗位置 → 执行器里有了读数",
          r0.get("status") == 200 and m.park_readings is not None, json.dumps(r0, ensure_ascii=False)[:80])
    bus.startup_done = False              # mock 的校准会话走完会把 startup_done 置真；真机上读搁架位置时没在保持里
    r = srv.post("/api/calib/m47/reset_all", {})
    st = srv.get("/api/state")
    pr4 = (((st.get("calib") or {}).get("m47") or {}).get("park_readings"))
    check("s56_2_6_reset_all_drops “从零开始”→ /api/state 里搁架读数是空",
          r.get("status") == 200 and pr4 is None, f"status={r.get('status')} pr={pr4}")
    srv.close()
    e.disconnect()


def s56_2_7() -> None:
    print("\n== 56.2 第 7 条：使能以后那段抛异常也先失能 ==")
    e = mk_exec()
    cfg = C.load_joint_configs()
    ids = {n: c.id for n, c in cfg.items()}
    real_t, real_m = C.EcbTransport, C.ScaMotor

    class FM(H.FakeMotor):
        def set_mode(self, m_):
            if self.f.get("raise_set_mode") and self.enabled:
                raise OSError(57, "Socket is not connected")
            return True

        def error(self, timeout=0.25, retries=None):
            if self.f.get("raise_error"):
                raise OSError(64, "Host is down")
            return super().error(timeout, retries)

    for name, flt, want in (("set_mode_raises", {"raise_set_mode": True}, "使能以后出错"),
                            ("error_raises", {"raise_error": True}, "使能以后出错")):
        class T:
            def __init__(self, *a, **k): pass
            def hello(self): return True
            def scan(self, to): return {c.id: int(c.sn4, 16) for c in cfg.values()}
            def close(self): pass
        made = {}

        def mk(t, mid, flt=flt, made=made):
            x = FM(mid, dict(flt))
            made[mid] = x
            return x
        C.EcbTransport, C.ScaMotor = T, mk
        sess = C.CalibSession(e)
        msg = raises(lambda: sess.prepare("J6", True), want)
        mot = made[ids["J6"]]
        check(f"s56_2_7_{name} 使能以后 set_mode/error 抛异常 → 先失能（disable 调了 {mot.disables} 次）再报原文",
              bool(msg) and not msg.startswith("<<") and not mot.enabled and mot.disables > 0
              and sess.motor is None and "OSError" in msg, msg[:90])
    C.EcbTransport, C.ScaMotor = real_t, real_m

    # read_park_q_raw：使能以后 set_mode 抛异常
    e2 = mk_exec()
    e2.connect("mock")
    bus = e2.bus
    bus.startup_done = False
    bus.enabled = False
    bus.off = set(JOINTS)
    bus.off.discard("J1")
    mot = bus.motors["J1"]
    real_sm = mot.set_mode
    mot.set_mode = lambda m_: (_ for _ in ()).throw(OSError(57, "Socket is not connected")) \
        if "J1" not in bus.off else None
    msg = raises(lambda: e2.read_park_q_raw("J1"), "使能以后出错")
    mot.set_mode = real_sm
    check("s56_2_7_read_park_q_raw read_park_q_raw 使能以后 set_mode 抛异常 → 先失能（J1 在 off 里）再报原文",
          bool(msg) and "J1" in bus.off and "OSError" in msg, msg[:90])
    e2.disconnect()
    e.disconnect()


def main() -> int:
    if not H.METAL:
        print("56.2 是金属臂 47.3 / 47.4 的改动：ARM_CONFIG=old 下只有空格那几条适用")
        H.s55_1_5()
        return 1 if H.FAILS else 0
    s56_2_2()
    s56_2_3()
    s56_2_4()
    s56_2_5()
    # 59.1：47.3 的“读一颗位置/从零开始”HTTP 接口已删，s56_2_6 一起删。
    s56_2_7()
    H.s55_1_5()
    print(f"\n结果：{len(H.FAILS)} 条没过" if H.FAILS else "\n结果：过（0 条没过）")
    for f in H.FAILS:
        print("  没过：" + f)
    return 1 if H.FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
