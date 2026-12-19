#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十八节 58.1（P44）自检：挡 47.4 的几条里能在 mock 里验的，每条带条号。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s58_selfcheck.py
    ARM_SELFCHECK=1 ARM_CONFIG=old    python3 tools/s58_selfcheck.py    # 只跑对旧臂也适用的几条

58.1 第 1 条（写限位：臂在保持 / 有一颗电源读不到 → 拒）、第 2 条（停机失败的出口清令牌）、
第 3 条（就地失能没失能完记 disable_failed，⑮ 在 park_272_check.py 里）、
第 7 条（网页读 s.park.park_result 的 .mjs 用例见 s58_park_result.mjs）。
做法照 52.6 / 54.6：临时配置副本、mock 执行器、真的函数、看返回值判结果。
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import park_272_check as P          # noqa: E402  （import 时就把金属臂配置换成临时副本）
from arm.executor import MotionError  # noqa: E402

METAL = P.METAL
FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def _raises(fn, want: str) -> str:
    try:
        fn()
    except Exception as exc:  # noqa: BLE001
        return str(exc) if want in str(exc) else f"<<抛了但原文不对：{exc}>>"
    return "<<没抛>>"


def _tokens(e) -> int:
    st = e.force_state()
    toks = st.get("tokens") if isinstance(st, dict) and "tokens" in st else st
    return len([k for k, v in (toks or {}).items() if v]) if isinstance(toks, dict) else 0


def _power_none(e, name: str):
    """只让这一颗的电源回读是 None（55.5 第 1 条：丢应答）；位置、别的照常。"""
    m0 = e.bus.motors[name]
    e.bus.motors[name] = type("M", (), {
        "power": staticmethod(lambda timeout=None, retries=None: None),
        "__getattr__": staticmethod(lambda k: getattr(m0, k))})()


def s58_1_write_limits() -> None:
    print("\n== 58.1 第 1 条：/api/limits/write 臂在保持 / 电源读不到 → 拒 ==")
    # 1a：startup_done 真 → 拒；没有一颗的模式、电流被改过、没有使能
    e = P.new_exec()
    w0, en0 = e.bus.writes, e.bus.enable_calls
    msg = _raises(lambda: e.write_limits_all(), "臂在保持")
    check("s58_1_1_startup_done_true_refused startup_done 真时调 → 拒", bool(msg) and "<<" not in msg, msg[:70])
    check("s58_1_1_no_write 没有一颗的模式、电流被改过（写命令数、使能数不变）",
          e.bus.writes == w0 and e.bus.enable_calls == en0,
          f"writes {w0}→{e.bus.writes} enable_calls {en0}→{e.bus.enable_calls}")
    e.disconnect()

    # 1b：六颗失能，但有一颗 power() 是 None → 拒，那一颗没被切电流模式
    e = P.new_exec()
    e.bus.disable_all(True, "自检：先全部失能")
    e.bus.startup_done = False
    _power_none(e, "J3")
    w0, en0 = e.bus.writes, e.bus.enable_calls
    msg = _raises(lambda: e.write_limits_all(), "读不到")
    check("s58_1_2_power_none_refused 某一颗 power() 返回 None → 拒", "J3" in msg and "读不到" in msg, msg[:70])
    check("s58_1_2_no_write 那一颗没被切电流模式、没使能（写命令数、使能数不变）",
          e.bus.writes == w0 and e.bus.enable_calls == en0,
          f"writes {w0}→{e.bus.writes} enable_calls {en0}→{e.bus.enable_calls}")
    e.disconnect()

    # 1c：有一颗回读还是 1 → 拒
    e = P.new_exec()
    e.bus.off = {"J1", "J2", "J3", "J4", "J5"}      # 只有 J6 还使能着
    e.bus.startup_done = False
    msg = _raises(lambda: e.write_limits_all(j2_6a=True), "没有六颗都确认失能")
    check("s58_1_3_one_still_on_refused 有一颗电源回读是 1 → 拒", "J6" in msg, msg[:70])
    e.disconnect()

    # 1d 对照：六颗确认失能 → 放行到后面的步骤（不在这里被拦）
    e = P.new_exec()
    e.bus.disable_all(True, "自检：先全部失能")
    e.bus.startup_done = False
    try:
        r = e.write_limits_all(j2_6a=True)
        got = f"ok={r.get('ok')} rows={len(r.get('rows') or [])}"
        okd = True
    except Exception as exc:  # noqa: BLE001
        got, okd = str(exc)[:80], False
    check("s58_1_4_all_off_passes_gate 对照：六颗 power() 都是 0、startup_done 假 → 过了这一道门槛", okd, got)
    e.disconnect()


def s58_2_tokens() -> None:
    print("\n== 58.1 第 2 条：停机失败的出口清令牌 ==")
    for label, fault in (("catch_failed", "seat"),):
        e = P.new_exec()
        e.park_cfg = dict(e.park_cfg, auto_park_disabled=False)
        e.mock_seat_z = 1.0              # 永远接不到 → 降到下限 → catch_failed
        e.force_continue_ok(["hold_failure"], "自检：挂一个令牌")
        n0 = _tokens(e)
        check(f"s58_2_{label}_setup 对照：令牌放进去了", n0 >= 1, f"{e.force_state()}")
        step = P.run_park(e, 90.0)
        ph = step.get("phase")
        n1 = _tokens(e)
        check(f"s58_2_{label}_cleared 停机走到 {label} → 令牌没了", ph == label and n1 == 0,
              f"phase={ph} tokens {n0}→{n1}")
        e.disconnect()


def s58_2_7_park_result_parked() -> None:
    print("\n== 58.1 第 7 条（后端一半）：正常停机走完 park_result == parked ==")
    e = P.new_exec()
    e.park_cfg = dict(e.park_cfg, auto_park_disabled=False)
    step = P.run_park(e, 90.0)
    st = e.state() if hasattr(e, "state") else {}
    pr = ((st.get("park") or {}).get("park_result"))
    check("s58_7_park_result_after_normal_park 正常停机走完 → state.park.park_result == parked",
          step.get("phase") == "parked" and pr == "parked", f"phase={step.get('phase')} park.park_result={pr}")
    e.disconnect()


def main() -> int:
    s58_1_write_limits()
    s58_2_tokens()
    s58_2_7_park_result_parked()
    print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
    for f in FAILS:
        print("  没过：" + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
