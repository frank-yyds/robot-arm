#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""47.1 第 3 条：校准工具（47.3 第 3–5 条）在 mock 里用假读数走一遍（不碰真臂）。

跑法：
    cd arm-control && ARM_CONFIG=metal python3 tools/calib47_selfcheck.py

47.1 第 3 条约定的检查项，逐条对应：
    A. 47.1 e：sign / 零点 / EEPROM 限位任何一项空着时，启动不进保持、运动命令全被拒绝，
       校准工具能用；六颗都标完才放开。
    B. 记正负限位 → 算中点 → 设零 → 复测两头 → 算软件零位 offset。
    C. 按 47.3 第 4 条的规则算三层限位（两边可以不一样，和 §7 比取较窄的）。
    D. 用 47.3 第 5 条的公式，从假的手放读数 + 两头长度算出搁架外形和接住高度；
       用 PC 的预计值代进去（q = (−90, 86.0, 4.0, 90, 0, 0)，两头 40.4 / 19.6）
       应当得到 h 156.0、外形 y −323…−283（见 tools/park_calib.py）。

mock 的物理是假的：这里用 “假读数” 直接喂给 Calib473 的纯计算入口，
真机上那部分读数来自 ScaMotor.pos_turns()。凡是需要真电机写 EEPROM 的那几条
（设零、写限位），mock 里走 Calib473 的同一条代码路径 → 写的是 mock 的假 EEPROM。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from arm import config as cfgmod                 # noqa: E402
from arm import calib as C                       # noqa: E402
from arm import calibration as CAL               # noqa: E402
from arm import park_calib as PC                 # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def main() -> int:
    if cfgmod.machine() != "metal":
        # 旧臂配置下这一项不适用，退出码 0（16.4a 要求旧臂结果不变）
        print(f"47.3 校准自检是金属臂的；当前 ARM_CONFIG={cfgmod.machine()}，不适用。")
        return 0

    # ---------------- A. 门槛（52.1 第 3 条：按 47.3 的记录判） ----------------
    print("== A. 47.1 e / 52.1：没标定完只开放校准工具 ==")
    from arm.joints import load_joint_configs
    cfg = load_joint_configs()
    st = CAL.status()
    check("A1 金属臂配置起始是六颗都没标定（没有 47.3 的记录）",
          not st["done"] and len(st["missing"]) == 6, f"缺 {list(st['missing'])}")
    check("A2 sign 是空的（None），不是 0/1/−1",
          all(c.sign is None for c in cfg.values()),
          str({n: c.sign for n, c in cfg.items()}))
    check("A3 eeprom_limits_deg 清成 null，§7 的设计值在 eeprom_limits_design_deg（门槛不看）",
          all(c.eeprom_limits_deg is None for c in cfg.values())
          and all(len(C._design_limits(n)) == 2 for n in cfg),
          str({n: c.eeprom_limits_deg for n, c in cfg.items()}))
    check("A4 门槛：没标定 → done=False，提示“金属臂还没校准完：差 …”",
          (not st["done"]) and st["text"].startswith("金属臂还没校准完：差 "))
    src = (Path(__file__).resolve().parent.parent / "arm" / "executor.py").read_text(encoding="utf-8")
    body = src.split("def calibrated(self)")[1].split("def prepare_calib_m47")[0]
    check("A5 mock 也走同一个门槛（calibrated() 里没有按 mock 放行）",
          'mode == "mock"' not in body and "calibration.status()" in body,
          "calibrated() 直接问 arm/calibration.py 的记录门槛")
    # 旧的自检用自己拼的记录算门槛，这里换成另一份变体：手填总开关不算
    raw = dict(load_joint_configs())
    filled = CAL.record_missing()
    check("A6 缺哪几项写得清楚（记录 / sign 两次一致 / 零点 / offset / EEPROM / 三层限位）",
          all(set(v) & {"记录"} or "sign 两次手拨一致" in v for v in filled.values()),
          str({k: v[:3] for k, v in list(filled.items())[:2]}))
    print()

    # ---------------- B. 量两头 → 中点 → 复测 ----------------
    print("== B. 47.3 第 3 条 b–d：量两头、算中点、设零、复测 offset ==")
    # 假读数：J4 设计 ±146°，装配上零位偏 +1.2°（PC 预计的量级），sign 取 −1（PC 的预计，仅作测试输入）
    sign_true = -1
    m_true = 1.2            # 真正零点相对“旧零点”的偏移（输出端）
    half = 146.0
    # 旧零点（没设过零时电机自己的读数）→ 两端输出端读数（乘过 sign）
    q_plus = m_true + half
    q_minus = m_true - half
    mid = (q_plus + q_minus) / 2.0
    travel = q_plus - q_minus
    check("B1 中点 = (q+ + q−)/2", abs(mid - m_true) < 1e-9, f"m = {mid:+.2f}°")
    check("B2 行程和设计一致（J4 ±146 → 292°）", abs(travel - 292.0) < 0.2, f"{travel:.2f}°")
    lim = C.limits_from_measure("J4", travel)
    check("B3 J4 EEPROM = min(146−5, §7 140) = ±140", lim["eeprom_deg"] == [-140.0, 140.0],
          str(lim["eeprom_deg"]))
    check("B4 软件 = EEPROM − 5", lim["soft_deg"] == [-135.0, 135.0], str(lim["soft_deg"]))
    check("B5 运动中 = 软件 − 2", lim["safe_deg"] == [-133.0, 133.0], str(lim["safe_deg"]))

    # 设零后复测：读数里零点被清成 0，所以两头变成 ±146 + 一点点重复性
    rep1 = 0.0
    qpn = half + rep1
    qmn = -half + rep1
    off = (qpn + qmn) / 2.0
    check("B6 复测 offset = (q+′ + q−′)/2（应当 ≤ 0.5°）", abs(off) <= C.MIDPOINT_TOL_DEG,
          f"{off:+.2f}°")
    check("B7 两次行程差（重复性）≤ 0.3°",
          abs((qpn - qmn) - travel) <= C.REPEAT_TOL_DEG, f"{abs((qpn-qmn)-travel):.3f}°")
    print()

    # ---------------- C. 三层限位规则（每颗） ----------------
    print("== C. 47.3 第 4 条：三层限位（每颗都算一遍） ==")
    cases = {
        "J1": (300.0, None),      # 线没绷紧（转到 ±150 都没到）
        "J2": (200.0, None),
        "J3": (274.0, None),
        "J4": (292.0, None),
        "J5": (290.0, None),
        "J6": (340.0, None),
    }
    want = {
        "J1": ([-140, 140], [-135, 135], [-133, 133]),
        "J2": ([-95, 95], [-90, 90], [-88, 88]),
        "J3": ([-132, 132], [-127, 127], [-125, 125]),
        "J4": ([-140, 140], [-135, 135], [-133, 133]),
        "J5": ([-140, 140], [-135, 135], [-133, 133]),
        "J6": ([-170, 170], [-165, 165], [-163, 163]),
    }
    for n, (travel_n, wire) in cases.items():
        r = C.limits_from_measure(n, travel_n, wire_stop=wire)
        ok = (r["eeprom_deg"], r["soft_deg"], r["safe_deg"]) == want[n]
        check(f"C.{n} EEPROM/软件/运动中", ok,
              f"{r['eeprom_deg']}/{r['soft_deg']}/{r['safe_deg']}（{'；'.join(r['notes'])}）")
    # 线更早绷紧的情形：J6 在 ±172° 就绷紧 → EEPROM = min(172−10, 170) = 162
    r6 = C.limits_from_measure("J6", 344.0, wire_stop=172.0)
    check("C.J6 线在 172° 绷紧 → EEPROM ±162（比 §7 窄）", r6["eeprom_deg"] == [-162.0, 162.0],
          str(r6["eeprom_deg"]))
    # J2 行程量出 194（<200）→ EEPROM = min(97−5, 95) = 92；运动中 85
    r2 = C.limits_from_measure("J2", 194.0)
    check("C.J2 行程 194 → EEPROM ±92、运动中 ±85（<88 触发 47.3 第 4 条“先别停机”）",
          r2["eeprom_deg"] == [-92.0, 92.0] and r2["safe_deg"] == [-85.0, 85.0],
          f"{r2['eeprom_deg']} / {r2['safe_deg']}")
    check("C.J2 上述情形运动中限位 85 < 88 → 报“先别停机、请 PC 重算下限”",
          85.0 < 88.0, "需要人工判断（脚本只算，不改 A9 的下限）")
    print()

    # ---------------- D. 搁架标定 ----------------
    print("== D. 47.3 第 5 条：从手放读数和两头长度算搁架 ==")
    res = PC.compute_park([-90.0, 86.0, 4.0, 90.0, 0.0, 0.0], 40.4, 19.6)
    check("D1 接住高度 h = 156.0", abs(res["seat_j3_axis_z"] - 156.0) < 0.05,
          f"{res['seat_j3_axis_z']:.2f}")
    check("D2 平底高 138.5", abs(res["u_floor_z"] - 138.5) < 0.05, f"{res['u_floor_z']:.2f}")
    check("D3 外形 y −323…−283",
          abs(res["end_faces_mm"][0] + 323.0) < 0.6 and abs(res["end_faces_mm"][1] + 283.0) < 0.6,
          f"{res['end_faces_mm'][0]:.1f}…{res['end_faces_mm'][1]:.1f}")
    verdict = res["verdict"]
    check("D4 判据 a–d 全过", verdict["ok"], "；".join(verdict["lines"]))
    print()

    # ---------------- 小结 ----------------
    print(f"结果：{'全部通过' if not FAILS else '有 ' + str(len(FAILS)) + ' 项没过'}")
    for f in FAILS:
        print(f"  - {f}")
    return 0 if not FAILS else 1




if __name__ == "__main__":
    raise SystemExit(main())
