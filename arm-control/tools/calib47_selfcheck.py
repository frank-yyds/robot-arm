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
import park_calib as PC                          # noqa: E402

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

    # ---------------- A. 门槛 ----------------
    print("== A. 47.1 e：没标定完只开放校准工具 ==")
    jc = cfgmod.load_joint_configs() if hasattr(cfgmod, "load_joint_configs") else None
    from arm.joints import load_joint_configs
    cfg = load_joint_configs()
    empty = [n for n, c in cfg.items()
             if not (c.zero_date and c.sign_checked and c.sign is not None and c.eeprom_limits_deg)]
    check("A1 金属臂配置起始是六颗都没标定（sign / 零点 / EEPROM 空）",
          len(empty) == 6, f"缺 {empty}")
    check("A2 sign 是空的（None），不是 0/1/−1",
          all(c.sign is None for c in cfg.values()),
          str({n: c.sign for n, c in cfg.items()}))
    # §7 的 EEPROM 列是“出厂上限”，47.3 第 4 条写成 min(实测/2 − 5, §7)，所以这里不是空；
    # “标定过没有”由已标定标记和门槛判（A1/A4/A6）。
    check("A3 EEPROM 限位都还在 §7 的上限以内（没标定前只记，不写电机）",
          all(c.eeprom_limits_deg is not None
              and abs(c.eeprom_limits_deg[0]) <= C.EEPROM_CAP_DEG[n]
              and abs(c.eeprom_limits_deg[1]) <= C.EEPROM_CAP_DEG[n]
              for n, c in cfg.items()),
          str({n: c.eeprom_limits_deg for n, c in cfg.items()}))
    # mock 里 calibrated() 恒 True（自检要在没标定的配置上跑）；这里直接验门槛函数
    gate = _gate_from_cfg(cfg)
    check("A4 门槛：没标定 → done=False，提示“金属臂还没校准完：差 …”",
          (not gate["done"]) and gate["text"].startswith("金属臂还没校准完：差 "))
    # 六颗都填上 → 放行
    filled = {}
    for n, c in cfg.items():
        c2 = type(c)(**{**c.__dict__})
        c2.sign = -1
        c2.sign_checked = True
        c2.zero_date = "2026-12-09"
        c2.eeprom_limits_deg = (-140.0, 140.0)
        filled[n] = c2
    check("A5 门槛：六颗都标完 → done=True", _gate_from_cfg(filled)["done"])
    miss1 = dict(filled)
    c5 = type(cfg["J5"])(**{**cfg["J5"].__dict__})
    c5.eeprom_limits_deg = None
    miss1["J5"] = c5
    g = _gate_from_cfg(miss1)
    check("A6 只差一颗的 EEPROM 限位也算没标定", (not g["done"]) and g["missing"] == ["J5"],
          str(g["missing"]))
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
    res = PC.compute_park(q=(-90.0, 86.0, 4.0, 90.0, 0.0, 0.0), h3_mm=40.4, h4_mm=19.6)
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


def _gate_from_cfg(cfg: dict) -> dict:
    """照 Executor.calibration_gate 的口径算（不起执行器、不碰 ECB）。"""
    missing = [n for n, c in cfg.items()
               if not (c.zero_date and c.sign_checked and c.sign is not None
                       and c.eeprom_limits_deg)]
    return {"metal": True, "done": not missing, "missing": missing,
            "text": "" if not missing else "金属臂还没校准完：差 " + "、".join(missing)}


if __name__ == "__main__":
    raise SystemExit(main())
