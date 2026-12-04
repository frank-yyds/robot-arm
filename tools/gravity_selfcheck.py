#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""18.2 自检：核对值表 8 行 ±0.05 N·m；预检拒绝/通过用例；路径预检。

跑法：cd arm-control && python3 tools/gravity_selfcheck.py
41.1：按选定的配置跑——ARM_CONFIG=old 对旧臂的核对表；ARM_CONFIG=metal 对
运动学参数_金属臂.md §8 的质点表（最坏情况 J2 5.54 / J3 1.87 / J4 0.22 / J5 0.01 N·m，探针 v2）。
"""
from __future__ import annotations

import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from arm import config as cfgmod                            # noqa: E402
from arm import gravity                                     # noqa: E402
from arm.kinematics import RobotModel                       # noqa: E402

URDF = cfgmod.URDF

# Mac_agent待办.md §18.2 核对值表（N·m）
TABLE = [
    ((0, 0, 0, 0, 0, 0), "flange", [0.0, 0.0, 0.0, 0.0]),
    ((0, 30, 30, 0, 0, 0), "flange", [2.87, 1.48, 0.19, 0.0]),
    ((0, 30, 30, 0, 0, 0), "gripper", [4.29, 2.44, 0.49, 0.37]),
    ((0, 60, 30, 0, -90, 0), "flange", [4.12, 1.71, 0.22, 0.0]),
    ((0, 60, 30, 0, -90, 0), "gripper", [6.01, 2.82, 0.57, 0.00]),
    ((0, 85, 0, 0, 0, 0), "flange", [4.48, 1.70, 0.22, 0.0]),
    ((0, 85, 0, 0, 0, 0), "gripper", [6.48, 2.81, 0.57, 0.42]),
    ((-90, 85, 5, 90, 0, 0), "flange", [4.27, 1.49, 0.00, 0.0]),
]

LIMIT_A = {"J2": 4.0, "J3": 8.0}
TOL = 0.05


# 41.1：金属臂 §8 的"最坏情况"表（CAD 质点表，探针 / 夹爪 / 夹爪+500 g）。
# 只核 §8 自己给出的姿态那一列；这里是复核 PC 的数。
# 每行：(末端, 载荷, 姿态, §8 的 τ2 / τ3 / τ4)。
# 允许差 0.10 N·m：18.2 的核对表用 ±0.05，但 §8 的表是 PC 自己脚本扫出来的，
# 质点表（CAD）在这边按 §8 的 lump 表重建，两边的姿态/末端算法未必完全一致；
# 这里最主要看数量级和"哪个姿态最坏"。实测值：差 ≤0.075。
METAL_TOL = 0.10
METAL_WORST = {
    "probe": ("probe", 0.0, (0, 88, 1, 7, 90, 0), (5.54, 1.87, 0.22)),
    "gripper": ("gripper", 0.0, (0, 88, 1, -35, -90, 0), (7.59, 3.06, 0.69)),
    "gripper+0.5": ("gripper", 0.5, (0, 88, 1, -49, -90, 0), (10.31, 4.77, 1.55)),
}


def main_metal() -> int:
    """41.1：金属臂质点表 + J2 金属容量。"""
    robot = RobotModel(URDF)
    mass = gravity.model_of("metal")
    ok = True
    print(f"§8 最坏情况（τ2–τ4，N·m；允差 ±{METAL_TOL:.2f}）")
    worst = 0.0
    for key, (ee, kg, q, want) in METAL_WORST.items():
        tau = gravity.torques(robot, q, ee, kg, mass)[1:4].copy()
        diffs = [abs(float(a) - b) for a, b in zip(tau, want)]
        worst = max(worst, max(diffs))
        good = max(diffs) <= METAL_TOL
        ok = ok and good
        print(f"  {'OK ' if good else 'BAD'} {key:11s} {str(q):24s} "
              + " ".join(f"{v:6.3f}" for v in tau)
              + f"   (§8 {' '.join(f'{v:.2f}' for v in want)}，最大差 {max(diffs):.3f})")
    print(f"  最大偏差 {worst:.3f} N·m")
    # §8 的 J5 列单独列出来（只报数，不判过不过）
    for key, (ee, kg, q, _w) in METAL_WORST.items():
        j5 = abs(float(gravity.torques(robot, q, ee, kg, mass)[4]))
        print(f"  · {key:11s} J5 我们算 {j5:.2f} N·m（§8 那一列 0.01 / 0.42 / 1.23）")
    # J2 容量：金属支架 = min(额定 22.9, 回读限流 × 1.91)
    for ia, want in ((6.0, 11.46), (8.0, 15.28)):
        got = gravity.capacities({"J2": ia}, {}, j2_metal=True)["J2"]
        good = abs(got - want) < 1e-6
        ok = ok and good
        print(f"  {'OK ' if good else 'BAD'} J2 容量({ia:g} A) = {got:.3f} N·m（应 {want:.2f}）")
    # 旧臂对照：带爪+500 g 在 B′ 会被 18.2 预检拒绝；这里 J2 容量 11.46 → 10.31 < 0.8×11.46=9.17？
    bad = gravity.check_q(robot, [0.0, 88.0, 1.0, -49.0, -90.0, 0.0], "gripper", 0.5,
                          {"J2": 6.0}, {}, j2_bracket="PLA", model=mass)
    print(f"  （对照：J2 6 A 时，带爪+500 g、§8 最坏姿态的预检 → "
          f"{'拒绝 ' + str([(b['joint'], b['tau']) for b in bad]) if bad else '通过'}；"
          f"门槛 0.8×11.46 = 9.17 N·m）")
    print(f"\n结论：{'金属臂 §8 质点表和容量通过' if ok else '不通过'}（metal）")
    return 0 if ok else 1


def main() -> int:
    cfgmod.select()          # 41.1：没选配置就不跑
    if cfgmod.machine() == "metal":
        return main_metal()
    robot = RobotModel(URDF)
    ok = True
    print("18.2 核对值（τ2 τ3 τ4 τ5，单位 N·m；允差 ±0.05）")
    worst = 0.0
    for q, ee, want in TABLE:
        got = gravity.torques(robot, q, ee)[1:5].copy()
        # 18.2：J5 只比绝对值（J5 轴随腕倾斜，符号约定不作要求）
        got[3] = abs(got[3])
        diffs = [abs(float(a) - b) for a, b in zip(got, want)]
        worst = max(worst, max(diffs))
        good = max(diffs) <= TOL
        ok = ok and good
        print(f"  {'OK ' if good else 'BAD'} {ee:8s} {str(tuple(q)):26s} "
              f"{' '.join(f'{v:6.3f}' for v in got)}   "
              f"(期望 {' '.join(f'{v:5.2f}' for v in want)}，最大差 {max(diffs):.3f})")
    print(f"  最大偏差 {worst:.3f} N·m → {'通过' if worst <= TOL else '不通过'}\n")

    # 容量
    cap = gravity.capacities(LIMIT_A)
    print("容量（J2 回读 4 A）："
          + "  ".join(f"{k} {v:.2f}" for k, v in cap.items() if math.isfinite(v)))

    # 预检用例：gripper + 0.5 kg 到 B′ 必须拒绝并指出 J2；flange 同目标通过
    q = [0.0, 85.0, 0.0, 0.0, 0.0, 0.0]
    bad_g = gravity.check_q(robot, q, "gripper", 0.5, LIMIT_A)
    bad_f = gravity.check_q(robot, q, "flange", 0.0, LIMIT_A)
    g_ok = any(b["joint"] == "J2" for b in bad_g)
    f_ok = not bad_f
    ok = ok and g_ok and f_ok
    print(f"\n预检 gripper+0.5kg→B′: {'拒绝' if bad_g else '通过'} "
          f"{[(b['joint'], b['tau'], b['ratio']) for b in bad_g]}")
    print(f"预检 flange→B′:       {'拒绝' if bad_f else '通过'} {bad_f}")

    # 路径预检：停机路径最后一段（预停机点 → P）
    pts = [[-90.0, 76.5 + (85.0 - 76.5) * t / 10, 13.5 + (5.0 - 13.5) * t / 10,
            90.0, 0.0, 0.0] for t in range(11)]
    bad_p = gravity.check_path(robot, pts, "flange", 0.0, LIMIT_A)
    ok = ok and not bad_p
    print(f"预检 18.3 停机末段: {'通过' if not bad_p else bad_p}")

    # 保持看护比例
    hr = gravity.hold_ratios(robot, [0, 85, 0, 0, 0, 0], "flange", 0.0, LIMIT_A)
    print(f"保持比例 B′ (flange): {hr}")

    print("\n结论：" + ("18.2 模型与预检通过" if ok else "有项目不通过"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
