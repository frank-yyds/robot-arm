#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十一节 41.3：金属臂名义版在 mock 里的自检（不碰真臂）。

跑法：
    cd arm-control && ARM_CONFIG=metal python3 tools/metal_selfcheck.py

内容（编号照 41.3）：
    1. FK：运动学参数_金属臂.md §5 的 A / B / B′ / C / D，法兰面中心、探针尖（L=90）
       和表差 ≤0.1 mm；§1 的方向核对（A 的针尖 y = +(106.7+L)，D 的针尖 x = −(106.7+L)）。
    2. 逆解：§5 的 5 个虚拟点击点（工具竖直向下、针尖离木板 20 mm），
       限位内离零位最近的一组，和表里关节角差 ≤0.1°、FK 回代 ≤0.01 mm。
    3. 碰撞/围栏：零位、A–D、停机 P、收拢点、预停机点；探针 v2 碰撞体一起算。
    4. G1 批处理脚本（第三十八节）在金属臂配置下预演：目标都在新限位里、没被围栏拦下。
    6.（第 5 条 MoveIt 在笔记本上，不在这里）
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm import config as cfgmod            # noqa: E402
from arm import kinematics, gravity         # noqa: E402
from arm.fence import Fence                 # noqa: E402
from arm.kinematics import RobotModel       # noqa: E402
from arm.joints import load_joint_configs   # noqa: E402
from arm.motion import Motion, MotionError  # noqa: E402
from arm.mock import MockJointBus           # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


# ---- §5 自检姿态（实测版 47.0；探针尖按 L = 90.00，见文末注） ----
# 47.1 第 3 条：41.3 第 1–2 条按实测版重跑。数取 运动学参数_金属臂.md §5 的
# gen:selfcheck / gen:click 两张表（J2 轴高 141.6、J2→J3 206.6，法兰 600.40）。
POSES = [
    ("A 零位", (0, 0, 0, 0, 0, 0), (0.00, 79.20, 600.40), (0.00, 106.70, 600.40), (0, 1, 0)),
    ("B 平伸", (0, 90, 0, 0, 0, 0), (458.80, 79.20, 141.60), (458.80, 106.70, 141.60), (0, 1, 0)),
    ("B′ 实物核对", (0, 85, 0, 0, 0, 0), (457.05, 79.20, 181.59), (457.05, 106.70, 181.59), (0, 1, 0)),
    ("C 工具竖直向下", (0, 60, 30, 0, -90, 0), (431.12, 79.20, 244.90), (431.12, 79.20, 217.40), (0, 0, -1)),
    ("D J1 转 90°", (90, 0, 0, 0, 0, 0), (-79.20, 0.00, 600.40), (-106.70, 0.00, 600.40), (-1, 0, 0)),
]
PROBE_L = 90.0
# 41.3 第 2 条：虚拟点击点（§5 gen:click 实测版），工具竖直向下、探针尖离木板 20
CLICK_POINTS = [
    ((300.0, 0.0), (-15.3, 42.1, 113.4, -65.5, -90.0, -0.3), True),
    ((350.0, 150.0), (11.2, 55.4, 79.2, -44.6, -90.0, -3.8), True),
    ((250.0, -100.0), (-38.9, 38.5, 124.9, -73.4, -90.0, 6.1), True),   # 贴着 J3 安全限位
    ((280.0, -100.0), (-35.1, 41.7, 114.5, -66.2, -90.0, -5.1), True),  # G3 用这个
    ((300.0, -100.0), (-32.9, 44.3, 107.2, -61.5, -90.0, -2.9), True),
]


def pose(name, q, want):
    wrist_e, flange_e, axis_e = want
    return dict(name=name, q=list(q), j56=wrist_e, flange=flange_e, axis=axis_e)


def main() -> int:
    cfgmod.select()          # 41.1：没选就不跑
    if cfgmod.machine() != "metal":
        print("✗ 这个自检只跑金属臂配置：ARM_CONFIG=metal python3 tools/metal_selfcheck.py")
        return 2
    robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
    jc = load_joint_configs()
    jcf = cfgmod.load_joints()
    lo = [jc[n].safe_limits_deg[0] for n in robot.joint_names]
    hi = [jc[n].safe_limits_deg[1] for n in robot.joint_names]
    fence = Fence(robot, workspace=jcf.get("fence_workspace"),
                  bodies=jcf.get("fence_bodies"))
    bus = MockJointBus()          # 自己按当前配置（metal）读关节表
    motion = Motion(bus, robot, fence, (lo, hi))
    motion.preset = "flange"
    motion.yaw_deg = 0.0
    motion.limits = (np.asarray(lo, float), np.asarray(hi, float))
    motion.mass_model = gravity.model_of("metal")
    motion.j2_bracket = jc["J2"].j2_bracket
    # 和 mock 一样按“回读 3.0 A”（MockJointBus 的固定回读）：J2 容量 3×1.91 = 5.73 N·m，
    # 这是最保守的一档；真机回到 6 A 时容量 11.46。
    # 47.1 第 3 条：设 METAL_SELFCHECK_LIMIT_A=6 按真机口径跑一遍，看第 4 项规划能不能全过。
    import os as _os
    _lim = float(_os.environ.get("METAL_SELFCHECK_LIMIT_A", "3"))
    motion.limit_a = {n: _lim for n in robot.joint_names}
    print(f"配置 {cfgmod.machine()}：{cfgmod.URDF.name}；安全限位 "
          + " ".join(f"{n}{a:.0f}/{b:.0f}" for n, a, b in zip(robot.joint_names, lo, hi)))
    print()

    # ---------------- 1. FK ----------------
    print("== 1. FK（§5 自检姿态，允差 0.1 mm）==")
    tcp_probe90 = dict(robot.tcp_presets["probe"], L_mm=PROBE_L)
    robot.tcp_presets["probe"] = tcp_probe90
    worst = 0.0
    ok1 = True
    for name, q, j56_e, flange_e, axis_e in POSES:
        f = robot.fk_frames(q)
        j56 = f["link6"][:3, 3]
        fl = f["flange_link"]
        tip = robot.tcp(q, "probe")[:3, 3]
        da = math.degrees(math.acos(max(-1.0, min(1.0, float(
            np.dot(fl[:3, 2], np.asarray(axis_e, float)))))))
        d56 = float(np.linalg.norm(j56 - np.asarray(j56_e)))
        dfl = float(np.linalg.norm(fl[:3, 3] - np.asarray(flange_e)))
        dtip = float(np.linalg.norm(tip - (np.asarray(flange_e) + np.asarray(axis_e, float) * PROBE_L)))
        worst = max(worst, d56, dfl, dtip, da)
        ok = d56 <= 0.1 and dfl <= 0.1 and dtip <= 0.1 and da <= 0.1
        ok1 = ok1 and ok
        print(f"  {'OK ' if ok else 'BAD'} {name:<14s} J5∩J6 差 {d56:.4f}  法兰差 {dfl:.4f}  "
              f"针尖(表={np.asarray(flange_e)+np.asarray(axis_e,float)*PROBE_L}) 差 {dtip:.4f}  "
              f"工具轴差 {da:.4f}°")
    check("1. FK 五个姿态全部 ≤0.1 mm", ok1, f"最大 {worst:.4f}")
    # §1 方向核对
    nameA, qA, _wA, flA, _aA = POSES[0]
    tipA = robot.tcp(qA, "probe")[:3, 3]
    nameD, qD, _wD, flD, _aD = POSES[4]
    tipD = robot.tcp(qD, "probe")[:3, 3]
    okY = abs(tipA[1] - (106.7 + PROBE_L)) <= 0.1
    okX = abs(tipD[0] + (106.7 + PROBE_L)) <= 0.1
    check("1. §1 方向核对：A 针尖 y=+(106.7+L)", okY, f"y={tipA[1]:.2f}")
    check("1. §1 方向核对：D 针尖 x=−(106.7+L)", okX, f"x={tipD[0]:.2f}")
    print()

    # ---------------- 2. 逆解 ----------------
    print("== 2. 逆解（§5 虚拟点击点；限位内离零位最近的一组）==")
    ok2 = True
    for (x, y), want, expects_solution in CLICK_POINTS:
        target = [x, y, 20.0]
        # 偏航 ψ=0 和竖直向下的工具轴不正交：具体解的行列式退化，q6 会乱跑（解本身是对的）。
        # 所以和 plan_click / 16.6 一样按“偏航自由”扫一圈 ψ，取限位内离零位最近的一组。
        sols = robot.ik_all(target, (0, 0, -1), None, seed_deg=[0.0] * 6,
                            preset="probe", limits=(lo, hi), time_budget_s=30.0)
        label = f"({x:g}, {y:g})"
        if not sols:
            print(f"  -- {label:<14s} 无解")
            check(f"2. {label} 有没有解 = 表里({expects_solution})", not expects_solution,
                  "表里说有解，实际无解（写进回报，不改选解规则）")
            ok2 = ok2 and not expects_solution
            continue
        best = min(sols, key=lambda s: float(s["max_change_deg"]))
        diff = max(abs(float(a) - b) for a, b in zip(best["q_deg"], want))
        # 工具竖直向下时 q6 由 q3+q4+q5 完全决定（同一个姿态换了 q6 就不再竖直向下）。
        # 按 41.3 的选解规则比 q1–q5；q6 另外用执行器的数值解（偏航自由）求出来对照。
        d15 = max(abs(float(a) - b) for a, b in zip(best["q_deg"][:5], list(want)[:5]))
        q6_fit = None
        try:
            res = robot.ik(target, (0, 0, -1), None, seed_deg=list(want),
                           preset="probe", limits=(lo, hi), time_budget_s=10.0)
            if res.ok:
                q6_fit = float(res.q_deg[5])
        except Exception:  # noqa: BLE001
            pass
        fk = robot.tcp(best["q_deg"], "probe")[:3, 3]
        resid = float(np.linalg.norm(fk - np.asarray(target)))
        good = d15 <= 0.1 and resid <= 0.01
        ok2 = ok2 and good
        same = [round(float(v), 1) for v in best["q_deg"]]
        q6s = "无" if q6_fit is None else f"{q6_fit:+.1f}°"
        print(f"  {'OK ' if good else 'BAD'} {label:<14s} 解 {same}  表 {list(want)}  "
              f"q1–q5 最大差 {d15:.3f}°  FK 残差 {resid:.2e} mm；"
              f"q6 表 {float(want[5]):+.1f}° / 数值 IK 从表的角度起步解出 {q6s}"
              f"（ik_all 按 ψ=0 只给了 {len(sols)} 组）")
        check(f"2. {label} q1–q5 和表差 ≤0.1°、FK ≤0.01 mm", good,
              f"q1–q5 差 {d15:.3f}° / FK {resid:.2e} mm；q6 不同（表 {float(want[5]):+.1f}°）")
    print()

    # ---------------- 3. 碰撞（围栏） ----------------
    print("== 3. 围栏 / 碰撞（探针 v2 碰撞体一起算）==")
    park_cfg = cfgmod.load_park()
    poses3 = [(name, list(q)) for name, q, *_ in POSES]
    poses3 += [("停机 P", [float(v) for v in park_cfg["poses"]["park"]]),
               ("收拢点", [float(v) for v in park_cfg["poses"]["tuck"]]),
               ("预停机点(§9)", [-90.0, 76.6, 13.4, 90.0, 0.0, 0.0])]
    for preset in ("flange", "probe"):
        for name, q in poses3:
            fr = fence.check(q, preset, 0.0, False, (lo, hi))
            bad = [r for r in fr.reasons]
            near = [(j, round(m, 1)) for j, m in fr.near_limit]
            detail = (f"围栏 {'过' if fr.ok else '拦'}；离地最小 {fr.min_ground_mm:.1f} mm；"
                      f"手腕到 J1 轴 {fr.max_reach_mm:.1f} mm；近限位 {near}")
            # 近限位只提示，不算失败（§5 的 B 的 q2=90° 就贴着 ±88°）
            check(f"3. {name}（{preset}）围栏通过", fr.ok, detail + ("" if fr.ok else f" 原因 {bad}"))
    print()

    # ---------------- 4. G1 批处理预演 ----------------
    print("== 4. G1（第三十八节）在金属臂配置下预演：目标都在新限位里、没被拦下 ==")
    ok4 = True
    home = [0.0] * 6
    tuck = [float(v) for v in park_cfg["poses"]["tuck"]]
    moves = []
    for i, n in enumerate(robot.joint_names):
        for ang in (30.0, -30.0):
            q = list(home)
            q[i] = ang
            moves.append((f"{n} {ang:+.0f}°", list(home), q))
    moves.append(("同步到 C", list(home), [0, 60, 30, 0, -90, 0]))
    moves.append(("C → 零位", [0, 60, 30, 0, -90, 0], list(home)))
    moves += [("零位 → 收拢点", list(home), tuck), ("收拢点 → 零位", tuck, list(home))]
    for label, q0, q1 in moves:
        inside = all(lo[i] - 1e-9 <= q1[i] <= hi[i] + 1e-9 for i in range(6))
        if not inside:
            print(f"  BAD {label:<16s} 目标超出安全限位")
            ok4 = False
            continue
        try:
            segs = motion._plan_move(q0, q1, label)
            note = f"{len(segs)} 段通过"
            if any(s.get("torque_retry") for s in segs):
                note += "（力矩预检触发远端先收）"
            print(f"  OK  {label:<16s} {note}")
        except MotionError as exc:
            print(f"  BAD {label:<16s} 被拦：{exc}")
            ok4 = False
    check("4. G1 全部目标在限位内且规划通过", ok4)
    print()

    # ---------------- 小结 ----------------
    print(f"结果：{'全部通过' if not FAILS else '有 ' + str(len(FAILS)) + ' 项没过'}")
    for f in FAILS:
        print(f"  - {f}")
    print()
    print("注：§5 的探针尖按 L = 90.00（名义）对表；配置里的 probe 仍是 40.4 实测 89.0，"
          "上真臂和 G3 之前要 PC 定用哪个。")
    return 0 if not FAILS else 1


if __name__ == "__main__":
    raise SystemExit(main())
