#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""52.5 第 3 条 + 54.2 第 10 条：金属臂的围栏体（``fence_bodies``）从 URDF 算出来，不手填。

    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py            # 打印，不写
    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py --apply    # 写进 config/metal/joints.json
    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py --check    # 只核对（对不上退出码 1）

54.2 第 10 条改的四件事（原来这个工具是手写 SPECS，几处号和 URDF 对不上，
而 `--check` 又拿它自己的表比，所以查不出来）：

* J5 电机（URDF link4 的 collision cylinder，原点 (0, 79.2, −8.9)）——原来中心漏了 y 79.2；
* J1 的 T1 大盘（URDF 在 z = −51）——原来符号反了；
* J3、J4 电机圆柱的轴向偏置（9.82、−8.9）——原来丢了；
* `--check` 改成拿 **URDF 的 FK** 比：零位把每个 collision 的原点/尺寸算到 B 系，
  围栏体必须盖住每一个“运动件”的碰撞体（端点距离 ≤ 该体的半径 + 容差）。

口径：
* p0/p1 是**零位时 B 系的绝对坐标**（和旧臂那份围栏体同一个约定；Fence 直接当 link 局部
  坐标用——零位时各 link 和 B 系平行、但原点不同，所以这里不减 zero_origins）；
* 每个 URDF collision 都包成一个胶囊（cylinder → 沿自己的轴；box → 用沿最长轴的胶囊，
  半径取另两轴的半对角线包住）；link4、link5 的电机圆柱半径用
  ``wrist.motor_cylinder_r_mm``（现在 #86/#101 = 28.7；支架 v1 装上以后 26.1，重跑 --apply）；
* 底座盒（贴着木板）、T1 大盘、J1 电机那一坨不参加“运动件离地 25 mm”（它们固定在底座上、
  只跟着 J1 转，离地不变）；reach 一栏都是 false——**这一套哪个体都不参加“端点离 J1 轴”的
  距离检查**，金属臂只查手腕到 J1 轴 ≤ 490（41.1；55.2 第 12 条把说明里写错的“参加 490”改掉）。

55.2 第 12 条（2026-12-14）改的：
* 删掉 “J2_薄板” 那个体：它不参加任何检查（离地关着、reach 关着），说明里却写“参加 490”。
  J2 在 ±88° 以内，按 URDF 算 link2 的碰撞体最低约 105 mm，不需要单独豁免；
* J1 电机那一坨（URDF link1 的盒）挂到 **link1** 上，单独一个体（原来被当成让底座盒盖住了——
  那是 base 上的体，根本不跟着 J1 转）；
* `coverage()` 只拿**同一个 link 上**的体去比（原来跨 link 比，link3 的件会被 link1 的体“盖住”）；
* `--check` 另外按 URDF 的 collision 采样点算一遍：J2、J3 一片姿态里每个 collision 的最低点，
  和围栏体算出来的离地逐个姿态比——围栏体不许比 URDF 乐观（漏拦）；把 URDF 说够高的
  姿态判成离地不够（假拦）只报个数、不算不过（64.3 第 4 条）。FK 两边是同一个 RobotModel.fk_frames，**不算独立**（58.1 第 6 条：
  执行器的 FK 47.1 时和 PC 对过，这一条不挡，回报里别写“独立”）。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from arm import config as cfgmod  # noqa: E402
from arm.kinematics import RobotModel  # noqa: E402

# URDF 的 collision 里哪几件算“运动件”（要参加离地 25 mm），以及哪几件固定不动
GROUND_NO = {"base", "link1"}          # 底座盒、T1 大盘：固定/贴在底座上，不参加离地
OPT_TOL_MM = 0.5                        # 围栏体比 URDF 乐观多少以内算一致


def _u(v: float) -> float:
    return round(float(v), 3)


def _parse_links(urdf_path: Path) -> list[dict]:
    """读 URDF 每个 link 的 collision：{link, kind, origin_mm, size_mm, rpy}。"""
    import xml.etree.ElementTree as ET

    root = ET.parse(urdf_path).getroot()
    out: list[dict] = []
    for link in root.findall("link"):
        name = link.get("name")
        for col in link.findall("collision"):
            o = col.find("origin")
            xyz = [float(v) * 1000.0 for v in (o.get("xyz") or "0 0 0").split()] if o is not None else [0.0, 0.0, 0.0]
            rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()] if o is not None else [0.0, 0.0, 0.0]
            g = col.find("geometry")
            if g is None:
                continue
            cyl = g.find("cylinder")
            box = g.find("box")
            sph = g.find("sphere")
            if cyl is not None:
                out.append({"link": name, "kind": "cyl", "origin": xyz, "rpy": rpy,
                            "r": float(cyl.get("radius")) * 1000.0,
                            "len": float(cyl.get("length")) * 1000.0})
            elif box is not None:
                size = [float(v) * 1000.0 for v in (box.get("size") or "0 0 0").split()]
                out.append({"link": name, "kind": "box", "origin": xyz, "rpy": rpy,
                            "size": size})
            elif sph is not None:
                out.append({"link": name, "kind": "sph", "origin": xyz, "rpy": rpy,
                            "r": float(sph.get("radius")) * 1000.0})
    return out


def _rot(rpy, v):
    """按 URDF 的 rpy（固定轴 X-Y-Z）把向量转到 link 系。"""
    roll, pitch, yaw = [float(x) for x in rpy]
    p = [float(x) for x in v]

    def rx(a):
        c, s = math.cos(a), math.sin(a)
        return [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]]

    def ry(a):
        c, s = math.cos(a), math.sin(a)
        return [c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]]

    def rz(a):
        c, s = math.cos(a), math.sin(a)
        return [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]]

    p = rz(yaw)
    p = ry(pitch)
    return rx(roll)


# 名字（zh）+ 哪几件合成一个体；没写到的，按 link 自动起名
NAMES = {
    "base": "base_B0立柱F1盖环",
    "link1": None,          # T1 大盘：只有当 collision 是那个大圆柱时才起名
    "link2": "上臂",
    "link3": "前臂",
    "link4": "J5",
    "link5": "J6",
}


# 54.2 第 10 条：围栏体**保持粗粒度**（一个部件一个胶囊），但每个数都从 URDF 的
# collision 里取，不再手写。每条：(名字, link, URDF collision 的 origin, 轴, 长度,
# 半径来源, 参加离地, 说明)。origin 是 URDF local（mm），零位 FK 把它搬到 B 系。
# 半径来源："urdf" = 用 URDF 那个 cylinder 的半径；数字 = 固定值；
# "wrist" = wrist.motor_cylinder_r_mm（#86/#101 = 28.7，v1 以后 26.1）。
SPECS = [
    # 底座盒：URDF base 的 box 130 × 126 × 85.7，中心 z 42.85（零位就在 B 系）
    ("base_B0立柱F1盖环", "base", (0.0, 0.0, 42.85), "z", 85.7, 0.0, False,
     "URDF 底座盒（B0+立柱+F1+盖环）；固定不动，不参加离地检查（这一套只查手腕到 J1 轴 ≤490）"),
    # T1 大盘：URDF link1 的 cylinder r75 × 8，origin z = −51（54.2 第 10 条：原来符号反了）
    ("J1_T1大盘", "link1", (0.0, 0.0, -51.0), "z", 8.0, "urdf", False,
     "URDF link1 的 T1 大盘 Ø150 × 8，origin z = −51（原来写成 +51，54.2 第 10 条改）；"
     "跟着 J1 转、固定在底座上，不参加离地检查（这一套只查手腕到 J1 轴 ≤490）"),
    # 55.2 第 12 条：J1 电机盒 87×67×80 + 四块耳板挂到 link1 上（原来没有体，被当成让 base 的
    # 底座盒盖住——那个体不跟着 J1 转）。固定在 J1 轴上、离地不变：不参加离地检查。
    # PC 按 URDF 算它在 ≥ 94.6 mm。
    ("J1电机", "link1", (0.0, 0.0, 0.0), "z", 80.0, 54.8, False,
     "URDF link1 的 J1 电机盒 87×67×80 + 耳板，用沿轴 r = 半对角线 54.8、长 80 的胶囊包住；"
     "固定在 J1 轴上、离地不变（PC 按 URDF 算 ≥ 94.6 mm），不参加离地检查"),
    # J2 那一坨（J2 电机盒 87×67×80 + 前后墙 W/W2 + 马鞍板 + B板 + R2脚板 + H轮毂）：
    # 54.2 第 10 条核对时发现它们是一整块（零位 local z ≈ −42…+78、y ≈ −60…+56），
    # 一个沿 z、长 120、中心 z = 0、r = 60 的胶囊才能全包住；半径按最远那个件的半对角线取。
    # 零位离地 = 141.6 − 0 − 60 = 81.6（比按 87×67 算的 58.1 更保守，也更接近实物）
    ("J2电机", "link2", (0.0, 0.0, 0.0), "z", 80.0, 43.5, True,
     "URDF link2 的 J2 电机盒 + 前后墙 + 马鞍板 + B板 + 脚板 + 轮毂整块（零位 local "
     "z −42…+78，中心在 J2 轴上）用沿轴 r = 半对角线 43.5、长 80 的胶囊包住；"
     "零位离地 58.1"),
    # （55.2 第 12 条：这里原来还有一个 “J2_薄板” 体，不参加任何检查，已删。J2 的前后墙、
    #   马鞍板、B板是 8–16 mm 厚的板，粗胶囊按设计不盖它们；J2 在 ±88° 以内按 URDF 算
    #   link2 的碰撞体最低约 105 mm。）
    # 上臂铝管：URDF link2 cylinder r17.5 × 53.1，origin z 118.55
    ("上臂铝管", "link2", (0.0, 0.0, 118.55), "z", 53.1, "urdf", True, ""),
    # J3 电机座（link2 上那一侧的 F3/R3/D3 板 + link3 上的 NE30 圆柱）：
    # 54.2 第 10 条核对时发现 link2 里还有一块 y 60.5 的板（R3）没被任何体盖住，
    # 它和 J3 电机是同一坨，所以这里用沿 y、覆盖 y −33…+61、中心 y = 14、r 30 的胶囊。
    ("J3_NE30", "link2", (0.0, 14.0, 206.6), "y", 94.0, 30.0, True,
     "URDF link2 的 J3 电机座（F3/R3/D3 板，y −33…+61）+ link3 的 NE30 圆柱，"
     "用一个沿 y、中心 y 14、长 94、r 30 的胶囊包住（54.2 第 10 条补上 R3 板）"),
    # 前臂铝管：URDF link3 cylinder r17.5 × 100，origin z 86.5
    ("前臂铝管", "link3", (0.0, 0.0, 86.5), "z", 100.0, "urdf", True, ""),
    # J4 电机（装在 link3 上）：URDF link3 cylinder r26 × 64.8，origin (0, −8.9, 173)
    ("J4_NE30", "link3", (0.0, -8.9, 173.0), "y", 64.8, "urdf", True,
     "URDF link3 的 NE30 圆柱，origin (0, −8.9, 173)（54.2 第 10 条补上 y 偏置）"),
    # J5 电机（装在 link4 上）：URDF link4 cylinder，origin (0, 79.2, −8.9)
    # 54.2 第 10 条：原来中心漏了 y 79.2，真的 J5 电机没被任何体盖住
    ("J5_NE30", "link4", (0.0, 79.2, -8.9), "z", 64.8, "wrist", True,
     "URDF link4 的 NE30 圆柱，origin (0, 79.2, −8.9)（54.2 第 10 条补上 y 79.2）；"
     "半径取 wrist.motor_cylinder_r_mm（#86/#101 = 28.7）"),
    # J6 电机（装在 link5 上）：URDF link5 cylinder，origin (0, −8.9, 79.2)、rpy 滚 90°，
    # 所以轴沿 y（54.2 第 10 条核对过）
    ("J6_NE30", "link5", (0.0, -8.9, 79.2), "y", 64.8, "wrist", True,
     "URDF link5 的 NE30 圆柱，origin (0, −8.9, 79.2)、rpy 翻滚 90° 所以轴沿 y；"
     "半径同 J5_NE30"),
    # 58.1 第 6 条：link5 上 y = 26.5 那一串板（两块 56×6×9.5 的横板 z 56…107、中间两块
    # 9.5×6×37 的竖板，#86/#101 手腕支架的一部分）。原来没有体：J5 = ±90 时它是全臂最低的件，
    # --check 报“围栏体比 URDF 乐观 10.9 mm / URDF < 25 而围栏体 ≥ 25”。四块板合起来是
    # x ±28、y ±3、z 51.25…107.25 的框：胶囊沿 x（最宽方向）放，r = √(3² + 27.75²) ≈ 27.9 取 28.2
    # 包住 8 个角；J5 转 90° 以后竖直方向是 z，胶囊只比板子多 28.2 − 27.75 ≈ 0.5 mm
    # （沿 z 放的话端帽要多伸 24 mm，J5 = ±90 的姿态会多出一片假拦）。
    ("手腕支架_y26", "link5", (0.0, 26.5, 81.5), "x", 55.4, 28.2, True,
     "URDF link5 上 y = 26.5 的四块板（56×6×9.5 ×2、9.5×6×37 ×2，#86/#101 手腕支架），"
     "用一个沿 x、长 55.4、r = 28.2 的胶囊包住；58.1 第 6 条补上"),
]


def build(bodies_now: list | None = None) -> list[dict]:
    """按 SPECS 和 URDF 的零位 FK 算出围栏体（B 系绝对坐标的胶囊）。"""
    raw = cfgmod.load_joints()
    wrist = (raw.get("wrist") or {}).get("motor_cylinder_r_mm") or {}
    by_link = {}
    for k, v in wrist.items():
        try:
            by_link[str(k)] = float(v)
        except (TypeError, ValueError):
            continue
    cols = _parse_links(Path(cfgmod.URDF))
    out = []
    for name, link, origin, axis, length, rsrc, ground, note in SPECS:
        # 54.2 第 10 条：Fence 把 p0/p1 当 **link 局部坐标**用（frames[link] @ p0），
        # 所以这里给的就是 URDF collision 的 link 局部原点，**不加** FK 的 link 原点
        # （加了会把 J5/J6 那几件整体再挪一个臂长，离地检查变成 -469 mm）。
        cx = [float(origin[k]) for k in range(3)]
        half = float(length) / 2.0
        vec = {"x": (half, 0.0, 0.0), "y": (0.0, half, 0.0), "z": (0.0, 0.0, half)}[axis]
        p0 = [cx[k] - vec[k] for k in range(3)]
        p1 = [cx[k] + vec[k] for k in range(3)]
        if rsrc == "urdf":
            # 找同一 link 里 origin 对得上的那个 cylinder，用它的半径
            best, bestd = None, 1e9
            for c in cols:
                if c["link"] != link or c["kind"] != "cyl":
                    continue
                d = math.dist(c["origin"], origin)
                if d < bestd:
                    best, bestd = c, d
            radius = float(best["r"]) if best is not None else 26.0
        elif rsrc == "wrist":
            radius = float(by_link.get(link, 26.1))
        else:
            radius = float(rsrc)
        row = {"name": name, "link": link,
               "p0": [_u(v) for v in p0], "p1": [_u(v) for v in p1],
               "r": _u(radius), "ground": bool(ground), "reach": False,
               "_source": ("gluon_2l6_metal.urdf（855b07ab）× 零位 FK；"
                           "tools/fence_bodies_from_urdf.py 生成")}
        if note:
            row["note"] = note
        out.append(row)
    return out


PARENT = {"link2": "link1", "link3": "link2", "link4": "link3", "link5": "link4"}
JOINT_AXIS = {"link2": [0.0, 1.0, 0.0], "link3": [0.0, 1.0, 0.0],
              "link4": [0.0, 1.0, 0.0], "link5": [0.0, 1.0, 0.0]}


def _coaxial_with_joint(c: dict) -> bool:
    """collision 是不是一根和本 link 关节轴同轴的圆柱（中心在轴上、轴向沿轴）。"""
    if c["kind"] != "cyl" or c["link"] not in JOINT_AXIS:
        return False
    ax = JOINT_AXIS[c["link"]]
    o = [float(v) for v in c["origin"]]
    if abs(o[0]) > 0.5 or abs(o[2]) > 0.5:
        return False
    d = _rot(c["rpy"], [0.0, 0.0, 1.0])
    return abs(abs(sum(d[i] * ax[i] for i in range(3))) - 1.0) < 1e-6


def coverage(bodies: list[dict]) -> list[dict]:
    """54.2 第 10 条：拿 URDF 的 collision 逐件比，看每个体有没有被围栏体盖住。

    零位把每个 collision 的轴线段算到 B 系，围栏体只要有一个胶囊能把它的两端
    都包住（端点距离 ≤ 该体的半径 + 0.5 mm）就算盖住。
    """
    robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
    frames = robot.fk_frames([0.0] * 6)
    inv = {k: np.linalg.inv(v) for k, v in frames.items()}

    def _into(target: str, src: str, p):
        """58.1 第 6 条：src link 局部的点换到 target link 的局部坐标
        （原来直接拿 link3 局部的点去比 link2 的胶囊，没加 J3 原点 z 206.6）。"""
        T = inv[target] @ frames[src]
        return [float(sum(T[i][k] * p[k] for k in range(3)) + T[i][3]) for i in range(3)]

    rows = []
    for c in _parse_links(Path(cfgmod.URDF)):
        link = c["link"]
        if link not in frames:
            continue
        # link 局部（和 SPECS 同一个口径）
        cx = [c["origin"][k] for k in range(3)]
        if c["kind"] == "cyl":
            axis = _rot(c["rpy"], [0.0, 0.0, 1.0])
            half = c["len"] / 2.0
            ends = [[cx[k] - axis[k] * half for k in range(3)],
                    [cx[k] + axis[k] * half for k in range(3)]]
            rad = c["r"]
        elif c["kind"] == "box":
            size = c["size"]
            ends = [cx, cx]
            rad = max(size) / 2.0
        else:
            ends = [cx, cx]
            rad = c["r"]
        best = None
        for b in bodies:
            # 55.2 第 12 条：只拿同一个 link 上的体比（p 是 link 局部坐标，跨 link 比没有意义）。
            # 唯一的例外：collision 和“这个 link 自己那根关节轴”同轴的回转体（J3 电机圆柱这种，
            # 转多少度位置都不变），可以由**上一级 link** 上的体盖住。
            bl = str(b.get("link"))
            if bl != link:
                if not (bl == PARENT.get(link) and _coaxial_with_joint(c)):
                    continue
            ok = True
            for p in ends:
                if bl != link:
                    p = _into(bl, link, p)        # 同轴例外：换到上一级 link 的坐标再比
                # 点到线段距离
                a0, a1 = b["p0"], b["p1"]
                v = [a1[i] - a0[i] for i in range(3)]
                w = [p[i] - a0[i] for i in range(3)]
                vv = sum(x * x for x in v)
                t = 0.0 if vv < 1e-12 else max(0.0, min(1.0, sum(w[i] * v[i] for i in range(3)) / vv))
                proj = [a0[i] + t * v[i] for i in range(3)]
                d = math.dist(p, proj)
                if d > float(b["r"]) + 0.5:
                    ok = False
                    break
            if ok:
                best = b["name"]
                break
        # 54.2 第 10 条：判"盖住"只对**大件**（电机圆柱、铝管、大盘）要求，薄板/耳板不单独
        # 建模（粗胶囊本来就不盖它们）。大件 = cylinder 且半径 ≥ 20 或长度 ≥ 50；
        # 盒子只有当最长边 ≥ 60 才算大件（J2 电机盒那种）。小件只报出来、不算失败。
        if c["kind"] == "cyl":
            # 55.2 第 12 条：厚度 < 20 的圆盘（法兰、轮毂）算小件；大盘（r ≥ 40）仍算大件
            major = ((rad >= 20.0 and c["len"] >= 20.0) or (c["len"] >= 50.0)
                     or rad >= 40.0)
        elif c["kind"] == "box":
            # 54.2 第 10 条：薄板（有一边 < 20 mm）算小件，不要求被粗胶囊盖住
            major = min(c["size"]) >= 20.0
        else:
            major = rad >= 20.0
        rows.append({"link": link, "kind": c["kind"],
                     "center": [_u(v) for v in cx], "r": _u(rad),
                     "major": bool(major),
                     "covered_by": best})
    return rows


def _collision_points(c: dict) -> list[list[float]]:
    """一个 collision 上的采样点（link 局部）：盒取 8 个角；圆柱取两端各 8 个沿边上的点。"""
    cx = [float(c["origin"][k]) for k in range(3)]
    if c["kind"] == "box":
        sx, sy, sz = (float(v) for v in c["size"])
        R = _mat3(c["rpy"])
        out = []
        for dx in (-0.5, 0.5):
            for dy in (-0.5, 0.5):
                for dz in (-0.5, 0.5):
                    v = [dx * sx, dy * sy, dz * sz]
                    out.append([cx[k] + sum(R[k][j] * v[j] for j in range(3)) for k in range(3)])
        return out
    axis = _rot(c["rpy"], [0.0, 0.0, 1.0])
    half = float(c["len"]) / 2.0
    # 和轴垂直的两个方向
    a0 = [1.0, 0.0, 0.0] if abs(axis[0]) < 0.9 else [0.0, 1.0, 0.0]
    u = _cross(axis, a0)
    w = _cross(axis, u)
    out = []
    for end in (-1.0, 1.0):
        for k in range(8):
            ang = 2.0 * math.pi * k / 8.0
            out.append([cx[i] + axis[i] * half * end
                        + float(c["r"]) * (u[i] * math.cos(ang) + w[i] * math.sin(ang))
                        for i in range(3)])
    return out


def _mat3(rpy) -> list[list[float]]:
    r, p, y = (float(v) for v in rpy)
    return [
        [math.cos(y) * math.cos(p), math.cos(y) * math.sin(p) * math.sin(r) - math.sin(y) * math.cos(r),
         math.cos(y) * math.sin(p) * math.cos(r) + math.sin(y) * math.sin(r)],
        [math.sin(y) * math.cos(p), math.sin(y) * math.sin(p) * math.sin(r) + math.cos(y) * math.cos(r),
         math.sin(y) * math.sin(p) * math.cos(r) - math.cos(y) * math.sin(r)],
        [-math.sin(p), math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)],
    ]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def ground_sweep(bodies: list[dict], ground_mm: float = 25.0) -> dict:
    """55.2 第 12 条：用 URDF 的 FK 独立算一遍离地，和围栏体逐姿态比。

    姿态：J1 = 0、J4–J6 = 0，J2 ∈ −88…88、J3 ∈ −125…125（各 8° 一格）。
    URDF 口径：运动件（link2…link5）每个 collision 采样点的最低 z；
    围栏体口径：Fence.check() 给的 min_ground。
    过不了的（64.3 第 4 条，PC 12-19 定）：围栏体比 URDF **乐观** > OPT_TOL_MM（漏拦；58.1 第 6 条起
    判据和说明一致，其中“URDF < 25 而围栏体 ≥ 25”单独列出来）。
    URDF 说离地够 25 mm、围栏体却判 < 25 mm（假拦）**照实报个数，不算不过**——那是胶囊代替圆柱
    本来就有的保守（J5 = ±90 时沿 y 的胶囊端帽比真实端面多伸一个半径），不会漏放行。
    注意：这里的 FK 和围栏用的是同一个 RobotModel.fk_frames，不算独立（执行器的 FK 47.1 时
    和 PC 对过）；“独立”的只是 collision 的采样点这一路口径。
    """
    from arm.fence import Fence
    robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
    fence = Fence(robot, bodies=bodies)
    cols = [c for c in _parse_links(Path(cfgmod.URDF)) if c["link"] not in GROUND_NO]
    pts = [(c["link"], c["kind"], c["origin"], _collision_points(c)) for c in cols]
    rows = []
    # 58.1 第 6 条：原来只扫 J4–J6 = 0；加 J5 = ±90 两组（手腕件翻下来的时候）
    poses = [[0.0, float(j2), float(j3), 0.0, float(j5), 0.0]
             for j5 in (0.0, 90.0, -90.0)
             for j2 in range(-88, 89, 8) for j3 in range(-125, 126, 8)]
    worst_opt = None     # 围栏体最乐观（离 URDF 最近）的一次
    most_cons = None     # 围栏体最保守的一次
    false_block = []
    for q in poses:
        fr = robot.fk_frames(q)
        z_urdf = 1e9
        low = ""
        for link, kind, origin, pps in pts:
            T = fr[link]
            for p in pps:
                z = float(sum(T[2][k] * p[k] for k in range(3)) + T[2][3])
                if z < z_urdf:
                    z_urdf, low = z, f"{link}/{kind}@{[round(v, 1) for v in origin]}"
        f_min = float(fence.check(q, "flange", 0.0, False, None).min_ground_mm)
        rows.append({"q5": q[4], "q2": q[1], "q3": q[2], "urdf_min_z": round(z_urdf, 1),
                     "fence_min_ground": round(f_min, 1), "lowest": low})
        gap = z_urdf - f_min
        if worst_opt is None or gap < worst_opt["gap"]:
            worst_opt = {"q2": q[1], "q3": q[2], "gap": round(gap, 2), "lowest": low,
                         "urdf": round(z_urdf, 1), "fence": round(f_min, 1)}
        if most_cons is None or gap < most_cons["gap"]:
            most_cons = {"q2": q[1], "q3": q[2], "gap": round(gap, 2)}
        if z_urdf >= ground_mm and f_min < ground_mm:
            false_block.append((q[1], q[2], round(z_urdf, 1), round(f_min, 1)))
    # 58.1 第 6 条：说明里写的是“围栏体比 URDF 乐观 > 0.5 mm 算不过”，判据照说明
    # （原来只判跨没跨过 25 mm 这一条）。
    optimistic = [r for r in rows if r["fence_min_ground"] - r["urdf_min_z"] > OPT_TOL_MM]
    lowest = min(rows, key=lambda r: r["urdf_min_z"])
    return {"n_poses": len(rows), "rows": rows,
            "urdf_lowest": lowest,
            "most_conservative": max(rows, key=lambda r: r["urdf_min_z"] - r["fence_min_ground"]),
            "worst_optimistic": worst_opt,
            "false_block": false_block, "optimistic": optimistic}


def _same(a: list[dict], b: list[dict]) -> bool:
    def key(r):
        return (r.get("name"), r.get("link"),
                tuple(round(float(v), 2) for v in r["p0"]),
                tuple(round(float(v), 2) for v in r["p1"]),
                round(float(r.get("r") or 0.0), 2),
                bool(r.get("ground")))
    return [key(r) for r in a] == [key(r) for r in b]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="52.5 第 3 条 / 54.2 第 10 条：从 URDF 生成金属臂的围栏体")
    ap.add_argument("--apply", action="store_true", help="写进当前配置的 joints.json")
    ap.add_argument("--check", action="store_true", help="只核对（退出码 1 = 对不上）")
    ap.add_argument("--out", default="", help="写进这个文件（不给就写当前配置；自检用）")
    args = ap.parse_args(argv)
    if cfgmod.machine() != "metal":
        print(f"这一项是金属臂的（52.5 第 3 条）；当前 ARM_CONFIG={cfgmod.machine()}，不动它")
        return 0
    now = build()
    raw = cfgmod.load_joints()
    cur = raw.get("fence_bodies") or []
    cov = coverage(now)
    for r in now:
        print(f"  {r['name']:<18s} {r['link']:<6s} p0={r['p0']} p1={r['p1']} r={r['r']} "
              f"ground={r['ground']}")
    missed = [c for c in cov if c["major"] and not c["covered_by"]]
    minor = [c for c in cov if not c["major"] and not c["covered_by"]]
    print(f"URDF 的 {len(cov)} 个 collision：大件 {sum(1 for c in cov if c['major'])} 个，"
          f"没被围栏体盖住的大件："
          + ("无" if not missed else str([(c['link'], c['center'], c['r']) for c in missed])))
    if minor:
        print(f"（薄板/耳板 {len(minor)} 个没单独建模——围栏体是粗胶囊，按设计不盖它们）")
    for c in cov:
        if c["major"]:
            print(f"  {c['link']:<6s} {c['kind']:<3s} center={c['center']} r={c['r']} "
                  f"→ {c['covered_by'] or '（没盖住！）'}")
    same = _same(cur, now) and not missed
    print(f"配置里的 fence_bodies {'和算出来的一致' if _same(cur, now) else '和算出来的不一样'}"
          + ("" if not missed else "；而且有 collision 没被盖住"))
    # 55.2 第 12 条 / 58.1 第 6 条：另外按 URDF collision 采样点算一遍离地，和围栏体比（FK 不独立）
    gs = ground_sweep(now)
    opt = gs["worst_optimistic"]
    print(f"离地（按 URDF 的 collision 采样点算，{gs['n_poses']} 个姿态，J2 −88…88 / J3 −125…125，"
          "J5 = 0 / +90 / −90）：")
    print(f"  URDF 运动件最低点 {gs['urdf_lowest']['urdf_min_z']} mm（J2 {gs['urdf_lowest']['q2']:+.0f}°、"
          f"J3 {gs['urdf_lowest']['q3']:+.0f}°、J5 {gs['urdf_lowest']['q5']:+.0f}°，{gs['urdf_lowest']['lowest']}）")
    mc = gs["most_conservative"]
    print(f"  围栏体最保守的一次：J2 {mc['q2']:+.0f}°、J3 {mc['q3']:+.0f}°，URDF {mc['urdf_min_z']} / "
          f"围栏体 {mc['fence_min_ground']}（差 {mc['urdf_min_z'] - mc['fence_min_ground']:.1f}）")
    print(f"  围栏体最乐观的一次：J2 {opt['q2']:+.0f}°、J3 {opt['q3']:+.0f}°，URDF 最低 {opt['urdf']} / "
          f"围栏体 {opt['fence']}（{opt['lowest']}）：围栏体高 {-opt['gap']:+.2f} mm")
    if gs["false_block"]:
        print(f"  假拦 {len(gs['false_block'])} 个姿态（URDF 说离地 ≥ 25、围栏体判 < 25；保守，照实报、不算不过）："
              + str([(f"J2 {a:+.0f}", f"J3 {b:+.0f}", c, d) for a, b, c, d in gs["false_block"][:8]]))
    else:
        print("  假拦：没有")
    # 漏拦 = URDF 说有件离地 < 25 mm、围栏体却判 ≥ 25 mm；假拦 = 反过来。
    # 两者之间只是保守的程度（围栏体是粗胶囊，薄板/耳板没建模），照实报，不算不过。
    missed_ground = [r for r in gs["rows"]
                     if r["urdf_min_z"] < 25.0 and r["fence_min_ground"] >= 25.0]
    optimistic = gs["optimistic"]
    if optimistic:
        o = max(optimistic, key=lambda r: r["fence_min_ground"] - r["urdf_min_z"])
        print(f"  乐观（围栏体比 URDF 高 > {OPT_TOL_MM} mm）：{len(optimistic)} 个姿态，最大 "
              f"{o['fence_min_ground'] - o['urdf_min_z']:+.2f} mm（J2 {o['q2']:+.0f}°、J3 {o['q3']:+.0f}°、"
              f"J5 {o['q5']:+.0f}°，{o['lowest']}）")
    # 64.3 第 4 条：假拦只报个数，不算不过；漏拦、乐观 > OPT_TOL_MM 才算不过
    ground_ok = not missed_ground and not optimistic
    if missed_ground:
        print("  漏拦（URDF < 25、围栏体判 ≥ 25）："
              + str([(r['q2'], r['q3'], r['urdf_min_z'], r['fence_min_ground']) for r in missed_ground[:8]]))
    else:
        print("  漏拦：没有")
    if not ground_ok:
        print("  离地比对不过")
    same = same and ground_ok
    if args.check:
        return 0 if same else 1
    if args.apply:
        raw["fence_bodies"] = now
        raw["fence_bodies_note"] = (
            "52.5 第 3 条 + 54.2 第 10 条：不再手填，改成从金属臂 URDF（855b07ab）的每个 collision "
            "按零位 FK 算出来（tools/fence_bodies_from_urdf.py 生成），一个 collision 一个胶囊；"
            "link4、link5 的电机圆柱半径 = wrist.motor_cylinder_r_mm（现在 28.7；v1 装上以后改回 "
            "26.1 再重跑 --apply）。底座盒、T1 大盘不参加“运动件离地 25 mm”；"
            "这一套不参加旧臂那套“每个端点离 J1 轴 ≤480”（41.1：只查手腕 ≤490）。"
            "--check 拿 URDF 的 collision 逐件比，不再拿自己的表比（FK 和围栏是同一个，不算独立）。")
        path = (Path(args.out) if args.out else cfgmod.CONFIG_DIR / "joints.json")
        cfgmod.guard_write(path)
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        tmp.replace(path)
        print(f"已写进 {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
