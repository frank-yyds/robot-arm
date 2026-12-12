#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""52.5 第 3 条：金属臂的围栏体（``fence_bodies``）从 URDF 和关节表算出来，不手填。

    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py            # 打印，不写
    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py --apply    # 写进 config/metal/joints.json
    ARM_CONFIG=metal python3 tools/fence_bodies_from_urdf.py --check    # 只核对（对不上退出码 1）

口径：
* 每个体的零位坐标 = URDF 里同一个 collision 的原点/尺寸（零位各 link 和 B 系平行）；
* link4、link5 的电机圆柱半径用 ``wrist.motor_cylinder_r_mm``（现在 #86/#101 = 28.7；
  支架 v1 装上以后改回 26.1，重跑 --apply）；
* 坐标系：p0/p1 是**零位时 B 系的绝对坐标**（和旧臂那份围栏体同一个约定；Fence 直接当
  link 局部坐标用）；
* 零位时 J2 电机盒（87 × 67 × 80，中心在 J2 轴上）最低点在 141.6 − 40 = 101.6，用沿轴
  r = 半对角线 43.5 的胶囊包住（离地 58.1）；不参加旧臂那条 z=140 的线；
* 底座盒（贴着木板）不参加“运动件离地 25 mm”；reach 一栏都是 false（金属臂只查手腕 ≤490）；
* 用 ``BRepBndLib``/URDF 的数，不拿模型量（待办第零节“包围盒一律用精确算法”这里用不上，
  因为数是 PC 给的 URDF）。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from arm import config as cfgmod  # noqa: E402

# (名字, link, URDF 注释里的件, 量, 零位中心, 轴/尺寸, 半径, 参加离地, 说明)
# 量 = ("cyl", 轴, 长) 或 ("box", 尺寸)
SPECS = [
    ("base_B0立柱F1盖环", "base", ("box", (130.0, 126.0, 85.7)), (0.0, 0.0, 42.85), 0.0, False,
     "URDF 底座盒（B0+立柱+F1+盖环）；固定不动，不参加离地检查，参加 490 距离"),
    ("J1_T1大盘", "link1", ("cyl", "z", 8.0), (0.0, 0.0, 51.0), 75.0, False,
     "T1 大盘 Ø150 × 8，跟着 J1 转、固定在底座上（离地恒 141.6 − 51 − 4 = 86.6）；"
     "和底座一样不参加离地检查（平放时这一片本来就在底座附近）"),
    # 52.5 第 3 条：J2 电机在 URDF 里是个 87 × 67 × 80 的盒子，中心正好在 J2 轴上；
    # 照盒子算，零位离地 141.6 − 40 = 101.6。围栏那一套是胶囊，这里用“沿 J2 轴、
    # r = 半对角线 43.5”包住这个盒子（比盒子略保守，离地 58.1）。
    ("J2电机", "link2", ("cyl", "z", 80.0), (0.0, 0.0, 0.0), 43.5, True,
     "URDF link2 的 J2 电机盒（87 × 67 × 80，中心在 J2 轴上）用沿轴 r = 半对角线 43.5 的"
     "胶囊包住，零位离地 58.1"),
    ("上臂铝管", "link2", ("cyl", "z", 53.1), (0.0, 0.0, 118.55), 17.5, True, ""),
    ("J3_NE30", "link2", ("cyl", "y", 66.7), (0.0, 0.0, 206.6), 26.0, True, ""),
    ("前臂铝管", "link3", ("cyl", "z", 100.0), (0.0, 0.0, 86.5), 17.5, True, ""),
    ("J4_NE30", "link3", ("cyl", "y", 64.8), (0.0, 0.0, 173.0), 26.0, True, ""),
    ("J5_NE30", "link4", ("cyl", "z", 64.8), (0.0, 0.0, -8.9), None, True,
     "半径取 wrist.motor_cylinder_r_mm（#86/#101 = 28.7；v1 装上以后 26.1）"),
    # URDF link5 的 J6 电机圆柱：零位沿 y、中心 (0, 79.2, 592.3)，胶囊从 J5∩J6 往外
    ("J6_NE30", "link5", ("cyl", "y", 64.8), (0.0, -8.9, 79.2), None, True,
     "半径同 J5_NE30；零位时沿 y、z = 600.4，长 64.8（URDF）"),
]


def _axis_vec(axis: str, length: float):
    half = length / 2.0
    return {"x": (half, 0.0, 0.0), "y": (0.0, half, 0.0), "z": (0.0, 0.0, half)}[axis]


def build(bodies_now: list | None = None) -> list[dict]:
    """按 SPECS 和配置里的 wrist.motor_cylinder_r_mm 算出 fence_bodies。"""
    raw = cfgmod.load_joints()
    wrist = (raw.get("wrist") or {}).get("motor_cylinder_r_mm") or {}
    by_link = {}
    for k, v in wrist.items():
        try:
            by_link[str(k)] = float(v)
        except (TypeError, ValueError):
            continue
    out = []
    for name, link, shape, center, r, ground, note in SPECS:
        cx, cy, cz = [float(x) for x in center]
        if shape[0] == "cyl":
            axis, length = shape[1], float(shape[2])
            half = _axis_vec(axis, length)
            p0 = [cx - half[0], cy - half[1], cz - half[2]]
            p1 = [cx + half[0], cy + half[1], cz + half[2]]
            radius = r if r is not None else by_link.get(link, 26.1)
        else:
            sx, sy, sz = [float(x) for x in shape[1]]
            p0 = [cx - sx / 2.0, cy - sy / 2.0, cz - sz / 2.0]
            p1 = [cx + sx / 2.0, cy + sy / 2.0, cz + sz / 2.0]
            radius = 0.0
        row = {"name": name, "link": link,
               "p0": [round(v, 3) for v in p0], "p1": [round(v, 3) for v in p1],
               "r": round(float(radius), 3), "ground": bool(ground), "reach": False,
               "_source": "gluon_2l6_metal.urdf（855b07ab）× 关节表；tools/fence_bodies_from_urdf.py 生成"}
        if note:
            row["note"] = note
        out.append(row)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="52.5 第 3 条：从 URDF 生成金属臂的围栏体")
    ap.add_argument("--apply", action="store_true", help="写进当前配置的 joints.json")
    ap.add_argument("--check", action="store_true", help="只核对（退出码 1 = 对不上）")
    # 52.6 第 1 条：自检 / 别的工具要“算出来的”那一份，但不许碰真实配置
    ap.add_argument("--out", default="", help="写进这个文件（不给就写当前配置；自检用）")
    args = ap.parse_args(argv)
    if cfgmod.machine() != "metal":
        print(f"这一项是金属臂的（52.5 第 3 条）；当前 ARM_CONFIG={cfgmod.machine()}，不动它")
        return 0
    now = build()
    raw = cfgmod.load_joints()
    cur = raw.get("fence_bodies") or []
    key = lambda r: (r.get("name"), r.get("link"), [round(float(v), 3) for v in r["p0"]],
                     [round(float(v), 3) for v in r["p1"]], round(float(r.get("r") or 0), 3))
    same = [key(r) for r in cur] == [key(r) for r in now]
    for r in now:
        print(f"  {r['name']:<18s} {r['link']:<6s} p0={r['p0']} p1={r['p1']} r={r['r']} "
              f"ground={r['ground']}")
    print(f"配置里的 fence_bodies {'和算出来的一致' if same else '和算出来的不一样'}")
    if args.check:
        return 0 if same else 1
    if args.apply:
        raw["fence_bodies"] = now
        raw["fence_bodies_note"] = (
            "52.5 第 3 条：不再手填名义版的数，改成从金属臂 URDF（855b07ab）和关节表算出来"
            "（tools/fence_bodies_from_urdf.py 生成）。link4、link5 的电机圆柱半径 = "
            "wrist.motor_cylinder_r_mm（现在 28.7；v1 装上以后改回 26.1 再重跑 --apply）。"
            "底座盒、T1 大盘不参加“运动件离地 25 mm”，但参加 490 水平距离；"
            "这一套不参加旧臂那套“每个端点离 J1 轴 ≤480”的检查（41.1：只查手腕 ≤490）。")
        path = (Path(args.out) if args.out else cfgmod.CONFIG_DIR / "joints.json")
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        tmp.replace(path)
        print(f"已写进 {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
