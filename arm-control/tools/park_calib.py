#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""47.3 第 5 条：用臂重新标定搁架位置（零扭矩模式下读的手放读数 + 尺子量的两头长度）。

公式照 Mac_agent待办 47.3 第 5 条 c（实测版几何 J2 轴高 141.6、J2→J3 206.6、J3→J4 173）：

    接住高度 h（J3 轴高） = 141.6 + 206.6 × cos(q2)
    平底高               = h − 17.5
    顶面高               = h + 12.5
    r3（J3 离 J1 轴水平距离） = 206.6 × sin(q2)
    搁架沿前臂的范围：s1 = 36.5 + H3 那头，s2 = 136.5 − H4 那头
    B 系外形：沿中线 r3 + s1 … r3 + s2，横向 ±45，z 0 … 顶面高；中线方向 = q1

判据（47.3 第 5 条 d，PC 的预计只在括号里用来对照）：
    q2 + q3 = 90 ± 3；q1 = −90 ± 3；h 和 156.0 差 ≤ 6，且 h − 151.9 ≥ 2.5；
    H3 那头 40.4 ± 5、H4 那头 19.6 ± 5，两数之和 60 ± 2。

两种用法：
    1) 在 calib47 自检 / 别的脚本里：from park_calib import compute_park
    2) 命令行：读网页“标定搁架”记下的读数文件（JSON），打印结果，--apply 才写进配置
         python3 tools/park_calib.py --readings 回报/搁架读数.json [--apply]
       读数文件格式：{"q": [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0], "h3_mm": 40.4, "h4_mm": 19.6}
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

# 47.3 第 5 条 c 的常数（实测版 47.0）
J2_AXIS_Z = 141.6      # 底板 → J2 轴
A2_A3 = 206.6          # J2 → J3
S1_BASE = 36.5         # 前臂管长 100 的中心到 J3 那侧端面的距离
S2_BASE = 136.5        # J3 轴 → 管另一端面（36.5 + 100）
HALF_WIDTH = 45.0
SHELF_WIDTH = 90.0     # 横向（B 系 x 向）外形，搁架 v5：x −45…45
SHELF_DEPTH = 40.0     # 沿管方向外形，搁架 v5：y −323…−283
FLOOR_DROP = 17.5      # 接住高度 → 平底（EVA 面）
TOP_RISE = 12.5        # 接住高度 → 搁架顶面
# 判据（47.3 第 5 条 d）
Q2Q3_TOL = 3.0
Q1_TARGET, Q1_TOL = -90.0, 3.0
H_NOMINAL, H_TOL = 156.0, 6.0
MIN_ABOVE_LIMIT = 2.5
DESCENT_MIN_Z = 151.9
H3_NOMINAL, H4_NOMINAL, END_TOL = 40.4, 19.6, 5.0
SUM_NOMINAL, SUM_TOL = 60.0, 2.0

# park.json 里和 B 系一致的方向：搁架在 −y 侧（park_side = −1）
PARK_SIDE = -1


def _rot(q1_deg: float) -> float:
    """搁架在世界（B 系）里绕 z 转的角度。

    52.2 第 7 条：原来 x 中心恒为 0、rotate_deg 恒 0，q1 = −93° 时差约 16 mm。
    现在中线方向 = (cos q1, sin q1)，即整块搁架绕中心转 q1 + 90°（q1 = −90 时转角 0，
    沿 −y 摆，和搁架 v5 实际贴的位置一致）。
    """
    return float(q1_deg) + 90.0


def compute_park(q, h3_mm: float, h4_mm: float) -> dict:
    """按 47.3 第 5 条 c 算接住高度和搁架外形（含转角），并按 d 判。"""
    q = [float(x) for x in q]
    q1, q2, q3 = q[0], q[1], q[2]
    # 实测版：前臂水平时 J4 轴 = J3 轴 = 管轴，所以接住高度就是 J3 轴高
    seat = J2_AXIS_Z + A2_A3 * math.cos(math.radians(q2))
    floor = seat - FLOOR_DROP
    top = seat + TOP_RISE
    r3 = A2_A3 * math.sin(math.radians(q2))
    s1 = S1_BASE + float(h3_mm)
    s2 = S2_BASE - float(h4_mm)
    along_near = r3 + s1
    along_far = r3 + s2
    # 中线方向 = q1：沿 (cos q1, sin q1)。中线上 r3 + (s1+s2)/2 处就是搁架中心。
    c, sn = math.cos(math.radians(q1)), math.sin(math.radians(q1))
    r_c = r3 + (s1 + s2) / 2.0
    center = [r_c * c, r_c * sn]
    rotate = _rot(q1)
    th = math.radians(rotate)
    closed = [math.cos(th), -math.sin(th)]      # 旧臂 v3 那种闭式：转角 = rotate_deg
    dirv = [math.cos(th), math.sin(th)]         # 方向：中线一角
    end_faces = {}
    for lab, r in (("近端", along_near), ("远端", along_far)):
        p = [r * c, r * sn]
        end_faces[lab] = {
            "r_mm": round(r, 3),
            "y_closed_form_mm": round(p[1] * closed[0] - p[0] * closed[1], 3),
            "y_direction_mm": round(p[0] * dirv[1] - p[1] * dirv[0], 3),
        }
    y_near_cf = end_faces["近端"]["y_closed_form_mm"]
    y_far_cf = end_faces["远端"]["y_closed_form_mm"]
    if abs(math.sin(math.radians(rotate))) < 0.7:
        # 转角接近 0 / 180：闭式里 y 就是中心 ± 半宽（v5、v4 这种情况）
        y_range = tuple(sorted((center[1] - SHELF_DEPTH / 2.0,
                                center[1] + SHELF_DEPTH / 2.0)))
    else:
        y_range = tuple(sorted((y_near_cf, y_far_cf)))
    lines = []
    ok = True

    def line(good, text):
        nonlocal ok
        lines.append(("OK  " if good else "BAD ") + text)
        ok = ok and good

    dq = (q2 + q3) - 90.0
    line(abs(dq) <= Q2Q3_TOL, f"q2 + q3 = {q2 + q3:.2f}°（= 90 ± {Q2Q3_TOL:g}，偏 {dq:+.2f}）")
    d1 = q1 - Q1_TARGET
    line(abs(d1) <= Q1_TOL, f"q1 = {q1:.2f}°（= {Q1_TARGET:g} ± {Q1_TOL:g}，偏 {d1:+.2f}）")
    dh = seat - H_NOMINAL
    line(abs(dh) <= H_TOL, f"h = {seat:.2f} mm（和 {H_NOMINAL} 差 {dh:+.2f}，限 ±{H_TOL:g}）")
    above = seat - DESCENT_MIN_Z
    line(above >= MIN_ABOVE_LIMIT,
         f"h − 下限 {DESCENT_MIN_Z} = {above:.2f} mm（要 ≥ {MIN_ABOVE_LIMIT}）")
    line(abs(float(h3_mm) - H3_NOMINAL) <= END_TOL,
         f"H3 那头 {float(h3_mm):.1f} mm（{H3_NOMINAL} ± {END_TOL:g}）")
    line(abs(float(h4_mm) - H4_NOMINAL) <= END_TOL,
         f"H4 那头 {float(h4_mm):.1f} mm（{H4_NOMINAL} ± {END_TOL:g}）")
    ssum = float(h3_mm) + float(h4_mm)
    line(abs(ssum - SUM_NOMINAL) <= SUM_TOL,
         f"两头之和 {ssum:.1f} mm（{SUM_NOMINAL} ± {SUM_TOL:g}）")
    return {
        "q": q,
        "h3_mm": float(h3_mm), "h4_mm": float(h4_mm),
        "seat_j3_axis_z": seat,
        "u_floor_z": floor,
        "top_z": top,
        "r3_mm": r3,
        "s1_mm": s1, "s2_mm": s2,
        "along_mm": [along_near, along_far],
        "rotate_deg": rotate,
        "center_direction": [round(v * SHELF_WIDTH / 2.0, 1) for v in (-sn, c)],
        "center": [round(center[0], 3), round(center[1], 3)],
        "end_faces_detail": end_faces,
        "end_faces_mm": sorted((y_near_cf, y_far_cf)),
        "y_range_mm": [round(y_range[0], 3), round(y_range[1], 3)],
        "verdict": {"ok": ok, "lines": lines},
    }


def to_park_cfg(res: dict, base: dict | None = None) -> dict:
    """把 47.3 第 5 条 e 的结果并进 park.json 的内容（不写盘）。"""
    out = dict(base or {})
    sh = dict(out.get("shelf") or {})
    sh.update({
        "height": res["top_z"],
        "center": res["center"],
        "u_floor_z": res["u_floor_z"],
        "seat_axis_z": res["seat_j3_axis_z"],
        "place_lines": {"center_x": 0.0,
                        "end_faces_y": [res["y_range_mm"][0], res["y_range_mm"][1]]},
        "_calibrated_47_3": True,
        "_source": "47.3 第 5 条 e：用臂标定（q1…q6 手放读数 + 两头长度）",
    })
    out["shelf"] = sh
    out["nominal_contact_j4_z"] = res["seat_j3_axis_z"]
    out["nominal_contact_j4_z_source"] = "47.3 第 5 条 e：标定的接住高度"
    out["descent_min_j4_z"] = DESCENT_MIN_Z   # 47.1 d：由 J2 限位定，不随搁架变
    poses = dict(out.get("poses") or {})
    park = list(poses.get("park") or [-90.0, 85.0, 5.0, 90.0, 0.0, 0.0])
    park[0] = res["q"][0]
    park[3], park[4], park[5] = 90.0, 0.0, 0.0
    poses["park"] = park
    out["poses"] = poses
    return out


def write_park_cfg(res: dict, path: Path | str) -> Path:
    path = Path(path)
    base = json.loads(path.read_text(encoding="utf-8"))
    new = to_park_cfg(res, base)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(new, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return path


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="47.3 第 5 条：搁架位置标定计算")
    ap.add_argument("--readings", required=True,
                    help="读数 JSON：{\"q\": [...6], \"h3_mm\": .., \"h4_mm\": ..}")
    ap.add_argument("--apply", action="store_true",
                    help="判据全过才写进 config/<arm>/park.json")
    ap.add_argument("--arm", default=None, choices=["old", "metal"])
    args = ap.parse_args(argv)
    data = json.loads(Path(args.readings).read_text(encoding="utf-8"))
    res = compute_park(data["q"], data["h3_mm"], data["h4_mm"])
    print(f"q = {['%.2f' % x for x in res['q']]}")
    print(f"h（接住高度）= {res['seat_j3_axis_z']:.2f}  平底 {res['u_floor_z']:.2f}  "
          f"顶面 {res['top_z']:.2f}")
    print(f"r3 = {res['r3_mm']:.2f}  s1 = {res['s1_mm']:.2f}  s2 = {res['s2_mm']:.2f}")
    print(f"外形 y {res['y_range_mm'][0]:.1f}…{res['y_range_mm'][1]:.1f}（中心 {res['center'][1]:.1f}）")
    print("判：")
    for ln in res["verdict"]["lines"]:
        print("  " + ln)
    if not res["verdict"]["ok"]:
        print("有一条没过：什么都不存（47.3 第 5 条 d），把读数和两个长度报给 PC")
        return 1
    if args.apply:
        from arm import config as cfgmod
        cfgmod.select(args.arm)
        p = write_park_cfg(res, cfgmod.PARK)
        print(f"已写进 {p}")
    else:
        print("（没加 --apply，只是算，没写配置）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
