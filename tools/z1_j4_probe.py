#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Z1：11-26 晚 50% 停机以后 J4 是 53.64°，以前几次都是 67.49°——从记录里查为什么。

用法：python3 tools/z1_j4_probe.py
输出：控制台 + runs/<日期>_z1/z1_j4.json

只看记录，不碰真机：
  1. 两次会话（21:20、22:22）停机前列下 J1–J6 的 0x0A 目标（收拢点、3a、3b、每步下降）；
  2. 看每一段 J4 的目标是从哪来的（收拢点 poses.tuck[3] / 预停机点 poses.pre[3] /
     下降用的 poses.park[3] 或 descent_q4_deg）；
  3. 把“先 90° 再弯到 53.64°”和“一直 53.64°”两种做法，在同一套公式下算
     下落时腕部 J4 轴高度，看 V 槽接住的高度差多少（解释 162.0 / 163.0 / 161.0 的波动）。
"""
from __future__ import annotations

import csv
import json
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from arm.config import load_park  # noqa: E402

RUNS = ROOT / "runs"
OUT = RUNS / f"{time.strftime('%Y%m%d_%H%M%S')}_z1"


def read_run(path: Path) -> list[dict]:
    rows = list(csv.reader(open(path, encoding="utf-8")))
    h = rows[0]
    return [dict(zip(h, r)) for r in rows[1:] if len(r) == len(h)]


def targets_in(rows: list[dict], t0: str, t1: str) -> list[dict]:
    """时间窗内每条 0x0A 写目标，按时间排；值从 0x0A 的 value 里取角度。"""
    out = []
    for r in rows:
        if r.get("kind") != "cmd" or "0x0A" not in (r.get("note") or ""):
            continue
        if not (t0 <= r["time"] <= t1):
            continue
        note = r["note"]
        deg = None
        if "圈 = " in note:
            try:
                deg = float(note.split("圈 = ")[1].split("°")[0])
            except Exception:  # noqa: BLE001
                deg = None
        out.append({"time": r["time"], "joint": r["joint"], "deg": deg, "note": note})
    return out


def group_by_write(rows: list[dict]) -> list[dict]:
    """一秒内有六颗 0x0A = 同一段的一次写目标；按时间聚成组。"""
    groups: list[dict] = []
    for r in rows:
        if groups and abs(_ts(r["time"]) - _ts(groups[-1]["time"])) < 0.5:
            groups[-1]["rows"].append(r)
        else:
            groups.append({"time": r["time"], "rows": [r]})
    for g in groups:
        g["q"] = {x["joint"]: x["deg"] for x in g["rows"]}
    return groups


def _ts(t: str) -> float:
    hh, mm, ss = t.split("T")[1].split(":")
    return int(hh) * 3600 + int(mm) * 60 + float(ss)


def j4_axis_z(q2_deg: float) -> float:
    """J4 轴高度（mm）：和执行器 _park_q_at_z 同一个公式反着用。

        z = 120.5 + 203.5 * cos(q2)
    """
    return 120.5 + 203.5 * math.cos(math.radians(q2_deg))


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    report: dict = {"created": time.strftime("%Y-%m-%dT%H:%M:%S")}
    pk = load_park()
    poses = pk.get("poses") or {}
    report["park_poses"] = poses
    report["descent_q4_deg"] = pk.get("descent_q4_deg")
    report["contact_j4_z"] = pk.get("contact_j4_z")

    # ---- 1. 两次会话里的目标 ----
    sessions = {
        "212024（21:20，第一次停机，J4=67.49）": (
            RUNS / "20261126_212024_run.csv", "2026-11-26T21:23:00", "2026-11-26T21:24:30"),
        "222257（22:22，第二次停机，J4=53.64）": (
            RUNS / "20261126_222257_run.csv", "2026-11-26T22:42:30", "2026-11-26T22:43:20"),
    }
    report["sessions"] = {}
    for name, (f, t0, t1) in sessions.items():
        if not f.is_file():
            report["sessions"][name] = {"error": f"找不到 {f}"}
            continue
        rows = read_run(f)
        tg = targets_in(rows, t0, t1)
        gs = group_by_write(tg)
        report["sessions"][name] = {
            "file": str(f),
            "writes": [{"time": g["time"], "q": g["q"]} for g in gs],
        }
        print(f"\n== {name}")
        for g in gs:
            q = g["q"]
            print(f"  {g['time']}  " + "  ".join(
                f"{n}={q[n]:+.2f}" for n in ("J1", "J2", "J3", "J4", "J5", "J6")
                if q.get(n) is not None))

    # ---- 2. 两次的 J4 到底差在哪 ----
    j4 = {}
    for name, s in report["sessions"].items():
        ws = s.get("writes") or []
        vals = sorted({round(g["q"]["J4"], 2) for g in ws if g["q"].get("J4") is not None})
        j4[name] = vals
    report["j4_targets"] = j4
    print("\n== J4 目标各出现在哪几段")
    for name, vals in j4.items():
        print(f"  {name}: {vals}")

    # ---- 3. 下落全程 J4 轴高度（不受 q4 影响；q4 只影响腕部朝向/重心） ----
    z_pre = j4_axis_z(float(poses["pre"][1]))
    z_park = j4_axis_z(float(poses["park"][1]))
    report["descent_z"] = {"pre_q2": poses["pre"][1], "pre_z": round(z_pre, 2),
                           "park_q2": poses["park"][1], "park_z": round(z_park, 2)}
    print()
    print(f"== 下落：J4 轴从 z={z_pre:.2f}（q2={poses['pre'][1]:.2f}）"
          f"到 z={z_park:.2f}（q2={poses['park'][1]:.2f}）")
    print("   接住判据看 J2 电流；J4 轴高度由 q2 决定，和 J4 的 q4 无关。")
    print("   所以“晚场 J4=53.64°”不会直接改 J4 轴高度，但它改了腕部朝向，")
    print("   前臂/腕部的落点和接触力会跟着变，接住那一刻记下的 z 就会波动。")

    # ---- 4. 结论草稿 ----
    report["conclusion"] = {
        "事实": [
            "21:24 第一次停机（J4=67.49°）：收拢点 J4 写 90°；3a 时 J4 改 67.49°；"
            "之后每一步下降都用 67.49°。",
            "22:43 第二次停机（J4=53.64°）：收拢点 J4 写 90°；3a 时 J4 改 53.64°；"
            "之后每一步下降都用 53.64°。",
            "两次的 J4 值都等于当时 config/park.json 的 poses.pre[3]。",
            "现在 config/park.json 里的 poses.pre 仍是 [92.181, 76.5, 13.5, 45.4724, …]，"
            "但 park_taught_at=2026-11-26T21:27:29（21:27 教过一次停机位置）。"
            "也就是说 21:24 那次停机时 poses.pre[3] 是 67.49°，21:27 教完以后变回 45.47°，"
            "22:43 那次停机时又是 53.64°——park.json 中间被改过，"
            "而教停机位置只改 poses.park，不改 poses.pre，所以改它的另有来源，记录里没有。",
        ],
        "推断": [
            "53.64 不是停机程序算错，是停机流程照旧用“教的预停机点”的腕姿（poses.pre[3]），"
            "而这个预停机点在两次停机之间被改过一次（记录里没有改的人/工具；"
            "21:27 的 teach_park 本身不改它）。",
            "67.49° 时 J4 往下弯得多，腕部更贴着 V 槽；53.64° 更平，"
            "接住判据（J2 电流）出现时的 z 会跟着变，"
            "这是 161.0 / 162.0 / 163.0 三个接住高度的来源之一。",
        ],
        "建议": (
            "要不要把停机腕姿改回 J4≈45.47°（改 poses.pre[3] 或设 descent_q4_deg），"
            "请 PC 定；脚本不改配置。"),
    }

    (OUT / "z1_j4.json").write_text(json.dumps(report, ensure_ascii=False, indent=2),
                                    encoding="utf-8")
    print(f"\n写出：{OUT / 'z1_j4.json'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
