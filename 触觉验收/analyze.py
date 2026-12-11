#!/usr/bin/env python3
"""第三十三节：分析 read_tactile.py 录的 CSV，出 summary.md 里的数。

    ~/third_party/paxini-toolkit/.venv/bin/python 触觉验收/analyze.py [--out 触觉验收/summary.md]

按 label 前缀分派到 33.4 的各条；判据一律用待办原文，不自己改。

数据里有两个必须注意的地方（2026-12-08 实测）：
1. 传感器在**空载**时（清零以后几乎全 0）很多时候连着好几帧数字完全一样——这是传感器的更新节拍，
   不是脚本重复发旧数据。所以统计一律用逐帧的时间戳，不用“去重后的样本数”。
2. 清零前 52 个测点之和是 −5.65 N，合力却只有 0/−0.2/+0.3 N：出厂清零后分测点还在绝对量上，
   清零过的只是合力。这也意味着传感器一定要在**空载**时清零。
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parent
DATA = ROOT / "数据"
G = 0.00981                    # 克 → 牛顿（33.4 第 3 条给的系数）


def load(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path, low_memory=False)
    df["t_s"] = pd.to_numeric(df["t_s"], errors="coerce")
    for c in ("Fx", "Fy", "Fz"):
        df[c] = pd.to_numeric(df[c], errors="coerce")
    tax = [c for c in df.columns if c.startswith("T") and c.endswith("_z")]
    for c in tax:
        df[c] = pd.to_numeric(df[c], errors="coerce")
    df = df.dropna(subset=["t_s", "Fx"]).reset_index(drop=True)
    df["F"] = np.sqrt(df["Fx"] ** 2 + df["Fy"] ** 2 + df["Fz"] ** 2)
    df["taxsum"] = df[tax].sum(axis=1, skipna=True)
    df.attrs["tax"] = tax
    df.attrs["path"] = str(path)
    return df


def events(df: pd.DataFrame) -> list[dict]:
    """CSV 里 event 列非空的行 → [{'t': 秒, 'text': ...}]。"""
    out = []
    if "event" not in df:
        return out
    col = df["event"]
    # event 行没有力值，load() 已经把时间外的行去掉；这里单独从原始文件读
    return out


def raw_events(path: Path) -> list[dict]:
    df = pd.read_csv(path, low_memory=False)
    out = []
    for _, r in df.iterrows():
        e = r.get("event")
        if isinstance(e, str) and e.strip():
            out.append({"t": float(r["t_s"]), "text": e})
    return out


def detect_zero(df: pd.DataFrame) -> float:
    """清零时刻：清零那一行后面第一帧；没有标记就找“|F| 掉到 0.1 N 以下并保持”的第一个点。"""
    return float("nan")


def noload(df: pd.DataFrame, side: dict, evs: list[dict]) -> dict:
    fr = df
    cal = [e["t"] for e in evs if e["text"].startswith("清零")]
    t_cal = cal[0] if cal else float("nan")
    pre = fr[fr["t_s"] <= t_cal] if cal else fr[fr["t_s"] <= 30.0]
    post = fr[(fr["t_s"] >= t_cal + 10.0) & (fr["t_s"] <= t_cal + 70.0)] if cal else fr[fr["t_s"] > 40.0]
    t0, t1 = float(post["t_s"].iloc[0]), float(post["t_s"].iloc[-1])
    axes = {c: {"mean": round(float(post[c].mean()), 3), "std": round(float(post[c].std()), 3),
                "min": round(float(post[c].min()), 3), "max": round(float(post[c].max()), 3),
                "span": round(float(post[c].max() - post[c].min()), 3)} for c in ("Fx", "Fy", "Fz")}
    dur = float(fr["t_s"].iloc[-1]) - float(fr["t_s"].iloc[0])
    fps = len(fr) / dur
    cond = {
        "空载时每轴均值 ≤ 0.2 N": all(abs(a["mean"]) <= 0.2 for a in axes.values()),
        "每轴极差（最大−最小）≤ 0.3 N": all(a["span"] <= 0.3 for a in axes.values()),
        "帧率 ≥ 80 Hz": fps >= 80,
        "超时 0 次": (side.get("timeouts") or 0) == 0,
        "校验错 0 次": (side.get("checksum_errors") or 0) == 0,
    }
    return {"清零前合力": [round(float(pre[c].mean()), 3) for c in ("Fx", "Fy", "Fz")],
            "清零前每轴标准差": [round(float(pre[c].std()), 3) for c in ("Fx", "Fy", "Fz")],
            "清零时刻": round(t_cal, 2), "统计窗口": [round(t0, 2), round(t1, 2)], "帧数": len(post),
            "均值": {k: v["mean"] for k, v in axes.items()},
            "标准差": {k: v["std"] for k, v in axes.items()},
            "最小": {k: v["min"] for k, v in axes.items()},
            "最大": {k: v["max"] for k, v in axes.items()},
            "极差": {k: v["span"] for k, v in axes.items()},
            "帧率": round(fps, 1), "超时": side.get("timeouts"), "校验错": side.get("checksum_errors"),
            "条件": cond, "过": all(cond.values())}


def _markers(evs: list[dict]) -> list[dict]:
    """把“标记:<克数>”解成 {'t':, 'g':}；不是数字的跳过。"""
    out = []
    for e in evs:
        if not e["text"].startswith("标记:"):
            continue
        try:
            g = float(e["text"].split(":", 1)[1])
        except ValueError:
            continue
        out.append({"t": e["t"], "g": g})
    return out


def press(df: pd.DataFrame, side: dict, evs: list[dict], passes: int = 3) -> dict:
    """33.4 第 3 条：每一级取稳住那 3 s 中间 2 s 的平均，和秤比。

    约定：每按到一个级别报一个克数（标记），标记时刻 = 刚稳住的那一刻；
    取 [标记 + 0.5 s, 标记 + 2.5 s] 这 2 s 平均。加和卸各 5 级，一遍 10 个标记。
    """
    mk = _markers(evs)
    if not mk:
        return {"过": None, "说明": "没有标记"}
    n_per = len(mk) // max(passes, 1)
    per_pass = [mk[i:i + n_per] for i in range(0, len(mk), n_per)]
    rows, cond_pairs = [], []
    for pi, mks in enumerate(per_pass, 1):
        load_levels, unload_levels = mks[:len(mks) // 2], mks[len(mks) // 2:]
        for phase, levels in (("加载", load_levels), ("卸载", unload_levels)):
            for m in levels:
                seg = df[(df["t_s"] >= m["t"] + 0.5) & (df["t_s"] <= m["t"] + 2.5)]
                if seg.empty:
                    continue
                fw = float(m["g"]) * G
                rows.append({"遍": pi, "阶段": phase, "秤_g": m["g"], "秤_N": round(fw, 2),
                             "|F|": round(float(seg["F"].mean()), 2),
                             "Fz": round(float(seg["Fz"].mean()), 2),
                             "52点Fz之和": round(float(seg["taxsum"].mean()), 2),
                             "误差%": round((float(seg["F"].mean()) - fw) / fw * 100, 1) if fw > 0 else None,
                             "帧数": len(seg)})
    # 同一级加载和卸载的差
    diffs = []
    for pi in range(1, len(per_pass) + 1):
        ld = [r for r in rows if r["遍"] == pi and r["阶段"] == "加载"]
        ul = [r for r in rows if r["遍"] == pi and r["阶段"] == "卸载"]
        for a, b in zip(ld, ul):
            diffs.append({"遍": pi, "秤_g": a["秤_g"], "差_N": round(abs(a["|F|"] - b["|F|"]), 2)})
    # 卸完 10 s 时 / 之后 5 s 的最大 |F|
    resid = []
    for pi, mks in enumerate(per_pass, 1):
        if len(mks) < 2:
            continue
        t_end = mks[-1]["t"]
        seg = df[(df["t_s"] >= t_end + 10.0) & (df["t_s"] <= t_end + 15.0)]
        if not seg.empty:
            resid.append({"遍": pi, "卸完10s后最大|F|": round(float(seg["F"].max()), 2)})
    cond = {
        "≥5 N 各级 | |F| 与秤差 | ≤10%": all(abs(r["误差%"]) <= 10 for r in rows if r["秤_N"] >= 5 - 0.5),
        "1 N 级差 ≤0.3 N": all(abs(r["|F|"] - r["秤_N"]) <= 0.3 for r in rows if r["秤_N"] < 5 - 0.5),
        "同级加卸差 ≤0.5 N": all(d["差_N"] <= 0.5 for d in diffs),
        "卸完 10 s 内回到 0.3 N 以内": all(r_["卸完10s后最大|F|"] <= 0.3 for r_ in resid),
    }
    return {"每级": rows, "加卸差": diffs, "余量": resid, "条件": cond, "过": all(cond.values()),
            "标记数": len(mk), "均分摊": n_per}


def main() -> int:
    ap = argparse.ArgumentParser(description="第三十三节分析")
    ap.add_argument("--out", default=None, help="写成 JSON 的总文件（默认打印到终端）")
    ap.add_argument("--only", default=None, help="只算这些前缀，比如 press")
    args = ap.parse_args()
    results = []
    for csv in sorted(DATA.rglob("[甲乙]_*.csv")):
        if "附_前两轮" in str(csv):
            continue
        side = json.loads(csv.with_suffix(".json").read_text(encoding="utf-8")) if csv.with_suffix(".json").exists() else {}
        label = csv.stem.split("_")[1]
        if args.only and not label.startswith(args.only):
            continue
        if label.startswith("noload"):
            df = load(csv)
            results.append({"文件": str(csv.relative_to(ROOT)), "甲/乙": csv.stem[0], "项": "2 空载零点",
                            **noload(df, side, raw_events(csv))})
        elif label.startswith("press"):
            df = load(csv)
            results.append({"文件": str(csv.relative_to(ROOT)), "甲/乙": csv.stem[0], "项": "3 压力对秤",
                            **press(df, side, raw_events(csv))})
    text = json.dumps(results, ensure_ascii=False, indent=2)
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
