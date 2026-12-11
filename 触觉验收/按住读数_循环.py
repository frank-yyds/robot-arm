#!/usr/bin/env python3
"""循环：你敲电子秤克数回车 → 立刻连读 N 次 → 打印传感器读数与差。

停止：直接 Ctrl+C 或敲 q 回车。
只读，不发清零、不改寄存器。
"""
import argparse, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import read_tactile as rt
import numpy as np

G = 0.00981
ap = argparse.ArgumentParser()
ap.add_argument("--port", default="/dev/cu.usbmodem5C930246721")
ap.add_argument("--tag", default="甲")
ap.add_argument("--n", type=int, default=100)
args = ap.parse_args()

rd = rt.Reader(args.port)
rd._open().close()
rd.start()
time.sleep(0.8)

def read_n(n: int):
    fr = []
    t_end = time.time() + 3.0
    while len(fr) < n and time.time() < t_end:
        try:
            ev = rd.q.get(timeout=0.3)
        except Exception:
            continue
        if ev["kind"] == "frame":
            fr.append(ev["v"])
    return fr

print("就绪。敲电子秤上的克数回车（q 回车退出）。", flush=True)
try:
    while True:
        line = input("> ").strip()
        if line.lower() in ("q", "quit", "退出"):
            break
        try:
            g = float(line)
        except ValueError:
            print("  看不懂，敲数字"); continue
        rd.q.queue.clear() if False else None
        # 先丢掉积压，取最新的
        while True:
            try: rd.q.get_nowait()
            except Exception: break
        fr = read_n(args.n)
        if not fr:
            print("  没读到帧"); continue
        comb = np.array([f[:3] for f in fr], float)
        mag = np.sqrt((comb**2).sum(1))
        taxz = np.array([f[3] for f in fr], float)[:, 2::3]
        w = g * G
        diff = mag.mean() - w
        print(f"  秤 {g:6.0f} g = {w:5.2f} N   连读 {len(fr)} 次：|F| 均 {mag.mean():5.2f}  最小 {mag.min():5.2f}  最大 {mag.max():5.2f} N"
              f"   Fz均 {comb[:,2].mean():+5.2f}   Σ52点Fz {taxz.sum(1).mean():+6.2f}   差 {diff:+.2f} N ({(diff/w*100 if w>0 else 0):+.1f}%)", flush=True)
finally:
    rd.stop.set(); rd.join(1)
