#!/usr/bin/env python3
"""你按住传感器、报电子秤克数，这边连读 N 次给平均值。

    ~/third_party/paxini-toolkit/.venv/bin/python 触觉验收/按住读数.py --tag 甲 --g 120

连读 --n 次（默认 100），打印：传感器平均值 | 最小~最大 | Fz平均 | 合力各轴 | 和秤的差及百分比。
不改变任何寄存器（只有开机时的读版本），设备读数是只读的。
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
ap.add_argument("--g", type=float, required=True, help="电子秤上读到的克数")
ap.add_argument("--n", type=int, default=100)
args = ap.parse_args()

rd = rt.Reader(args.port)
rd._open().close()
rd.start()
time.sleep(0.8)
frames=[]
while len(frames) < args.n:
    try:
        ev = rd.q.get(timeout=0.5)
    except Exception:
        continue
    if ev["kind"] == "frame":
        frames.append(ev["v"])
rd.stop.set(); rd.join(1)

comb = np.array([f[:3] for f in frames], dtype=float)
mag = np.sqrt((comb**2).sum(axis=1))
tax = np.array([f[3] for f in frames], dtype=float)
taxz = tax[:, 2::3]
w = args.g * G
print(f"\n{args.tag}  秤 {args.g:.0f} g = {w:.2f} N   传感器连读 {len(frames)} 次（{len(frames)/ (frames and 1 or 1):.0f} 帧）")
print(f"  合力 Fx {comb[:,0].mean():+.2f}  Fy {comb[:,1].mean():+.2f}  Fz {comb[:,2].mean():+.2f}  N")
print(f"  |F|   平均 {mag.mean():.3f} N   最小 {mag.min():.3f}   最大 {mag.max():.3f}")
print(f"  52 点 Fz 之和 平均 {taxz.sum(axis=1).mean():+.2f} N")
diff = mag.mean() - w
print(f"  和秤的差 {diff:+.2f} N  ({diff/w*100:+.1f}%)" if w > 0 else "")
