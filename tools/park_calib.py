#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""47.3 第 5 条：搁架标定。**现在只是一个薄壳**（54.4 第 4 条）。

真正的实现在 `arm/park_calib.py`（`compute_park(q, h3_mm, h4_mm)`），网页 47.3 面板的
“读六个位置 → 填两头长度 → 算并保存”和 `calib.Calib473.park_calib` 走的都是它。

这个文件原来是一个独立脚本，另带一套命令行（`--readings 文件.json [--apply]`）和几条老
bug（x 中心恒为 0 等）；54.4 第 4 条要求"去掉，或者改成只调网页用的同一个函数"，这里选
后者：**不再有命令行**，只把 `arm.park_calib` 的函数原样转出来，方便旧代码 `import
tools.park_calib as PC` 继续用（`calib47_selfcheck.py` 就这么引的）。
"""
from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm.park_calib import (  # noqa: E402,F401
    A2_A3, J2_AXIS_Z, S1_BASE, S2_BASE, SHELF_DEPTH, SHELF_WIDTH,
    compute_park,
)

__all__ = ["compute_park", "J2_AXIS_Z", "A2_A3", "S1_BASE", "S2_BASE",
           "SHELF_WIDTH", "SHELF_DEPTH"]

if __name__ == "__main__":
    print("这一项没有命令行了（54.4 第 4 条）：搁架标定走网页 47.3 面板的"
          "“读六个位置 → 填两头长度 → 算并保存”，实现在 arm/park_calib.py。")
    raise SystemExit(0)
