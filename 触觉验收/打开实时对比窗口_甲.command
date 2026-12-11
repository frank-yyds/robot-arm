#!/bin/bash
# 双击运行：第三十三节“电子秤 vs 传感器”实时对比窗口。
# 参数可以是 甲 或 乙（默认 甲）。
cd /Users/frank/robot-arm || exit 1
TAG="${1:-甲}"
exec ~/third_party/paxini-toolkit/.venv/bin/python 触觉验收/live_view.py --tag "$TAG"
