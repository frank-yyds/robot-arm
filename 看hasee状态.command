#!/bin/bash
# 打开 hasee 的实时状态面板：CPU / 内存 / 温度 / GPU
# 双击运行会自动开一个终端窗口，每秒刷新一次；按 q 或 Ctrl+C 退出。
set -u

HOST=hasee

exec ssh -t "$HOST" '~/.local/bin/hasee-mon'
