#!/bin/bash
# 双击运行：PaXini 触觉传感器图形界面（paxkit）——实时合力曲线 + 52 点测点热力图。
#
# 这个窗口是给我们看热力图用的：按住传感器，右边那张图上被压到的测点会亮起来。
# 图形界面同时只能被一个程序打开串口；开着它的时候，别的读取脚本（read_tactile.py 等）连不上传感器。
#
# 看之前注意（33.1 红线）：
#   - 传感器必须在**空载**时清零（界面里点清零/Calibrate），否则看到的颜色带着底数；
#   - 法向最多压 20 N，只用平压板或指肚，别用指甲、笔尖；
#   - 一颗传感器只用这一个接收端，换传感器先拔 USB。
#
# paxkit 在项目仓库外面（~/third_party/paxini-toolkit），这里只负责用它的 venv 启动。
set -e
TOOLKIT="$HOME/third_party/paxini-toolkit"
if [ ! -x "$TOOLKIT/.venv/bin/python" ]; then
  echo "找不到 $TOOLKIT/.venv/bin/python"
  echo "paxkit 没装？按待办 33.2 第 2 条装一份："
  echo "  mkdir -p ~/third_party && cd ~/third_party && git clone https://github.com/yknxh/paxini-toolkit.git"
  echo "  cd paxini-toolkit && python3.12 -m venv .venv && .venv/bin/pip install -e ."
  read -r -p "按回车关闭" _
  exit 1
fi
cd "$TOOLKIT"
exec "$TOOLKIT/.venv/bin/python" -m paxkit
