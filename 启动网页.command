#!/bin/bash
# GLUON 机械臂网页启动脚本
# 双击本文件，或在终端运行：  ./启动网页.command
# 模拟模式：              ./启动网页.command --mock
# 指定端口：              ./启动网页.command 8771
# 41.1：启动必须选一套配置，不选就退出：
#   旧臂（真机）：          ./启动网页.command --arm old
#   旧臂 mock：            ./启动网页.command --mock --arm old
#   金属臂（真机）：        ./启动网页.command --arm metal
#   金属臂 mock：          ./启动网页.command --arm metal --mock
#   （金属臂真机：47.3 标定完以前只开放校准工具；标定完才进保持、能动。
#    --mock 放在 --arm 前后都行，下面都会把它认出来。）
set -u
cd "$(dirname "$0")/arm-control" || exit 1

MOCK_FLAG=""
MODE="真机"
ARM=""
if [ "${1:-}" = "--mock" ]; then
  MOCK_FLAG="--mock"
  MODE="模拟（--mock）"
  shift
fi
if [ "${1:-}" = "--arm" ]; then
  ARM="--arm ${2:-}"
  shift 2 || { echo "缺少 --arm 的值"; exit 2; }
elif [ "${1:-}" = "--arm=old" ] || [ "${1:-}" = "--arm=metal" ]; then
  ARM="--arm ${1#--arm=}"; shift
fi
if [ -z "$ARM" ]; then
  echo "没有选配置（41.1）。加 --arm old（旧臂）或 --arm metal（金属臂；mock 再加 --mock）。"
  read -n 1 -s -r -p "按任意键关闭..."
  exit 2
fi
# 52.5 第 8 条：--mock 写在 --arm 后面也要认（原来只在第一个参数时认，放后面会被当成端口）
if [ "${1:-}" = "--mock" ]; then
  MOCK_FLAG="--mock"
  MODE="模拟（--mock）"
  shift
fi
PORT="${1:-8770}"

if command -v lsof >/dev/null 2>&1 && lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1; then
  echo "端口 $PORT 已被占用。先停掉占用进程，或换端口："
  echo "  ./启动网页.command 8771"
  echo
  lsof -nP -iTCP:"$PORT" -sTCP:LISTEN
  echo
  read -n 1 -s -r -p "按任意键关闭..."
  exit 1
fi

echo "启动 GLUON 网页执行器"
echo "  目录: $(pwd)"
echo "  模式: $MODE"
echo "  配置: $ARM"
echo "  端口: $PORT"
echo "  地址: http://127.0.0.1:$PORT/"
echo
echo "停止：Ctrl+C"
echo

if [ -n "$MOCK_FLAG" ]; then
  python3 -m arm.executor "$MOCK_FLAG" $ARM --port "$PORT"
else
  python3 -m arm.executor $ARM --port "$PORT"
fi
RC=$?
echo
echo "执行器已退出（code=$RC）。"
read -n 1 -s -r -p "按任意键关闭..."
exit $RC
