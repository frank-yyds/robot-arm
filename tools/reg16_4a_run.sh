#!/usr/bin/env bash
# 16.4a 回归全套（25 个自检程序；39 节加 task39_selfcheck.py，45 节加 park_v5_selfcheck.py，
# 46 节加 gravity_drag_selfcheck.py，47 节加 calib47_selfcheck.py / calib47_session_check.py）跑一遍，
# 每个程序一行用时、退出码。
# 用法：cd arm-control && tools/reg16_4a_run.sh [--timeout 900] [--only pat1,pat2] [--arm old|metal]
# 默认 timeout=900 s/程序；trend_guard_check 单独按 1800 s（笔记本上更慢）。
# 41.1：必须选一套配置（--arm，或环境变量 ARM_CONFIG）；不选就退出。
set -u
TIMEOUT=900
ONLY=""
ARM="${ARM_CONFIG:-}"
LOG=${LOG:-/tmp/reg16_4a_$(date +%Y%m%d_%H%M%S).log}
while [ $# -gt 0 ]; do
  case "$1" in
    --timeout) TIMEOUT=$2; shift 2;;
    --only) ONLY=$2; shift 2;;
    --arm) ARM=$2; shift 2;;
    -h|--help) sed -n '1,8p' "$0"; exit 0;;
    *) echo "unknown arg $1"; exit 2;;
  esac
done
PROGS=(
  kinematics_selfcheck.py gravity_selfcheck.py task20_selfcheck.py
  task21_selfcheck.py task21_4_check.py task22_offline.py
  tomorrow_walkthrough.py a4_clear_check.py a6_latch_check.py
  a7_enable_check.py park_side_check.py hold_fail_check.py
  write_confirm_check.py read_path_check.py readback_tick_check.py
  cvp_check.py park_272_check.py lock_takeover_check.py rec29_check.py
  trend_guard_check.py task39_selfcheck.py gravity_drag_selfcheck.py
  park_v5_selfcheck.py calib47_selfcheck.py calib47_session_check.py
)
case "$ARM" in
  old|metal) ;;
  *) echo "✗ 没有选配置：加 --arm old 或 --arm metal（41.1）" >&2; exit 2;;
esac
export ARM_CONFIG="$ARM"
TALL=0
echo "16.4a runner start $(date +%Y-%m-%dT%H:%M:%S) arm=${ARM} timeout=${TIMEOUT}s log=$LOG"
for f in "${PROGS[@]}"; do
  if [ -n "$ONLY" ]; then
    case ",$ONLY," in
      *",$f,"*) ;;
      *) continue;;
    esac
  fi
  case "$f" in
    trend_guard_check.py) tmo=${TG_TIMEOUT:-1800};;
    *) tmo=$TIMEOUT;;
  esac
  t0=$(date +%s)
  echo "=== $f start $(date +%H:%M:%S) (timeout ${tmo}s)"
  # 41.1：python 直接跑（不要换成 timeout 包装：有的机器上 timeout 起来以后环境变量传不过去）
  # 2026-12-12：执行器要求必须选配置（41.1），这里从脚本参数 ARM 传下去，免得每个自检自己被拒
  ARM_CONFIG="$ARM" python3 -u "tools/$f" 2>&1 | tail -n 40
  rc=${PIPESTATUS[0]}
  t1=$(date +%s)
  dt=$((t1 - t0))
  TALL=$((TALL + dt))
  # 41.3 第 4 条：金属臂配置下有的项“不适用”（停机回搁架被关、mock 限流 3 A 等），原样写出来
  if [ "$ARM" = "metal" ] && [ "$rc" != "0" ]; then
    note=$(ARM_CONFIG=metal python3 -c "import sys; sys.path.insert(0, 'tools'); import metal_tool_skips as m; print(m.note('$f'))" 2>/dev/null)
    [ -n "$note" ] && echo "--- 不适用（metal 配置）：$note"
  fi
  echo "=== $f end rc=$rc elapsed=${dt}s"
done
echo "16.4a runner end $(date +%Y-%m-%dT%H:%M:%S) total_elapsed=${TALL}s"
