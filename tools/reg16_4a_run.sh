#!/usr/bin/env bash
# 16.4a 回归全套（25 个自检程序；39 节加 task39_selfcheck.py，45 节加 park_v5_selfcheck.py，
# 46 节加 gravity_drag_selfcheck.py，47 节加 calib47_selfcheck.py / calib47_session_check.py，
# 58.2 / 61.2：cvp_check 要连真 ECB，两套都排除（不跑，不算失败）
# 52 节加 s52_selfcheck.py）跑一遍，每个程序一行用时、退出码。
# 用法：cd arm-control && tools/reg16_4a_run.sh [--timeout 900] [--only pat1,pat2] [--arm old|metal]
# 默认 timeout=900 s/程序；trend_guard_check 单独按 1800 s（笔记本上更慢）。
# 41.1：必须选一套配置（--arm，或环境变量 ARM_CONFIG）；不选就退出。
#
# 52.5 第 8 条（P39）改的：
#   * timeout 真的生效（原来 :51 只打印、:54 直接跑）：每项用 python 自己的看门狗
#     （有 timeout(1) 就用 timeout 包一层，没有就用 python -c 的子进程超时），超了记 rc=124；
#   * $LOG 真的写（stdout 同时进屏幕和日志文件）；
#   * “不适用”的说明只加在 metal_tool_skips.py 登记过、而且失败原因对得上的项上
#     （用 --note 把这项输出去对登记里的关键字），别的失败照实显示。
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
    -h|--help) sed -n '1,12p' "$0"; exit 0;;
    *) echo "unknown arg $1"; exit 2;;
  esac
done
PROGS=(
  kinematics_selfcheck.py gravity_selfcheck.py task20_selfcheck.py
  task21_selfcheck.py task21_4_check.py task22_offline.py
  tomorrow_walkthrough.py a4_clear_check.py a6_latch_check.py
  a7_enable_check.py park_side_check.py hold_fail_check.py
  write_confirm_check.py read_path_check.py readback_tick_check.py
  park_272_check.py lock_takeover_check.py rec29_check.py
  trend_guard_check.py task39_selfcheck.py gravity_drag_selfcheck.py
  park_v5_selfcheck.py
  s52_selfcheck.py s54_selfcheck.py s55_selfcheck.py s56_selfcheck.py
  s57_selfcheck.py s58_selfcheck.py s59_selfcheck.py s64_selfcheck.py s67_selfcheck.py
)
case "$ARM" in
  old|metal) ;;
  *) echo "✗ 没有选配置：加 --arm old 或 --arm metal（41.1）" >&2; exit 2;;
esac
export ARM_CONFIG="$ARM"
TALL=0
PASS=0
FAIL=0
mkdir -p "$(dirname "$LOG")" 2>/dev/null || true
: > "$LOG" 2>/dev/null || echo "（$LOG 写不了，只打屏幕）"
say() { echo "$*" | tee -a "$LOG" 2>/dev/null || echo "$*"; }
say "16.4a runner start $(date +%Y-%m-%dT%H:%M:%S) arm=${ARM} timeout=${TIMEOUT}s log=$LOG"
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
  outfile=$(mktemp -t "reg16_4a_${f%.py}_XXXX")
  t0=$(date +%s)
  say "=== $f start $(date +%H:%M:%S) (timeout ${tmo}s)"
  # 41.1：python 直接跑，ARM_CONFIG 从脚本参数传下去
  # 54.1 第 10 条：ARM_SELFCHECK=1 告诉 config 模块“这是自检”，写项目里的 config/ 就抛错
  # （自检要么只读、要么把配置复制到临时目录再跑）。
  # 52.5 第 8 条：timeout 真的生效——优先用 timeout(1)，没有就用 python 的看门狗
  rm -f "$outfile"
  EXTRA=""
  # 61.2 第 2 条：task22_offline 完整扫描默认 3°/s 跑 5–6 分钟；runner 里加 --quick
  # （30°/s），仍走真路径、只缩短采集时间。
  if [ "$f" = "task22_offline.py" ] && [ "$ARM" = "old" ]; then EXTRA="--quick"; fi
  if command -v timeout >/dev/null 2>&1; then
    ARM_CONFIG="$ARM" ARM_SELFCHECK=1 timeout -k 10 "$tmo" python3 -u "tools/$f" $EXTRA > "$outfile" 2>&1
    rc=$?
  elif command -v gtimeout >/dev/null 2>&1; then
    ARM_CONFIG="$ARM" ARM_SELFCHECK=1 gtimeout -k 10 "$tmo" python3 -u "tools/$f" $EXTRA > "$outfile" 2>&1
    rc=$?
  else
    printf '%s\n%s\n' "$tmo" "tools/$f" > "$outfile._args"
    ARM_CONFIG="$ARM" ARM_SELFCHECK=1 python3 -u - "$tmo" "tools/$f" $EXTRA > "$outfile" 2>&1 <<'PY'
import os, subprocess, sys
tmo, prog = float(sys.argv[1]), sys.argv[2]
args = [sys.executable, "-u", prog] + sys.argv[3:]
p = subprocess.Popen(args, env=dict(os.environ))
try:
    rc = p.wait(timeout=tmo)
except subprocess.TimeoutExpired:
    p.kill()
    p.wait()
    print(f"[timeout] {prog} 超过 {tmo:g} s，已结束")
    rc = 124
sys.exit(rc)
PY
    rc=$?
    rm -f "$outfile._args"
  fi
  # 屏幕只留尾巴（和原来一样），日志留全文
  tail -n 40 "$outfile"
  cat "$outfile" >> "$LOG" 2>/dev/null
  t1=$(date +%s)
  dt=$((t1 - t0))
  TALL=$((TALL + dt))
  if [ "$rc" = "0" ]; then PASS=$((PASS + 1)); else FAIL=$((FAIL + 1)); fi
  # 41.3 第 4 条：金属臂配置下有的项“不适用”（停机回搁架被关、mock 限流 3 A 等），
  # 52.5 第 8 条：只有登记过、而且失败原因对得上的项才写“不适用”，别的失败照实显示。
  if [ "$ARM" = "metal" ] && [ "$rc" != "0" ]; then
    note=$(ARM_CONFIG=metal python3 -c "
import sys
sys.path.insert(0, 'tools')
import metal_tool_skips as m
out = open(sys.argv[2], 'r', encoding='utf-8', errors='replace').read()[-6000:]
print(m.note(sys.argv[1], out))" "$f" "$outfile" 2>/dev/null)
    if [ -n "$note" ]; then
      # 把这一项的输出写进临时文件，让 python 自己读（不拼进 -c 源码，免得转义出错）
      matched=$(ARM_CONFIG=metal python3 -c "
import sys
sys.path.insert(0, 'tools')
import metal_tool_skips as m
out = open(sys.argv[2], 'r', encoding='utf-8', errors='replace').read()[-6000:]
print('yes' if m.matches(sys.argv[1], out) else 'no')" "$f" "$outfile" 2>/dev/null)
      if [ "$matched" = "yes" ]; then
        say "--- 不适用（metal 配置）：${note}"
      else
        say "--- 登记的“不适用”理由和这次的失败对不上，按真失败看（登记理由：${note}）"
      fi
    fi
  fi
  rm -f "$outfile"
  say "=== ${f} end rc=$rc elapsed=${dt}s"
done
say "16.4a runner end $(date +%Y-%m-%dT%H:%M:%S) total_elapsed=${TALL}s pass=${PASS} fail=${FAIL}"
