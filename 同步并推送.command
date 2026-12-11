#!/bin/bash
# GLUON 机械臂：源码 → 发布仓库 同步并推送
#
# 用法：
#   ./同步并推送.command                    同步 + 确认 + 提交 + 推送
#   ./同步并推送.command --dry-run          只列出会改哪些文件，不改任何东西
#   ./同步并推送.command --yes              全部用默认值，不逐步确认
#   ./同步并推送.command --no-push          同步并提交，但不推送
#   ./同步并推送.command -m "提交信息"       指定提交信息
#   ./同步并推送.command --allow-same-version  版本号没变也允许同步
#
# 约定：
#   - 源码只改根目录的 arm-control/；
#   - dist/robot-arm-web/ 是它的发布副本，也是 GitHub 仓库的工作区，不要手改其中的 arm-control/；
#   - README.md、requirements.txt、.gitignore、docs/ 只存在于发布目录，本脚本不会碰。
set -u

ROOT=$(cd "$(dirname "$0")" && pwd)
SRC="${ROOT}/arm-control"
DIST="${ROOT}/dist/robot-arm-web"
LAUNCHER="启动网页.command"

DRY_RUN=0
ASSUME_YES=0
DO_PUSH=1
ALLOW_SAME=0
MSG=""

usage() {
  awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$0"
}

while [ $# -gt 0 ]; do
  case "$1" in
    --dry-run)              DRY_RUN=1 ;;
    --yes|-y)               ASSUME_YES=1 ;;
    --no-push)              DO_PUSH=0 ;;
    --allow-same-version)   ALLOW_SAME=1 ;;
    --message|-m)
      shift
      [ $# -gt 0 ] || { echo "✗ --message 需要一个参数" >&2; exit 2; }
      MSG="$1"
      ;;
    -h|--help)              usage; exit 0 ;;
    *)                      echo "✗ 未知参数：$1" >&2; echo; usage; exit 2 ;;
  esac
  shift
done

finish() {
  rc=${1:-0}
  if [ -t 0 ]; then
    printf '\n按任意键关闭...'
    read -n 1 -s -r || true
    printf '\n'
  fi
  exit "$rc"
}

die() {
  printf '\n✗ %s\n' "$*" >&2
  finish 1
}

# ---------- 前置检查 ----------
[ -d "${SRC}" ]        || die "找不到源码目录：${SRC}"
[ -s "${SRC}/web/version.json" ] || die "缺少 ${SRC}/web/version.json"
[ -s "${ROOT}/${LAUNCHER}" ]     || die "找不到启动脚本：${ROOT}/${LAUNCHER}"
[ -d "${DIST}/.git" ]  || die "dist/robot-arm-web 不是 git 仓库：${DIST}"
command -v rsync >/dev/null 2>&1 || die "找不到 rsync"
git -C "${DIST}" remote get-url origin >/dev/null 2>&1 || die "发布仓库没有配置 origin"

CUR_BRANCH=$(git -C "${DIST}" symbolic-ref --short -q HEAD) || die "发布仓库处于 detached HEAD"

DIRTY=$(git -C "${DIST}" status --porcelain)
if [ -n "${DIRTY}" ]; then
  echo "发布仓库当前有未提交改动："
  printf '%s\n' "${DIRTY}"
  die "先自己提交或 git -C dist/robot-arm-web stash，再跑本脚本（避免和同步内容混在一起）。"
fi

# ---------- 版本校验 ----------
json_version() {
  sed -n 's/.*"version"[[:space:]]*:[[:space:]]*"\([^"]*\)".*/\1/p' | head -n 1
}
js_version() {
  sed -n "s/.*WEB_VERSION[[:space:]]*=[[:space:]]*['\"]\([^'\"]*\)['\"].*/\1/p" | head -n 1
}

V_JSON=$(json_version < "${SRC}/web/version.json")
V_JS=$(js_version < "${SRC}/web/app.js")
[ -n "${V_JSON}" ] || die "读不到 arm-control/web/version.json 里的 version"
[ "${V_JSON}" = "${V_JS}" ] || die "版本号不一致：version.json=${V_JSON}，app.js WEB_VERSION=${V_JS}。先改成一致再同步。"

V_REPO=$(git -C "${DIST}" show "HEAD:arm-control/web/version.json" 2>/dev/null | json_version)

echo "源码   ${SRC}"
echo "仓库   ${DIST}（${CUR_BRANCH}）"
if [ -n "${V_REPO}" ]; then
  echo "网页   v${V_JSON}（仓库里是 v${V_REPO}）"
else
  echo "网页   v${V_JSON}"
fi
echo

# ---------- 差异预览 ----------
RSYNC_OPTS=(
  -a --delete
  --exclude=.DS_Store
  --exclude=__pycache__/
  --exclude=*.py[cod]
  --exclude=*.log
  --exclude=runs/
  --exclude=config/park_state.json
)

PREVIEW=$(rsync "${RSYNC_OPTS[@]}" -n -i "${SRC}/" "${DIST}/arm-control/")
LAUNCHER_CHANGED=0
if ! cmp -s "${ROOT}/${LAUNCHER}" "${DIST}/${LAUNCHER}"; then
  LAUNCHER_CHANGED=1
fi

if [ -n "${PREVIEW}" ]; then
  echo "arm-control/ 差异："
  printf '%s\n' "${PREVIEW}" | sed 's/^/  /'
else
  echo "arm-control/ 没有内容差异"
fi
[ "${LAUNCHER_CHANGED}" -eq 1 ] && echo "  （${LAUNCHER} 有变化）"
echo

HAS_CHANGES=0
if [ -n "${PREVIEW}" ] || [ "${LAUNCHER_CHANGED}" -eq 1 ]; then
  HAS_CHANGES=1
fi

if [ "${HAS_CHANGES}" -eq 1 ] && [ "${V_REPO}" = "${V_JSON}" ] && [ "${ALLOW_SAME}" -eq 0 ]; then
  echo "⚠ 文件有改动，但网页版本号仍是 v${V_JSON}（没和仓库里的 v${V_REPO} 拉开）。"
  echo "  改网页时请同时改 arm-control/web/version.json 和 app.js 的 WEB_VERSION。"
  if [ "${DRY_RUN}" -eq 0 ]; then
    if [ "${ASSUME_YES}" -eq 1 ] || [ ! -t 0 ]; then
      die "版本号未变化，已中止（确需同步请加 --allow-same-version）。"
    fi
    printf '仍然继续？[y/N] '
    read -r ans || ans=""
    case "$ans" in
      [Yy]*) ;;
      *) echo "已取消。"; finish 0 ;;
    esac
  fi
  echo
fi

if [ "${DRY_RUN}" -eq 1 ]; then
  echo "（--dry-run：上面是全部差异，未改动任何文件）"
  finish 0
fi

if [ "${ASSUME_YES}" -eq 0 ] && [ -t 0 ]; then
  printf '继续同步并提交？[Y/n] '
  read -r ans || ans=""
  case "${ans:-Y}" in
    [Yy]*) ;;
    *) echo "已取消。"; finish 0 ;;
  esac
  echo
fi

# ---------- 同步 ----------
rsync "${RSYNC_OPTS[@]}" "${SRC}/" "${DIST}/arm-control/" || die "rsync 同步 arm-control 失败"
if [ "${LAUNCHER_CHANGED}" -eq 1 ]; then
  cp -p "${ROOT}/${LAUNCHER}" "${DIST}/${LAUNCHER}" || die "复制 ${LAUNCHER} 失败"
  chmod +x "${DIST}/${LAUNCHER}"
fi
echo "✓ 已同步到 ${DIST}"

# ---------- 提交 ----------
CHANGES=$(git -C "${DIST}" status --porcelain)

if [ -z "${CHANGES}" ]; then
  echo "没有需要提交的改动。"
  AHEAD=$(git -C "${DIST}" rev-list --count '@{u}..HEAD' 2>/dev/null || echo 0)
  if [ "${AHEAD}" -eq 0 ]; then
    echo "仓库已是最新，且没有待推送的提交。"
    finish 0
  fi
  echo "本地还有 ${AHEAD} 个提交没推送。"
  if [ "${DO_PUSH}" -eq 0 ]; then
    echo "已按 --no-push 跳过推送。"
    finish 0
  fi
  if [ "${ASSUME_YES}" -eq 0 ] && [ -t 0 ]; then
    printf '现在推送？[Y/n] '
    read -r ans || ans=""
    case "${ans:-Y}" in
      [Yy]*) ;;
      *) echo "已跳过推送。"; finish 0 ;;
    esac
  fi
  git -C "${DIST}" push || die "推送失败：检查网络/SSH key（ssh -T git@github.com），或先 git -C dist/robot-arm-web pull --rebase"
  echo "✓ 已推送"
  finish 0
fi

echo
git -C "${DIST}" status --short
echo
git -C "${DIST}" diff --stat

if [ -z "${MSG}" ]; then
  MSG="Sync arm-control from workspace (web v${V_JSON})"
fi
if [ "${ASSUME_YES}" -eq 0 ] && [ -t 0 ]; then
  printf '\n提交信息 [%s]: ' "${MSG}"
  read -r input || input=""
  [ -n "${input}" ] && MSG="${input}"
fi

git -C "${DIST}" add -A || die "git add 失败"
git -C "${DIST}" commit -m "${MSG}" || die "git commit 失败"
SHORT=$(git -C "${DIST}" rev-parse --short HEAD)
echo "✓ 已提交 ${SHORT}：${MSG}"

if [ "${DO_PUSH}" -eq 0 ]; then
  echo "已按 --no-push 跳过推送（可稍后 cd dist/robot-arm-web && git push）。"
  finish 0
fi

echo "推送到 $(git -C "${DIST}" remote get-url origin) ..."
git -C "${DIST}" push || die "推送失败：检查网络/SSH key（ssh -T git@github.com），或先 git -C dist/robot-arm-web pull --rebase"
echo "✓ 已推送 ${SHORT} 到 ${CUR_BRANCH}"
finish 0
