#!/bin/bash
# 打开 hasee 的真实桌面（x11vnc 镜像 :0）
# 双击运行：自动建立 SSH 隧道 -> 打开 macOS「屏幕共享」
# 注意：本机 bash 3.2 对 "$VAR" 紧跟中文/全角字符会误判变量名，故统一用 ${VAR} 且不与全角字符相邻。
set -u

HOST=hasee
PORT=5900
VNC_PASS="hasee239"   # 仅 127.0.0.1 可连，端口不对外

SSH=/usr/bin/ssh
NC=/usr/bin/nc

# 端口在监听不代表隧道健康（可能指向已重启/失效的对端），直接读 RFB 版本号确认
tunnel_ok() {
  local banner
  # macOS 的 nc 在 stdin EOF 时立即退出，故用 sleep 撑住 stdin 才能读到服务端 banner
  banner=$(sleep 2 | "$NC" 127.0.0.1 "$PORT" 2>/dev/null | head -c 12)
  case "$banner" in
    RFB*) return 0 ;;
    *)    return 1 ;;
  esac
}

start_tunnel() {
  "$SSH" -f -N -o ExitOnForwardFailure=yes -o ConnectTimeout=8 \
         -o ServerAliveInterval=30 -L "${PORT}:127.0.0.1:${PORT}" "$HOST"
}

if tunnel_ok; then
  echo "隧道已在运行"
else
  # 端口被占但握手失败：清掉旧隧道再重建
  if "$NC" -z 127.0.0.1 "$PORT" >/dev/null 2>&1; then
    echo "检测到失效的旧隧道，重建中 ..."
    pkill -f "ssh .*-L ${PORT}:127.0.0.1:${PORT}" 2>/dev/null
    sleep 1
  fi
  echo "建立 SSH 隧道 ..."
  if ! start_tunnel; then
    echo "隧道建立失败：确认 hasee 已开机、同网段可 ssh ${HOST}"
    exit 1
  fi
  i=0
  while [ "$i" -lt 12 ]; do
    tunnel_ok && break
    sleep 0.5
    i=$((i + 1))
  done
  if ! tunnel_ok; then
    echo "端口 ${PORT} 未就绪"
    exit 1
  fi
fi

echo "已连上 hasee 桌面，VNC 密码：${VNC_PASS}"

if [ "${SKIP_OPEN:-0}" != "1" ]; then
  # 对话框放后台，避免阻塞「屏幕共享」的启动
  /usr/bin/osascript >/dev/null 2>&1 <<EOF &
display dialog "VNC 密码：${VNC_PASS}

macOS 会弹出密码框，输入它即可。
若看到紫色锁屏，直接在窗口里输入 hasee 的登录密码解锁。" buttons {"关闭"} default button "关闭" with title "hasee 远程桌面"
EOF
  /usr/bin/open "vnc://localhost:${PORT}"
  echo "已打开屏幕共享；关掉窗口只断画面，隧道保留，下次运行秒连"
fi
