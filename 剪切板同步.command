#!/bin/bash
# hasee <-> Mac 文本剪贴板双向同步（走 SSH，不依赖 VNC 客户端）
# 双击运行后常驻；Ctrl+C 停止。只同步文本，不同步图片/文件。
set -u

HOST=hasee
SSH=/usr/bin/ssh
XA="DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority"
CP="$HOME/.ssh/cm-hasee-clip.sock"
INTERVAL=${INTERVAL:-0.7}

# 复用一条 SSH 连接，避免每 0.7 秒重新握手
"$SSH" -o ControlMaster=auto -o ControlPath="$CP" -o ControlPersist=300 \
       -o ConnectTimeout=8 -fN "$HOST" 2>/dev/null

b64() { base64 | tr -d '\n'; }

remote_get() {
  "$SSH" -o ControlPath="$CP" "$HOST" \
    "$XA timeout 2 xclip -selection clipboard -o -t UTF8_STRING 2>/dev/null" 2>/dev/null | b64
}

remote_put() {
  "$SSH" -o ControlPath="$CP" "$HOST" \
    "$XA xclip -selection clipboard -t UTF8_STRING -i" 2>/dev/null
}

remote_dump() {
  "$SSH" -o ControlPath="$CP" "$HOST" \
    "$XA xclip -selection clipboard -o -t UTF8_STRING 2>/dev/null" 2>/dev/null
}

# 启动时只记录双方现状，不互相覆盖（避免一启动就抢掉 Mac 的剪贴板）
last_mac=$(pbpaste 2>/dev/null | b64)
last_lin=$(remote_get)
echo "剪贴板双向同步已启动：Mac ⇄ hasee（Ctrl+C 停止）"

while true; do
  m=$(pbpaste 2>/dev/null | b64)
  l=$(remote_get)

  # Mac 上复制了新内容 -> 推到 hasee
  if [ -n "$m" ] && [ "$m" != "$last_mac" ] && [ "$m" != "$last_lin" ]; then
    if pbpaste 2>/dev/null | remote_put; then
      last_mac="$m"
      last_lin="$m"
      l="$m"                 # 本轮已取到的 l 是推送前的旧值，直接视作已同步，避免回声
      echo "[$(date +%H:%M:%S)] Mac -> hasee"
    fi
  fi

  # hasee 上复制了新内容 -> 拉回 Mac
  if [ -n "$l" ] && [ "$l" != "$last_lin" ] && [ "$l" != "$last_mac" ]; then
    if remote_dump | pbcopy; then
      last_lin="$l"
      last_mac="$l"
      echo "[$(date +%H:%M:%S)] hasee -> Mac"
    fi
  fi

  sleep "$INTERVAL"
done
