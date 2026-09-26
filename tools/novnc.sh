#!/usr/bin/env bash
# 브라우저로 이 PC 화면을 보게 해 주는 noVNC 프록시.
#
# x11vnc가 내보내는 VNC 화면을 웹소켓으로 감싸서 브라우저에 띄운다.
# 노트북에 VNC 클라이언트를 깔 필요가 없다 — 크롬만 있으면 된다.
# (윈도우에서 포트 예약, NVIDIA 오버레이 DLL 충돌, 유료 계정 요구로 세 번 막힌 끝에 택한 길)
#
#   ./tools/novnc.sh start | stop | status
#
# 미리 필요한 것 (sudo 없이 됨):
#   python3 -m pip install --user websockify
#   git clone --depth 1 https://github.com/novnc/noVNC.git ~/novnc
set -euo pipefail

WEB="${WEB:-$HOME/novnc}"
VNC_PORT="${VNC_PORT:-5900}"
WEB_PORT="${WEB_PORT:-6080}"
BIND="${BIND:-100.93.33.92}"     # 기본은 Tailscale 주소. 일반 LAN에는 열지 않는다
LOG=/tmp/novnc.log
PIDFILE=/tmp/novnc.pid

running() { [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; }

case "${1:-start}" in
  start)
    [ -f "$WEB/vnc.html" ] || { echo "noVNC가 없다: git clone --depth 1 https://github.com/novnc/noVNC.git $WEB"; exit 1; }
    python3 -c "import websockify" 2>/dev/null || { echo "websockify가 없다: python3 -m pip install --user websockify"; exit 1; }
    ss -ltn 2>/dev/null | grep -q ":${VNC_PORT}" || { echo "VNC(${VNC_PORT})가 안 떠 있다. 먼저: ./tools/remote_view.sh start"; exit 1; }
    running && { echo "이미 떠 있다 (포트 ${WEB_PORT})"; exit 0; }

    # 대상은 localhost — x11vnc는 이 PC 안에서만 받는다 (remote_view.sh 기본)
    nohup python3 -m websockify --web="$WEB" "${BIND}:${WEB_PORT}" "127.0.0.1:${VNC_PORT}" > "$LOG" 2>&1 &
    echo $! > "$PIDFILE"
    sleep 3
    if ss -ltn 2>/dev/null | grep -q ":${WEB_PORT}"; then
      echo "떴다. 브라우저에서:"
      echo "  http://${BIND}:${WEB_PORT}/vnc.html?host=${BIND}&port=${WEB_PORT}&autoconnect=1&resize=scale"
      echo "  (resize=scale 이 없으면 4K 화면이 창 크기에 안 맞아 잘린다)"
    else
      echo "안 떴다. 로그:"; tail -10 "$LOG"; rm -f "$PIDFILE"; exit 1
    fi
    ;;
  stop)
    # pkill -f 로 잡지 않는다. 패턴이 자기 명령줄까지 잡아 셸이 먼저 죽는다 (실제로 겪음)
    if running; then kill "$(cat "$PIDFILE")"; rm -f "$PIDFILE"; echo "정지했다"; else echo "떠 있지 않다"; fi
    ;;
  status)
    if running; then echo "실행 중 (PID $(cat "$PIDFILE"), 포트 ${WEB_PORT})"; else echo "꺼져 있다"; fi
    ;;
  *) echo "사용법: $0 {start|stop|status}"; exit 1 ;;
esac
