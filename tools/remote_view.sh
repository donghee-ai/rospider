#!/usr/bin/env bash
# SSH로 접속한 곳에서 이 PC의 화면(:0)을 보기 위한 x11vnc 시작/정지.
#
# 왜 VNC인가: Gazebo·RViz는 GPU로 그린다. `ssh -X`로 X11을 넘기면 GL 명령이 네트워크를
# 타면서 거의 못 쓰게 느려진다. VNC는 그리기를 이 PC에서 끝내고 **픽셀만** 보낸다.
#
# 포트는 localhost에만 연다. 밖에서 직접은 못 붙고 SSH 터널로만 들어온다.
#
#   ./tools/remote_view.sh start | stop | status
#
# 노트북에서 (기본: SSH 터널):
#   ssh -L 5900:localhost:5900 <사용자>@<이PC>
#   VNC 뷰어로 localhost:5900 접속
#
# 노트북에서 5900이 안 열리면(윈도우가 예약한 대역 등) 노트북 쪽 포트만 바꾼다:
#   ssh -L 15900:localhost:5900 <사용자>@<이PC>   →  뷰어는 localhost:15900
#
# Tailscale 같은 암호화 오버레이를 이미 쓴다면 터널 없이 바로 붙어도 된다:
#   BIND=100.93.33.92 ./tools/remote_view.sh start   →  뷰어는 그 주소:5900
# 이때 포트는 그 인터페이스에만 열린다. 일반 LAN에 열지 않는다.
set -euo pipefail

PORT="${PORT:-5900}"
DISPLAY_NUM="${DISPLAY_NUM:-:0}"
BIND="${BIND:-}"            # 비우면 localhost 전용. 주소를 주면 그 인터페이스에만 연다
PASSWD="$HOME/.vnc/passwd"
LOG=/tmp/x11vnc.log

running() { pgrep -f "x11vnc -display ${DISPLAY_NUM}" >/dev/null 2>&1; }

case "${1:-start}" in
  start)
    command -v x11vnc >/dev/null || {
      echo "x11vnc가 없다. 먼저:  sudo apt install -y x11vnc"; exit 1; }
    [ -f "$PASSWD" ] || {
      echo "비밀번호를 먼저 만든다:  x11vnc -storepasswd"; exit 1; }
    running && { echo "이미 떠 있다 (포트 ${PORT})"; exit 0; }

    if [ -n "$BIND" ]; then
      ip -4 addr show 2>/dev/null | grep -q "inet ${BIND}" || {
        echo "이 PC에 ${BIND} 주소가 없다. ip -4 addr로 확인할 것"; exit 1; }
      echo "주의: ${BIND} 에서 직접 접근을 연다. 그 망을 믿을 수 있을 때만 쓸 것"
      LISTEN_ARGS=(-listen "${BIND}")
    else
      LISTEN_ARGS=(-localhost)
    fi

    nohup x11vnc -display "${DISPLAY_NUM}" -auth guess -rfbauth "$PASSWD" \
      "${LISTEN_ARGS[@]}" -forever -shared -noxdamage -rfbport "${PORT}" \
      > "$LOG" 2>&1 &
    sleep 2
    if ss -ltn 2>/dev/null | grep -q ":${PORT}"; then
      if [ -n "$BIND" ]; then
        echo "떴다. 화면 ${DISPLAY_NUM} → ${BIND}:${PORT}"
        echo "뷰어에서 바로: ${BIND}:${PORT}"
      else
        echo "떴다. 화면 ${DISPLAY_NUM} → localhost:${PORT} (이 PC 안에서만)"
        echo "노트북에서:  ssh -L ${PORT}:localhost:${PORT} ${USER}@<이PC>"
        echo "5900이 안 열리면 노트북 쪽 포트만 바꾼다:  ssh -L 15900:localhost:${PORT} ..."
      fi
    else
      echo "안 떴다. 로그:"; tail -10 "$LOG"; exit 1
    fi
    ;;
  stop)
    if running; then pkill -f "x11vnc -display ${DISPLAY_NUM}"; echo "정지했다"; else echo "떠 있지 않다"; fi
    ;;
  status)
    if running; then
      echo "실행 중 (포트 ${PORT})"; ss -ltn 2>/dev/null | grep ":${PORT}" || true
    else
      echo "꺼져 있다"
    fi
    ;;
  *)
    echo "사용법: $0 {start|stop|status}"; exit 1
    ;;
esac
