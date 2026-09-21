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
# 노트북에서:
#   ssh -L 5900:localhost:5900 <사용자>@<이PC>
#   VNC 뷰어로 localhost:5900 접속
set -euo pipefail

PORT="${PORT:-5900}"
DISPLAY_NUM="${DISPLAY_NUM:-:0}"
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

    nohup x11vnc -display "${DISPLAY_NUM}" -auth guess -rfbauth "$PASSWD" \
      -localhost -forever -shared -noxdamage -rfbport "${PORT}" \
      > "$LOG" 2>&1 &
    sleep 2
    if ss -ltn 2>/dev/null | grep -q ":${PORT}"; then
      echo "떴다. 화면 ${DISPLAY_NUM} → localhost:${PORT} (이 PC 안에서만)"
      echo "노트북에서:  ssh -L ${PORT}:localhost:${PORT} ${USER}@\$(hostname -I | awk '{print \$1}')"
      echo "그다음 VNC 뷰어로 localhost:${PORT}"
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
