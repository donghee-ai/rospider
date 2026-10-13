#!/usr/bin/env bash
# 공식 스택을 브라우저로 보기 (rospider-official 컨테이너 안에서, root로).
#   view.sh start [비밀번호]   가상 화면 :99 + VNC(컨테이너 안 5901) + noVNC(BIND:6080) + Gazebo 창 + RViz
#   view.sh stop
# 서버의 실제 화면(:0·:1)은 다른 사용자 세션일 수 있어 쓰지 않는다 — 로봇 전용 가상 화면만 내보낸다.
# BIND 기본값은 Tailscale 주소 (일반 LAN에는 열지 않는다 — docs/2-우리가한것/실행방법/ko/REMOTE.md).
# 브라우저: http://<BIND>:6080/go.html
set -o pipefail
DISPLAY_NUM=:99
BIND="${BIND:-100.93.33.92}"
WEB=/tmp/novnc
PASSFILE=/tmp/vnc.passwd
case "${1:-}" in
  start)
    pass="${2:-}"
    [ -n "$pass" ] || { echo "비밀번호를 주세요: view.sh start <비밀번호>"; exit 1; }
    pgrep -f "[X]vfb $DISPLAY_NUM" >/dev/null || \
      nohup Xvfb $DISPLAY_NUM -screen 0 1920x1080x24 +extension GLX > /tmp/xvfb.log 2>&1 &
    sleep 2
    x11vnc -storepasswd "$pass" "$PASSFILE" >/dev/null 2>&1
    pgrep -f "[x]11vnc -display $DISPLAY_NUM" >/dev/null || \
      nohup x11vnc -display $DISPLAY_NUM -localhost -rfbport 5901 -rfbauth "$PASSFILE" \
        -forever -shared > /tmp/x11vnc.log 2>&1 &
    # 웹 폴더는 지우지 않는다 — 떠 있는 websockify가 지운 폴더를 붙잡아 파일을 못 찾았다 (ERR_CONNECTION_RESET)
    [ -d "$WEB" ] || cp -r /usr/share/novnc "$WEB"
    cat > "$WEB/go.html" <<'HTML'
<!doctype html>
<meta charset="utf-8">
<title>ROSpider 공식 스택 화면</title>
<script>
  const host = location.hostname, port = location.port || 6080;
  location.replace(`vnc.html?host=${host}&port=${port}&autoconnect=1&resize=scale&quality=6&compression=2`);
</script>
HTML
    pgrep -f "[w]ebsockify.*6080" >/dev/null || \
      nohup websockify --web "$WEB" "$BIND:6080" localhost:5901 > /tmp/websockify.log 2>&1 &
    sleep 1
    # 창 관리자 (창을 옮기고 크기를 바꿀 수 있게)
    pgrep -f "[f]luxbox" >/dev/null || su dev -c "DISPLAY=$DISPLAY_NUM nohup fluxbox > /tmp/fluxbox.log 2>&1 &"
    sleep 1
    pkill -f "[r]viz2"; pkill -f "[i]gn gazebo -g"   # 다시 띄울 때 두 벌이 되지 않게
    # Gazebo 창(이미 도는 시뮬 서버에 붙는다)과 RViz(공식 SLAM 화면 설정을 odom 기준 + 카메라로 바꾼 판)
    RVIZ=/home/dev/ws_official/src/rospider_virtual_hw/config/view.rviz
    su dev -c "export DISPLAY=$DISPLAY_NUM; source /home/dev/ws/install/setup.bash; \
      source /home/dev/ws_official/install/setup.bash; \
      nohup ign gazebo -g > /tmp/gz_gui.log 2>&1 & \
      nohup rviz2 -d $RVIZ > /tmp/rviz.log 2>&1 &"
    sleep 12
    # 왼쪽 반: Gazebo, 오른쪽 반: RViz
    place() {
      local id
      id=$(DISPLAY=$DISPLAY_NUM xdotool search --onlyvisible --name "$1" | tail -1)
      [ -n "$id" ] && DISPLAY=$DISPLAY_NUM xdotool windowsize "$id" 950 1040 windowmove "$id" "$2" 0
    }
    place "Gazebo" 0
    place "RViz" 965
    echo "브라우저: http://$BIND:6080/go.html"
    ;;
  stop)
    for p in "[r]viz2" "[i]gn gazebo -g" "[f]luxbox" "[w]ebsockify" "[x]11vnc -display" "[X]vfb $DISPLAY_NUM"; do
      pkill -f "$p"
    done ;;
  *) echo "usage: $0 {start <비밀번호>|stop}"; exit 1 ;;
esac
