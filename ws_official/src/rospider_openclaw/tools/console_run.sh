#!/usr/bin/env bash
# ROSpider 콘솔 — 한 화면: 로봇(카메라·추정/참값/오차·작은 지도·조종·임무) + 오른쪽 OpenClaw 대화, 큰 지도·Vizanti는 덮개.
# 호스트 브라우저에서 http://127.0.0.1:18800/ (Vizanti는 5000, rosbridge 5001을 같이 띄운다)
#   console_run.sh [start|stop]     로그 /tmp/console.log · /tmp/vizanti.log. 대화는 게이트웨이가 떠 있어야 (openclaw_run.sh gateway)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
stop_all() {
  pkill -f "rospider_openclaw/[c]onsole" 2>/dev/null
  pkill -INT -f "launch vizanti_server" 2>/dev/null; sleep 2
  pkill -9 -f "launch vizanti_server" 2>/dev/null; pkill -9 -f "__node:=vizanti" 2>/dev/null; pkill -9 -f "lib/vizanti_server/" 2>/dev/null
}
case "${1:-start}" in
  start) stop_all
         nohup ros2 launch vizanti_server vizanti_server.launch.py > /tmp/vizanti.log 2>&1 &
         nohup ros2 run rospider_openclaw console > /tmp/console.log 2>&1 &
         sleep 3; echo "콘솔: http://127.0.0.1:18800/  (로그 /tmp/console.log, Vizanti /tmp/vizanti.log)" ;;
  stop) stop_all ;;
esac
