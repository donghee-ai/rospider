#!/usr/bin/env bash
# 덧씌우기(다리 odom + Cartographer)를 다시 띄워 지도를 새로 시작하고 로봇을 출발점에 놓는다.
# (명령줄에 pkill 패턴이 보이지 않게 파일로 둔다)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
$T/stack.sh stop-overlay >/dev/null 2>&1
# 덧씌우기가 nav:=legged로 떠 있었으면 Nav2 노드가 남을 수 있다 — 같이 정리 (패턴은 파일 안에만)
for p in "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" "[b]ehavior_server" "[s]moother_server" \
         "[v]elocity_smoother" "[l]ifecycle_manager" "[m]ap_server" "[a]mcl" "[c]artographer_occupancy" "[c]md_relay"; do
	pkill -9 -f "$p" 2>/dev/null
done
sleep 2
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null
sleep 3
$T/stack.sh overlay odom:=leg slam:=cartographer slam_extra:=cartographer_imu
sleep 15
cd /home/dev/ws_official/compare && rm -f pilot_trail.json
python3 pilot.py peek p01 2>&1 | tail -8
