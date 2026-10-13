#!/usr/bin/env bash
# 공식 스택 + 덧씌우기 전부(odom:=leg, nav:=legged) — TB3 목표 다섯 (시험용).
# 먼저: stack.sh world world:=tb3_house x:=-1.0 y:=0.45
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
MAP="${1:-/home/dev/ws/install/rospider_navigation/share/rospider_navigation/maps/tb3_house.yaml}"
$T/stack.sh stop-overlay >/dev/null 2>&1
$T/stack.sh stop-robot >/dev/null 2>&1
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null
$T/stack.sh robot official_ekf:=false; sleep 40
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
$T/stack.sh overlay odom:=leg nav:=legged map:="$MAP"
sleep 30
python3 -u $(ros2 pkg prefix rospider_navigation)/lib/rospider_navigation/nav_check tb3_house --map-origin -1.0 0.45 0
