#!/usr/bin/env bash
# 공식 스택 + 시뮬 덧씌우기(odom:=$ODOM 기본 leg, slam:=cartographer)로 TB3 House 지도 (시험용).
# 먼저: stack.sh world world:=tb3_house x:=-1.0 y:=0.45 (로봇 스택은 여기서 다시 띄운다)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
OUT="${1:-/home/dev/ws_official/maps_overlay_tb3}"
$T/stack.sh stop-overlay >/dev/null 2>&1
$T/stack.sh stop-robot >/dev/null 2>&1
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null
$T/stack.sh robot official_ekf:=false; sleep 40
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null   # 공식 기본 자세로 서게
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
nohup ros2 launch rospider_sim_overlay overlay.launch.py odom:="${ODOM:-leg}" slam:=cartographer \
  > /tmp/overlay.log 2>&1 &
nohup ros2 run rospider_sim_overlay cmd_vel_relay --ros-args -r __node:=cmd_relay_tool > /tmp/relay.log 2>&1 &
sleep 10
ros2 run rospider_navigation route_drive tb3_house --save "$OUT"
