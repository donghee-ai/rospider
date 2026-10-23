#!/usr/bin/env bash
# 공식 Nav2 launch + 덧씌우기(EKF odom:=cmd, params_file=예전 스택 nav2_legged.yaml) — TB3 목표 다섯 (시험용).
# 공식 controller_server는 공식 nav2_controller_dwb.yaml을 고정으로 읽어 그대로다 (AMCL·코스트맵·평활기만 바뀐다).
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
MAP=/home/dev/ws/install/rospider_navigation/share/rospider_navigation/maps/tb3_house.yaml
PARAMS=/home/dev/ws/install/rospider_navigation/share/rospider_navigation/config/nav2_legged.yaml
$T/stack.sh stop-overlay >/dev/null 2>&1
$T/stack.sh stop-robot >/dev/null 2>&1
pkill -f "[o]verlay.launch"; pkill -f "[c]artographer"; pkill -f "[o]dom_publisher"; pkill -f "[c]md_vel_relay"
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null
$T/stack.sh robot official_ekf:=false; sleep 40
nohup ros2 launch rospider_sim_overlay overlay.launch.py odom:=cmd > /tmp/overlay.log 2>&1 &
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
nohup ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py map:="$MAP" \
  params_file:="$PARAMS" use_teb:=false use_sim_time:=false rtabmap:=false use_namespace:=false \
  autostart:=true > /tmp/nav.log 2>&1 &
sleep 25
python3 -u $(ros2 pkg prefix rospider_navigation)/lib/rospider_navigation/nav_check tb3_house --map-origin -1.0 0.45 0
