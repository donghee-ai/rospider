#!/usr/bin/env bash
# 공식 Nav2(navigation/launch/include/bringup.launch.py, 공식 nav2_params.yaml)로 TB3 목표 다섯 (시험용).
# 먼저: stack.sh world world:=tb3_house x:=-1.0 y:=0.45 / stack.sh robot
# TEB는 Humble 바이너리가 없어 공식에 있는 DWB 쪽(use_teb:=false). 채점은 예전 스택 nav_check (참값).
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
MAP="${1:-/home/dev/ws_official/maps_official_tb3.yaml}"
nohup ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py map:="$MAP" use_teb:=false use_sim_time:=false \
  rtabmap:=false use_namespace:=false autostart:=true > /tmp/nav.log 2>&1 &
sleep 25
ros2 run rospider_navigation nav_check tb3_house --map-origin -1.0 0.45 0
