#!/usr/bin/env bash
# 공식 SLAM(slam_toolbox, 공식 slam.yaml·공식 EKF)으로 TB3 House 지도를 딴다 (시험용).
# 먼저: stack.sh world world:=tb3_house x:=-1.0 y:=0.45 / stack.sh robot
# 예전 스택의 route_drive(/cmd_vel)를 공식 이름(/controller/cmd_vel)으로 중계해 같은 길을 걷는다.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
OUT="${1:-/tmp/official_tb3}"
nohup ros2 launch slam slam_base.launch.py use_sim_time:=false enable_save:=false > /tmp/slam.log 2>&1 &
nohup ros2 run rospider_sim_overlay cmd_vel_relay --ros-args -r __node:=cmd_relay_tool > /tmp/relay.log 2>&1 &
sleep 8
ros2 run rospider_navigation route_drive tb3_house --save "$OUT"
