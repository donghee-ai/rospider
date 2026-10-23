#!/usr/bin/env bash
# IMU 변형 + 대본 주행, 천천히. fresh_map.sh 뒤에 돌린다. 로그 /tmp/slow_run.log
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
cd /home/dev/ws_official/compare
NAME="${1:-slam_overlay_imu_slow_tb3_r1}"
pkill -f "[c]md_relay" ; sleep 1
nohup ros2 run rospider_sim_overlay cmd_vel_relay --ros-args -r __node:=cmd_relay_slow -p linear_scale:=${LIN:-0.7} -p angular_scale:=${ANG:-0.5} > /tmp/relay_slow.log 2>&1 &
sleep 3
date +%T
ros2 run rospider_navigation route_drive tb3_house --save /home/dev/ws_official/compare/$NAME
date +%T
W=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_tb3_house.sdf
for yaw in -1.5708 0; do
	echo "== 시작 yaw $yaw"
	timeout 180 ros2 run rospider_navigation map_check $NAME.yaml --world "$W" --start -1.0 0.45 $yaw --align 2>&1 | tail -2
done
echo DONE
