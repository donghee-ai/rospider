#!/usr/bin/env bash
# 판 2의 route_drive가 뜨면 bag 기록을 시작하고, 끝나면 멈춘다 (돌고 있는 묶음 스크립트는 건드리지 않음).
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
OUT=/home/dev/ws_official/compare/bags/slam_overlay_imu_slower_tb3_r2
until grep -q "=== 판 2 시작" /tmp/slow_batch.log 2>/dev/null; do sleep 5; done
until pgrep -f "route_drive tb3_house" >/dev/null; do sleep 2; done
echo "bag 시작 $(date +%T)"
ros2 bag record -o "$OUT" /scan /scan_raw /imu /imu_corrected /odom /odom_leg /tf /tf_static \
	/sim/ground_truth /controller/servo_states /controller/cmd_vel /cmd_vel > /tmp/bag_r2.log 2>&1 &
BAGPID=$!
while pgrep -f "route_drive tb3_house" >/dev/null; do sleep 5; done
kill -INT $BAGPID; wait $BAGPID 2>/dev/null
echo "bag 끝 $(date +%T) $OUT"
