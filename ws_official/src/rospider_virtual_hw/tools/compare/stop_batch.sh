#!/usr/bin/env bash
# 돌고 있는 SLAM 묶음을 멈춘다 (패턴은 파일 안에만). bag은 INT로 정상 종료.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
pkill -f "[s]low_batch.sh"; pkill -f "[s]low_run.sh"; pkill -f "[b]ag_watch.sh"
pkill -INT -f "[r]oute_drive tb3_house"; sleep 2; pkill -9 -f "[r]oute_drive tb3_house"
pkill -INT -f "[r]os2 bag record"; sleep 3
pkill -f "[c]md_relay_slow"
ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
echo "남은 것:"; pgrep -af "slow_|route_drive|bag record|cmd_relay" | cut -c1-80
ls -la /home/dev/ws_official/compare/bags/slam_overlay_imu_slower_tb3_r2/ 2>/dev/null | awk '{print $5, $9}'
