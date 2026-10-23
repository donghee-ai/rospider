#!/usr/bin/env bash
# 시연: 지금 로봇 스택 위에 다리 오도메트리 + Cartographer 지도 그리기 켜기 (명령줄 패턴 충돌 피하려고 파일로)
source /home/dev/ws/install/setup.bash; source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
$T/stack.sh stop-overlay >/dev/null 2>&1; sleep 2
$T/stack.sh overlay odom:=leg slam:=cartographer; sleep 12
ros2 node list 2>/dev/null | grep -E "cartographer|leg_odometry|ekf"
timeout 6 ros2 topic hz /map 2>&1 | grep -m1 average || echo "/map 아직"
timeout 6 ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | grep -m1 Translation
