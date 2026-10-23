#!/usr/bin/env bash
# 실험-0025 묶음 7 — 14:43 docker 중지로 끊긴 묶음 6의 나머지 (컨테이너 안에서: bash ~/ws_official/compare/batch_official7.sh)
# Cartographer+IMU → +공식 SLAM_POSE·팔 자세 → 다른 집(AWS) 공식·덧씌우기 지도
source /home/dev/ws/install/setup.bash; source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
C=/home/dev/ws_official/compare
world() { $T/stack.sh stop >/dev/null 2>&1; sleep 3; $T/stack.sh world "$@"; sleep 30; }
rm -f $C/slam_overlay_imu_tb3_house_r1.*; rm -rf $C/bags/slam_overlay_imu_tb3_house_r1   # 끊긴 판 잔재
world world:=tb3_house x:=-1.0 y:=0.45
SLAM_EXTRA=cartographer_imu $T/compare.sh slam overlay_imu tb3_house r1
SLAM_EXTRA=cartographer_imu POSE=SLAM_POSE ARM=slam $T/compare.sh slam overlay_imu_slampose tb3_house r1
world world:=aws_small_house x:=0.0 y:=0.0
$T/compare.sh slam official aws_small_house r1
$T/compare.sh slam overlay aws_small_house r1
$T/stack.sh stop
echo "== 끝 $(date)"
