#!/usr/bin/env bash
# 자체 추정(/odom, /odom_leg)을 참값과 견준다: 직진·회전·옆걸음 (시험용)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
echo "== 직진 vx 0.05 × 10 s"; python3 $T/walk_check.py --vx 0.05 --seconds 10 | tail -3
echo "== 회전 wz 0.12 × 10 s"; python3 $T/walk_check.py --wz 0.12 --seconds 10 | sed -n '3p;6,7p'
echo "== 옆 vy 0.05 × 8 s"; python3 $T/walk_check.py --vy 0.05 --seconds 8 | tail -2
