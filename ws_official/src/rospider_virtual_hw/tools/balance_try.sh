#!/usr/bin/env bash
# self_balancing을 IMU 칩 추가 회전각 하나로 시험한다 (실험용). 인자: 각도(°)
# 방 가운데에 세우고, 한 번 걸어 공식 기본 자세로 선 뒤 30 s 돌린다.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
export ROSPIDER_SIM_IMU_EXTRA_YAW_DEG="$1"
pkill -9 -f "[a]pp/self_balancing"
$T/stack.sh stop-robot >/dev/null 2>&1
$T/stack.sh robot; sleep 40
python3 $T/reset_pose.py 0 0 0 >/dev/null; sleep 3
python3 $T/walk_check.py --vx 0.03 --seconds 3 >/dev/null
python3 $T/reset_pose.py 0 0 0 >/dev/null; sleep 3
nohup ros2 run app self_balancing > /tmp/self_balancing.log 2>&1 &
sleep 8
timeout 80 python3 $T/app_client.py self_balancing --bool --mode 1 --seconds 30 | grep -E "s  자리" | awk '{print $(NF-2), $NF}' | tr '\n' ' '; echo
echo "IK 오류 $(grep -c 'Unreachable\|Invalid radians' /tmp/self_balancing.log)"
pkill -9 -f "[a]pp/self_balancing"
