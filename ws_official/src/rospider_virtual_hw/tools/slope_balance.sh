#!/usr/bin/env bash
# 경사판(험지 월드) 위에서 self_balancing 끔/켬 몸 기울기 (실험용). 인자: 칩 추가 회전각(°), 경사 y
# 먼저: stack.sh world world:=terrain
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
export ROSPIDER_SIM_IMU_EXTRA_YAW_DEG="$1"
Y="${2:--2.6}"
pkill -9 -f "[a]pp/self_balancing"
$T/stack.sh stop-robot >/dev/null 2>&1
$T/stack.sh robot; sleep 40
python3 $T/reset_pose.py 0 0 0 >/dev/null; sleep 3
python3 $T/walk_check.py --vx 0.03 --seconds 3 >/dev/null
python3 $T/reset_pose.py 0.75 "$Y" 0 0.08 >/dev/null; sleep 5
echo -n "끔: "; python3 $T/measure.py --settle 0 -- sleep 3 | grep "롤"
nohup ros2 run app self_balancing > /tmp/self_balancing.log 2>&1 &
sleep 8
timeout 60 python3 $T/app_client.py self_balancing --bool --mode 1 --seconds 20 | grep -E "s  자리" | tail -4 | awk '{print $(NF-2), $NF}' | tr '\n' ' '; echo
echo "IK 오류 $(grep -c 'Unreachable\|Invalid radians' /tmp/self_balancing.log)"
pkill -9 -f "[a]pp/self_balancing"
