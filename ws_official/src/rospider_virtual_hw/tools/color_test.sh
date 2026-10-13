#!/usr/bin/env bash
# 공식 색 앱 점검 (시험용): 시뮬판 LAB 값 재기 → 물체 추적(빨강) → 라인 추종(검정).
# 먼저: stack.sh world world:=$(ros2 pkg prefix rospider_virtual_hw)/share/rospider_virtual_hw/worlds/rospider_color.sdf
#       stack.sh robot
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
LAB=/home/dev/ws_official/src/rospider_virtual_hw/config/lab_tool/lab_config.yaml
reset() { python3 $T/reset_pose.py "$1" "$2" "$3" >/dev/null; sleep 3; }
arm() {  # 공식 색 앱이 들어갈 때 잡는 팔 자세 (object_tracking·line_following enter)
  ros2 topic pub --once /servo_controller servo_controller_msgs/msg/ServosPosition \
    "{duration: 1.0, position_unit: pulse, position: [{id: 24, position: 500.0}, {id: 23, position: 500.0}, {id: 22, position: 150.0}, {id: 21, position: 130.0}, {id: 20, position: 720.0}, {id: 19, position: 500.0}]}" >/dev/null
  sleep 4  # 1 s 동안 움직이고 카메라 영상이 새로 올 때까지
}
echo "== 시뮬판 LAB 값"
# 블록마다 그쪽을 보고 0.6~0.85 m 앞에 선다 (빨강 (1.2, 0), 초록 (1.2, 0.6), 파랑 (1.2, −0.6))
reset 0.6 0 0; arm; python3 $T/lab_measure.py red --write $LAB
reset 0.6 0 0.785; arm; python3 $T/lab_measure.py green --write $LAB
reset 0.6 0 -0.785; arm; python3 $T/lab_measure.py blue --write $LAB
reset -2.0 -3.2 0; arm
python3 $T/lab_measure.py black --write $LAB
ls -la /home/ubuntu/software/lab_tool/lab_config.yaml

echo "== 물체 추적 (공식 app object_tracking, 빨강)"
reset 0.3 0.15 0
nohup ros2 run app object_tracking > /tmp/object_tracking.log 2>&1 &
sleep 8
timeout 70 python3 $T/app_client.py object_tracking --bool --mode 1 --color red --seconds 40 2>/dev/null | tail -4
echo "빨간 블록은 (1.2, 0.0)"
pkill -f "[a]pp/object_tracking"

echo "== 라인 추종 (공식 app line_following, 검정)"
reset -2.5 -3.2 0
nohup ros2 run app line_following > /tmp/line_following.log 2>&1 &
sleep 8
timeout 90 python3 $T/app_client.py line_following --bool --mode 1 --color black --seconds 60 2>/dev/null | tail -6
echo "선은 y −3.2 (x −3~3)"
pkill -f "[a]pp/line_following"
