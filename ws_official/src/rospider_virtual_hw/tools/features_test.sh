#!/usr/bin/env bash
# 공식 기능 반입 점검 (시험용): LiDAR 따라가기·경계, 춤 셋, 비전 예제 기동.
# 먼저: stack.sh world (room) / stack.sh robot. 결과는 표준 출력.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
reset() { python3 $T/reset_pose.py "${1:-0}" "${2:-0}" "${3:-0}" >/dev/null; sleep 3; }

echo "== LiDAR 앱 (공식 app lidar_controller)"
# 따라가기·경계는 가까운 물체가 있어야 움직인다 — 기둥 pillar_0 (2.0, 1.5) 표면 약 0.5 m, 30° 비스듬히 선다 (room 월드) — 공식 따라가기는 0.6 m 안 가장 가까운 점을 0.3 m·정면 ±15°로 맞춘다
nohup ros2 run app lidar_controller > /tmp/lidar_app.log 2>&1 &
sleep 6
for mode in 2 3; do
  reset "${LIDAR_X:-1.35}" "${LIDAR_Y:-1.1}" "${LIDAR_YAW:-0.0}"
  echo "-- 모드 $mode (2 따라가기, 3 경계)"
  timeout 60 python3 $T/app_client.py lidar_app --mode $mode --seconds 30 2>/dev/null | tail -4
done
pkill -f "[a]pp/lidar_controller"

echo "== 춤 (공식 app perform_actions)"
nohup ros2 run app perform_actions > /tmp/perform.log 2>&1 &
sleep 6
for dance in dance_1 dance_2 dance_3; do
  reset
  echo "-- $dance"
  python3 $T/measure.py --settle 2 --timeout 60 -- bash -c "ros2 topic pub --once \
    /perform_actions/actions interfaces/msg/RunActionSet \
    \"{action_path: '$dance', interrupt: false}\" >/dev/null; sleep 25" | tail -3
done
grep -iE "error|exception" /tmp/perform.log | head -3
pkill -f "[a]pp/perform_actions"

echo "== 비전 예제 기동 (15 s, 살아 있나·결과 영상 주기)"
# 공식 예제는 cv2.imshow로 창을 연다 — 가상 화면(xvfb-run) 위에서. ar은 공식 launch처럼 model 인자를 준다
for ex in apriltag_recognition ar hand_detect finger_trajectory; do
  extra=""; [ "$ex" = ar ] && extra="--ros-args -p model:=bicycle"
  nohup xvfb-run -a ros2 run example $ex $extra > /tmp/ex_$ex.log 2>&1 &
  sleep 12
  out=$(ros2 topic list | grep -E "^/(apriltag_detect|ar)/image_result" | head -1)
  rate=""
  if [ -n "$out" ]; then rate=$(timeout 5 ros2 topic hz "$out" 2>/dev/null | grep -m1 average); fi
  alive=$(pgrep -f "[e]xample/$ex" >/dev/null && echo 살아있음 || echo 죽음)
  echo "-- $ex: $alive ${out:+$out $rate}"
  grep -iE "error|exception|Traceback" /tmp/ex_$ex.log | head -2
  pkill -f "[e]xample/$ex"
done
