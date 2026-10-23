#!/usr/bin/env bash
# 발표 시각 자료 묶음 (컨테이너 안): 집 월드 → 집 전경·로봇·카메라·RViz 센서 화면 → TF 화면 → 덧씌우기 지도 그리기(빨리 감기 영상·지도)
# → 길찾기 다섯 목표(빨리 감기 영상). 결과 /home/dev/ws_official/compare/scenes/ (호스트에서 보임)
source /home/dev/ws/install/setup.bash; source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; CFG=/home/dev/ws_official/src/rospider_virtual_hw/config
export OUT=/home/dev/ws_official/compare/scenes; mkdir -p $OUT
export DISPLAY=:99
$T/stack.sh stop >/dev/null 2>&1; sleep 3
$T/stack.sh world world:=tb3_house x:=-1.0 y:=0.45; sleep 30
$T/capture.sh gazebo; sleep 5
$T/stack.sh robot official_ekf:=false; sleep 45
for i in $(seq 1 120); do grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null && break; sleep 1; done
python3 $T/walk_check.py --vx 0.03 --seconds 3 >/dev/null
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
$T/stack.sh overlay odom:=leg; sleep 8
echo "== house $(date)"; $T/scenes.sh house
echo "== tf $(date)"; $T/capture.sh rviz $CFG/capture_tf.rviz; sleep 8; VIEW=rviz $T/capture.sh still $OUT/tf.png
$T/capture.sh rviz $CFG/capture_tf_top.rviz; sleep 8; VIEW=rviz $T/capture.sh still $OUT/tf_top.png
ros2 run tf2_tools view_frames -o $OUT/frames >/dev/null 2>&1; (cd $OUT && dot -Tpng frames.gv -o tf_tree.png 2>/dev/null || true)
echo "== walk clip $(date)"; $T/capture.sh gazebo; sleep 5; python3 $T/gz_cam.py --azimuth 200 --dist 1.2 --height 0.6 --look-z 0.1 --track --seconds 25 --rate 4 & 
python3 $T/walk_check.py --vx 0.05 --seconds 20 >/dev/null & $T/capture.sh clip $OUT/walk.mp4 20; wait
ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null
echo "== slam_ours $(date)"; $T/scenes.sh slam_ours
echo "== nav $(date)"; $T/scenes.sh nav
$T/stack.sh stop
echo "== 끝 $(date)"
