#!/usr/bin/env bash
# 직접 조종 지도 마무리: Cartographer 궤적 닫기 → 저장 → 채점. 인자: 이름 (기본 manual_tb3)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
NAME="${1:-manual_tb3}"
OUT=/home/dev/ws_official/compare/$NAME
timeout 20 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" >/dev/null 2>&1
sleep 8
timeout 60 ros2 run nav2_map_server map_saver_cli -f "$OUT" 2>&1 | grep -E "saved|fail"
W=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_tb3_house.sdf
# IMU 변형은 지도 틀이 imu_link(yaw −90°) 기준이라 시작 각도를 −90°로 준다
for yaw in -1.5708 0; do
	echo "== 시작 yaw $yaw"
	timeout 180 ros2 run rospider_navigation map_check "$OUT.yaml" --world "$W" \
		--start -1.0 0.45 $yaw --align 2>&1 | tail -2
done
