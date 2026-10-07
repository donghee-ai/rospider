#!/usr/bin/env bash
# 시뮬 관련 프로세스를 모두 정리한다.
#
# 왜 스크립트로 따로 두나: `docker compose exec ... pkill -f "gz sim"`처럼 한 줄로 쓰면
# pkill이 자기 자신의 명령줄까지 잡아 셸이 먼저 죽는다. 스크립트 안에서는 그 일이 없다.
#
# 남은 프로세스는 실제로 문제를 일으킨다. 예전 robot_state_publisher가 살아 있으면
# /robot_description에 엉뚱한 URDF가 같이 흘러 스폰이 그걸 집는다.
set -u

for pattern in "ign gazebo" "gz sim" "ros2 launch rospider_" parameter_bridge \
               controller_manager/spawner robot_state_publisher \
               joint_state_publisher rviz2 mj_view lib/rospider_; do
  pkill -9 -f "$pattern" 2>/dev/null || true
done

sleep 2
left=$(pgrep -f "ign gazebo|gz sim|robot_state_publisher|parameter_bridge" | wc -l)
echo "정리 완료. 남은 관련 프로세스 ${left}개"
