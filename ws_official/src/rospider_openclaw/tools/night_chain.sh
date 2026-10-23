#!/usr/bin/env bash
# 10-14 새벽 묶음: 장면 2 재시도 → 험지 장면 7 → 집 월드 복귀 → 탐색 2판(KEEP) + 기본 설정 재생 → 의미 지도 질의.
# 각 단계는 독립 스크립트. 로그 /tmp/night_chain.log
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; P=/home/dev/ws_official/src/rospider_openclaw/tools
export ROSPIDER_LLM_PROVIDER=openclaw
step() { echo; echo "##### $(date +%T) $*"; }

step "장면 2 재시도 (xvfb-run)"
SCENES=2 bash $P/scene124_run.sh 2>&1 | tail -n 8

step "Nav2 목표 취소·스택 정리 → 험지 월드"
timeout 10 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{}" >/dev/null 2>&1 || true
$T/stack.sh stop >/dev/null 2>&1; sleep 5
$T/stack.sh world world:=terrain; sleep 25
bash $P/terrain_scene.sh both 2>&1 | tail -n 6

step "집 월드 복귀"
$T/stack.sh stop >/dev/null 2>&1; sleep 5
$T/stack.sh world world:=tb3_house x:=-1.0 y:=0.45; sleep 25

step "탐색 2판 (좌표 고침, KEEP=1) + 3분 뒤 기본 설정 재생(기록 r1)"
( sleep 180; cd /home/dev/ws_official/compare/replay; rm -f explore_r1_base.*; BAG_DOMAIN=23 nice -n 15 bash $T/bag_slam.sh /home/dev/ws_official/compare/bags/explore_imu_tb3_r1 none explore_r1_base 2 > explore_r1_base.run.log 2>&1; echo "재생 base: $(cat explore_r1_base.score)" ) &
KEEP=1 bash $P/explore_run.sh explore_imu_tb3_r2 tb3_house 30 2>&1 | tail -n 6

step "의미 지도 질의 — box"
bash $P/semantic_query_scene.sh box 2>&1 | tail -n 25
wait
step "끝"
