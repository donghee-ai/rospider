#!/usr/bin/env bash
# 10-14 새벽 묶음 2: 울타리 집 월드에서 탐색 5판(KEEP) → 질의(스크립트+에이전트) → 험지 재시험(공식 traveling, 발 45 mm)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; P=/home/dev/ws_official/src/rospider_openclaw/tools
export ROSPIDER_LLM_PROVIDER=openclaw
step() { echo; echo "##### $(date +%T) $*"; }
FENCED=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_tb3_house_fenced.sdf

step "울타리 집 월드"
$T/stack.sh stop >/dev/null 2>&1; sleep 5
$T/stack.sh world world:="$FENCED" x:=-1.0 y:=0.45; sleep 25

step "탐색 5판 (울타리, KEEP=1)"
KEEP=1 bash $P/explore_run.sh explore_imu_tb3_r5 tb3_house_fenced 30 2>&1 | tail -n 12

step "질의"
bash $P/semantic_query_scene.sh box 2>&1 | tail -n 40

step "험지 재시험 (traveling, 발 45 mm)"
$T/stack.sh stop >/dev/null 2>&1; sleep 5
$T/stack.sh world world:=terrain; sleep 25
GAIT=traveling HEIGHT=45 STRIDE=45 TAG=_h45 bash $P/terrain_scene.sh both 2>&1 | tail -n 8

step "집 월드 복귀(다음 작업용)"
$T/stack.sh stop >/dev/null 2>&1; sleep 5
$T/stack.sh world world:=tb3_house x:=-1.0 y:=0.45; sleep 20
step "끝"
