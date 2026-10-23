#!/usr/bin/env bash
# 장면 묶음 2: 지도 그리기(빨리 감기) → 길찾기(빨리 감기). 월드·Gazebo 창은 떠 있는 상태에서.
source /home/dev/ws/install/setup.bash; source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
export OUT=/home/dev/ws_official/compare/scenes DISPLAY=:99
pkill -f "[g]azebo -g"   # Gazebo 창은 끈다 — RViz만 녹화, 실시간 비율 확보
echo "== slam_ours $(date)"; $T/scenes.sh slam_ours
echo "== nav $(date)"; $T/scenes.sh nav
$T/stack.sh stop
echo "== 끝 $(date)"
