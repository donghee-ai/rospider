#!/usr/bin/env bash
# 장면 5 준비·실행 — 집 월드에서 로봇 스택 + 덧씌우기 Nav2(지도 있음) + 공식 navigation_controller + OpenClaw 연결 노드 + 게이트웨이,
# 그 위에서 openclaw_scene.sh default 를 돌린다 (한국어 지시 둘, 대화 기록 compare/scenes/openclaw_*.txt).
#   scene5_run.sh            먼저 stack.sh world world:=tb3_house x:=-1.0 y:=0.45 가 떠 있어야
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; P=/home/dev/ws_official/src/rospider_openclaw/tools
MAP=/home/dev/ws/install/rospider_navigation/share/rospider_navigation/maps/tb3_house.yaml
$T/stack.sh stop-overlay >/dev/null 2>&1; $T/stack.sh stop-robot >/dev/null 2>&1
pkill -f "lib/rospider_openclaw/claw_" 2>/dev/null; pkill -f "large_models_examples/navigation_controller" 2>/dev/null
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 2
$T/stack.sh robot official_ekf:=false; sleep 40
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null; python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
$T/stack.sh overlay odom:=leg nav:=legged map:="$MAP"; sleep 30
nohup ros2 run large_models_examples navigation_controller > /tmp/scene5_navctl.log 2>&1 &
$P/openclaw_run.sh nodes
pgrep -f "openclaw gateway run" >/dev/null || { $P/openclaw_run.sh gateway >/dev/null; for i in $(seq 1 60); do grep -aq "\[gateway\] ready" /tmp/openclaw_gateway.log && break; sleep 1; done; }
sleep 5
$P/capture.sh gazebo >/dev/null 2>&1 || $T/capture.sh gazebo >/dev/null 2>&1
python3 $T/gz_cam.py --azimuth 35 --dist 1.2 --height 0.6 >/dev/null 2>&1
$T/capture.sh lapse /home/dev/ws_official/compare/scenes/openclaw_scene5_lapse.mp4 1500 > /tmp/scene5_lapse.log 2>&1 &
LAPSE=$!
$P/openclaw_scene.sh default
kill -INT $LAPSE 2>/dev/null; sleep 3
echo "=== 장면 5 끝 $(date +%T)"; ls -la /home/dev/ws_official/compare/scenes/ | grep openclaw
