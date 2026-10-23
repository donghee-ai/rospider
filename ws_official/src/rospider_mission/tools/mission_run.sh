#!/usr/bin/env bash
# 임무 시나리오 한 판 — 집 월드 + 로봇 스택 + 덧씌우기 Nav2(지도) + 임무 스택(mission.launch.py) + 녹화.
#   mission_run.sh [시나리오=house_tour] [auto=true|false]
# auto=false면 mission_director가 첫 단계 앞에서 멈추고, OpenClaw(스킬 rospider-mission)나
# `ros2 service call /mission_director/next std_srvs/srv/Trigger`로 한 단계씩 간다 (대화 진행).
# 결과: ~/rospider_voice/mission/<시나리오>_<시각>.md (보고서), 사진, compare/scenes/mission_<시나리오>.mp4, 상태 로그.
# 월드가 떠 있지 않으면 띄운다. 끝나도 스택은 남겨 둔다 (대화를 이어 가려고). 끄기: stack.sh stop
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; P=/home/dev/ws_official/src/rospider_openclaw/tools
SCN="${1:-house_tour}"; AUTO="${2:-true}"
MAP=/home/dev/ws/install/rospider_navigation/share/rospider_navigation/maps/tb3_house.yaml
OUT=/home/dev/ws_official/compare/scenes; mkdir -p "$OUT"
export ROSPIDER_LLM_PROVIDER="${ROSPIDER_LLM_PROVIDER:-openclaw}"
echo "=== 임무 $SCN auto=$AUTO $(date +%T)"
timeout 5 ros2 node list 2>/dev/null | grep -q sim_controller_manager || { $T/stack.sh world world:=tb3_house x:=-1.0 y:=0.45; sleep 25; }
$T/stack.sh stop-overlay >/dev/null 2>&1; $T/stack.sh stop-robot >/dev/null 2>&1
pkill -9 -f "rospider_openclaw/[c]law_" 2>/dev/null; pkill -9 -f "[s]emantic_mapper" 2>/dev/null
pkill -9 -f "large_models_examples/[n]avigation_controller" 2>/dev/null; pkill -9 -f "[m]ission_director" 2>/dev/null
python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 2
$T/stack.sh robot official_ekf:=false; sleep 40
for i in $(seq 1 180); do grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null && break; sleep 1; done
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null; python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
$T/stack.sh overlay odom:=leg nav:=legged map:="$MAP"; sleep 30
pgrep -f "openclaw [g]ateway run" >/dev/null || { $P/openclaw_run.sh gateway >/dev/null; for i in $(seq 1 60); do grep -aq "\[gateway\] ready" /tmp/openclaw_gateway.log && break; sleep 1; done; }
rm -f ~/rospider_voice/semantic_map.yaml   # 기억은 지도 틀 좌표 — 지난 판(다른 지도)의 것을 지운다
nohup ros2 launch rospider_mission mission.launch.py scenario:="$SCN" auto:="$AUTO" > /tmp/mission.log 2>&1 &
sleep 12
$T/capture.sh gazebo >/dev/null 2>&1; sleep 4
python3 $T/gz_cam.py --azimuth 35 --dist 1.3 --height 0.7 >/dev/null 2>&1
python3 $T/gz_cam.py --azimuth 35 --dist 1.3 --height 0.7 --track --seconds 1500 --rate 2 >/dev/null 2>&1 &
$T/capture.sh lapse "$OUT/mission_${SCN}_lapse.mp4" 1500 > /tmp/mission_lapse.log 2>&1 &
LAPSE=$!
echo "상태: ros2 topic echo /rospider/mission/status  |  로그 /tmp/mission.log"
if [ "$AUTO" = true ]; then
	for i in $(seq 1 90); do
		sleep 20
		st=$(timeout 5 ros2 topic echo --once /rospider/mission/status --field data 2>/dev/null | head -c 400)
		echo "$(date +%T) $st"
		echo "$st" | grep -qE '"state": "(done|aborted)"' && break
	done
	kill -INT $LAPSE 2>/dev/null
	echo "=== 끝 $(date +%T)"; ls -t ~/rospider_voice/mission/*.md 2>/dev/null | head -n 1 | xargs -r cat
fi
