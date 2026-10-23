#!/usr/bin/env bash
# 장면 1·2·4 — 공식 11장 노드(speech 대역, 제공자 openclaw=구독)를 실제 모델로 돌리고 답·화면을 남긴다.
#   scene124_run.sh [nav 목적지 문장]     로봇 스택 + 덧씌우기 Nav2(지도)가 떠 있어야 (scene5_run.sh가 띄운 상태 그대로 됨)
# 결과: compare/scenes/scene{1,2,4}_*.{txt,mp4}, 답 전체는 ~/rospider_voice/out/tts.log
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
OUT=/home/dev/ws_official/compare/scenes; mkdir -p "$OUT"
export ROSPIDER_LLM_PROVIDER="${ROSPIDER_LLM_PROVIDER:-openclaw}"
gt() { timeout 5 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " "; }
scene() {   # 번호 모드 문장 대기초 [llm_run 인자]
	local no="$1" mode="$2" text="$3" wait="$4"
	echo "=== 장면 $no ($mode) $(date +%T): $text"
	$T/llm_run.sh "$mode" | tail -n 2
	sleep 3
	python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.2 --height 0.6 >/dev/null 2>&1
	python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.2 --height 0.6 --track --seconds "$wait" --rate 2 >/dev/null 2>&1 &
	$T/capture.sh clip "$OUT/scene${no}_${mode}.mp4" "$wait" > /dev/null 2>&1 &
	local rec=$!
	{ echo "전: $(gt)"; python3 $T/say.py --wait "$wait" "$text"; echo "후: $(gt)"; } 2>&1 | tee "$OUT/scene${no}_${mode}.txt"
	wait $rec 2>/dev/null
	$T/llm_run.sh stop >/dev/null
	sleep 3
}
pkill -f "large_models_examples/[n]avigation_controller" 2>/dev/null; sleep 2
$T/capture.sh gazebo >/dev/null 2>&1; sleep 4
SCENES="${SCENES:-1 2 4}"   # 예: SCENES=2 로 하나만
for n in $SCENES; do case $n in
	1) scene 1 move "walk forward two steps, then turn left" 60 ;;
	2) scene 2 camera "what do you see in front of you?" 90 ;;
	4) scene 4 nav "${1:-go to the northwest room and tell me what you see there}" 480 ;;
esac; done
echo "=== 끝 $(date +%T)"; python3 $T/say.py --log | tail -n 6
