#!/usr/bin/env bash
# 공식 11장(대형 모델) 노드를 가상 로봇 위에서 — 공식 파일 그대로, speech 대역으로.
#   llm_run.sh voice                 공식 음성 셋 (vocal_detect·agent_process·tts_node)
#   llm_run.sh move                  + 11.2.3 llm_control_move  (말로 걷기)
#   llm_run.sh camera                + 11.3.3 vllm_with_camera  (카메라 설명, DISPLAY=:99 창)
#   llm_run.sh nav [장소.yaml]       + 11.3.5 vllm_navigation(우리 장소 yaml) + navigation_controller (덧씌우기 Nav2가 떠 있어야)
#   llm_run.sh stop
# 말 대신 글: python3 $T/say.py "walk forward two steps"  (답은 say.py --log)
# 제공자·모델: config/llm.yaml (키는 ANTHROPIC_API_KEY / OPENAI_API_KEY, 없으면 mock)
# 먼저 stack.sh world / stack.sh robot. 로그 /tmp/llm_*.log
# (set -u 금지 — setup.bash가 COLCON_TRACE 미정의로 죽는다)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
export DISPLAY="${DISPLAY:-:99}"

voice() {
	rm -f ~/rospider_voice/in/*.txt
	nohup ros2 run large_models vocal_detect > /tmp/llm_vocal.log 2>&1 &
	nohup ros2 run large_models agent_process > /tmp/llm_agent.log 2>&1 &
	nohup ros2 run large_models tts_node > /tmp/llm_tts.log 2>&1 &
	for s in vocal_detect/enable_wakeup agent_process/set_model tts_node/init_finish; do
		timeout 30 bash -c "until ros2 service list 2>/dev/null | grep -q /$s; do sleep 0.5; done"
	done
	echo "음성 셋 준비 (speech 대역 제공자: ${ROSPIDER_LLM_PROVIDER:-auto} — auto면 ANTHROPIC_API_KEY → OPENAI_API_KEY → OpenClaw 게이트웨이 토큰 → mock 순, llm.yaml)"
}
example() {  # 이름 [인자...]
	local name="$1"; shift
	nohup ros2 run large_models_examples "$name" "$@" > "/tmp/llm_$name.log" 2>&1 &
	timeout 60 bash -c "until ros2 service list 2>/dev/null | grep -q /$name/init_finish; do sleep 0.5; done" \
		&& echo "$name 준비 — python3 $T/say.py \"...\"" || echo "$name 안 뜸: /tmp/llm_$name.log"
}
case "${1:-}" in
	voice) voice ;;
	move) voice; example llm_control_move ;;
	camera)   # 공식 예제가 cv2.imshow로 창을 연다 — :99에서 GTK 초기화가 실패해(10-14) 가상 화면(xvfb-run) 위에서 띄운다 (features_test.sh와 같게)
		voice
		nohup xvfb-run -a ros2 run large_models_examples vllm_with_camera > /tmp/llm_vllm_with_camera.log 2>&1 &
		timeout 60 bash -c "until ros2 service list 2>/dev/null | grep -q /vllm_with_camera/init_finish; do sleep 0.5; done" \
			&& echo "vllm_with_camera 준비 — python3 $T/say.py \"what do you see\"" || echo "안 뜸: /tmp/llm_vllm_with_camera.log" ;;
	nav)
		voice
		nohup ros2 run large_models_examples navigation_controller > /tmp/llm_navigation_controller.log 2>&1 &
		timeout 60 bash -c "until ros2 service list 2>/dev/null | grep -q /navigation_controller/init_finish; do sleep 0.5; done" \
			|| echo "navigation_controller 안 뜸 (Nav2가 떠 있나?)"
		# 공식 vllm_navigation을 우리 장소 yaml로 (position_dict·프롬프트만 바꿔 끼움)
		nohup python3 $T/vllm_navigation_sim.py ${2:+"$2"} > /tmp/llm_vllm_navigation.log 2>&1 &
		timeout 60 bash -c "until ros2 service list 2>/dev/null | grep -q /vllm_navigation/init_finish; do sleep 0.5; done" \
			&& echo "vllm_navigation 준비 — python3 $T/say.py \"go to the northeast room and tell me what you see\"" \
			|| echo "vllm_navigation 안 뜸: /tmp/llm_vllm_navigation.log" ;;
	stop)
		pkill -f "tools/vllm_navigation_sim.py" 2>/dev/null
		for p in navigation_controller vllm_with_camera llm_control_move; do
			pkill -f "large_models_examples/$p" 2>/dev/null; done
		pkill -f "[x]vfb-run.*vllm_with_camera" 2>/dev/null
		for p in vocal_detect agent_process tts_node; do pkill -f "large_models/$p" 2>/dev/null; done
		ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
		echo "끔" ;;
	*) sed -n 2,10p "$0"; exit 1 ;;
esac
