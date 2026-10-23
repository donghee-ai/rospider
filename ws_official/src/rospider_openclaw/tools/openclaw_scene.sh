#!/usr/bin/env bash
# 장면 5 — OpenClaw 에이전트에게 한국어로 시키고 대화 기록을 남긴다 (로봇 스택 + nodes + gateway가 떠 있어야).
#   openclaw_scene.sh "<지시>" [이름]        결과: ~/ws_official/compare/scenes/openclaw_<이름>.txt (+ 참값 자리 전·후)
#   openclaw_scene.sh default                기본 지시 셋을 차례로
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
OUT=/home/dev/ws_official/compare/scenes; mkdir -p "$OUT"
gt() { timeout 5 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " "; }
ask() {   # 지시 이름
	local text="$1"
	local name="$2"
	local f="$OUT/openclaw_$name.txt"
	{ echo "### $(date +%T) 지시: $text"; echo "전: $(gt)"; } | tee "$f"
	timeout 900 openclaw agent --agent main --message "$text" 2>&1 | tee -a "$f"
	{ echo "후: $(gt)"; echo; } | tee -a "$f"
}
case "${1:-}" in
	default)
		ask "앞에 뭐가 있는지 센서로 확인하고, 0.5 m 이상 비어 있으면 앞으로 3초 걸은 뒤 멈춰. 그리고 사진을 찍어서 뭐가 보이는지 한국어로 두 문장으로 말해 줘." sense_walk_look
		ask "갈 수 있는 장소 목록을 알려 주고, 북동쪽 방으로 가서 도착하면 사진을 찍어 설명해 줘. 도착할 때까지 상태를 확인하면서 기다려." goto_ne
		;;
	"") sed -n 2,4p "$0"; exit 1 ;;
	*) ask "$1" "${2:-custom}" ;;
esac
