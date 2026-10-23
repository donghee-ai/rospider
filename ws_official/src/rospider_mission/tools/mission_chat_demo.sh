#!/usr/bin/env bash
# 대화로 임무를 끌고 가는 판 — mission_run.sh <시나리오> false 로 띄운 뒤(감독이 첫 단계 앞에서 멈춤):
# 사용자 역할의 한국어 지시를 OpenClaw 에이전트에게 차례로 보내고 대화 기록을 남긴다.
#   mission_chat_demo.sh [시나리오=house_tour]    결과: compare/scenes/mission_chat_<시나리오>.txt
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
SCN="${1:-house_tour}"
OUT=/home/dev/ws_official/compare/scenes/mission_chat_$SCN.txt
gt() { timeout 5 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " "; }
say() {   # 사용자 말
	local t0=$(date +%s)
	echo; echo "👤 $(date +%T) $1"
	timeout 900 openclaw agent --agent main --message "$1" 2>&1 | grep -v "^$" | sed "s/^/🤖 /" | cut -c1-400
	echo "   ($(( $(date +%s) - t0 )) s, 로봇 $(gt))"
}
{
echo "=== 대화 진행 판 $SCN $(date +%T)"
say "집 둘러보기 시나리오($SCN)를 시작해. 단계 목록을 짧게 알려 줘."
total=$(python3 /home/dev/.openclaw/workspace/skills/rospider-mission/scripts/mission.py --status 2>/dev/null | python3 -c "import sys,json; print(json.load(sys.stdin).get('total', 11))")
for i in $(seq 1 "$total"); do
	say "다음 단계 진행해. 끝나면 무엇을 했는지 한두 문장으로."
	st=$(python3 /home/dev/.openclaw/workspace/skills/rospider-mission/scripts/mission.py --status 2>/dev/null)
	echo "$st" | grep -qE '"state": "(done|aborted)"' && break
done
say "지금까지 어디까지 했고 결과가 어땠는지 요약해 줘."
echo "=== 끝 $(date +%T)"
} 2>&1 | tee "$OUT"
