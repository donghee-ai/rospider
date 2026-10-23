#!/usr/bin/env bash
# 에이전트 응답 시간 — 지시 하나에 걸린 벽시계와 도구(exec) 호출 횟수. 로봇 스택·노드·게이트웨이가 떠 있어야.
#   agent_timing.sh            결과: compare/scenes/agent_timing.txt
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
OUT=/home/dev/ws_official/compare/scenes/agent_timing.txt
LOG=/tmp/openclaw_gateway.log
ask() {   # 이름 지시
	local before=$(grep -ac "tool.*exec\|exec.*tool" "$LOG" 2>/dev/null)
	local t0=$(date +%s)
	local reply=$(timeout 600 openclaw agent --agent main --message "$2" 2>&1 | tail -n 3 | tr "\n" " " | cut -c1-240)
	local t1=$(date +%s)
	local after=$(grep -ac "tool.*exec\|exec.*tool" "$LOG" 2>/dev/null)
	echo "$1: $((t1 - t0)) s, exec 로그 줄 $((after - before)) | $reply"
}
{
echo "=== 에이전트 응답 시간 $(date +%T) (Opus 5.5, thinking low, 한 번 부르면 끝나는 스킬)"
ask "걷기" "앞으로 3초 걸어."
ask "센서" "앞에 뭐 있어? 한 문장으로."
ask "사진" "사진 찍어서 뭐가 보이는지 한 문장으로 말해 줘."
ask "장소" "북동쪽 방으로 가. 도착하면 한 줄로 알려 줘."
echo "=== 끝 $(date +%T)"
} 2>&1 | tee "$OUT"
