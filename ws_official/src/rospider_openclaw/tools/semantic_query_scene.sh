#!/usr/bin/env bash
# 장면 6 마무리 — 탐색이 끝난 스택(KEEP=1, Cartographer 지도·Nav2·semantic_mapper 살아 있음) 위에서
# 기억한 물건을 묻고 그 앞으로 가서 사진을 찍는다. ① 스크립트로(where.py) ② OpenClaw 에이전트에게 한국어로.
#   semantic_query_scene.sh "<물건 이름>"       결과: compare/scenes/semantic_query_*.txt, openclaw_find_go.txt
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; P=/home/dev/ws_official/src/rospider_openclaw
OUT=/home/dev/ws_official/compare/scenes; mkdir -p "$OUT"
NAME="${1:-box}"
# 찾는 이름이 기억에 없으면 가장 많이 본 물건으로 대신한다 (탐색이 그 물건 근처를 안 지났을 수 있다)
source /home/dev/ws_official/install/setup.bash
if ! python3 /home/dev/ws_official/src/rospider_openclaw/skills/rospider-semantic-map/scripts/where.py "$NAME" 2>/dev/null | grep -q '"found": true'; then
	ALT=$(python3 /home/dev/ws_official/src/rospider_openclaw/skills/rospider-semantic-map/scripts/where.py --list 2>/dev/null | python3 -c "import sys,json; o=json.load(sys.stdin)['objects']; print(max(o, key=lambda x: x['seen'])['name'] if o else '')")
	[ -n "$ALT" ] && { echo "'$NAME' 기억 없음 → '$ALT'로 대신"; NAME="$ALT"; }
fi
gt() { timeout 5 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " "; }
{
echo "=== $(date +%T) 기억 목록:"; python3 $P/skills/rospider-semantic-map/scripts/where.py --list | cut -c1-600
echo "=== 찾기: $NAME"; python3 $P/skills/rospider-semantic-map/scripts/where.py "$NAME"
} 2>&1 | tee "$OUT/semantic_query_$NAME.txt"
# where.py --goto가 Nav2 액션으로 직접 보내고 도착까지 기다린다 (공식 navigation_controller는 AMCL이 없는 SLAM 모드에서 응답하지 않는다)
$P/tools/openclaw_run.sh nodes >/dev/null 2>&1
echo "=== 전: $(gt)" | tee -a "$OUT/semantic_query_$NAME.txt"
python3 $P/skills/rospider-semantic-map/scripts/where.py --goto "$NAME" 2>&1 | tee -a "$OUT/semantic_query_$NAME.txt"
echo "=== 후: $(gt)" | tee -a "$OUT/semantic_query_$NAME.txt"
$P/skills/ros2-cam-subscribe/scripts/cam_subscribe.sh 2>&1 | tail -n 1 | tee -a "$OUT/semantic_query_$NAME.txt"
# 에이전트에게도 같은 일을 한국어로
$P/tools/openclaw_scene.sh "탐색하면서 기억한 물건 중에 '$NAME'가 어디 있는지 찾아서 그 앞까지 가고, 도착하면 사진을 찍어 설명해 줘." find_go
