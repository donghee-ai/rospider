#!/usr/bin/env bash
# 이동 속도 시험 — 지도 있는 Nav2 스택(mission_run.sh 뒤 상태)에서:
#   ① Nav2 기본(0.027)으로 장소 이동 시간·오차 ② nav_speed.py 0.05 0.35로 같은 이동 ③ 시간 기반 걷기(move.py) 속도별 5 s 이동량
#   speed_test.sh            결과: compare/scenes/speed_test.txt
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools; S=/home/dev/ws_official/src/rospider_openclaw/skills
OUT=/home/dev/ws_official/compare/scenes/speed_test.txt
gt() { timeout 5 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " "; }
trip() {   # 이름 장소
	local t0=$(date +%s)
	echo "--- $1: $(gt)"
	python3 $S/claw-navigation-manager/scripts/navigate.py --go "$2" --wait 2>&1 | tail -n 1
	echo "    $(( $(date +%s) - t0 )) s → $(gt)"
}
{
echo "=== 속도 시험 $(date +%T)"
echo "## Nav2 기본 (0.027 m/s, 0.25 rad/s)"
python3 $T/nav_speed.py | tail -n 1
trip "origin→northwest" "northwest room"
echo "## Nav2 0.05 m/s, 0.35 rad/s"
python3 $T/nav_speed.py 0.05 0.35 | tail -n 1
trip "northwest→origin" "origin"
trip "origin→northwest" "northwest room"
echo "## Nav2 0.08 m/s, 0.45 rad/s"
python3 $T/nav_speed.py 0.08 0.45 | tail -n 1
trip "northwest→origin" "origin"
python3 $T/nav_speed.py | tail -n 1
echo "## 시간 기반 걷기 5 s (move.py), 참값 이동"
for v in 0.05 0.08 0.11; do
	ros2 param set /claw_move_control linear_speed $v >/dev/null
	b=$(gt); python3 $S/claw-move-control/scripts/move.py "forward 5" | tail -n 1; a=$(gt)
	python3 - "$v" "$b" "$a" <<'PY'
import re, sys, math
v, b, a = sys.argv[1], sys.argv[2], sys.argv[3]
f = lambda s: [float(x) for x in re.findall(r'[xy]:\s*(-?[\d.]+)', s)[:2]]
(bx, by), (ax, ay) = f(b), f(a)
print(f'    명령 {v} m/s: 5 s 동안 {math.hypot(ax-bx, ay-by):.2f} m')
PY
	python3 $S/claw-move-control/scripts/move.py "backward 5" >/dev/null
done
ros2 param set /claw_move_control linear_speed 0.05 >/dev/null
echo "=== 끝 $(date +%T)"
} 2>&1 | tee "$OUT"
