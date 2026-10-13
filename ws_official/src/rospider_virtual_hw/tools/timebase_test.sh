#!/usr/bin/env bash
# 시뮬 실시간 비율(RTF)을 바꿔 자체 추정(/odom, /odom_leg)이 흔들리는지 본다 (시험용).
# 공식 노드는 실물처럼 벽시계를 쓰고 Gazebo는 시뮬 시간으로 돈다 — 시뮬이 느려지면 둘이 어긋난다.
# 먼저: stack.sh world …, stack.sh robot [official_ekf:=false], (덧씌우기면) stack.sh overlay odom:=leg
# 인자: 시험할 RTF 목록 (기본 "1.0 0.6"). 끝나면 1.0으로 돌린다. 집 월드(tb3_house) 시작점 기준
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
set_rtf() {
	ign service -s /world/rospider/set_physics --reqtype ignition.msgs.Physics \
		--reptype ignition.msgs.Boolean --timeout 2000 \
		--req "max_step_size: 0.004, real_time_factor: $1" >/dev/null
}
rtf() { timeout 5 ign topic -e -t /stats -n 1 | awk '/real_time_factor/ {print $2}'; }
for r in ${1:-1.0 0.6}; do
	set_rtf "$r"; sleep 4
	echo "== RTF 목표 $r, 잰 값 $(rtf)"
	python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3   # 판마다 같은 자리 (집 월드 시작점, 앞이 비어 있음)
	echo "-- 직진 vx 0.05 × 10 s"; python3 $T/walk_check.py --vx 0.05 --seconds 10 | sed -n "2,3p;6,7p"
	python3 $T/reset_pose.py -1.0 0.45 0 >/dev/null; sleep 3
	echo "-- 회전 wz 0.12 × 10 s"; python3 $T/walk_check.py --wz 0.12 --seconds 10 | sed -n "2,3p;6,7p"
	echo "   (재는 동안 RTF $(rtf))"
done
set_rtf 1.0
