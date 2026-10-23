#!/usr/bin/env bash
# 자동 탐색 한 판 — 처음 보는 집을 explore_lite가 돌며 Cartographer로 지도를 따고, 의미 지도 노드가 VLM에 묻는다.
#   explore_run.sh <판 이름> [월드=tb3_house] [분=30]
# 환경변수: GAIT=ours(시뮬용 보행 모드 — 월드를 legs:=trajectory 로 띄운 뒤; 실험-0026 ours_r3 98.8 %), SLAM_EXTRA=cartographer_imu(기본)|none|… , ROSPIDER_LLM_PROVIDER(없으면 llm.yaml auto), BAG=0이면 기록 안 함, KEEP=1이면 끝나도 스택·의미 지도 노드를 남김
# 결과: ~/ws_official/compare/<판>.{yaml,pgm,png,log,rtf,odom.csv,semantic.yaml} + results.tsv 한 줄 + bags/<판>
# compare.sh(실험-0025)와 같은 채점(map_check --align)·같은 폴더라 대본 주행 지도와 바로 견준다.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
P=/home/dev/ws_official/src/rospider_openclaw
OUT=/home/dev/ws_official/compare
NAME="$1"; WORLD="${2:-tb3_house}"; MINUTES="${3:-30}"; EXTRA="${SLAM_EXTRA:-cartographer_imu}"
case "$WORLD" in tb3_house|tb3_house_fenced) X=-1.0; Y=0.45 ;; aws_small_house) X=0.0; Y=0.0 ;; *) echo "월드?"; exit 1 ;; esac
SDF=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_$WORLD.sdf
stop_all() {
	timeout 5 ros2 topic pub -w 0 -t 3 -r 5 /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
	pkill -INT -f "[e]xplore.launch.py"; pkill -INT -f "[r]os2 bag record -o $OUT/bags"; sleep 2
	# compare.sh와 같은 목록 + map_server·amcl: 지도 있는 Nav2(장면 4·5)가 남긴 map_server가 /map에 정답 지도를 섞어
	# 탐색 2·3판 지도 점수가 가짜(99 %)가 됐다 (10-14). 탐색 전에는 지도·위치 추정 노드가 하나도 없어야 한다
	for p in "[e]xplore_lite" "[s]emantic_mapper" "[m]ap_trinary" "[c]md_vel_relay" "[c]artographer" "[s]lam_toolbox" "[a]mcl" "[m]ap_server" \
		"[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" "[b]ehavior_server" "[s]moother_server" "[w]aypoint_follower" \
		"[v]elocity_smoother" "[l]ifecycle_manager" "[c]omponent_container_isolated" "[n]avigation_controller" "rospider_openclaw/[c]law_"; do pkill -9 -f "$p"; done
	sleep 2
	if timeout 5 ros2 topic info /map 2>/dev/null | grep -q "Publisher count: [1-9]"; then echo "경고: /map 퍼블리셔가 아직 있다"; timeout 5 ros2 topic info -v /map | grep "Node name"; fi
	$T/stack.sh stop-overlay >/dev/null 2>&1
	$T/stack.sh stop-robot >/dev/null 2>&1
}
reset() { python3 $T/reset_pose.py "$X" "$Y" 0 >/dev/null; sleep 3; }
echo "=== $NAME 시작 $(date +%T) (slam_extra=$EXTRA, ${MINUTES}분)"
stop_all
if [ "${GAIT:-official}" = ours ]; then   # 시뮬용 보행 모드 (월드 legs:=trajectory): 궤적 제어기는 명령이 없으면 다리가 풀려 — 보행 노드를 순간이동 전에
	$T/stack.sh overlay odom:=gait gait:=ours; sleep 10
fi
reset
$T/stack.sh robot official_ekf:=false; sleep 40
# 먼저 공식 기본 자세로 세운다(시작 자세는 서보 떨림이 커 보정이 "아직 움직여"로 계속 미뤄졌다 — 5·6판: /imu가 안 나와 IMU 변형 Cartographer가 멈추고 EKF가 흘렀다)
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
reset
for i in $(seq 1 300); do grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null && break; sleep 1; done
if grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null; then grep "자이로 편향 \[" /tmp/robot.log | tail -n 1 | cut -c1-120
else
	echo "중단: 자이로 편향 보정이 300 s 안에 안 끝남 (/imu 없음) — $(grep -a '아직 움직여' /tmp/robot.log | tail -n 1 | cut -c1-100)"
	stop_all; exit 2
fi
rm -f ~/rospider_voice/semantic_map.yaml
if [ "${GAIT:-official}" = ours ]; then   # 보행·EKF는 먼저 떠 있다 — SLAM·Nav2만
	nohup ros2 launch rospider_sim_overlay overlay.launch.py slam:=cartographer slam_extra:=$EXTRA nav:=legged_slam > /tmp/overlay_slam.log 2>&1 &
else
	$T/stack.sh overlay odom:=leg slam:=cartographer slam_extra:=$EXTRA nav:=legged_slam
fi
sleep 30
if [ "${BAG:-1}" = 1 ]; then
	mkdir -p "$OUT/bags"; rm -rf "$OUT/bags/$NAME"
	nohup ros2 bag record -o "$OUT/bags/$NAME" /scan /scan_raw /imu /imu_corrected /odom /odom_leg /tf /tf_static \
		/sim/ground_truth /controller/servo_states /controller/cmd_vel /cmd_vel > "$OUT/$NAME.bag.log" 2>&1 &
fi
( while true; do timeout 4 ign topic -e -t /stats -n 1 2>/dev/null | awk '/real_time_factor/ {print $2}'; sleep 5; done ) > "$OUT/$NAME.rtf" &
RTF_PID=$!
python3 $T/odom_log.py "$OUT/$NAME.odom.csv" > "$OUT/$NAME.odom.txt" 2>&1 &
LOG_PID=$!
START=$(date +%s)
# 기동 순서가 중요하다 (10-13 1~3판 "Could not find nearby clear cell"): 조금 걷고 → 삼값 지도(map_trinary)를 먼저 띄우고 →
# 로봇이 선 칸이 빈 칸(0)으로 찍힐 때까지 기다린 뒤 → explore_lite. 같이 띄우면 첫 지도에 로봇 칸이 모름(-1)이라 바로 끝난다
# 라이다 시야가 240°라 제자리에서 한 바퀴 돌아 주변을 다 보게 한 뒤(2판은 지도가 작아 프런티어가 0.5 m 문턱에 못 미쳐 바로 끝났다)
python3 $T/walk_check.py --vx 0.03 --seconds 4 >/dev/null
python3 $T/walk_check.py --wz 0.3 --seconds 24 >/dev/null
nohup ros2 run rospider_openclaw map_trinary > "$OUT/$NAME.trinary.log" 2>&1 &
for i in $(seq 1 12); do
	probe=$(python3 $P/tools/explore_probe.py 2>/dev/null | tr "\n" " ")
	free=$(echo "$probe" | grep -o "빈 [0-9]*" | grep -o "[0-9]*")
	echo "$probe" | grep -q "값=0" && [ "${free:-0}" -gt 1500 ] && { echo "지도 준비: $probe"; break; }
	python3 $T/walk_check.py --wz 0.3 --seconds 6 >/dev/null
done
launch_explore() { nohup ros2 launch rospider_openclaw explore.launch.py trinary:=false >> "$OUT/$NAME.log" 2>&1 & }
launch_explore
RELAUNCHED=0
for i in $(seq 1 $((MINUTES * 2))); do
	sleep 30
	if grep -q "Exploration stopped" "$OUT/$NAME.log"; then
		if [ "$RELAUNCHED" = 0 ] && [ $i -lt 10 ]; then   # 5분 안에 끝났으면 한 번 더 (지도가 덜 생긴 것)
			echo "탐색이 일찍 끝남 — 다시 띄움 $(date +%T)"; pkill -INT -f "[e]xplore.launch.py"; sleep 3
			python3 $T/walk_check.py --vx 0.03 --seconds 4 >/dev/null; sed -i 's/Exploration stopped/Exploration stopped (1st)/' "$OUT/$NAME.log"
			launch_explore; RELAUNCHED=1; continue
		fi
		echo "탐색 끝 (프런티어 없음) $(date +%T)"; break
	fi
	gt=$(timeout 4 ros2 topic echo --once /sim/ground_truth --field pose.pose.position 2>/dev/null | tr -d "\n" | tr -s " ")
	echo "$(date +%T) $gt | 기억 $(grep -c "name:" ~/rospider_voice/semantic_map.yaml 2>/dev/null || echo 0)"
done
pkill -INT -f "[e]xplore.launch.py"; sleep 2
timeout 5 ros2 topic pub -w 0 -t 3 -r 5 /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
sleep 5
ros2 run nav2_map_server map_saver_cli -f "$OUT/$NAME" > "$OUT/$NAME.save.log" 2>&1
cp ~/rospider_voice/semantic_map.yaml "$OUT/$NAME.semantic.yaml" 2>/dev/null
MIN=$(( ($(date +%s) - START) / 60 ))
kill "$RTF_PID" 2>/dev/null; kill -INT "$LOG_PID" 2>/dev/null
SCORE=$(ros2 run rospider_navigation map_check "$OUT/$NAME.yaml" --world "$SDF" --start "$X" "$Y" 0 --align 2>&1 | tail -1)
RESULT=$(echo "$SCORE" | grep -oE "정밀도 [0-9.]+%, 재현율 [0-9.]+%")
RTF=$(awk 'NF {s+=$1; n++; if (min=="" || $1<min) min=$1} END {if (n) printf "%.3f\t%.3f", s/n, min}' "$OUT/$NAME.rtf")
if [ "${KEEP:-0}" = 1 ]; then   # KEEP=1: 스택(Cartographer 지도·Nav2)을 남겨 둔다 — 탐색 뒤 "어디 있어? 가" 질의에 바로 쓰려고
	pkill -INT -f "[r]os2 bag record -o $OUT/bags"; pkill -9 -f "[e]xplore_lite"; pkill -9 -f "[m]ap_trinary"
else
	stop_all
fi
printf '%s\t%s\t%s\t%s\t%s\t%s\t%s분\t%s\n' "$(date +%m-%d_%H:%M)" explore "overlay_$EXTRA" "$WORLD" "${NAME##*_}" \
	"$RESULT" "$MIN" "$RTF" | tee -a "$OUT/results.tsv"
python3 $T/run_plot.py "$OUT/$NAME" --world "$SDF" --start "$X" "$Y" 0 --title "$NAME — $RESULT" > /dev/null 2>&1 || echo "그림 실패"
echo "=== 끝 $(date +%T)"
