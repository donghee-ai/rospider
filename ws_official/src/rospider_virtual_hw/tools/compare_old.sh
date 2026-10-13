#!/usr/bin/env bash
# 공정 비교 한 판 — 예전 스택 (ws/, rospider-dev 컨테이너, 도메인 0, 모든 노드 시뮬 시간). 실험-0025
#   compare_old.sh slam <tb3_house|aws_small_house> <판 이름>    (Cartographer + 걸음 명령 오도메트리 EKF)
#   compare_old.sh nav tb3_house <판 이름>                        (nav2_legged, 지도 maps/tb3_house)
# 공식 컨테이너와 같은 호스트 네트워크라 Gazebo 구획을 나눠 돌린다 (IGN_PARTITION=oldstack).
# rospider-dev에는 ws_official이 붙어 있지 않다 — docker cp로 넣어 돌린다.
export IGN_PARTITION=oldstack
source /home/dev/ws/install/setup.bash
OUT="${OUT:-/home/dev/ws/compare_old}"
KIND="$1"; WORLD="$2"; TAG="$3"
NAME="${KIND}_old_${WORLD}_${TAG}"
mkdir -p "$OUT"
case "$WORLD" in
	tb3_house) X=-1.0; Y=0.45 ;;
	aws_small_house) X=0.0; Y=0.0 ;;
	*) echo "월드: tb3_house | aws_small_house"; exit 1 ;;
esac
SDF=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_$WORLD.sdf
NAVMAP=$(ros2 pkg prefix rospider_navigation)/share/rospider_navigation/maps/tb3_house.yaml
stop_all() {
	pkill -INT -f "[r]os2 launch rospider_bringup sim.launch.py"; sleep 5
	pkill -9 -f "[i]gn gazebo"; pkill -9 -f "[p]arameter_bridge"; pkill -9 -f "[g]ait_node"
	pkill -9 -f "[c]artographer"; pkill -9 -f "[e]kf_node"; pkill -9 -f "[r]obot_state_publisher"
	for p in "[s]lam_toolbox" "[a]mcl" "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" \
		"[b]ehavior_server" "[s]moother_server" "[w]aypoint_follower" "[v]elocity_smoother" \
		"[l]ifecycle_manager" "[m]ap_server" "[s]im_services_node" "[s]can_level"; do pkill -9 -f "$p"; done
	sleep 2
}
stop_all
if [ "$KIND" = slam ]; then ARGS="mode:=slam mapper:=cartographer"; else ARGS="mode:=nav map:=$NAVMAP"; fi
nohup ros2 launch rospider_bringup sim.launch.py world:="$WORLD" x:="$X" y:="$Y" $ARGS \
	> "$OUT/$NAME.launch.log" 2>&1 &
sleep 45
( while true; do
	timeout 4 ign topic -e -t /stats -n 1 2>/dev/null | awk '/real_time_factor/ {print $2}'
	sleep 5
done ) > "$OUT/$NAME.rtf" &
RTF_PID=$!
START=$(date +%s)
if [ "$KIND" = slam ]; then
	ros2 run rospider_navigation route_drive "$WORLD" --save "$OUT/$NAME" > "$OUT/$NAME.log" 2>&1
	SCORE=$(ros2 run rospider_navigation map_check "$OUT/$NAME.yaml" --world "$SDF" \
		--start "$X" "$Y" 0 --align 2>&1 | tail -1)
	RESULT=$(echo "$SCORE" | grep -oE "정밀도 [0-9.]+%, 재현율 [0-9.]+%")
else
	sleep 15
	python3 -u "$(ros2 pkg prefix rospider_navigation)/lib/rospider_navigation/nav_check" \
		"$WORLD" --map-origin "$X" "$Y" 0 > "$OUT/$NAME.log" 2>&1
	ERRS=$(grep -oE "오차 [0-9.]+ cm" "$OUT/$NAME.log" | awk '{printf "%s ", $2}')
	RESULT="$(tail -1 "$OUT/$NAME.log") | 오차 ${ERRS}"
fi
MIN=$(( ($(date +%s) - START) / 60 ))
kill "$RTF_PID" 2>/dev/null
RTF=$(awk 'NF {s+=$1; n++; if (min=="" || $1<min) min=$1} END {if (n) printf "%.3f\t%.3f", s/n, min}' "$OUT/$NAME.rtf")
stop_all
printf '%s\t%s\t%s\t%s\t%s\t%s\t%s분\t%s\n' "$(date +%m-%d_%H:%M)" "$KIND" old "$WORLD" "$TAG" \
	"$RESULT" "$MIN" "$RTF" | tee -a "$OUT/results.tsv"
