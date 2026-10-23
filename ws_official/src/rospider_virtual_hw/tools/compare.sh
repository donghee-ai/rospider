#!/usr/bin/env bash
# 공정 비교 한 판 (실험-0025): 같은 길·같은 채점으로 지도(SLAM) 또는 길찾기(Nav2).
#   compare.sh slam <official|overlay> <tb3_house|aws_small_house> <판 이름>
#   compare.sh nav  <official|overlay> tb3_house <판 이름>
# official = 공식 그대로 (공식 EKF rf2o+IMU, slam_toolbox 공식 설정 / 공식 Nav2 DWB)
# overlay_ours = 시뮬용 보행 모드 — 예전 보행 노드(궤적 직접·명령 0이면 쉼·명령 적분 오도메트리) + 공식 뼈대 나머지. 월드를 legs:=trajectory 로 띄운다
# overlay_truth = 진단 — 시뮬 참값을 오도메트리로 (truth_odom.py, EKF 없음). 10-15 밤에 compare.sh에 넣음 (그 전엔 묶음 스크립트가 따로)
# overlay  = 덧씌우기 (odom:=leg, slam:=cartographer / nav:=legged)
# 길찾기 지도는 모두 같은 지도(예전 스택 maps/tb3_house)를 쓴다 — 위치 추정·주행만 견준다.
# 먼저: stack.sh world world:=<월드> x:= y:= (월드는 띄워 둔다). 결과 한 줄을 $OUT/results.tsv에 덧붙인다.
# 판 동안 Gazebo 실시간 비율을 5초마다 적는다 ($OUT/<판>.rtf).
# 판마다 남기는 것: 결과 한 줄(results.tsv), 지도(slam), 길찾기 로그, 실시간 비율, 기록(bag, BAG=0이면 안 함), 그림 <판>.png (run_plot.py)
# 환경변수: POSE=<공식 내장 자세> (서고 나서 /controller/set_pose_1), SLAM_EXTRA=<lua 이름> (덧씌우기 Cartographer에 덧붙임), ARM=slam (공식 조이스틱의 지도 그리기 팔 자세), FOOT=<mm> (cmd_vel 발 들기, 공식 기본 20), PERIOD=<s> (걸음 주기), ROUTE_GAIT=traveling ROUTE_STRIDE_MM=15 (길 따라가기를 공식 traveling 보행으로 느리게 — 지도 그릴 때)
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
OUT="${OUT:-/home/dev/ws_official/compare}"
KIND="$1"; STACK="$2"; WORLD="$3"; TAG="$4"
NAME="${KIND}_${STACK}_${WORLD}_${TAG}"
mkdir -p "$OUT"
case "$WORLD" in
	tb3_house) X=-1.0; Y=0.45 ;;
	aws_small_house) X=0.0; Y=0.0 ;;
	*) echo "월드: tb3_house | aws_small_house"; exit 1 ;;
esac
SDF=$(ros2 pkg prefix rospider_gazebo)/share/rospider_gazebo/worlds/rospider_$WORLD.sdf
NAVMAP=$(ros2 pkg prefix rospider_navigation)/share/rospider_navigation/maps/tb3_house.yaml
stop_all() {
	timeout 5 ros2 topic pub -w 0 -t 3 -r 5 /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1   # -w 0: 받는 쪽이 없어도 기다리지 않음
	pkill -INT -f "[r]os2 bag record -o $OUT/bags"; sleep 2
	pkill -f "[c]md_relay_tool"; pkill -f "[t]ruth_odom.py"   # 진단용 정답 오도메트리도
	pkill -INT -f "[s]lam_base.launch"; pkill -INT -f "[b]ringup.launch.py map"
	sleep 2
	# 공식 Nav2는 노드 묶음 하나(component_container_isolated)라 이름으로 안 잡힌다 —
	# 안 끄면 다음 판의 Nav2와 겹쳐 바로 실패한다 (실험-0025 덧씌우기 길찾기 2판 무효)
	for p in "[s]lam_toolbox" "[a]mcl" "[c]ontroller_server" "[p]lanner_server" "[b]t_navigator" \
		"[b]ehavior_server" "[s]moother_server" "[w]aypoint_follower" "[v]elocity_smoother" \
		"[l]ifecycle_manager" "[m]ap_server" "[c]omponent_container_isolated"; do pkill -9 -f "$p"; done
	$T/stack.sh stop-overlay >/dev/null 2>&1
	$T/stack.sh stop-robot >/dev/null 2>&1
}
reset() { python3 $T/reset_pose.py "$X" "$Y" 0 >/dev/null; sleep 3; }
stop_all
if [ "$STACK" = overlay_ours ]; then   # 궤적 제어기는 명령이 없으면 다리가 풀려 로봇이 주저앉고(정강이 메시가 바닥에 깔려 RTF 0.1) — 보행 노드를 먼저 띄워 세운다
	$T/stack.sh overlay odom:=gait gait:=ours; sleep 10
fi
reset
# overlay_imu 같은 변형 이름(접미사)도 덧씌우기로 다룬다
if [ "${STACK%%_*}" = overlay ]; then $T/stack.sh robot official_ekf:=false ${ROBOT_EXTRA:-}; else $T/stack.sh robot ${ROBOT_EXTRA:-}; fi   # ROBOT_EXTRA=sensors:=isaac (Isaac 백엔드)
sleep 40
# 자이로 편향 보정이 끝날 때까지 기다린다 (기동 직후 시뮬이 느려 보드가 IMU를 늦게 내고, 그 뒤 10 s 평균 — 실험-0025).
# 걷기 시작 전에 끝나야 보정값에 걸음이 안 섞인다. 최대 180 s
for i in $(seq 1 180); do grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null && break; sleep 1; done
grep "자이로 편향 \[" /tmp/robot.log | tail -1 | cut -c1-160
python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null   # 공식 기본 자세로 서게
if [ -n "${FOOT:-}${PERIOD:-}" ]; then   # cmd_vel 보행의 발 들기(mm)·걸음 주기(s)를 공식 API(traveling gait+10)로 바꿈 — 기본 20 mm·1.0 s (foot_lift.py)
	python3 $T/foot_lift.py --height "${FOOT:-20}" --period "${PERIOD:-1.0}"   # 지도 그릴 때는 PERIOD로 느리게 (실험-0026: 공식 보행은 cmd_vel을 줄여도 60 mm/s 아래로 안 내려간다)
fi
if [ -n "${POSE:-}" ]; then   # 공식 내장 자세 (예: POSE=SLAM_POSE — 조이스틱이 지도 그리기 전에 쓰는 높이 100 mm 자세)
	ros2 service call /controller/set_pose_1 kinematics_msgs/srv/SetPose1 "{pose: '$POSE', duration: 2.0}" >/dev/null 2>&1
	sleep 4
fi
if [ "${ARM:-}" = slam ]; then   # 공식 조이스틱이 지도 그리기 때 두는 팔 자세 (peripherals/joystick_control.py start_callback, rtabmap 아닐 때)
	ros2 topic pub --once /servo_controller servo_controller_msgs/msg/ServosPosition "{duration: 1.0, position_unit: 'pulse', position: [{id: 19, position: 500.0}, {id: 20, position: 720.0}, {id: 21, position: 130.0}, {id: 22, position: 150.0}, {id: 23, position: 500.0}, {id: 24, position: 500.0}]}" >/dev/null 2>&1
	sleep 2
fi
reset
( while true; do
	timeout 4 ign topic -e -t /stats -n 1 2>/dev/null | awk '/real_time_factor/ {print $2}'
	sleep 5
done ) > "$OUT/$NAME.rtf" &
RTF_PID=$!
if [ "${BAG:-1}" = 1 ]; then   # 기록(bag): 센서·오도메트리·참값·TF·Nav2 경로 — 나중에 재생·그림 (BAG=0이면 끔)
	mkdir -p "$OUT/bags"; rm -rf "$OUT/bags/$NAME"
	nohup ros2 bag record -o "$OUT/bags/$NAME" /scan /scan_raw /imu /imu_corrected /odom /odom_leg /odom_rf2o \
		/tf /tf_static /sim/ground_truth /controller_manager/servo_states /controller/cmd_vel /cmd_vel \
		/plan /local_plan /amcl_pose /goal_pose /initialpose > "$OUT/$NAME.bag.log" 2>&1 &
fi
START=$(date +%s)
if [ "$KIND" = slam ]; then
	if [ "$STACK" = overlay_truth ]; then   # 진단: 시뮬 참값을 /odom·TF로 (EKF·다리 오도메트리 없이) — 오도메트리 탓인지 스캔 탓인지 가른다
		nohup python3 $T/truth_odom.py > "$OUT/$NAME.truth.log" 2>&1 &
		$T/stack.sh overlay odom:=none slam:=cartographer ${SLAM_EXTRA:+slam_extra:=$SLAM_EXTRA}
	elif [ "$STACK" = overlay_ours ]; then   # 시뮬용 보행 모드: 보행·EKF는 위에서 먼저 띄웠고 여기선 SLAM만 (월드는 legs:=trajectory 로)
		nohup ros2 launch rospider_sim_overlay overlay.launch.py slam:=cartographer ${SLAM_EXTRA:+slam_extra:=$SLAM_EXTRA} > /tmp/overlay_slam.log 2>&1 &
	elif [ "${STACK%%_*}" = overlay ]; then
		$T/stack.sh overlay odom:=leg slam:=cartographer ${SLAM_EXTRA:+slam_extra:=$SLAM_EXTRA}
	else
		nohup ros2 launch slam slam_base.launch.py use_sim_time:=false enable_save:=false \
			> "$OUT/$NAME.slam.log" 2>&1 &
	fi
	nohup ros2 run rospider_sim_overlay cmd_vel_relay --ros-args -r __node:=cmd_relay_tool > /tmp/relay.log 2>&1 &
	sleep 10
	ros2 run rospider_navigation route_drive "$WORLD" --save "$OUT/$NAME" > "$OUT/$NAME.log" 2>&1
	SCORE=$(ros2 run rospider_navigation map_check "$OUT/$NAME.yaml" --world "$SDF" \
		--start "$X" "$Y" 0 --align 2>&1 | tail -1)
	RESULT=$(echo "$SCORE" | grep -oE "정밀도 [0-9.]+%, 재현율 [0-9.]+%")
else
	if [ "$STACK" = overlay_ours ]; then   # 시뮬용 보행 모드로 길찾기 (보행·EKF는 먼저 떠 있다)
		nohup ros2 launch rospider_sim_overlay overlay.launch.py nav:=legged map:="$NAVMAP" > /tmp/overlay_nav.log 2>&1 &
	elif [ "${STACK%%_*}" = overlay ]; then
		$T/stack.sh overlay odom:=leg nav:=legged map:="$NAVMAP"
	else
		nohup ros2 launch /home/ubuntu/ros2_ws/src/navigation/launch/include/bringup.launch.py \
			map:="$NAVMAP" use_teb:=false use_sim_time:=false rtabmap:=false \
			use_namespace:=false autostart:=true > "$OUT/$NAME.nav.log" 2>&1 &
	fi
	sleep 30
	python3 -u "$(ros2 pkg prefix rospider_navigation)/lib/rospider_navigation/nav_check" \
		"$WORLD" --map-origin "$X" "$Y" 0 > "$OUT/$NAME.log" 2>&1
	ERRS=$(grep -oE "오차 [0-9.]+ cm" "$OUT/$NAME.log" | awk '{printf "%s ", $2}')
	RESULT="$(tail -1 "$OUT/$NAME.log") | 오차 ${ERRS}"
fi
MIN=$(( ($(date +%s) - START) / 60 ))
kill "$RTF_PID" 2>/dev/null
RTF=$(awk 'NF {s+=$1; n++; if (min=="" || $1<min) min=$1} END {if (n) printf "%.3f\t%.3f", s/n, min}' "$OUT/$NAME.rtf")
stop_all
printf '%s\t%s\t%s\t%s\t%s\t%s\t%s분\t%s\n' "$(date +%m-%d_%H:%M)" "$KIND" "$STACK" "$WORLD" "$TAG" \
	"$RESULT" "$MIN" "$RTF" | tee -a "$OUT/results.tsv"
python3 $T/run_plot.py "$OUT/$NAME" --world "$SDF" --start "$X" "$Y" 0 --title "$NAME — $RESULT" > /dev/null 2>&1 || echo "그림 실패: $NAME"
