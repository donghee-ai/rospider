#!/usr/bin/env bash
# 보고·강의용 장면 녹화 (컨테이너 안에서). 결과는 $OUT (기본 /tmp/scenes).
#   scenes.sh hero | walk           아무 월드 (로봇 스택이 떠 있어야 함)
#   scenes.sh line | track          색 시험 방 (rospider_color.sdf)
#   scenes.sh house | slam_ours | slam_official | nav    집 월드 (tb3_house, 시작 -1.0 0.45)
#   (slam_*·nav는 로봇 스택을 스스로 다시 띄운다)
# 먼저 capture.sh gazebo 로 캡처용 Gazebo 창을 띄워 둔다.
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
CFG=/home/dev/ws_official/src/rospider_virtual_hw/config
OUT="${OUT:-/tmp/scenes}"
mkdir -p "$OUT"
stop() { ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null; }
reset() { python3 $T/reset_pose.py "$@" >/dev/null; sleep 3; }
# 바깥 모습(Gazebo)과 앱 처리 영상(로봇 눈)을 같이 녹화하고 옆으로 붙인다. 인자: 이름 초 토픽
both() {
	python3 $T/topic_rec.py "$3" "$OUT/$1_eye.mp4" --seconds "$2" > /dev/null &
	local rec=$!
	$T/capture.sh clip "$OUT/$1_out.mp4" "$2"
	wait "$rec"   # 그냥 wait는 백그라운드 앱까지 기다려 끝나지 않는다
	ffmpeg -loglevel error -y -i "$OUT/$1_out.mp4" -i "$OUT/$1_eye.mp4" -filter_complex \
		"[0:v]scale=-2:540[a];[1:v]scale=-2:540,fps=15[b];[a][b]hstack=inputs=2" \
		-c:v libx264 -preset veryfast -crf 27 -pix_fmt yuv420p -movflags +faststart "$OUT/$1.mp4"
}
app() {  # 공식 앱 띄우기 → 들어가기·시작 (app_client) — 인자: 앱 이름, app_client 인자...
	local name="$1"; shift
	nohup ros2 run app "$name" > "/tmp/$name.log" 2>&1 &
	sleep 8
	timeout 90 python3 $T/app_client.py "$name" "$@" > "/tmp/${name}_client.log" 2>&1 &
}
case "${1:-}" in
	hero)
		python3 $T/gz_cam.py --azimuth 35 --dist 0.95 --height 0.42 --look-z 0.1
		sleep 3
		$T/capture.sh still "$OUT/hero.png" ;;
	walk)
		python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.0 --height 0.5
		sleep 2
		python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.0 --height 0.5 \
			--track --seconds 16 --rate 4 &
		(sleep 1; python3 $T/walk_check.py --vx 0.06 --seconds 12 > /tmp/walk_clip.log 2>&1) &
		$T/capture.sh clip "$OUT/walk.mp4" 15
		wait; stop ;;
	line)  # 공식 line_following, 검은 선 (y −3.2, x −3~3)
		reset -2.5 -3.2 0
		app line_following --bool --mode 1 --color black --seconds 40
		sleep 4
		python3 $T/gz_cam.py --fixed-yaw --azimuth 215 --dist 1.2 --height 0.8
		python3 $T/gz_cam.py --fixed-yaw --azimuth 215 --dist 1.2 --height 0.8 \
			--track --seconds 30 --rate 4 &
		both line 28 /line_following/image_result
		pkill -f "[a]pp/line_following"; stop ;;
	track)  # 공식 object_tracking, 빨간 블록 (1.2, 0)
		reset 0.3 0.15 0
		app object_tracking --bool --mode 1 --color red --seconds 40
		sleep 4
		python3 $T/gz_cam.py --fixed-yaw --azimuth 120 --dist 1.1 --height 0.7
		python3 $T/gz_cam.py --fixed-yaw --azimuth 120 --dist 1.1 --height 0.7 \
			--track --seconds 30 --rate 4 &
		both track 28 /object_tracking/image_result
		pkill -f "[a]pp/object_tracking"; stop ;;
	# ---- 집 월드 (stack.sh world world:=tb3_house x:=-1.0 y:=0.45) ----
	house)  # 집 전체를 비스듬히 위에서 + 센서 화면(RViz) + 로봇 카메라 한 장
		python3 $T/gz_cam.py --fixed-yaw --azimuth 200 --dist 4.5 --height 6.5 --look-z 0
		sleep 3
		$T/capture.sh still "$OUT/house.png"
		python3 $T/gz_cam.py --azimuth 200 --dist 0.9 --height 0.45 --look-z 0.1
		sleep 3
		$T/capture.sh still "$OUT/house_robot.png"
		python3 $T/topic_rec.py /depth_cam/rgb/image_raw "$OUT/eye.mp4" --seconds 1 >/dev/null
		ffmpeg -loglevel error -y -i "$OUT/eye.mp4" -frames:v 1 "$OUT/eye.png"
		$T/capture.sh rviz "$CFG/capture_sensors.rviz"
		sleep 6
		VIEW=rviz $T/capture.sh still "$OUT/sensors.png"
		$T/capture.sh gazebo ;;
	slam_ours | slam_official)  # 같은 길로 한 바퀴 돌며 지도 그리기 — RViz 빨리 감기
		$T/stack.sh stop-overlay >/dev/null 2>&1
		pkill -INT -f "[s]lam_base.launch"; pkill -9 -f "[s]lam_toolbox"
		$T/stack.sh stop-robot >/dev/null 2>&1
		reset -1.0 0.45 0
		if [ "$1" = slam_ours ]; then $T/stack.sh robot official_ekf:=false; else $T/stack.sh robot; fi
		sleep 40
		python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
		reset -1.0 0.45 0
		if [ "$1" = slam_ours ]; then
			$T/stack.sh overlay odom:=leg slam:=cartographer
		else
			nohup ros2 launch slam slam_base.launch.py use_sim_time:=false enable_save:=false \
				> /tmp/slam.log 2>&1 &
		fi
		pkill -f "[c]md_relay_tool"
		nohup ros2 run rospider_sim_overlay cmd_vel_relay --ros-args -r __node:=cmd_relay_tool > /tmp/relay.log 2>&1 &
		sleep 10
		$T/capture.sh rviz "$CFG/capture_map.rviz"
		VIEW=rviz $T/capture.sh lapse "$OUT/$1.mp4" &
		local_rec=$!
		ros2 run rospider_navigation route_drive tb3_house --save "$OUT/map_${1#slam_}" \
			> "/tmp/$1.log" 2>&1
		sleep 3
		VIEW=rviz $T/capture.sh still "$OUT/$1.png"
		kill -INT "$local_rec"; wait "$local_rec"
		pkill -f "[c]md_relay_tool"; stop ;;
	nav)  # 덧씌우기 길찾기 목표 다섯 — RViz 빨리 감기
		MAP=/home/dev/ws/install/rospider_navigation/share/rospider_navigation/maps/tb3_house.yaml
		$T/stack.sh stop-overlay >/dev/null 2>&1
		pkill -INT -f "[s]lam_base.launch"; pkill -9 -f "[s]lam_toolbox"
		$T/stack.sh stop-robot >/dev/null 2>&1
		reset -1.0 0.45 0
		$T/stack.sh robot official_ekf:=false; sleep 40
		python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
		reset -1.0 0.45 0
		$T/stack.sh overlay odom:=leg nav:=legged map:="$MAP"
		sleep 30
		$T/capture.sh rviz "$CFG/capture_nav.rviz"
		VIEW=rviz $T/capture.sh lapse "$OUT/nav.mp4" &
		local_rec=$!
		python3 -u "$(ros2 pkg prefix rospider_navigation)/lib/rospider_navigation/nav_check" \
			tb3_house --map-origin -1.0 0.45 0 > /tmp/nav_scene.log 2>&1
		VIEW=rviz $T/capture.sh still "$OUT/nav.png"
		kill -INT "$local_rec"; wait "$local_rec"; stop ;;
	*) echo "usage: $0 {hero|walk|line|track|house|slam_ours|slam_official|nav}"; exit 1 ;;
esac
