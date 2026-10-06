#!/usr/bin/env bash
# 젠가 쌓기를 Gazebo 화면으로 본다. **컨테이너 안에서** 실행한다.
#
#   bash src/rospider_sim/tools/show_jenga.sh            # 가지런한 더미 9개 (rospider_task jenga_task)
#   bash src/rospider_sim/tools/show_jenga.sh scatter 2  # 흩뿌린 9개 (rospider_task scatter_task, seed 2)
#   bash src/rospider_sim/tools/show_jenga.sh stop       # 모두 끄기
#
# 서버(헤드리스)를 먼저 띄우고 화면 창(ign gazebo -g)을 따로 붙인다. 화면은
# DISPLAY(기본 :0)에 뜬다 — 원격에서 보려면 docs/2-우리가한것/실행방법/ko/REMOTE.md.
# 로봇 자세는 시뮬 참값을 쓴다 (실험-0008·0015). 조종이 아니라 자동이다.
MODE="${1:-jenga}"
SEED="${2:-2}"
WS=/home/dev/ws
T="$WS/src/rospider_sim/tools"

stop_all() {
	# 패턴 첫 글자를 [ ]로 감싸 이 스크립트 자신은 잡지 않는다. 상태 추정·지도(AMCL)도
	# 끈다 — 안 끄면 다시 띄울 때마다 AMCL이 하나씩 늘어 map TF를 여럿이 냈다
	for p in $(ps -eo pid,args --no-headers | awk '/[i]gn gazebo|[r]uby|[r]os2 launch|[p]arameter_bridge|[r]obot_state_pub|lib\/rospider_sim\/[g]ait_node|[i]mu_lowpass|[j]enga_task|[s]catter_task|[a]rm_pick_node|[e]kf_node|[r]f2o|[s]can_to_scan|[i]mu_filter|nav2_[a]mcl|nav2_[m]ap_server|[l]ifecycle_manager/ {print $1}'); do
		kill -9 "$p" 2>/dev/null
	done
	sleep 2
}

cd "$WS" && source install/setup.bash
export DISPLAY="${DISPLAY:-:0}"
stop_all
[ "$MODE" = stop ] && { echo "껐다"; exit 0; }

echo "1/4 시뮬 서버"
setsid nohup ros2 launch rospider_sim gazebo.launch.py gui:=false \
	world:=install/rospider_sim/share/rospider_sim/worlds/rospider_room.sdf \
	> /tmp/show_gz.log 2>&1 < /dev/null &
for _ in $(seq 60); do
	ros2 control list_controllers 2>/dev/null | grep -c active | grep -q 4 && break
	sleep 3
done

echo "2/4 보행 노드"
setsid nohup ros2 run rospider_sim gait_node --ros-args \
	--params-file src/rospider_sim/config/gait.yaml -p use_sim_time:=true \
	> /tmp/show_gait.log 2>&1 < /dev/null &
sleep 12

echo "3/4 화면 창"
setsid nohup ign gazebo -g -v1 > /tmp/show_gui.log 2>&1 < /dev/null &
sleep 20
# 화면 카메라를 로봇 앞 탑 자리로 (눈 위치 → 바라볼 점, m)
python3 - 0.45 -0.32 0.28 0.13 0.0 0.03 <<'PY'
import math, subprocess, sys
ex, ey, ez, tx, ty, tz = map(float, sys.argv[1:7])
yaw = math.atan2(ty - ey, tx - ex)
pitch = math.atan2(ez - tz, math.hypot(tx - ex, ty - ey))
cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
w, x, y, z = cy * cp, -sy * sp, cy * sp, sy * cp
subprocess.run([
	'ign', 'service', '-s', '/gui/move_to/pose', '--reqtype',
	'ignition.msgs.GUICamera', '--reptype', 'ignition.msgs.Boolean',
	'--timeout', '3000', '--req',
	f'pose: {{position: {{x: {ex}, y: {ey}, z: {ez}}}, '
	f'orientation: {{w: {w}, x: {x}, y: {y}, z: {z}}}}}'
], capture_output=True)
PY

echo "4/4 쌓기 ($MODE)"
cd "$T"
if [ "$MODE" = scatter ]; then
	ros2 run rospider_task scatter_task scatter --seed "$SEED" && \
		ros2 run rospider_task scatter_task run --scan camera
else
	ros2 run rospider_task jenga_task setup > /dev/null && \
		for k in 1 2 3 4 5 6 7 8 9; do
			ros2 run rospider_task jenga_task build --moves "$k-$k" | grep "^\["
		done
	ros2 run rospider_task jenga_task check
fi
