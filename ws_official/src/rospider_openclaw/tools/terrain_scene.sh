#!/usr/bin/env bash
# 장면 7 — 다리 로봇의 강점: 공식 보행으로 험지 월드의 계단(30 mm×3)·경사(15°)를 지나며 IMU 롤·피치를 기록하고 화면을 녹화한다.
#   terrain_scene.sh stairs|slope|both     결과: ~/ws_official/compare/scenes/terrain_<줄>.{mp4,imu.csv,log}
#   GAIT=traveling HEIGHT=45 STRIDE=45 terrain_scene.sh both   공식 traveling(발 들기·보폭 지정)으로. TAG=<접미사>로 파일 이름 구분
#   FOOT=45 terrain_scene.sh both                             cmd_vel 길 그대로, 발 들기만 공식 API로 45 mm (foot_lift.py)
#   STAIRS_SECONDS=60 SLOPE_SECONDS=50                        줄 시간(벽시계). 실시간 비율 0.9면 경사 줄은 25 s면 판 끝(0.5 m 평지)까지 간다 — 더 길면 떨어져 뒤집힌다 (실험-0026)
# 먼저 험지 월드: stack.sh world world:=terrain  (집 월드가 떠 있으면 stack.sh stop 뒤). 로봇 스택은 여기서 띄운다.
# 줄 자리(월드, rospider_gazebo/worlds/rospider_terrain.sdf): 계단 y −1.0(x 1.0~1.5, 한 단 30 mm·디딤 0.25 m), 경사 15° y −2.6(x 0.5~1.0, 그 뒤 평지 0.5 m)
# 공식 cmd_vel 보행은 발을 20 mm 든다(step_controller cmd_height, 예제 traveling은 30). 통과 여부는 참값 z·롤·피치로 판정(실험-0014와 같은 기준: 끝까지 기울기 45° 미만).
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
OUT=/home/dev/ws_official/compare/scenes; mkdir -p "$OUT"
lane() {   # 이름 y 길이(m) 초
	local name="$1${TAG:-}" y="$2" seconds="$3"
	python3 $T/reset_pose.py 0.0 "$y" 0 >/dev/null; sleep 3
	python3 $T/walk_check.py --vx 0.0 --seconds 1 >/dev/null
	python3 $T/reset_pose.py 0.0 "$y" 0 >/dev/null; sleep 3
	python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.3 --height 0.6 >/dev/null 2>&1
	python3 $T/gz_cam.py --fixed-yaw --azimuth 300 --dist 1.3 --height 0.6 --track --seconds "$seconds" --rate 4 >/dev/null 2>&1 &
	# IMU 롤·피치·참값 z를 10 Hz로 CSV에
	python3 - "$OUT/terrain_$name.imu.csv" "$seconds" <<'PY' &
import csv, math, sys, time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
out, seconds = sys.argv[1], float(sys.argv[2])
rclpy.init(); n = Node('terrain_log'); last = {}
n.create_subscription(Imu, '/imu', lambda m: last.__setitem__('imu', m), 10)
n.create_subscription(Odometry, '/sim/ground_truth', lambda m: last.__setitem__('gt', m), 10)
def rp(q):
	gx = 2 * (q.x * q.z - q.w * q.y); gy = 2 * (q.w * q.x + q.y * q.z); gz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z
	bx, by = gy, -gx   # imu_link yaw -90°
	return math.degrees(math.atan2(by, gz)), math.degrees(math.atan2(-bx, math.hypot(by, gz)))
with open(out, 'w', newline='') as f:
	w = csv.writer(f); w.writerow(['t', 'roll_deg', 'pitch_deg', 'x', 'y', 'z'])
	t0 = time.time()
	while time.time() - t0 < seconds:
		rclpy.spin_once(n, timeout_sec=0.1)
		if 'imu' in last and 'gt' in last:
			r, p = rp(last['imu'].orientation); g = last['gt'].pose.pose.position
			w.writerow([round(time.time() - t0, 2), round(r, 2), round(p, 2), round(g.x, 3), round(g.y, 3), round(g.z, 3)])
		time.sleep(0.1)
PY
	LOG=$!
	$T/capture.sh clip "$OUT/terrain_$name.mp4" "$seconds" > /dev/null 2>&1 &
	REC=$!
	if [ "${GAIT:-cmd_vel}" = traveling ]; then
		# 공식 traveling 서비스로 발 들기(height)·보폭(stride)을 직접 준다 — cmd_vel 경로의 기본 발 들기로는 30 mm 계단을 못 넘었다(1판)
		python3 - "$seconds" "${HEIGHT:-45}" "${STRIDE:-45}" > "$OUT/terrain_$name.log" 2>&1 <<'PY'
import sys, time, rclpy
from controller.controller_client import ControllerClient
seconds, height, stride = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rclpy.init(); c = ControllerClient(); time.sleep(1.5)   # 퍼블리셔가 붙을 때까지
c.traveling(gait=2, stride=stride, height=height, direction=0.0, rotation=0.0, time=1.0, steps=0, interrupt=True, relative_height=True)
print(f'traveling gait 2 stride {stride} height {height} steps 0 (계속) {seconds}s')
time.sleep(seconds)
c.traveling(gait=-2, time=1, steps=0)
PY
	else
		python3 $T/walk_check.py --vx 0.05 --seconds "$seconds" > "$OUT/terrain_$name.log" 2>&1
	fi
	ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
	wait $LOG $REC 2>/dev/null
	python3 - "$OUT/terrain_$name.imu.csv" <<'PY'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))
if rows:
	r = [abs(float(x['roll_deg'])) for x in rows]; p = [abs(float(x['pitch_deg'])) for x in rows]
	print(f"{sys.argv[1].split('/')[-1]}: 끝 x {float(rows[-1]['x']):.2f} z {float(rows[-1]['z']):.3f} | 최대 |롤| {max(r):.1f}° 최대 |피치| {max(p):.1f}°")
PY
}
$T/stack.sh stop-robot >/dev/null 2>&1
python3 $T/reset_pose.py 0 0 0 >/dev/null
$T/stack.sh robot; sleep 40
# /imu는 자이로 편향 보정이 끝나야 나온다 (compare.sh와 같은 대기, 최대 180 s) — 1판은 안 기다려 IMU CSV가 비었다
for i in $(seq 1 180); do grep -q "자이로 편향 \[" /tmp/robot.log 2>/dev/null && break; sleep 1; done
if [ -n "${FOOT:-}" ]; then python3 $T/foot_lift.py --height "$FOOT"; fi   # cmd_vel 길의 발 들기를 공식 API로 (기본 20 mm)
$T/capture.sh gazebo >/dev/null 2>&1; sleep 5
case "${1:-both}" in
	stairs) lane stairs -1.0 "${STAIRS_SECONDS:-60}" ;;
	slope) lane slope -2.6 "${SLOPE_SECONDS:-50}" ;;
	both) lane stairs -1.0 "${STAIRS_SECONDS:-60}"; lane slope -2.6 "${SLOPE_SECONDS:-50}" ;;
esac
ls -la "$OUT" | grep terrain_
