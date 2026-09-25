#!/usr/bin/env python3
"""험지 시험 (Gazebo, worlds/rospider_terrain.sdf). 줄마다 로봇을 놓고 앞으로 걷게 한다.

    ros2 launch rospider_sim gazebo.launch.py world:=.../rospider_terrain.sdf
    ros2 run rospider_sim gait_node ...          # 보행 노드 + IK 서버
    python3 terrain_test.py                       # 모든 줄
    python3 terrain_test.py step_30mm ramp_15deg  # 고른 줄만
    python3 terrain_test.py --selftest

판정 (시뮬 참값): 몸통(base_footprint)이 장애물 위로 올라가 앞면에서 0.35 m
넘게 갔고(몸 전체가 위), 높이가 장애물 높이만큼 올랐고, 기울기가 45°를 넘은 적이
없으면 통과. 공식 삼각보행 그대로다 — 몸 기울이기·발 높이 맞추기는 없다.
"""
import argparse
import math
import re
import subprocess
import sys
import time
from typing import Final, NamedTuple

import terrain_lanes

WORLD: Final[str] = 'rospider'
EDGE_X: Final[float] = 0.5  # 장애물 앞면 (월드 파일과 같게)
ON_TOP_X: Final[float] = EDGE_X + 0.35  # 몸 전체가 올라선 것으로 볼 x
FLIP_DEG: Final[float] = 45.0
STANCE_Z: Final[float] = -0.048  # 평지에 선 base_footprint 높이
RISE_SLACK: Final[float] = 0.005
# 방향을 /odom으로 붙들 때 출발 전 기다림 (순간이동 뒤 추정이 가라앉기를)
SETTLE_SECONDS: Final[float] = 3.0
SETTLE_DEG: Final[float] = 0.5
SETTLE_TIMEOUT: Final[float] = 40.0


class Lane(NamedTuple):
	"""시험 줄 하나."""

	name: str
	y: float
	height: float  # 올라설 높이 (m)
	# 몸이 위에 있다고 볼 구간 시작 x (0.3 m 폭). 계단 오르내리기는 꼭대기 평지
	top_x: float = ON_TOP_X
	# 0이 아니면 이 x까지 가야 통과 (내려오기·울퉁불퉁한 바닥 끝까지)
	end_x: float = 0.0


LANES: Final = (
	Lane('flat', 0.0, 0.0),
	*(
		Lane(f'step_{mm}mm', 1.0 + 0.8 * i, mm / 1000)
		for i, mm in enumerate((20, 30, 40, 50, 60))
	),
	Lane('stairs_3x30mm', -1.0, 0.09),
	*(
		Lane(
			f'ramp_{deg}deg', -1.8 - 0.8 * i,
			0.5 * math.sin(math.radians(deg))
		) for i, deg in enumerate((10, 15, 20, 25))
	),
	# 오르고 꼭대기 평지를 지나 내려와 뒷다리까지 바닥에 (몸 중심 +0.25 m)
	*(
		Lane(
			name, y, terrain_lanes.STAIR_STEPS * rise,
			terrain_lanes.FRONT_X +
			terrain_lanes.STAIR_STEPS * terrain_lanes.TREAD + 0.15,
			terrain_lanes.stair_end() + 0.25
		) for name, y, rise in terrain_lanes.STAIRS
	),
	*(
		Lane(
			name, y, 0.0, ON_TOP_X,
			terrain_lanes.FRONT_X + terrain_lanes.ROUGH_LENGTH + 0.25
		) for name, y, _ in terrain_lanes.ROUGH
	),
)


def robot_state() -> tuple[float, float, float, float, float, float]:
	"""로봇 참값 (x, y, z, roll, pitch, yaw) [m, rad]."""
	out = subprocess.run(
		['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
		capture_output=True,
		text=True,
		timeout=20
	).stdout
	for block in out.split('pose {')[1:]:
		if '"rospider"' not in block.split('\n')[1]:
			continue

		def value(section: str, key: str, default: float = 0.0) -> float:
			part = re.search(section + r' \{([^}]*)\}', block)
			found = re.search(
				key + r': ([-\d.e]+)', part.group(1)
			) if part else None
			return float(found.group(1)) if found else default

		x, y, z = (value('position', axis) for axis in 'xyz')
		w = value('orientation', 'w', 1.0)
		qx, qy, qz = (value('orientation', axis) for axis in 'xyz')
		roll = math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
		pitch = math.asin(max(-1.0, min(1.0, 2 * (w * qy - qz * qx))))
		yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
		return x, y, z, roll, pitch, yaw
	raise RuntimeError('로봇 자세를 못 읽었다')


def place_robot(y: float, stance_z: float = STANCE_Z) -> None:
	"""로봇을 줄 시작점(x 0)에 +x를 보게 놓는다."""
	subprocess.run(
		[
			'ign', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype',
			'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
			'--timeout', '3000', '--req',
			f'name: "rospider", position: {{x: 0.0, y: {y}, '
			f'z: {stance_z + 0.01}}}, orientation: {{w: 1.0}}'
		],
		check=True,
		capture_output=True
	)


def walk(
	speed: float,
	seconds: float,
	heading_gain: float = 0.0,
	heading_source: str = 'truth',
) -> list[tuple[float, ...]]:
	"""cmd_vel을 seconds(시뮬 시간) 동안 보내며 1 s마다 자세를 기록한다.

	heading_gain이 0보다 크면 방향을 출발 방향으로 붙든다 (wz = −gain·틀어진 각).
	heading_source: 'truth'는 시뮬 참값 yaw, 'odom'은 로봇 자체 추정 /odom
	(EKF: IMU + 다리 오도메트리 — 실기체와 같은 체인, localization.launch.py가
	떠 있어야 한다). 0이면 열린 루프 (조종하지 않는다).
	"""
	import rclpy
	from geometry_msgs.msg import Twist
	from nav_msgs.msg import Odometry
	from rclpy.node import Node
	from rclpy.parameter import Parameter

	node = Node(
		'terrain_test',
		parameter_overrides=[Parameter('use_sim_time', value=True)]
	)
	pub = node.create_publisher(Twist, 'cmd_vel', 10)
	odom_yaw: list[float] = []

	def on_odom(msg: Odometry) -> None:
		q = msg.pose.pose.orientation
		odom_yaw[:] = [
			math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
		]

	if heading_source == 'odom':
		node.create_subscription(Odometry, '/odom', on_odom, 10)
	clock = node.get_clock()
	while clock.now().nanoseconds == 0 or (
		heading_source == 'odom' and not odom_yaw
	):
		rclpy.spin_once(node, timeout_sec=0.05)
	if heading_source == 'odom':
		wait_settled(node, odom_yaw)
	# 출발 방향 (순간이동 뒤라 /odom의 절대 yaw는 참값과 다르다 — 차이만 본다)
	aim = odom_yaw[0] if heading_source == 'odom' else 0.0
	start = clock.now().nanoseconds
	command = Twist()
	command.linear.x = speed
	track = []
	next_sample = 0.0
	while (clock.now().nanoseconds - start) / 1e9 < seconds:
		pub.publish(command)
		rclpy.spin_once(node, timeout_sec=0.1)
		elapsed = (clock.now().nanoseconds - start) / 1e9
		if heading_gain or elapsed >= next_sample:
			state = robot_state()
			yaw = odom_yaw[0] if heading_source == 'odom' else state[5]
			error = (yaw - aim + math.pi) % (2 * math.pi) - math.pi
			command.angular.z = max(-0.25, min(0.25, -heading_gain * error))
		if elapsed >= next_sample:
			track.append((elapsed, *state))
			next_sample += 1.0
	pub.publish(Twist())
	node.destroy_node()
	return track


def wait_settled(node: 'Node', odom_yaw: list[float]) -> None:
	"""/odom yaw가 SETTLE_SECONDS 동안 SETTLE_DEG 안에 머물 때까지 (시뮬 시간).

	순간이동 직후 로봇은 서 있는데 /odom yaw가 몇 초 동안 +2° → +66°로 튀었다
	(스캔이 끊겨 레이저 오도메트리가 회전으로 읽는 것으로 본다 — 실기체엔 없는
	시험 도구의 인공물). 그때 출발 방향을 잡으면 틀어진 쪽으로 붙든다.
	"""
	import rclpy

	clock = node.get_clock()
	deadline = clock.now().nanoseconds + int(SETTLE_TIMEOUT * 1e9)
	window: list[tuple[int, float]] = []
	while clock.now().nanoseconds < deadline:
		rclpy.spin_once(node, timeout_sec=0.05)
		now = clock.now().nanoseconds
		window = [w for w in window if now - w[0] <= SETTLE_SECONDS * 1e9]
		window.append((now, math.degrees(odom_yaw[0])))
		span = now - window[0][0]
		values = [w[1] for w in window]
		if span >= SETTLE_SECONDS * 1e9 * 0.95 and (
			max(values) - min(values) < SETTLE_DEG
		):
			return
	print('  /odom yaw가 가라앉지 않았다 — 그대로 출발', flush=True)


def judge(
	lane: Lane,
	track: list[tuple[float, ...]],
	stance_z: float = STANCE_Z,
) -> tuple[bool, str]:
	"""기록으로 통과 여부와 한 줄 요약을 낸다.

	높이는 몸 전체가 장애물 위에 있는 구간(앞면에서 0.35~0.65 m)에서 가장 높이
	오른 값으로 본다. 마지막 값만 보면 장애물 끝을 지나 내려온 뒤라 낮게 나왔다.
	"""
	x = max(sample[1] for sample in track)
	# 기울기는 몸이 위 구간 끝(앞면 +0.65 m)에 닿기 전까지만 본다. 경사 위
	# 평지가 0.6 m라 그 뒤로 걸어가면 17~21 cm 아래로 떨어져 뒤집혔다.
	# 끝까지 가야 하는 줄(end_x)은 내려오는 것까지 시험이라 전부 본다
	end = len(track) if lane.end_x else next(
		(i for i, s in enumerate(track) if s[1] > lane.top_x + 0.3), len(track)
	)
	tilt = max(
		max(abs(math.degrees(r)), abs(math.degrees(p)))
		for _, _, _, _, r, p, _ in track[:max(end, 1)]
	)
	on_top = [s[3] for s in track if lane.top_x <= s[1] <= lane.top_x + 0.3]
	rise = (max(on_top) if on_top else track[-1][3]) - stance_z
	# 평지에서도 몸이 몇 mm 가라앉는다 (−1.7 mm) — 5 mm 여유
	is_on_top = (
		x >= max(lane.top_x, lane.end_x) and
		rise >= lane.height * 0.7 - RISE_SLACK
	)
	is_ok = is_on_top and tilt < FLIP_DEG
	summary = (
		f'x {x:+.2f} m  높이 +{rise * 1000:5.1f} mm (목표 +'
		f'{lane.height * 1000:.0f})  최대 기울기 {tilt:4.1f}°'
	)
	return is_ok, summary


def selftest() -> None:
	"""판정 규칙을 가짜 기록으로 본다."""
	step = Lane('step', 0.0, 0.03)
	up = [
		(0.0, 0.0, 0.0, STANCE_Z, 0, 0, 0),
		(9, 0.9, 0, STANCE_Z + 0.03, 0.05, 0.1, 0),
	]
	assert judge(step, up)[0]
	stuck = [(9, 0.45, 0, STANCE_Z, 0, 0.2, 0)]  # 앞면에서 멈춤
	# 올라갔다가 끝을 지나 내려와도 통과 (위에 있던 구간으로 본다)
	assert judge(step, up + [(20, 1.6, 0, STANCE_Z, 0, 0, 0)])[0]
	assert not judge(step, stuck)[0]
	flipped = up[:1] + [(5, 0.7, 0, STANCE_Z + 0.03, 1.2, 0, 0)] + up[1:]
	# 위 구간을 지나 떨어져 뒤집힌 것은 오르기 실패가 아니다
	assert judge(step, up + [(20, 1.6, 0, STANCE_Z, 3.0, 0, 0)])[0]
	assert not judge(step, flipped)[0]
	assert len({lane.y for lane in LANES}) == len(LANES)  # 줄이 겹치지 않는다
	# 오르내리기: 꼭대기를 지나 끝까지 가야 하고, 내려오며 뒤집히면 실패
	updown = next(lane for lane in LANES if lane.name == 'updown_30mm')
	over = [
		(0.0, 0.0, 0, STANCE_Z, 0, 0, 0),
		(20, updown.top_x + 0.1, 0, STANCE_Z + 0.09, 0, 0, 0),
	]
	assert not judge(updown, over)[0]  # 꼭대기에서 멈춤
	down = over + [(40, updown.end_x + 0.01, 0, STANCE_Z, 0, 0, 0)]
	assert judge(updown, down)[0]
	assert not judge(updown, down + [(45, 3.0, 0, STANCE_Z, 1.2, 0, 0)])[0]
	print('selftest OK')


def main() -> int:
	"""고른 줄(없으면 전부)을 차례로 시험한다."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('lanes', nargs='*', help='줄 이름 (없으면 전부)')
	parser.add_argument(
		'--speed', type=float, default=0.1, help='cmd_vel [m/s]'
	)
	parser.add_argument(
		'--seconds', type=float, default=40.0, help='시뮬 시간 [s]'
	)
	parser.add_argument(
		'--stance-z',
		type=float,
		default=STANCE_Z,
		help='평지에 선 base_footprint 높이 (몸을 올린 자세면 바꾼다)'
	)
	parser.add_argument(
		'--heading-gain',
		type=float,
		default=0.0,
		help='방향 붙들기 세기 (0이면 열린 루프). 조종하는 사람·IMU 대신'
	)
	parser.add_argument(
		'--heading-source',
		choices=('truth', 'odom'),
		default='truth',
		help='붙들 방향을 어디서 읽나 (odom = EKF, 실기체와 같다)'
	)
	args = parser.parse_args()
	chosen = [
		lane for lane in LANES if not args.lanes or lane.name in args.lanes
	]

	import rclpy
	rclpy.init()
	failures = 0
	for lane in chosen:
		place_robot(lane.y, args.stance_z)
		time.sleep(3.0)  # 떨어져 자리 잡기
		track = walk(
			args.speed, args.seconds, args.heading_gain, args.heading_source
		)
		is_ok, summary = judge(lane, track, args.stance_z)
		failures += not is_ok
		print(f'{"✓" if is_ok else "✗"} {lane.name:14s} {summary}', flush=True)
	rclpy.shutdown()
	return 1 if failures else 0


if __name__ == '__main__':
	sys.exit(main())
