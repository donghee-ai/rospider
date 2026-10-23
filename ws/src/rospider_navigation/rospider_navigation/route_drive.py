#!/usr/bin/env python3
"""정한 길을 걸어 SLAM 지도를 딴다 — 사람이 조종하는 대신 (시뮬 전용).

    ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=slam \\
        x:=-1.0 y:=0.45
    ros2 run rospider_navigation route_drive tb3_house --save ~/maps/tb3_house

길 이름만 주면 `share/rospider_navigation/routes/<이름>.yaml`, 경로를 주면 그 파일.

길(월드 좌표 웨이포인트)은 시뮬 참값(`/sim/ground_truth`)으로 따라간다. SLAM은 센서만
쓰므로 지도 품질과는 상관없다 — 조종을 대신할 뿐이다. 실기체에서는 teleop으로 같은 길을 걷는다.

웨이포인트 방향이 크면(> TURN_FIRST) 제자리에서 돌고, 아니면 걸으며 고친다.
환경변수 ROUTE_GAIT=traveling이면 직진을 공식 ``traveling`` 보행(보폭 ROUTE_STRIDE_MM,
기본 15 mm → 약 30 mm/s)으로 걷는다 — 공식 cmd_vel 보행은 속도를 줄여도 60 mm/s 아래로
안 내려가 지도가 흔들린다(실험-0026). 방향은 틀어지면 제자리에서 cmd_vel로 돈다.
ROUTE_STOP_EVERY_S=<s>면 그만큼 걷고 공식 멈춤으로 쉬었다 다시 걷는다(멈춰서 찍기).
STUCK_SECONDS 동안 10 cm도 못 가면(벽·문기둥에 걸림) BACKUP_SECONDS 동안 뒤로 물러나
다시 겨눈다(BACKUP_TRIES번). 그래도 안 되면 다음 점으로. 걸린 채 걸으면 다리
오도메트리가 흘러 지도가 망가진다 (실험-0026 feet_r1·r2).
"""
import argparse
import math
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Final

import yaml

from rospider_locomotion.walk import walk_speeds

SPEED, TURN_SPEED = walk_speeds()  # m/s, rad/s (config/walk.yaml)
HEADING_GAIN: Final[float] = 1.2
TURN_FIRST: Final[float] = 0.5  # rad, 이보다 틀어져 있으면 먼저 돈다
REACHED: Final[float] = 0.15  # m
# 이 동안 10 cm도 못 가면 다음 점으로. 짧게 둔다 — 몸이 벽에 막혀도 다리 오도메트리는
# 걸음을 계속 세어 /odom이 흐른다 (문 기둥에 걸린 몇 분 동안 18 m, 실험-0018)
STUCK_SECONDS: Final[float] = 30.0
BACKUP_SECONDS: Final[float] = 4.0  # 걸렸을 때 뒤로 물러나는 시간
BACKUP_TRIES: Final[int] = 2
PERIOD: Final[float] = 0.1  # s
# 공식 traveling 보행으로 직진 (지도 그릴 때 느리게). 보폭 mm, 걸음 1.0 s, 제자리 회전 문턱 rad
TRAVELING: Final[bool] = os.environ.get('ROUTE_GAIT', '') == 'traveling'
STRIDE_MM: Final[float] = float(os.environ.get('ROUTE_STRIDE_MM', '15'))
TRAVELING_TURN_FIRST: Final[float] = 0.2
# 멈춰서 찍기: 이만큼(s) 걸으면 공식 멈춤(gait 0)으로 쉬었다가 다시 걷는다. 0이면 안 함.
# Cartographer 이동 필터를 걸음 구간보다 크게 두면 멈춘 동안의 깨끗한 스캔만 지도에 들어간다
STOP_EVERY_S: Final[float] = float(os.environ.get('ROUTE_STOP_EVERY_S', '0'))
STOP_WAIT_S: Final[float] = float(os.environ.get('ROUTE_STOP_WAIT_S', '1.5'))
FINISH_WAIT: Final[float] = 15.0  # s, 최적화 뒤 점유 격자가 다시 나오는 시간


def wrap(angle: float) -> float:
	"""[−π, π)."""
	return (angle + math.pi) % (2 * math.pi) - math.pi


def command(
	pose: tuple[float, float, float], goal: tuple[float, float]
) -> tuple[float, float, bool]:
	"""(vx, wz, 도착했나) — 몸 기준 명령."""
	x, y, yaw = pose
	dx, dy = goal[0] - x, goal[1] - y
	if math.hypot(dx, dy) < REACHED:
		return 0.0, 0.0, True
	error = wrap(math.atan2(dy, dx) - yaw)
	wz = max(-TURN_SPEED, min(TURN_SPEED, HEADING_GAIN * error))
	vx = 0.0 if abs(error) > TURN_FIRST else SPEED * math.cos(error)
	return vx, wz, False


def selftest() -> None:
	"""도착·제자리 회전·직진."""
	assert command((0.0, 0.0, 0.0), (0.1, 0.0))[2]
	vx, wz, _ = command((0.0, 0.0, 0.0), (0.0, 1.0))
	assert vx == 0.0 and wz == TURN_SPEED
	vx, wz, _ = command((0.0, 0.0, 0.0), (2.0, 0.0))
	assert vx == SPEED and wz == 0.0
	print('selftest OK')


def finish_cartographer() -> None:
	"""Cartographer가 떠 있으면 궤적을 끝내 마지막 최적화를 한 뒤 지도가 갱신되길 기다린다.

	slam_toolbox면 서비스가 없어 아무것도 안 한다.
	"""
	services = subprocess.run(
		['ros2', 'service', 'list'], capture_output=True, text=True, check=False
	).stdout.split()
	if '/finish_trajectory' not in services:
		return
	subprocess.run(
		[
			'ros2', 'service', 'call', '/finish_trajectory',
			'cartographer_ros_msgs/srv/FinishTrajectory', '{trajectory_id: 0}'
		],
		capture_output=True, text=True, timeout=120, check=False
	)
	time.sleep(FINISH_WAIT)


def main(argv: list[str] | None = None) -> int:
	"""길을 다 걷고, `--save`면 지도를 저장한다."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'route', help='길 이름 또는 웨이포인트 yaml (points: [[x, y], ...])'
	)
	parser.add_argument('--save', help='map_saver_cli -f 경로 (확장자 없이)')
	args = parser.parse_args(argv)
	route = Path(args.route)
	if not route.suffix:
		from ament_index_python.packages import get_package_share_directory
		share = get_package_share_directory('rospider_navigation')
		route = Path(share) / 'routes' / f'{args.route}.yaml'
	points = yaml.safe_load(route.read_text(encoding='utf-8'))['points']

	import rclpy
	from geometry_msgs.msg import Twist
	from rclpy.node import Node

	from rospider_sim_client.sim_client import robot_state

	rclpy.init()
	node = Node('route_drive')
	publisher = node.create_publisher(Twist, 'cmd_vel', 10)
	traveling_pub = None
	if TRAVELING:
		from kinematics_msgs.msg import Traveling
		traveling_pub = node.create_publisher(
			Traveling, '/controller/traveling', 1
		)
		print(f'공식 traveling 보행으로 직진: 보폭 {STRIDE_MM:.0f} mm', flush=True)
	mode = ''  # traveling 상태 (매번 보내면 걸음이 다시 시작된다)
	walk_since = time.monotonic()

	def send_traveling(gait: int, stride: float) -> None:
		msg = Traveling()
		msg.gait, msg.stride, msg.height = gait, stride, 20.0
		msg.time, msg.steps, msg.interrupt = 1.0, 0, True
		traveling_pub.publish(msg)

	start = time.monotonic()
	try:
		for index, goal in enumerate(points):
			last_x, last_y = robot_state()[:2]
			last_progress = time.monotonic()
			backups = 0
			while True:
				x, y, _, _, _, yaw = robot_state()
				vx, wz, is_reached = command((x, y, yaw), goal)
				if traveling_pub is not None and not is_reached:
					error = wrap(math.atan2(goal[1] - y, goal[0] - x) - yaw)
					if abs(error) > TRAVELING_TURN_FIRST or mode == 'turn' and \
							abs(error) > 0.05:
						# 틀어지면 제자리에서 cmd_vel로 돈다 (traveling은 보폭 0이면 안 돈다)
						mode = 'turn'
						message = Twist()
						message.angular.z = wz
						publisher.publish(message)
					elif mode != 'walk':
						mode = 'walk'
						walk_since = time.monotonic()
						send_traveling(2, STRIDE_MM)
					elif STOP_EVERY_S > 0 and \
							time.monotonic() - walk_since > STOP_EVERY_S:
						# 멈춰서 찍기 — 걸음을 끝내고 완전히 선 뒤 다시 걷는다
						send_traveling(0, 0.0)
						time.sleep(STOP_WAIT_S)
						mode = ''
				else:
					message = Twist()
					message.linear.x, message.angular.z = vx, wz
					publisher.publish(message)
				if is_reached:
					if traveling_pub is not None:
						send_traveling(0, 0.0)
						mode = ''
					break
				if math.hypot(x - last_x, y - last_y) > 0.1:
					last_x, last_y, last_progress = x, y, time.monotonic()
				elif time.monotonic() - last_progress > STUCK_SECONDS:
					if backups < BACKUP_TRIES:
						backups += 1
						print(
							f'  {index}: {goal} 막힘 — {BACKUP_SECONDS:.0f} s 뒤로 '
							f'({backups}/{BACKUP_TRIES})', flush=True
						)
						back = Twist()
						back.linear.x = -SPEED
						until = time.monotonic() + BACKUP_SECONDS
						while time.monotonic() < until:
							publisher.publish(back)
							time.sleep(PERIOD)
						mode = ''
						last_x, last_y = robot_state()[:2]
						last_progress = time.monotonic()
						continue
					print(f'  {index}: {goal} 못 감 — 다음 점으로', flush=True)
					break
				time.sleep(PERIOD)
			minutes = (time.monotonic() - start) / 60
			print(
				f'{index + 1}/{len(points)} {goal} ({minutes:.1f}분)', flush=True
			)
	finally:
		publisher.publish(Twist())
		time.sleep(0.5)
		node.destroy_node()
		rclpy.try_shutdown()
	if args.save:
		Path(args.save).parent.mkdir(parents=True, exist_ok=True)
		finish_cartographer()
		subprocess.run(
			[
				'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f',
				args.save, '--ros-args', '-p', 'use_sim_time:=true'
			],
			check=True
		)
	return 0


if __name__ == '__main__':
	sys.exit(main())
