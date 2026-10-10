#!/usr/bin/env python3
"""Nav2 점검 — 지도 위 목표 몇 개로 보내 도착 오차·시간을 참값으로 재고, 장애물을 피하는지 본다.

    ros2 launch rospider_bringup sim.launch.py world:=tb3_house mode:=nav \\
        map:=<지도.yaml> x:=-1.0 y:=0.45
    ros2 run rospider_navigation nav_check tb3_house \\
        --map-origin -1.0 0.45 0 --obstacle 1

목표는 길 파일(`routes/<이름>_goals.yaml`의 `goals`, 월드 좌표)이다. 지도 틀은 SLAM을 시작한 자리라
`--map-origin`(그 자리의 월드 자세)으로 바꿔 보낸다. `--obstacle k`면 k번째 목표로 가는 도중
(출발 20 s 뒤) Nav2가 낸 경로(`/plan`) 위 로봇 앞 0.8 m에 `obstacle_box`를 놓는다 —
돌아가서 닿아야 통과, 상자와 몸이 닿으면(중심 거리 < 반폭 합) 실패. 참값은 채점·시험
배치에만 쓴다 (시뮬 전용).
"""
import argparse
import math
import sys
import time
from pathlib import Path
from typing import Final

import yaml

OBSTACLE: Final[str] = 'obstacle_box'
OBSTACLE_HALF: Final[float] = 0.15  # m (0.3 × 0.3 상자)
ROBOT_HALF: Final[float] = 0.20  # m, 다리 끝까지 반폭 (nav2_legged robot_radius 0.22)
OBSTACLE_DELAY: Final[float] = 20.0  # s, 출발하고 이만큼 뒤에 길을 막는다
OBSTACLE_AHEAD: Final[float] = 0.8  # m, 로봇 앞 이 거리 (목표 쪽)
PARK: Final[tuple[float, float, float]] = (20.0, 20.0, 0.2)
ARRIVED: Final[float] = 0.10  # m, 통과 기준 (계획 P5)
GOAL_TIMEOUT: Final[float] = 900.0  # s
# --refine: 도착 뒤 서서 AMCL을 다시 맞추고, 믿는 자리가 이만큼 넘게 벗어나면 다시 보낸다
REFINE_TOLERANCE: Final[float] = 0.03  # m
REFINE_TRIES: Final[int] = 2
SETTLE_SECONDS: Final[float] = 3.0  # 공식 걸음이 쉬는 위상까지 마저 걷는 시간
NOMOTION_UPDATES: Final[int] = 5  # 서서 받는 AMCL 갱신 (스캔 하나씩)


def to_map(
	point: tuple[float, float, float], origin: tuple[float, float, float]
) -> tuple[float, float, float]:
	"""월드 자세 → 지도 틀 (지도 원점의 월드 자세 origin)."""
	dx, dy = point[0] - origin[0], point[1] - origin[1]
	c, s = math.cos(origin[2]), math.sin(origin[2])
	return c * dx + s * dy, -s * dx + c * dy, point[2] - origin[2]


def to_world(
	point: tuple[float, float], origin: tuple[float, float, float]
) -> tuple[float, float]:
	"""지도 틀 점 → 월드."""
	c, s = math.cos(origin[2]), math.sin(origin[2])
	return (
		origin[0] + c * point[0] - s * point[1],
		origin[1] + s * point[0] + c * point[1]
	)


def ahead_on_plan(
	poses: list, robot: tuple[float, float], origin: tuple[float, float, float]
) -> tuple[float, float] | None:
	"""경로에서 로봇과 가장 가까운 점부터 OBSTACLE_AHEAD만큼 간 점 (월드)."""
	points = [
		to_world((p.pose.position.x, p.pose.position.y), origin) for p in poses
	]
	if len(points) < 2:
		return None
	start = min(range(len(points)), key=lambda i: math.dist(points[i], robot))
	travelled = 0.0
	for a, b in zip(points[start:], points[start + 1:]):
		travelled += math.dist(a, b)
		if travelled >= OBSTACLE_AHEAD:
			return b
	return None


def selftest() -> None:
	"""틀 변환."""
	x, y, yaw = to_map((0.0, 1.45, 0.5), (-1.0, 0.45, 0.0))
	assert math.isclose(x, 1.0) and math.isclose(y, 1.0) and yaw == 0.5
	x, y, _ = to_map((0.0, 1.0, 0.0), (0.0, 0.0, math.pi / 2))
	assert math.isclose(x, 1.0, abs_tol=1e-9)
	assert math.isclose(y, 0.0, abs_tol=1e-9)
	assert to_world((1.0, 1.0), (-1.0, 0.45, 0.0)) == (0.0, 1.45)
	print('selftest OK')


def main(argv: list[str] | None = None) -> int:
	"""목표를 차례로 보내고 표를 찍는다. 다 통과하면 0."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'route', help='길 이름 (routes/<이름>_goals.yaml) 또는 경로'
	)
	parser.add_argument(
		'--map-origin', type=float, nargs=3, default=(0.0, 0.0, 0.0),
		metavar=('X', 'Y', 'YAW'), help='지도 원점의 월드 자세'
	)
	parser.add_argument(
		'--obstacle', type=int, default=0,
		help='이 번째 목표에서 길을 막는다 (0 = 안 함)'
	)
	parser.add_argument(
		'--refine', action='store_true',
		help='도착 뒤 서서 AMCL을 다시 맞추고 벗어났으면 목표를 다시 보낸다'
	)
	args = parser.parse_args(argv)
	path = Path(args.route)
	if not path.suffix:
		from ament_index_python.packages import get_package_share_directory
		share = get_package_share_directory('rospider_navigation')
		path = Path(share) / 'routes' / f'{args.route}_goals.yaml'
	goals = [tuple(g) for g in yaml.safe_load(path.read_text())['goals']]
	origin = tuple(args.map_origin)

	import rclpy
	from geometry_msgs.msg import PoseWithCovarianceStamped
	from nav2_msgs.action import NavigateToPose
	from nav_msgs.msg import Path as PathMsg
	from std_srvs.srv import Empty
	from rclpy.action import ActionClient
	from rclpy.node import Node

	from rospider_sim_client.sim_client import robot_state, set_pose

	rclpy.init()
	node = Node('nav_check')
	client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
	plan: dict = {}
	node.create_subscription(
		PathMsg, '/plan', lambda m: plan.update(poses=m.poses), 10
	)
	belief: dict = {}
	node.create_subscription(
		PoseWithCovarianceStamped, '/amcl_pose',
		lambda m: belief.update(pose=m.pose.pose), 10
	)
	nomotion = node.create_client(Empty, '/request_nomotion_update')
	if not client.wait_for_server(timeout_sec=120.0):
		print('navigate_to_pose 액션이 없다 (mode:=nav인가)')
		return 1

	def wait(future: object, seconds: float, tick: object = None) -> object:
		end = time.monotonic() + seconds
		while not future.done() and time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.1)
			if tick:
				tick()
		return future.result() if future.done() else None

	passed = 0
	for index, goal_world in enumerate(goals, start=1):
		gx, gy, gyaw = to_map(goal_world, origin)
		goal = NavigateToPose.Goal()
		goal.pose.header.frame_id = 'map'
		goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
		goal.pose.pose.orientation.z = math.sin(gyaw / 2)
		goal.pose.pose.orientation.w = math.cos(gyaw / 2)
		start = time.monotonic()
		state = {'blocked': None, 'closest': math.inf}

		def tick() -> None:
			"""정한 때 길을 막고, 상자와 몸의 거리를 잰다."""
			if args.obstacle != index:
				return
			x, y, *_ = robot_state()
			is_due = time.monotonic() - start > OBSTACLE_DELAY
			if state['blocked'] is None and is_due and plan.get('poses'):
				box = ahead_on_plan(plan['poses'], (x, y), origin)
				if box is not None:
					set_pose(OBSTACLE, (*box, PARK[2]))
					state['blocked'] = box
			if state['blocked'] is not None:
				box = state['blocked']
				state['closest'] = min(
					state['closest'], max(abs(x - box[0]), abs(y - box[1]))
				)

		def go() -> object:
			handle = wait(client.send_goal_async(goal), 30.0)
			if handle is None or not handle.accepted:
				return None
			return wait(handle.get_result_async(), GOAL_TIMEOUT, tick)

		def relocalize() -> float:
			"""서서 AMCL을 몇 번 갱신하고, 믿는 자리와 목표의 거리 [m]."""
			end = time.monotonic() + SETTLE_SECONDS
			while time.monotonic() < end:
				rclpy.spin_once(node, timeout_sec=0.1)
			for _ in range(NOMOTION_UPDATES):
				if nomotion.wait_for_service(timeout_sec=2.0):
					wait(nomotion.call_async(Empty.Request()), 5.0)
				end = time.monotonic() + 0.5
				while time.monotonic() < end:
					rclpy.spin_once(node, timeout_sec=0.1)
			pose = belief.get('pose')
			if pose is None:
				return 0.0
			return math.dist((pose.position.x, pose.position.y), (gx, gy))

		result = go()
		tries = 0
		while (
			args.refine and result is not None and result.status == 4
			and tries < REFINE_TRIES and relocalize() > REFINE_TOLERANCE
		):
			tries += 1
			result = go()
		seconds = time.monotonic() - start
		x, y, *_ = robot_state()
		error = math.dist((x, y), goal_world[:2])
		is_ok = result is not None and result.status == 4 and error <= ARRIVED
		note = ''
		if state['blocked'] is not None:
			is_touched = state['closest'] < OBSTACLE_HALF + ROBOT_HALF
			is_ok = is_ok and not is_touched
			note = (
				f', 장애물 ({state["blocked"][0]:.2f}, {state["blocked"][1]:.2f}) '
				f'가장 가까이 {state["closest"]:.2f} m'
				f'{" — 닿음" if is_touched else ""}'
			)
			set_pose(OBSTACLE, PARK)
		passed += is_ok
		status = result.status if result is not None else '없음'
		print(
			f'{"PASS" if is_ok else "FAIL"} {index}/{len(goals)} 목표 '
			f'({goal_world[0]:.2f}, {goal_world[1]:.2f}) 결과 {status} '
			f'오차 {error * 100:.1f} cm, {seconds:.0f} s{note}'
			f'{f", 다시 보냄 {tries}" if args.refine else ""}', flush=True
		)
	node.destroy_node()
	rclpy.try_shutdown()
	print(f'{passed}/{len(goals)} 통과')
	return 0 if passed == len(goals) else 1


if __name__ == '__main__':
	sys.exit(main())
