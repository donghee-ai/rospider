#!/usr/bin/env python3
"""바닥에 흩어진 젠가 9개를 주워 와 3층으로 쌓는다 (Gazebo).

    python3 scatter_task.py scatter --seed 1   # 탑 자리를 정하고 블록을 흩뿌린다
    python3 scatter_task.py run                # 9개를 주워 와 쌓는다
    python3 scatter_task.py run --moves 4-9    # 중간부터
    python3 scatter_task.py check              # 쌓인 블록 채점
    python3 scatter_task.py --selftest

jenga_task(공급 더미를 로봇 앞에 둔 판)와 쌓는 계획·동작은 같다. 다른 것은
블록을 가지러 **걸어간다**는 것 하나다. 한 번 옮기기:

1. 블록 목록에서 가장 가까운 것을 고른다 (``--scan camera``면 팔 카메라로 둘러봐
   찾은 것, ``truth``면 시뮬 참값)
2. 격자 A*로 다른 블록·탑·기둥을 피해 블록 앞까지 걸어간다
3. 관찰 자세에서 카메라로 블록을 다시 찾는다 (block_finder, 참값 안 씀)
4. 찾은 좌표로 집어 든다 (arm_pick_node stage=pick)
5. 탑 뒤까지 걸어와 앞으로 곧게 들어가 선다 (탑을 차지 않게)
6. 놓고 민다 (stage=place). 뒤로 곧게 물러난다

로봇 자세는 Gazebo 참값이다 (jenga_task와 같은 시뮬 지름길 — 실기체라면 상태
추정). 파지 보조(DetachableJoint)가 붙일 모델 이름도 참값에서 고른다 (시뮬 장치).
"""
import argparse
import heapq
import json
import math
import random
import subprocess
import sys
import time
from typing import Final

import numpy as np

import jenga_task
from jenga_task import (
	END_PUSH_HEIGHT, END_PUSH_OPEN, GRASP_HEIGHT, GRIP_CLOSE,
	RELEASE_OPEN, SQUARE_MODEL, TOWER_CENTER, TOWER_YAW, model_poses, plan,
	set_pose, set_work_stance, to_world, vector
)
from terrain_test import robot_state

# 로봇 자세를 주는 함수 (x, y, z, roll, pitch, yaw). 'truth'면 시뮬 참값(월드),
# 'odom'이면 로봇 자체 추정(odom 틀) — run·scatter가 --pose로 바꾼다
POSE: dict = {'fn': robot_state, 'mode': 'truth'}


def pose() -> tuple[float, float, float, float, float, float]:
	"""지금 쓰는 자세 공급원으로 로봇 자세."""
	return POSE['fn']()

BLOCKS: Final = tuple(f'jenga_{i}' for i in range(9))
Seen = tuple[float, float, float | None]  # 바닥 블록 (x, y, 긴 축 yaw 또는 모름)
SCATTER_FILE: Final[str] = '/tmp/jenga_scatter.json'
LOCATE_FAIL_IMAGE: Final[str] = '/tmp/scatter_locate_fail.png'
ARM_LOG: Final[str] = '/tmp/scatter_arm_{stage}.log'  # 마지막 팔 노드 출력
# 흩뿌리는 곳: 로봇(처음 자리)에서 이 거리 고리 안, 블록끼리 이만큼 떨어지게
SCATTER_RADII: Final = (0.55, 1.4)
SCATTER_SPACING: Final[float] = 0.35
# 기둥 (rospider_room.sdf, 중심 x, y) — 반지름 0.1 m
PILLARS: Final = ((2.0, 1.5), (-1.5, 2.2), (-2.5, -1.0), (1.2, -2.4))
PILLAR_RADIUS: Final[float] = 0.1
# 걸을 때 비킬 거리 (장애물 중심에서 로봇 중심까지). 발끝이 몸 중심에서 0.2~0.25 m
ROBOT_RADIUS: Final[float] = 0.26
BLOCK_RADIUS: Final[float] = 0.04  # 블록 반 길이
TOWER_RADIUS: Final[float] = 0.06  # 3층 탑 (블록 셋 폭 75 mm, 대각)
GRID: Final[float] = 0.03  # A* 칸 (m)
ESCAPE_COST: Final[float] = 5.0  # 장애물 둘레 안에서 한 칸 가는 값 (빈칸 1)
# 집을 때 블록이 로봇 앞 이 거리에 오게 선다 (관찰 자세 카메라가 보는 곳)
PICK_REACH: Final[float] = 0.19
# 블록·탑 앞 곧게 들어가기 시작하는 거리 (로봇 중심 기준, 장애물을 비킨 곳)
LEAD_IN: Final[float] = 0.45
# 걷기 (cmd_vel). 멀면 몸을 돌려 앞으로, 가까우면 옆걸음까지 섞어 맞춘다
FAR: Final[float] = 0.10
SPEED: Final[float] = 0.08  # m/s (보폭 상한 65 mm에서 평지 약 63 mm/s)
FINE_SPEED: Final[float] = 0.03
TURN_SPEED: Final[float] = 0.25  # rad/s (보행 노드가 이 근처에서 포화)
MIN_SPEED: Final[float] = 0.006  # 이보다 느리면 보폭이 4 mm 밑이라 안 움직인다
# 둘러보기 팔 자세 (joint1~5): 팔을 세우고 손목을 젖혀 카메라가 0.40 m 높이에서
# 35° 아래를 본다 → 바닥 0.39~2.2 m (URDF 순기구학). 몸을 60°씩 돌려 한 바퀴
SCAN_JOINTS: Final = (0.0, 0.0, -0.2, -2.0, 0.0)
SCAN_TURNS: Final[int] = 6
# 둘러본 점을 같은 블록으로 묶는 거리, 쌓은 탑으로 보고 버리는 거리
MERGE_DISTANCE: Final[float] = 0.12
TOWER_IGNORE: Final[float] = 0.15
# 둘러보는 곳 (탑 기준 거리, 방향 — 탑 뒤부터). 다 찾으면 멈춘다
VIEWPOINTS: Final = ((0.635, math.pi), (0.9, math.pi / 2), (0.9, 0.0),
						(0.9, -math.pi / 2))
# 작업 자세에 선 base_footprint 높이 (m, 시뮬 참값으로 잰 값). 자체 추정
# 모드에선 이 값을 쓴다 — 실기체라면 다리 기구학으로 구한다
STANCE_Z: Final[float] = -0.0441
# 탑 앞에서 빨간 네모로 자리를 다시 잡는 허용 (이만큼 안이면 그대로 놓는다)
ALIGN_XY: Final[float] = 0.003
ALIGN_YAW: Final[float] = math.radians(0.7)
ALIGN_TRIES: Final[int] = 3
WAYPOINT_TOLERANCE: Final[float] = 0.06
GOAL_TOLERANCE: Final[float] = 0.008
YAW_TOLERANCE: Final[float] = math.radians(1.5)


def wrap(angle: float) -> float:
	"""[−π, π)로 접는다."""
	return (angle + math.pi) % (2 * math.pi) - math.pi


def scatter_positions(
	seed: int, home: tuple[float, float, float]
) -> dict[str, tuple[float, float, float]]:
	"""블록마다 (x, y, yaw) 월드. 탑·기둥·서로에서 떨어지게 무작위로."""
	rng = random.Random(seed)
	tower = to_world((*TOWER_CENTER, 0.0), home)[:2]
	placed: dict[str, tuple[float, float, float]] = {}
	while len(placed) < len(BLOCKS):
		distance = rng.uniform(*SCATTER_RADII)
		angle = rng.uniform(-math.pi, math.pi)
		x = home[0] + distance * math.cos(angle)
		y = home[1] + distance * math.sin(angle)
		others = [p[:2] for p in placed.values()]
		if math.dist((x, y), tower) < SCATTER_RADII[0]:
			continue
		if any(math.dist((x, y), p) < SCATTER_SPACING for p in others):
			continue
		if any(math.dist((x, y), p) < 0.6 for p in PILLARS):
			continue
		placed[BLOCKS[len(placed)]] = (x, y, rng.uniform(-math.pi, math.pi))
	return placed


def scatter(seed: int) -> int:
	"""작업 자세로 서서 탑 자리를 정하고, 블록 9개를 흩뿌린다.

	탑 자리는 월드(참값, 채점용)와 작업 틀(자세 공급원 — odom이면 odom 틀)로
	함께 적는다. 블록·표시를 놓는 것은 사람이 하는 준비라 참값으로 한다.
	"""
	set_work_stance()
	x, y, _, _, _, yaw = robot_state()
	home = (x, y, yaw)
	task_home = pose()
	task_home = (task_home[0], task_home[1], task_home[5])
	tower = to_world((*TOWER_CENTER, 0.0), home)
	set_pose(SQUARE_MODEL, tower, yaw + TOWER_YAW)
	positions = scatter_positions(seed, home)
	z = jenga_task.BLOCK_HEIGHT / 2
	for name, (bx, by, byaw) in positions.items():
		for _ in range(3):  # 순간이동이 가끔 안 먹는다 (jenga_task.setup)
			set_pose(name, (bx, by, z), byaw)
			time.sleep(0.5)
			if math.dist(model_poses()[name][:2], (bx, by)) < 0.002:
				break
		else:
			print(f'{name}를 옮기지 못했다')
			return 1
		print(f'{name} → ({bx:.3f}, {by:.3f}) yaw {math.degrees(byaw):+.0f}°')
	with open(SCATTER_FILE, 'w', encoding='utf-8') as file:
		json.dump({
			'seed': seed,
			'pose': POSE['mode'],
			'home': task_home,
			'home_truth': home,
			'blocks': positions
		}, file)
	return 0


def home_pose(truth: bool = False) -> tuple[float, float, float]:
	"""탑을 쌓을 때 설 자리 (scatter 때 저장, 탑 앞에서 네모로 고친다).

	작업 틀(자세 공급원)이다. truth면 월드 참값 (채점용). jenga_task 배치 파일과
	따로 둔다.
	"""
	with open(SCATTER_FILE, encoding='utf-8') as file:
		data = json.load(file)
	return tuple(data['home_truth' if truth else 'home'])


def save_home(home: tuple[float, float, float]) -> None:
	"""작업 틀의 탑 앞 자리를 고쳐 적는다 (자체 추정이 흐른 만큼)."""
	with open(SCATTER_FILE, encoding='utf-8') as file:
		data = json.load(file)
	data['home'] = list(home)
	with open(SCATTER_FILE, 'w', encoding='utf-8') as file:
		json.dump(data, file)


def plan_path(
	start: tuple[float, float],
	goal: tuple[float, float],
	obstacles: list[tuple[float, float, float]],
) -> list[tuple[float, float]] | None:
	"""격자 A*. 장애물은 (x, y, 비킬 반지름). 꺾이는 점만 남긴 경로."""
	low = np.minimum(start, goal) - 1.0
	high = np.maximum(start, goal) + 1.0
	shape = tuple(((high - low) / GRID).astype(int) + 1)
	xs = low[0] + np.arange(shape[0]) * GRID
	ys = low[1] + np.arange(shape[1]) * GRID
	gx, gy = np.meshgrid(xs, ys, indexing='ij')
	blocked = np.zeros(shape, bool)
	for ox, oy, radius in obstacles:
		blocked |= np.hypot(gx - ox, gy - oy) < radius

	def cell(point: tuple[float, float]) -> tuple[int, int]:
		i = int(round((point[0] - low[0]) / GRID))
		j = int(round((point[1] - low[1]) / GRID))
		return min(max(i, 0), shape[0] - 1), min(max(j, 0), shape[1] - 1)

	begin, end = cell(start), cell(goal)
	if blocked[end]:
		return None
	frontier = [(0.0, begin)]
	cost = {begin: 0.0}
	parent = {begin: begin}
	steps = [(di, dj) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
	while frontier:
		_, current = heapq.heappop(frontier)
		if current == end:
			break
		for di, dj in steps:
			near = (current[0] + di, current[1] + dj)
			if not (0 <= near[0] < shape[0] and 0 <= near[1] < shape[1]):
				continue
			if blocked[near] and not blocked[current]:
				continue
			# 출발점이 장애물 둘레 안이면 (막 집은 자리 옆) 빠져나가는 것만
			# 허락하되 비싸게 — 가장 짧게 빠져나간다
			step = math.hypot(di, dj) * (ESCAPE_COST if blocked[near] else 1.0)
			new = cost[current] + step
			if new < cost.get(near, math.inf):
				cost[near] = new
				parent[near] = current
				guess = new + math.hypot(end[0] - near[0], end[1] - near[1])
				heapq.heappush(frontier, (guess, near))
	if end not in parent:
		return None
	cells = [end]
	while cells[-1] != begin:
		cells.append(parent[cells[-1]])
	cells.reverse()

	def clear(a: tuple[int, int], b: tuple[int, int]) -> bool:
		count = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
		for t in np.linspace(0.0, 1.0, count + 1):
			i = int(round(a[0] + (b[0] - a[0]) * t))
			j = int(round(a[1] + (b[1] - a[1]) * t))
			if blocked[i, j]:
				return False
		return True

	# 시야가 트인 점까지 건너뛴다 (꺾이는 점만)
	corners = [cells[0]]
	index = 0
	while index < len(cells) - 1:
		far = len(cells) - 1
		while far > index + 1 and not clear(cells[index], cells[far]):
			far -= 1
		corners.append(cells[far])
		index = far
	path = [(float(xs[i]), float(ys[j])) for i, j in corners[1:]]
	path[-1] = goal
	return path


class Walker:
	"""cmd_vel로 목표 자세까지 걷는다 (참값 자세로 되먹임)."""

	def __init__(self) -> None:
		import rclpy
		from geometry_msgs.msg import Twist
		from rclpy.context import Context
		from rclpy.executors import SingleThreadedExecutor
		from rclpy.node import Node

		# 따로 쓰는 컨텍스트 — 관찰·촬영(vision_pick·block_finder)이 기본
		# 컨텍스트를 열고 닫는다
		self._context = Context()
		rclpy.init(context=self._context)
		self._rclpy = rclpy
		self._twist = Twist
		self._node = Node('scatter_walker', context=self._context)
		self._executor = SingleThreadedExecutor(context=self._context)
		self._executor.add_node(self._node)
		self._pub = self._node.create_publisher(Twist, 'cmd_vel', 10)
		self._odom: tuple[float, float, float] | None = None
		self._tilt = (0.0, 0.0)
		self._fresh = False

	def listen(self) -> None:
		"""로봇 자체 추정을 받기 시작한다: /odom(EKF x·y·yaw), /imu(롤·피치)."""
		from nav_msgs.msg import Odometry
		from sensor_msgs.msg import Imu

		def on_odom(msg: Odometry) -> None:
			q = msg.pose.pose.orientation
			self._odom = (
				msg.pose.pose.position.x, msg.pose.pose.position.y,
				math.atan2(
					2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)
				)
			)
			self._fresh = True

		def on_imu(msg: Imu) -> None:
			q = msg.orientation
			roll = math.atan2(
				2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x**2 + q.y**2)
			)
			pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
			self._tilt = (roll, pitch)

		self._node.create_subscription(Odometry, '/odom', on_odom, 10)
		self._node.create_subscription(Imu, '/imu', on_imu, 10)

	def odom_state(self) -> tuple[float, float, float, float, float, float]:
		"""자체 추정 자세 (x, y, z, roll, pitch, yaw) — odom 틀. 새 값을 기다린다."""
		self._fresh = False
		while not self._fresh:
			self._executor.spin_once(timeout_sec=0.05)
		x, y, yaw = self._odom
		return x, y, STANCE_Z, self._tilt[0], self._tilt[1], yaw

	def close(self) -> None:
		"""멈추고 노드를 닫는다."""
		self.send(0.0, 0.0, 0.0)
		self._executor.shutdown()
		self._node.destroy_node()
		self._rclpy.shutdown(context=self._context)

	def send(self, vx: float, vy: float, wz: float) -> None:
		"""속도 명령 하나."""
		command = self._twist()
		command.linear.x, command.linear.y, command.angular.z = vx, vy, wz
		for _ in range(2):
			self._pub.publish(command)
			time.sleep(0.02)

	def go(
		self,
		goal: tuple[float, float],
		yaw: float | None = None,
		tolerance: float = GOAL_TOLERANCE,
		sideways: bool = False,
		timeout: float = 240.0,
	) -> bool:
		"""goal까지 간다. yaw가 있으면 그 방향으로 선다.

		sideways면 몸을 돌리지 않고 옆·뒷걸음으로 간다 (탑 앞에서 물러날 때).
		"""
		start = time.time()
		while time.time() - start < timeout:
			x, y, _, _, _, heading = pose()
			dx, dy = goal[0] - x, goal[1] - y
			distance = math.hypot(dx, dy)
			cos_h, sin_h = math.cos(heading), math.sin(heading)
			ahead = cos_h * dx + sin_h * dy  # 로봇 기준
			left = -sin_h * dx + cos_h * dy
			turn = 0.0 if yaw is None else wrap(yaw - heading)
			if distance < tolerance and abs(turn) < YAW_TOLERANCE:
				self.send(0.0, 0.0, 0.0)
				return True
			if distance > FAR and not sideways:
				# 목표 쪽으로 돌며 앞으로. 많이 틀어졌으면 제자리에서 돈다
				bearing = wrap(math.atan2(dy, dx) - heading)
				forward = SPEED * max(0.0, math.cos(bearing))**4
				self.send(forward, 0.0, clamp(1.5 * bearing, TURN_SPEED))
				continue
			limit = SPEED if distance > FAR else FINE_SPEED
			vx = clamp(1.2 * ahead, limit)
			vy = clamp(1.2 * left, limit)
			wz = clamp(1.2 * turn, TURN_SPEED)
			# 너무 느리면 보폭이 안 나온다. 남은 축은 최소 속도로
			if distance >= tolerance and math.hypot(vx, vy) < MIN_SPEED:
				scale = MIN_SPEED / max(math.hypot(vx, vy), 1e-9)
				vx, vy = vx * scale, vy * scale
			if abs(turn) >= YAW_TOLERANCE and abs(wz) < 0.03:
				wz = math.copysign(0.03, turn)
			self.send(vx, vy, wz)
		self.send(0.0, 0.0, 0.0)
		return False


def clamp(value: float, limit: float) -> float:
	"""±limit 안으로."""
	return max(-limit, min(limit, value))


def obstacles(
	blocks: dict[str, Seen], skip: str = ''
) -> list[tuple[float, float, float]]:
	"""걸을 때 비킬 것: 바닥 블록 (skip 빼고), 탑, 기둥."""
	tower = to_world((*TOWER_CENTER, 0.0), home_pose())
	found = [
		(x, y, ROBOT_RADIUS + BLOCK_RADIUS)
		for name, (x, y, _) in blocks.items() if name != skip
	]
	found.append((tower[0], tower[1], ROBOT_RADIUS + TOWER_RADIUS))
	found += [(x, y, ROBOT_RADIUS + PILLAR_RADIUS) for x, y in PILLARS]
	return found


def walk_path(
	walker: Walker,
	goal: tuple[float, float],
	yaw: float,
	blocked: list[tuple[float, float, float]],
) -> bool:
	"""장애물을 피해 goal 앞 LEAD_IN까지 가고, 곧게 들어가 yaw로 선다."""
	lead = behind((*goal, yaw))
	x, y, *_ = pose()
	path = plan_path((x, y), lead, blocked)
	if path is None:
		print(f'  경로 없음 → ({lead[0]:.2f}, {lead[1]:.2f})')
		return False
	for point in path[:-1]:
		if not walker.go(point, tolerance=WAYPOINT_TOLERANCE):
			return False
	if not walker.go(lead, yaw, tolerance=0.02):
		return False
	return walker.go(goal, yaw)


def approach_yaws(
	block: Seen, blocked: list[tuple[float, float, float]]
) -> list[float]:
	"""블록을 향해 설 수 있는 방향들 (먼저 해 볼 것부터).

	블록 방향을 알면 긴 축에 **직각**으로 선다. 긴 축을 따라 서면 가까운 끝이
	관찰 자세의 그리퍼에 가려 카메라가 블록 크기를 못 맞춘다 (로봇 앞 0.12~0.15 m).
	곧게 들어가는 길 (설 자리부터 그 뒤 LEAD_IN까지)에 장애물이 없어야 한다.
	"""
	x, y, *_ = pose()
	bearing = math.atan2(block[1] - y, block[0] - x)
	turns = [
		bearing + turn * math.pi / 4 for turn in (0, 1, -1, 2, -2, 3, -3, 4)
	]
	if block[2] is not None:
		across = [block[2] + math.pi / 2, block[2] - math.pi / 2]
		across.sort(key=lambda a: abs(wrap(a - bearing)))
		turns = across + turns
	clear = []
	for yaw in turns:
		line = np.linspace(PICK_REACH, PICK_REACH + LEAD_IN, 10)
		if all(
			math.dist(
				(block[0] - t * math.cos(yaw), block[1] - t * math.sin(yaw)),
				o[:2]
			) >= o[2] for t in line for o in blocked
		):
			clear.append(yaw)
	return clear


def locate(expected: tuple[float, float]) -> tuple[float, float, float] | None:
	"""관찰 자세에서 카메라로 expected 근처 블록을 찾는다 (x, y, yaw)."""
	from block_finder import capture, find_blocks
	from vision_pick import observe

	observe()
	rgb, intrinsics, camera = capture(pose)
	found = find_blocks(rgb, intrinsics, camera, layers=(1, ))
	near = [b for b in found if math.dist((b.x, b.y), expected) <= 0.08]
	if not near:
		# 왜 못 찾았는지 보려고 영상을 남긴다
		from PIL import Image
		Image.fromarray(rgb).save(LOCATE_FAIL_IMAGE)
		print(f'  찾은 것 {[(round(b.x, 3), round(b.y, 3)) for b in found]}, '
				f'영상 {LOCATE_FAIL_IMAGE}')
		return None
	block = min(near, key=lambda b: math.dist((b.x, b.y), expected))
	return block.x, block.y, block.yaw


def arm(arguments: dict) -> bool:
	"""arm_pick_node 한 번 (성공이면 True)."""
	command = ['ros2', 'run', 'rospider_sim', 'arm_pick_node', '--ros-args']
	for key, value in arguments.items():
		command += ['-p', f'{key}:={value}']
	result = subprocess.run(command, capture_output=True, text=True)
	with open(ARM_LOG.format(stage=arguments.get('stage', 'all')), 'w',
				encoding='utf-8') as file:
		file.write(result.stdout + result.stderr)
	if '완료' not in result.stdout + result.stderr:
		print((result.stdout + result.stderr)[-600:])
		return False
	return True


def robot_arguments() -> dict:
	"""지금 로봇 자세 (팔 좌표 변환용, 참값)."""
	x, y, height, roll, pitch, yaw = pose()
	return {
		'use_sim_time': 'true',
		'use_odom': 'false',
		'robot_xy': f'[{x}, {y}]',
		'robot_yaw': yaw,
		'base_height': height,
		'robot_tilt': f'[{roll}, {pitch}]',
	}


def move_arguments(move: jenga_task.Move) -> dict:
	"""놓기·밀기 인자 (jenga_task.build와 같다)."""
	home = home_pose()
	arguments = {
		'place': vector(to_world(move.place, home)),
		'place_yaw': move.yaw + home[2],
		'release_open': RELEASE_OPEN,
		'grasp_height': GRASP_HEIGHT,
		'grip_close': GRIP_CLOSE,
		'all_models': '[' + ', '.join(BLOCKS) + ']',
	}
	if move.push:
		arguments['push'] = 'true'
		arguments['push_from'] = vector(to_world(move.push[0], home))
		arguments['push_to'] = vector(to_world(move.push[1], home))
	if move.end_push:
		arguments['push_open'] = END_PUSH_OPEN
		arguments['push_height'] = END_PUSH_HEIGHT
	if move.grip:
		arguments['grip_offset'] = move.grip
	return arguments


def floor_blocks(placed: set[str]) -> dict[str, Seen]:
	"""아직 바닥에 있는 블록 (x, y, yaw) — 시뮬 참값 (``--scan truth``)."""
	return {
		name: (x, y, yaw)
		for name, (x, y, _, yaw) in model_poses().items()
		if name in BLOCKS and name not in placed
	}


def scan(walker: Walker, known: dict[str, Seen], wanted: int) -> None:
	"""팔 카메라로 둘러봐 바닥 블록 대략 위치를 known에 더한다 (참값 안 씀).

	둘러보는 곳을 차례로 가서 몸을 돌려 가며 찍는다. wanted개를 찾으면 멈춘다.
	"""
	from block_finder import capture, coarse_blocks
	from vision_pick import observe

	home = home_pose()
	tower = to_world((*TOWER_CENTER, 0.0), home)
	for distance, angle in VIEWPOINTS:
		heading = home[2] + angle
		spot = (
			tower[0] + distance * math.cos(heading),
			tower[1] + distance * math.sin(heading)
		)
		blocked = obstacles(known)
		if any(math.dist(spot, o[:2]) < o[2] for o in blocked):
			continue
		if not walk_path(walker, spot, heading + math.pi, blocked):
			continue
		for turn in range(SCAN_TURNS):
			yaw = heading + math.pi + turn * 2 * math.pi / SCAN_TURNS
			walker.go(spot, wrap(yaw), tolerance=0.05)
			observe(SCAN_JOINTS)
			rgb, intrinsics, camera = capture(pose)
			for x, y, yaw in coarse_blocks(rgb, intrinsics, camera):
				if math.dist((x, y), tower[:2]) < TOWER_IGNORE:
					continue
				near = [
					k for k, v in known.items()
					if math.dist(v[:2], (x, y)) < MERGE_DISTANCE
				]
				if near:
					kx, ky, kyaw = known[near[0]]
					known[near[0]] = (
						(kx + x) / 2, (ky + y) / 2, kyaw if yaw is None else yaw
					)
				else:
					known[f'seen_{len(known)}_{turn}'] = (x, y, yaw)
		print(f'  둘러보기 ({spot[0]:.2f}, {spot[1]:.2f}): {len(known)}개')
		if len(known) >= wanted:
			return


def fetch_and_place(
	walker: Walker,
	move: jenga_task.Move,
	known: dict[str, Seen],
) -> str | None:
	"""known에서 가장 가까운 블록을 가져와 move대로 놓는다. 놓은 모델 이름.

	가져온 블록(과 카메라로 못 찾은 후보)은 known에서 뺀다.
	"""
	home = home_pose()
	x, y, *_ = pose()
	chosen = None
	for key in sorted(known, key=lambda k: math.dist(known[k][:2], (x, y))):
		blocked = obstacles(known, skip=key)
		bx, by, _ = known[key]
		for yaw in approach_yaws(known[key], blocked):
			stand = (
				bx - PICK_REACH * math.cos(yaw), by - PICK_REACH * math.sin(yaw)
			)
			if plan_path((x, y), behind((*stand, yaw)), blocked) is not None:
				chosen = key, yaw, stand
				break
		if chosen:
			break
	if chosen is None:
		print('  다가갈 수 있는 블록이 없다')
		return None
	key, yaw, stand = chosen
	bx, by, _ = known[key]
	print(f'  ({bx:.3f}, {by:.3f})로 — 설 곳 방향 {math.degrees(yaw):.0f}°')
	if not walk_path(walker, stand, yaw, blocked):
		return None
	seen = locate((bx, by))
	del known[key]
	if seen is None:
		print('  카메라로 못 찾았다 — 후보에서 뺀다')
		return ''
	sx, sy, syaw = seen
	# 파지 보조가 붙일 모델 = 추정 위치에 가장 가까운 참값 (시뮬 장치).
	# 추정은 작업 틀이라 로봇 기준으로 바꾼 뒤 참값 로봇 자세로 월드에 놓는다
	poses = model_poses()
	world = task_to_world((sx, sy))
	name = min(BLOCKS, key=lambda k: math.dist(poses[k][:2], world))
	print(
		f'  카메라 추정 ({sx:.3f}, {sy:.3f}) — 참값 대비 '
		f'{math.dist(poses[name][:2], world) * 1000:.1f} mm ({name})'
	)
	arguments = {
		**robot_arguments(),
		**move_arguments(move),
		'stage': 'pick',
		'place_robot': f'[{home[0]}, {home[1]}, {home[2]}]',
		'target': vector((sx, sy, jenga_task.BLOCK_HEIGHT / 2)),
		'target_yaw': syaw,
		'grasp_model': name,
	}
	if not arm(arguments):
		return None
	# 탑으로: 탑 뒤 LEAD_IN에서 곧게 들어가 선다
	if not walk_path(walker, home[:2], home[2], obstacles(known)):
		return None
	home = align_home(walker, home)
	if home is None:
		return None
	truth = home_pose(truth=True)
	x, y, *_, yaw = robot_state()
	print(
		f'  탑 앞 (참값): {math.dist((x, y), truth[:2]) * 1000:.1f} mm, '
		f'{math.degrees(wrap(yaw - truth[2])):+.1f}°'
	)
	arguments = {
		**robot_arguments(),
		**move_arguments(move),
		'stage': 'place',
		'grasp_model': name,
	}
	if not arm(arguments):
		return None
	# 곧게 물러난다 (돌면 발이 탑을 찬다)
	walker.go(behind(home), home[2], tolerance=0.03, sideways=True)
	return name


def use_pose(mode: str, walker: Walker) -> None:
	"""자세 공급원을 고른다 (truth 참값 / odom 자체 추정)."""
	POSE['mode'] = mode
	if mode == 'odom':
		walker.listen()
		POSE['fn'] = walker.odom_state
	else:
		POSE['fn'] = robot_state


def run(first: int, last: int, mode: str, pose_mode: str) -> int:
	"""first~last번째를 주워 와 쌓는다. mode: camera(둘러보기) 또는 truth."""
	moves = plan()
	with open(SCATTER_FILE, encoding='utf-8') as file:
		data = json.load(file)
	placed = set(data.get('placed', []))
	if data.get('pose', 'truth') != pose_mode:
		print(f'scatter 때 자세 공급원({data.get("pose")})과 다르다')
		return 1
	walker = Walker()
	use_pose(pose_mode, walker)
	known: dict[str, Seen] = {}
	try:
		home = home_pose()
		x, y, *_ = pose()
		if math.dist((x, y), home[:2]) < LEAD_IN / 2:
			walker.go(behind(home), home[2], tolerance=0.03, sideways=True)
		number = first
		misses = 0
		while number <= last:
			start = time.time()
			if mode == 'truth':
				known = floor_blocks(placed)
			elif not known:
				scan(walker, known, len(moves) - len(placed))
			print(f'[{number}/{len(moves)}]')
			name = fetch_and_place(walker, moves[number - 1], known)
			if name == '' and misses < 3:  # 못 찾은 후보 — 다음 후보로
				misses += 1
				continue
			if not name:
				print(f'{number}번째에서 실패. 멈춘다')
				return 1
			placed.add(name)
			save_placed(placed, number, name)
			print(f'  {name} 놓음 ({time.time() - start:.0f} s)')
			number += 1
	finally:
		walker.close()
	return check() if last == len(moves) else 0


def task_to_world(point: tuple[float, float]) -> tuple[float, float]:
	"""작업 틀의 점 → 월드 (참값). 지금 로봇 기준으로 바꿔 참값 자세로 놓는다."""
	if POSE['mode'] == 'truth':
		return point
	x, y, *_, yaw = pose()
	dx, dy = point[0] - x, point[1] - y
	ahead = math.cos(yaw) * dx + math.sin(yaw) * dy
	left = -math.sin(yaw) * dx + math.cos(yaw) * dy
	tx, ty, *_, tyaw = robot_state()
	return to_world((ahead, left, 0.0), (tx, ty, tyaw))[:2]


def align_home(
	walker: Walker, home: tuple[float, float, float]
) -> tuple[float, float, float] | None:
	"""탑 앞에서 빨간 네모를 보고 탑 자리를 다시 잡아 그 앞에 선다.

	자체 추정(odom)은 걸을수록 흐른다. 네모가 보이는 자리(관찰 자세)에서 네모의
	중심·방향을 재어 작업 틀의 탑 앞 자리를 고치고, 그 자리로 다시 걷는다.
	참값 모드에선 하지 않는다. **자체 추정 모드는 아직 통과 못 했다** (실험-0015).
	"""
	from block_finder import capture, square_pose
	from vision_pick import observe

	if POSE['mode'] == 'truth':  # 참값이면 고칠 것이 없다 (검증된 흐름 그대로)
		return home
	for _ in range(ALIGN_TRIES):
		observe()
		rgb, intrinsics, camera = capture(pose)
		square = square_pose(rgb, intrinsics, camera, home[2] + TOWER_YAW)
		if square is None:
			print('  빨간 네모를 못 찾았다')
			return None
		sx, sy, syaw = square
		yaw = syaw - TOWER_YAW
		seen = (
			sx - math.cos(yaw) * TOWER_CENTER[0] +
			math.sin(yaw) * TOWER_CENTER[1],
			sy - math.sin(yaw) * TOWER_CENTER[0] -
			math.cos(yaw) * TOWER_CENTER[1], yaw
		)
		shift = math.dist(seen[:2], home[:2])
		turn = wrap(seen[2] - home[2])
		print(
			f'  네모로 본 탑 앞: {shift * 1000:.1f} mm, '
			f'{math.degrees(turn):+.2f}° 어긋남'
		)
		home = seen
		save_home(home)
		x, y, *_, heading = pose()
		if (
			math.dist((x, y), home[:2]) < ALIGN_XY and
			abs(wrap(heading - home[2])) < ALIGN_YAW
		):
			return home
		walker.go(home[:2], home[2], tolerance=ALIGN_XY / 2, sideways=True)
	return home


def behind(pose: tuple[float, float, float]) -> tuple[float, float]:
	"""pose 뒤 LEAD_IN (곧게 들어가기 시작하는 곳)."""
	return (
		pose[0] - LEAD_IN * math.cos(pose[2]),
		pose[1] - LEAD_IN * math.sin(pose[2])
	)


def save_placed(placed: set[str], number: int, name: str) -> None:
	"""놓은 블록을 기록한다 (이어 하기·채점용: 몇 번째 자리에 무엇을)."""
	with open(SCATTER_FILE, encoding='utf-8') as file:
		data = json.load(file)
	data['placed'] = sorted(placed)
	data.setdefault('slots', {})[str(number)] = name
	with open(SCATTER_FILE, 'w', encoding='utf-8') as file:
		json.dump(data, file)


def check() -> int:
	"""자리마다 놓인 블록을 채점한다 (jenga_task.check와 같은 허용 오차)."""
	with open(SCATTER_FILE, encoding='utf-8') as file:
		slots = json.load(file).get('slots', {})
	poses = model_poses()
	home = home_pose(truth=True)
	has_failed = False
	for number, move in enumerate(plan(), start=1):
		name = slots.get(str(number))
		if name is None:
			print(f'✗ {number}번째 자리: 비었다')
			has_failed = True
			continue
		x, y, z, yaw = poses[name]
		goal = to_world(move.final, home)
		error_xy = math.hypot(x - goal[0], y - goal[1])
		error_z = z - goal[2]
		error_yaw = (math.degrees(yaw - move.yaw - home[2]) + 90) % 180 - 90
		is_ok = (
			error_xy <= jenga_task.TOLERANCE_XY and
			abs(error_z) <= jenga_task.TOLERANCE_Z and
			abs(error_yaw) <= jenga_task.TOLERANCE_YAW_DEG
		)
		has_failed |= not is_ok
		print(
			f'{"✓" if is_ok else "✗"} {number} {name}: xy '
			f'{error_xy * 1000:5.1f} mm  z {error_z * 1000:+5.1f} mm  '
			f'yaw {error_yaw:+5.1f}°'
		)
	return 1 if has_failed else 0


def selftest() -> None:
	"""흩뿌리기·경로 계획을 본다."""
	home = (0.0, 0.0, 0.0)
	blocks = scatter_positions(3, home)
	assert len(blocks) == 9
	tower = to_world((*TOWER_CENTER, 0.0), home)
	for name, (x, y, _) in blocks.items():
		assert SCATTER_RADII[0] - 1e-9 <= math.hypot(x, y) <= SCATTER_RADII[1]
		assert math.dist((x, y), tower[:2]) >= SCATTER_RADII[0]
		for other, (ox, oy, _) in blocks.items():
			assert other == name or math.dist((x, y), (ox, oy)) >= 0.35
	assert scatter_positions(3, home) == blocks  # 같은 seed면 같다
	# 가운데 장애물을 돌아간다
	wall = [(0.5, 0.0, 0.3)]
	path = plan_path((0.0, 0.0), (1.0, 0.0), wall)
	assert path is not None and path[-1] == (1.0, 0.0)
	points = [(0.0, 0.0)] + path
	for a, b in zip(points, points[1:]):
		for t in np.linspace(0, 1, 50):
			p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
			assert math.dist(p, (0.5, 0.0)) >= 0.3 - GRID, (path, p)
	assert plan_path((0.0, 0.0), (0.5, 0.0), wall) is None  # 목표가 막힘
	# 출발점이 둘레 안이면 빠져나가서 간다
	assert plan_path((0.4, 0.0), (-0.5, 0.0), wall) is not None
	assert abs(wrap(3 * math.pi / 2) + math.pi / 2) < 1e-12
	print('selftest OK')


def main(argv: list[str] | None = None) -> int:
	"""명령을 고른다."""
	if (argv or sys.argv[1:]) == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('command', choices=('scatter', 'run', 'check'))
	parser.add_argument('--seed', type=int, default=1)
	parser.add_argument('--moves', default='1-9')
	parser.add_argument(
		'--scan',
		choices=('camera', 'truth'),
		default='camera',
		help='블록을 어떻게 찾나 (truth는 시뮬 참값 — 비교용)'
	)
	parser.add_argument(
		'--pose',
		choices=('truth', 'odom'),
		default='truth',
		help='로봇 자세: truth 시뮬 참값, odom 자체 추정(EKF, 탑 앞에서 네모로 고침)'
	)
	args = parser.parse_args(argv)
	if args.command == 'scatter':
		walker = Walker()
		use_pose(args.pose, walker)
		try:
			return scatter(args.seed)
		finally:
			walker.close()
	if args.command == 'run':
		first, last = map(int, args.moves.split('-'))
		return run(first, last, args.scan, args.pose)
	return check()


if __name__ == '__main__':
	sys.exit(main())
