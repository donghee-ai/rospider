#!/usr/bin/env python3
"""바닥에 흩어진 젠가 9개를 주워 와 3층으로 쌓는다 (Gazebo).

    ros2 run rospider_task scatter_task scatter --seed 1   # 탑 자리를 정하고 블록을 흩뿌린다
    ros2 run rospider_task scatter_task run                # 9개를 주워 와 쌓는다
    ros2 run rospider_task scatter_task run --moves 4-9    # 중간부터
    ros2 run rospider_task scatter_task check              # 쌓인 블록 채점
    ros2 run rospider_task scatter_task --selftest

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
import sys
import time
from collections.abc import Callable
from typing import Final

import numpy as np

from rospider_task import jenga_task
from rospider_task.jenga_task import (
	END_PUSH_HEIGHT, END_PUSH_OPEN, GRASP_HEIGHT, GRIP_CLOSE,
	RELEASE_OPEN, SQUARE_MODEL, TOWER_CENTER, TOWER_YAW, model_poses, plan,
	set_pose, set_work_stance, to_world, vector
)
from rospider_sim.sim_truth import robot_state

# 로봇 자세를 주는 함수 (x, y, z, roll, pitch, yaw). 'truth'면 시뮬 참값(월드),
# 'odom'이면 로봇 자체 추정(odom 틀) — run·scatter가 --pose로 바꾼다
POSE: dict = {'fn': robot_state, 'mode': 'truth'}


def pose() -> tuple[float, float, float, float, float, float]:
	"""지금 쓰는 자세 공급원으로 로봇 자세 (먼 길·둘러보기 좌표)."""
	return POSE['fn']()


def local() -> tuple[float, float, float, float, float, float]:
	"""가까운 일(마지막 접근·찾기·팔·탑 맞추기)에 쓰는 자세.

	지도 모드에선 odom이다 — AMCL 지도 위치는 걷는 중에 10~20 cm씩 튀어서, 다시 본
	블록 앞 0.45 m를 그걸로 걸으니 엉뚱한 데 섰다. odom은 흐르지만 매끄럽다.
	다른 모드는 pose와 같다.
	"""
	return POSE.get('local', POSE['fn'])()


def change_frame(
	point: tuple[float, float, float],
	source: 'Callable[[], tuple[float, ...]]',
	target: 'Callable[[], tuple[float, ...]]',
) -> tuple[float, float, float]:
	"""source 틀의 (x, y, yaw) → target 틀. 지금 로봇 자세를 두 틀에서 읽어 옮긴다."""
	a, b = source(), target()
	dx, dy = point[0] - a[0], point[1] - a[1]
	ahead = math.cos(a[5]) * dx + math.sin(a[5]) * dy
	left = -math.sin(a[5]) * dx + math.cos(a[5]) * dy
	x, y, _ = to_world((ahead, left, 0.0), (b[0], b[1], b[5]))
	return x, y, wrap(point[2] - a[5] + b[5])

BLOCKS: Final = tuple(f'jenga_{i}' for i in range(9))
Seen = tuple[float, float, float | None]  # 바닥 블록 (x, y, 긴 축 yaw 또는 모름)
SCATTER_FILE: Final[str] = '/tmp/jenga_scatter.json'
LOCATE_FAIL_IMAGE: Final[str] = '/tmp/scatter_locate_fail.png'
LOOK_FAR_IMAGE: Final[str] = '/tmp/scatter_look_far.png'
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
# 로봇 중심이 들어가면 안 되는 거리: 바닥 블록, 탑 (다리가 흔들리며 차지 않게 여유 8 cm)
BLOCK_KEEP: Final[float] = ROBOT_RADIUS + BLOCK_RADIUS
TOWER_KEEP: Final[float] = ROBOT_RADIUS + TOWER_RADIUS + 0.08
GRID: Final[float] = 0.03  # A* 칸 (m)
ESCAPE_COST: Final[float] = 5.0  # 장애물 둘레 안에서 한 칸 가는 값 (빈칸 1)
# 집을 때 블록이 로봇 앞 이 거리에 오게 선다 (관찰 자세 카메라가 보는 곳)
PICK_REACH: Final[float] = 0.19
# 블록·탑 앞 곧게 들어가기 시작하는 거리 (로봇 중심 기준, 장애물을 비킨 곳)
LEAD_IN: Final[float] = 0.45
# 놓은 뒤 물러나는 거리: 탑 금지 구역 바로 밖까지 (예전엔 LEAD_IN 0.45 m)
BACK_OFF: Final[float] = TOWER_KEEP + 0.05 - jenga_task.TOWER_CENTER[0]
# 걷기 (cmd_vel). 멀면 몸을 돌려 앞으로, 가까우면 옆걸음까지 섞어 맞춘다
FAR: Final[float] = 0.10
SPEED: Final[float] = 0.1  # m/s (보폭 상한 65 mm에서 평지 약 63 mm/s)
FINE_SPEED: Final[float] = 0.05
TURN_SPEED: Final[float] = 0.25  # rad/s (보행 노드가 이 근처에서 포화)
MIN_SPEED: Final[float] = 0.006  # 이보다 느리면 보폭이 4 mm 밑이라 안 움직인다
# 둘러보기 팔 자세 (joint1~5): 팔을 세우고 손목을 젖혀 카메라가 0.40 m 높이에서
# 35° 아래를 본다 → 바닥 0.39~2.2 m (URDF 순기구학). 몸을 60°씩 돌려 한 바퀴
SCAN_JOINTS: Final = (0.0, 0.0, -0.2, -2.0, 0.0)
SCAN_TURNS: Final[int] = 6
# 둘러본 점을 같은 블록으로 묶는 거리, 쌓은 탑으로 보고 버리는 거리
MERGE_DISTANCE: Final[float] = 0.12
# 탑 중심에서 이만큼 안의 둘러본 후보는 버린다. 흩뿌린 블록은 탑에서 0.55 m 넘게
# 떨어져 있고, 쌓인 탑 블록은 높이 때문에 바닥 평면에 투영하면 수 cm 밀려 보인다
# (0.15 m일 때 탑 블록을 바닥 블록으로 알고 다가가다 탑을 무너뜨렸다)
TOWER_IGNORE: Final[float] = 0.35
# 둘러보는 곳 (탑 기준 거리, 방향 — 탑 뒤부터). 다 찾으면 멈춘다
VIEWPOINTS: Final = ((0.635, math.pi), (0.9, math.pi / 2), (0.9, 0.0),
						(0.9, -math.pi / 2))
# 작업 자세에 선 base_footprint 높이 (m, 시뮬 참값으로 잰 값). 자체 추정
# 모드에선 이 값을 쓴다 — 실기체라면 다리 기구학으로 구한다
STANCE_Z: Final[float] = -0.0441
ACCEL_WINDOW: Final[int] = 25  # 기울기에 쓸 가속도 샘플 (50 Hz × 0.5 s)
# IMU 장착 방향 (공식 URDF: base_footprint → imu_link yaw −90°)
IMU_YAW_IN_BASE: Final[float] = -math.pi / 2
# 탑 앞에서 빨간 네모로 자리를 다시 잡는 허용 (이만큼 안이면 그대로 놓는다)
# 10 mm·2°로 넓혀 봤더니 (팔은 도착한 자세로 계산하니 괜찮을 줄 알았다) 9개 중 1층 둘이
# 5.1~5.2 mm 밀린 판이 나왔다 — 아낀 시간은 10~20 s. 검증된 값으로 둔다
ALIGN_XY: Final[float] = 0.004
ALIGN_YAW: Final[float] = math.radians(1.0)
ALIGN_TRIES: Final[int] = 3
# 네모는 90° 돌려도 같다 — 방향 믿음이 45° 넘게 틀리자 90° 돌린 자리로 맞춰 블록을
# 260 mm 옆에 놓았다. 이 밖이면 못 찾은 것으로 친다 (restage가 멀리서 다시 잡는다)
ALIGN_SEARCH_DEG: Final[float] = 25.0
# 탑 앞에서 네모가 안 보일 때 해 볼 것 (탑 앞 yaw에서 돌 각, 뒤로 물러날 거리 m)
SQUARE_SEARCH: Final = (
	(math.radians(20), 0.0), (math.radians(-20), 0.0),
	(math.radians(40), 0.0), (math.radians(-40), 0.0), (0.0, 0.10),
	(math.radians(25), 0.0), (math.radians(-25), 0.0),
)
# 가까이 가서 없던 후보 (둘러보기에서 같은 블록을 두 번 센 것 등)를 몇 번까지 넘기나
MAX_MISSES: Final[int] = 10
# 시각 서보: 멀리 보는 자세는 블록이 SERVO_FAR 앞이 될 때까지 SERVO_STEP씩, 그다음
# SERVO_NEAR 앞까지 눈 감고 가서 관찰 자세로 맞춘다 (설 자리와 SERVO_DONE 안이면 끝)
SERVO_FAR: Final[float] = 0.44
# 0.25이면 블록 하나에 멀리 보기 2.4번 — 한 걸음에 SERVO_FAR까지 가고 다시 본다
SERVO_STEP: Final[float] = 0.45
SERVO_NEAR: Final[float] = 0.22  # 0.28이면 블록이 관찰 영상 위 끝에 잘렸다
SERVO_LOOK_TURNS: Final[tuple[float, ...]] = (
	math.radians(35), math.radians(-35)
)
SERVO_TRIES: Final[int] = 10
SERVO_FINE_TRIES: Final[int] = 3
SERVO_DONE: Final[float] = 0.012
HOLD_WRIST: Final[float] = math.pi / 2  # 든 채 볼 때 손목 (holding_pose)
# 돌아올 때 탑 자리를 다시 볼 거리 (m, 탑 중심에서). odom이 20~30 cm 흘러도 탑
# 금지 구역(0.40 m) 밖이고, 멀리 보는 자세의 시야(0.39~2.2 m) 안
# 0.9 m에선 네모 추정이 20~45 cm·25° 틀렸다
RECHECK_DISTANCE: Final[float] = 0.7
# 한 번 다녀오는 동안 odom 방향이 흐르는 폭 안
RECHECK_SEARCH_DEG: Final[float] = 15.0
RECHECK_MAX_SHIFT: Final[float] = 0.30  # m, 이보다 크게 고치면 잘못 본 것으로
# 헛걸음한 자리 둘레 이만큼 안의 후보는 다시 쫓지 않는다 (같은 헛후보가 되풀이됐다)
MISS_RADIUS: Final[float] = 0.25
SCAN_TURN_SETTLE: Final[float] = 0.8  # s
# 놓을 때 블록을 띄우는 높이 (m). 참값 모드는 arm_pick_node 기본 3 mm. 자체 추정은
# IMU 피치가 참값보다 0.6° 커서(2.1° 대 1.55°) 집기·놓기에서 손끝 높이가 2 mm씩
# 어긋났다 — 3 mm로는 들고 온 블록이 아래층을 눌러 1층 셋이 함께 22 mm 밀렸다
PLACE_CLEARANCE_TRUTH: Final[float] = 0.003
PLACE_CLEARANCE_SELF: Final[float] = 0.006
PUSH_HEIGHT_DEFAULT: Final[float] = 0.012  # arm_pick_node push_height 기본값
PUSH_RAISE_SELF: Final[float] = 0.0025
# 빠르게 (1차 목표: 9개 20분 안) — 보기: 팔 이동·도착 뒤 대기 (s), 팔 동작 한 단계 (s)
LOOK_MOVE: Final[float] = 1.2
LOOK_SETTLE: Final[float] = 1.0
# 팔 서보 무부하 0.20 s/60° — 1.2 s는 그보다 한참 느렸다. 밀기는 블록·탑에 닿아
# 그대로 둔다 (ARM_PUSH_SECONDS)
ARM_MOVE_SECONDS: Final[float] = 0.8
ARM_STEP_PAUSE: Final[float] = 0.15
ARM_PUSH_SECONDS: Final[float] = 1.2
ARM_START_WAIT: Final[float] = 0.2  # 띄워 둔 팔 노드가 관절 상태를 새로 받는 시간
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


def belief_error(home: tuple[float, float, float], tag: str) -> None:
	"""[진단, 시뮬 전용] 믿는 탑 앞 자리(전역 틀)와 실제 자리의 차이를 찍는다."""
	if POSE['mode'] == 'truth':
		return
	actual = change_frame(home_pose(truth=True), robot_state, pose)
	print(
		f'  [진단] {tag}: 탑 자리 믿음 오차 '
		f'{math.dist(actual[:2], home[:2]) * 1000:.0f} mm, '
		f'{math.degrees(wrap(home[2] - actual[2])):+.1f}°'
	)


_TIMES: dict = {'last': 0.0}


def tick(name: str) -> None:
	"""[진단] 지난 tick부터 걸린 시간을 name에 더한다 (옮기기마다 찍는다)."""
	now = time.time()
	if _TIMES['last']:
		_TIMES[name] = _TIMES.get(name, 0.0) + now - _TIMES['last']
	_TIMES['last'] = now


def times_report() -> str:
	"""이번 옮기기의 단계별 시간 문자열, 그리고 비운다."""
	parts = [f'{k} {v:.0f}' for k, v in _TIMES.items() if k != 'last']
	last = _TIMES['last']
	_TIMES.clear()
	_TIMES['last'] = last
	return ' · '.join(parts)


def remember_miss(point: tuple[float, float]) -> None:
	"""가 보니 블록이 없던 자리를 탑 앞 자리 기준으로 적는다 (좌표가 흘러도 따라가게)."""
	home = home_pose()
	dx, dy = point[0] - home[0], point[1] - home[1]
	c, s_ = math.cos(home[2]), math.sin(home[2])
	with open(SCATTER_FILE, encoding='utf-8') as file:
		data = json.load(file)
	data.setdefault('misses', []).append([c * dx + s_ * dy, -s_ * dx + c * dy])
	with open(SCATTER_FILE, 'w', encoding='utf-8') as file:
		json.dump(data, file)


def miss_spots() -> list[tuple[float, float]]:
	"""헛걸음한 자리들 (전역 틀)."""
	with open(SCATTER_FILE, encoding='utf-8') as file:
		misses = json.load(file).get('misses', [])
	home = home_pose()
	return [to_world((mx, my, 0.0), home)[:2] for mx, my in misses]


def save_home(home: tuple[float, float, float]) -> None:
	"""작업 틀의 탑 앞 자리를 고쳐 적는다 (자체 추정이 흐른 만큼)."""
	belief_error(home, '고친 뒤')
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
	if begin == end:  # 이미 와 있다
		return [goal]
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
		self._accel: list[tuple[float, float, float]] = []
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
			a = msg.linear_acceleration
			self._accel = (self._accel + [(a.x, a.y, a.z)])[-ACCEL_WINDOW:]

		self._node.create_subscription(Odometry, '/odom', on_odom, 10)
		self._node.create_subscription(Imu, '/imu_corrected', on_imu, 50)

	def odom_state(self) -> tuple[float, float, float, float, float, float]:
		"""자체 추정 자세 (x, y, z, roll, pitch, yaw) — odom 틀. 새 값을 기다린다."""
		self._fresh = False
		while not self._fresh:
			self._executor.spin_once(timeout_sec=0.05)
		x, y, yaw = self._odom
		roll, pitch = accel_tilt(self._accel)
		return x, y, STANCE_Z, roll, pitch, yaw

	def listen_map(self) -> None:
		"""지도 기준 자세를 받기 시작한다: TF map→base_footprint (AMCL), /imu."""
		import tf2_ros

		self.listen()
		self._tf = tf2_ros.Buffer()
		self._tf_listener = tf2_ros.TransformListener(
			self._tf, self._node, spin_thread=False
		)

	def map_state(self) -> tuple[float, float, float, float, float, float]:
		"""지도 기준 자세 (x, y, z, roll, pitch, yaw).

		AMCL이 지도에 라이다를 맞춰 map→odom(odom의 흐름)을 고친다 — 걸어도 오차가
		쌓이지 않는다. map→base_footprint를 한 번에 찾으면 두 변환이 **함께 있는
		가장 최근 시각**이라 AMCL이 고친 때(몇 초 전)의 자세가 나온다 (몇 초씩 멈췄다
		튀었다). 그래서 최신 map→odom과 최신 odom(/odom)을 따로 곱한다.
		"""
		import rclpy.time

		ox, oy, _, roll, pitch, oyaw = self.odom_state()
		while True:
			try:
				t = self._tf.lookup_transform(
					'map', 'odom', rclpy.time.Time()
				).transform
				break
			except Exception:  # noqa: BLE001 — AMCL이 아직 map TF를 안 냄
				self._executor.spin_once(timeout_sec=0.05)
		q = t.rotation
		shift = math.atan2(
			2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)
		)
		c, s_ = math.cos(shift), math.sin(shift)
		return (
			t.translation.x + c * ox - s_ * oy,
			t.translation.y + s_ * ox + c * oy, STANCE_Z, roll, pitch,
			wrap(oyaw + shift)
		)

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
		source: 'Callable[[], tuple[float, ...]] | None' = None,
	) -> bool:
		"""goal까지 간다. yaw가 있으면 그 방향으로 선다.

		sideways면 몸을 돌리지 않고 옆·뒷걸음으로 간다 (탑 앞에서 물러날 때).
		source: goal이 어느 틀인지 (자세 함수). 없으면 pose.
		"""
		start = time.time()
		while time.time() - start < timeout:
			x, y, _, _, _, heading = (source or pose)()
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
				# 목표 쪽으로 곧장 걸으며 동시에 돈다 (서 있을 방향이 있으면 그쪽,
				# 없으면 가는 쪽). 6족은 옆·대각선으로도 걷는다 — 먼저 제자리에서
				# 돌던 때보다 0.8 m + 180°가 21.5 → 16 s, odom 오차는 같다
				bearing = wrap(math.atan2(dy, dx) - heading)
				face = bearing if yaw is None else turn
				self.send(
					SPEED * ahead / distance, SPEED * left / distance,
					clamp(1.5 * face, TURN_SPEED)
				)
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


def accel_tilt(
	samples: list[tuple[float, float, float]]
) -> tuple[float, float]:
	"""가속도계 평균(서 있을 때 = 중력)으로 몸통 롤·피치.

	IMU 자세 필터(madgwick)는 걷고 나면 피치가 0.6° 흘러 있었다 — 미는 손끝이
	아래층을 긁었다. 서 있을 때 가속도 평균은 참값과 0.05° 안이다. 팔은 늘 서서
	쓰니 이것을 쓴다. IMU는 몸통에 yaw IMU_YAW_IN_BASE로 달려 있어 축을 돌린다.
	"""
	if not samples:
		return 0.0, 0.0
	ax, ay, az = (sum(v[k] for v in samples) / len(samples) for k in range(3))
	c, s_ = math.cos(IMU_YAW_IN_BASE), math.sin(IMU_YAW_IN_BASE)
	bx, by = c * ax - s_ * ay, s_ * ax + c * ay  # 몸통 틀
	return math.atan2(by, az), math.atan2(-bx, math.hypot(by, az))


def clamp(value: float, limit: float) -> float:
	"""±limit 안으로."""
	return max(-limit, min(limit, value))


def obstacles(
	blocks: dict[str, Seen], skip: str = ''
) -> list[tuple[float, float, float]]:
	"""걸을 때 비킬 것: 바닥 블록 (skip 빼고), 탑, 기둥."""
	tower = to_world((*TOWER_CENTER, 0.0), home_pose())
	found = [
		(x, y, BLOCK_KEEP)
		for name, (x, y, _) in blocks.items() if name != skip
	]
	found.append((tower[0], tower[1], TOWER_KEEP))
	found += [(x, y, ROBOT_RADIUS + PILLAR_RADIUS) for x, y in PILLARS]
	return found


def walk_path(
	walker: Walker,
	goal: tuple[float, float],
	yaw: float,
	blocked: list[tuple[float, float, float]],
	stop_at_lead: bool = False,
) -> bool:
	"""장애물을 피해 goal 앞 LEAD_IN까지 가고, 곧게 들어가 yaw로 선다.

	stop_at_lead면 LEAD_IN 자리에서 멈춘다 (자체 추정 모드: 거기서부터는 카메라로
	보며 다가간다 — servo_to_block, 탑은 align_home).
	"""
	lead = behind((*goal, yaw))
	x, y, *_ = pose()
	# 막히면 비킬 거리를 줄여 다시 (자체 추정 모드의 블록 자리는 수 cm 틀린다)
	# 막히면 바닥 블록만 비킬 거리를 줄여 다시 (블록 자리는 수 cm 틀린다).
	# 탑·기둥은 줄이지 않는다 — 탑까지 줄였더니 탑 중심 0.19 m로 지나가 다리가
	# 탑을 찼다 (탑 건너편 블록을 가지러 갈 때)
	for scale in (1.0, 0.8, 0.6):
		shrunk = [
			(ox, oy, radius * scale if radius == BLOCK_KEEP else radius)
			for ox, oy, radius in blocked
		]
		path = plan_path((x, y), lead, shrunk)
		if path is not None:
			break
	if path is None:
		print(f'  경로 없음 → ({lead[0]:.2f}, {lead[1]:.2f})')
		return False
	for point in path[:-1]:
		if not walker.go(point, tolerance=WAYPOINT_TOLERANCE):
			return False
	if not walker.go(lead, yaw, tolerance=0.02):
		return False
	if stop_at_lead:
		return True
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


def servo_to_block(
	walker: Walker,
	expected: tuple[float, float],
	keepout: tuple[float, float, float],
) -> tuple[float, float, float] | None:
	"""카메라로 보며 블록 앞 PICK_REACH에 선다 (시각 서보). 가까운 일 틀(local).

	1. 멀리 보는 자세로 블록을 보고 SERVO_STEP씩 다가간다 (블록이 SERVO_FAR 앞이 될 때까지)
	2. 카메라 아래 끝(0.39 m)과 관찰 자세 위 끝(0.34 m) 사이는 짧게 눈 감고 간다
	3. 관찰 자세로 정밀하게 보고 설 자리로 옮기기를 SERVO_FINE_TRIES번까지

	keepout (x, y, 반지름): 로봇 중심이 들어가면 안 되는 곳 (탑). 걸음 목표가 그
	안이면 그만둔다 — 이 단계엔 길 찾기가 없어 탑으로 걸어 들어간 적이 있다.
	"""

	def go(point: tuple[float, float], heading: float, **kw) -> bool:
		if math.dist(point, keepout[:2]) < keepout[2]:
			print('  다가갈 자리가 탑에 너무 가깝다 — 그만둔다')
			return False
		walker.go(point, heading, source=local, **kw)
		return True

	block = expected
	for tries in range(SERVO_TRIES):
		seen = look_far(block, 'block')
		if seen is None and tries:
			# 한 번 본 블록을 다가가다 놓쳤다 — 0.44 m 앞이면 블록이 영상 아래 끝에
			# 걸려 버려진다. 마지막으로 본 자리로 간다 (관찰 자세에서 다시 본다)
			print('  다가가다 놓쳤다 — 마지막으로 본 자리로')
			break
		if seen is None:
			# 첫 둘러보기의 먼 후보는 20~35 cm 틀려 앞에 안 보였다 — 헛걸음 뒤
			# 둘러보기(240~300 s)보다 좌우로 돌아보는 게 싸다
			x, y, *_, heading = local()
			for turn in SERVO_LOOK_TURNS:
				walker.go(
					(x, y), wrap(heading + turn), tolerance=0.05, source=local
				)
				seen = look_far(block, 'block')
				if seen is not None:
					break
		if seen is None:
			return None
		block = seen[:2]
		x, y, *_ = local()
		distance = math.dist(block, (x, y))
		heading = math.atan2(block[1] - y, block[0] - x)
		if distance <= SERVO_FAR + 0.02:
			break
		step = min(distance - SERVO_FAR, SERVO_STEP)
		if not go(
			(x + step * math.cos(heading), y + step * math.sin(heading)),
			heading, tolerance=0.015
		):
			return None
	x, y, *_ = local()
	heading = math.atan2(block[1] - y, block[0] - x)
	if not go(
		(block[0] - SERVO_NEAR * math.cos(heading),
			block[1] - SERVO_NEAR * math.sin(heading)),
		heading, tolerance=0.015
	):
		return None
	seen = None
	for _ in range(SERVO_FINE_TRIES):
		seen = locate(block)
		if seen is None:
			# 조금 멀리 서면 블록이 영상 위 끝에 걸려 버려진다 — 5 cm 다가가 한 번 더
			x, y, *_, heading = local()
			if not go(
				(x + 0.05 * math.cos(heading), y + 0.05 * math.sin(heading)),
				heading, tolerance=0.01
			):
				return None
			seen = locate(block)
		if seen is None:
			return None
		block = seen[:2]
		x, y, *_, heading = local()
		stand = (
			block[0] - PICK_REACH * math.cos(heading),
			block[1] - PICK_REACH * math.sin(heading)
		)
		if math.dist(stand, (x, y)) < SERVO_DONE:
			break
		if not go(stand, heading):
			return None
	return seen


def locate(expected: tuple[float, float]) -> tuple[float, float, float] | None:
	"""관찰 자세에서 카메라로 expected 근처 블록을 찾는다 (x, y, yaw)."""
	from rospider_perception.block_finder import capture, find_blocks
	from rospider_task.vision_pick import OBSERVE_JOINTS

	look(OBSERVE_JOINTS)
	rgb, intrinsics, camera = capture(local)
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


class _ArmLog:
	"""띄워 둔 팔 노드의 로그를 모은다 (단계별 파일로 남긴다)."""

	def __init__(self) -> None:
		self.lines: list[str] = []

	def _add(self, level: str, message: str) -> None:
		self.lines.append(f'[{level}] {message}')

	def debug(self, message: str, **_) -> None:
		self._add('DEBUG', message)

	def info(self, message: str, **_) -> None:
		self._add('INFO', message)

	def warning(self, message: str, **_) -> None:
		self._add('WARN', message)

	warn = warning

	def error(self, message: str, **_) -> None:
		self._add('ERROR', message)


_ARM: dict = {}  # 띄워 둔 팔 노드 (node, executor, context, 기본값)


def arm_node():
	"""팔 노드를 한 번 띄워 둔다. 단계마다 `ros2 run`으로 새로 띄우면 프로세스
	시작·발견·연결 대기·1초 대기가 매번 들었다.
	"""
	if _ARM:
		return _ARM['node']
	import rclpy
	from rclpy.context import Context
	from rclpy.executors import SingleThreadedExecutor
	from rclpy.parameter import Parameter

	from rospider_manipulation.arm_pick_node import ArmPickNode

	class ArmServer(ArmPickNode):
		log = _ArmLog()

		def get_logger(self):  # noqa: ANN201 — rclpy 로거 자리
			return self.log

	context = Context()
	rclpy.init(context=context)
	node = ArmServer(
		context=context,
		parameter_overrides=[
			Parameter('use_sim_time', value=True),
			Parameter('use_odom', value=False),
		],
	)
	executor = SingleThreadedExecutor(context=context)
	executor.add_node(node)
	defaults = {
		name: node.get_parameter(name).value
		for name in node._parameters  # noqa: SLF001 — 선언된 전부
	}
	_ARM.update(node=node, executor=executor, context=context,
				defaults=defaults)
	return node


def close_arm() -> None:
	"""띄워 둔 팔 노드를 내린다."""
	if not _ARM:
		return
	_ARM['executor'].shutdown()
	_ARM['node'].destroy_node()
	_ARM['context'].try_shutdown()
	_ARM.clear()


def parameter_value(value, default):  # noqa: ANN001, ANN201
	"""`-p key:=value` 문자열을 선언된 기본값의 형으로 (ros2 run과 같게 YAML)."""
	import yaml

	value = yaml.safe_load(str(value)) if isinstance(value, str) else value
	if isinstance(default, float):
		return float(value)
	if isinstance(default, list) and default and isinstance(default[0], float):
		return [float(v) for v in value]
	return value


def arm(arguments: dict) -> bool:
	"""팔 노드로 한 번 (성공이면 True). 파라미터는 매번 기본값 + 이번 인자 —
	새로 띄우던 때와 같게 이전 호출 값이 남지 않는다.
	"""
	from rclpy.parameter import Parameter

	forget_look()
	arguments = {
		'move_seconds': ARM_MOVE_SECONDS, 'step_pause': ARM_STEP_PAUSE,
		'push_seconds': ARM_PUSH_SECONDS, 'start_wait': ARM_START_WAIT,
		**arguments
	}
	node = arm_node()
	values = dict(_ARM['defaults'])
	for key, value in arguments.items():
		if key in values and key not in ('use_sim_time', 'use_odom'):
			values[key] = parameter_value(value, values[key])
	node.set_parameters([Parameter(k, value=v) for k, v in values.items()])
	node.load_parameters()
	node.log.lines.clear()
	try:
		ok = node.run(list(values['target']), list(values['place']))
	except Exception as error:  # noqa: BLE001 — 로그에 남기고 실패로
		node.log.error(repr(error))
		ok = False
	text = '\n'.join(node.log.lines)
	with open(ARM_LOG.format(stage=values['stage']), 'w',
				encoding='utf-8') as file:
		file.write(text + '\n')
	if not ok:
		print(text[-600:])
	return ok


def robot_arguments() -> dict:
	"""지금 로봇 자세 (팔 좌표 변환용, 가까운 일 틀)."""
	x, y, height, roll, pitch, yaw = local()
	return {
		'use_sim_time': 'true',
		'use_odom': 'false',
		'robot_xy': f'[{x}, {y}]',
		'robot_yaw': yaw,
		'base_height': height,
		'robot_tilt': f'[{roll}, {pitch}]',
	}


def move_arguments(
	move: jenga_task.Move, home: tuple[float, float, float]
) -> dict:
	"""놓기·밀기 인자 (jenga_task.build와 같다). home은 가까운 일 틀."""
	arguments = {
		'place_clearance': (
			PLACE_CLEARANCE_TRUTH
			if POSE['mode'] == 'truth' else PLACE_CLEARANCE_SELF
		),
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
	# 자체 추정이면 미는 손끝을 조금 높게 — 닫은 손끝이 아래층 위 4 mm를 지나
	# 가는데, 기울기·탑 자리 오차로 손끝이 1층을 긁어 1층이 통째로 밀렸다
	raise_push = 0.0 if POSE['mode'] == 'truth' else PUSH_RAISE_SELF
	arguments['push_height'] = PUSH_HEIGHT_DEFAULT + raise_push
	if move.end_push:
		arguments['push_open'] = END_PUSH_OPEN
		arguments['push_height'] = END_PUSH_HEIGHT + raise_push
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
	from rospider_perception.block_finder import capture, coarse_blocks

	home = home_pose()
	tower = to_world((*TOWER_CENTER, 0.0), home)
	hidden: list[Seen] = []  # 헛걸음 자리 근처라 뺀 후보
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
			time.sleep(SCAN_TURN_SETTLE)  # 돈 뒤 몸 흔들림 (영상·자세 시점 어긋남)
			look(SCAN_JOINTS)
			rgb, intrinsics, camera = capture(pose)
			misses = miss_spots()
			for x, y, yaw in coarse_blocks(rgb, intrinsics, camera):
				if any(math.dist((x, y), m) < MISS_RADIUS for m in misses):
					if all(
						math.dist((x, y), h[:2]) >= MERGE_DISTANCE
						for h in hidden
					):
						hidden.append((x, y, yaw))
					continue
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
		# 찾은 게 있으면 여기서 멈춘다. 다음 둘러볼 곳까지 걷고 돌면 자체 추정이
		# 흘러 같은 블록을 두 번 셌다 (9개가 13개). 남은 블록은 다음 둘러보기에서
		if len(known) >= wanted or (known and POSE['mode'] != 'truth'):
			return
	# 헛걸음 자리에 가려진 것뿐이면 그것도 가 본다 — 진짜 블록을 다가가다 놓친
	# 자리였는데 기억이 그 블록을 끝까지 가렸다 (9번째를 못 찾고 멈춤)
	for number, (x, y, yaw) in enumerate(hidden):
		known[f'hidden_{number}'] = (x, y, yaw)
	if hidden:
		print(f'  헛걸음 자리 후보 {len(hidden)}개를 다시 넣는다')


def fetch_and_place(
	walker: Walker,
	move: jenga_task.Move,
	known: dict[str, Seen],
) -> str | None:
	"""known에서 가장 가까운 블록을 가져와 move대로 놓는다. 놓은 모델 이름.

	가져온 블록(과 카메라로 못 찾은 후보)은 known에서 뺀다.
	"""
	home = home_pose()
	home_pose_before = home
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
	if POSE['mode'] == 'truth':
		if not walk_path(walker, stand, yaw, blocked):
			del known[key]
			return ''
		seen = locate((bx, by))
	else:
		# 자체 추정은 걸은 거리를 틀리게 센다 (작업 자세에서 한 번에 0.45 m를
		# 걸으니 블록이 몸 아래로 들어갔다). 들어가는 곳까지만 가서 카메라로 보며
		# 조금씩 다가간다
		prepare_look(SCAN_JOINTS)  # 블록까지 걷는 동안 멀리 보는 자세로
		if not walk_path(walker, stand, yaw, blocked, stop_at_lead=True):
			del known[key]
			return ''
		tick('걷기(블록)')
		tower = to_world((*TOWER_CENTER, 0.0), home)
		tower_local = change_frame((tower[0], tower[1], 0.0), pose, local)
		seen = servo_to_block(
			walker, change_frame((bx, by, 0.0), pose, local)[:2],
			(*tower_local[:2], TOWER_KEEP)
		)
		tick('다가가기')
		if seen is None:
			print('  다가가며 다시 봤는데 없다')
			remember_miss((bx, by))
	del known[key]
	if seen is None:
		print('  카메라로 못 찾았다 — 후보에서 뺀다')
		return ''
	sx, sy, syaw = seen
	# 둘러보기에서 같은 블록을 두 번 셌을 수 있다 (도는 동안 추정이 흘러) — 집을
	# 블록 근처 후보도 지운다
	gx, gy, _ = change_frame((sx, sy, 0.0), local, pose)
	for other in [
		k for k, v in known.items() if math.dist(v[:2], (gx, gy)) < 0.3
	]:
		del known[other]
	# 파지 보조가 붙일 모델 = 추정 위치에 가장 가까운 참값 (시뮬 장치).
	# 추정은 작업 틀이라 로봇 기준으로 바꾼 뒤 참값 로봇 자세로 월드에 놓는다
	poses = model_poses()
	world = task_to_world((sx, sy))
	name = min(BLOCKS, key=lambda k: math.dist(poses[k][:2], world))
	print(
		f'  카메라 추정 ({sx:.3f}, {sy:.3f}) — 참값 대비 '
		f'{math.dist(poses[name][:2], world) * 1000:.1f} mm ({name})'
	)
	# 놓을 때 설 자리 (가까운 일 틀로 어림 — 손끝각·쥐는 끝을 정하는 데만 쓴다)
	home_guess = change_frame(home, pose, local)
	arguments = {
		**robot_arguments(),
		**move_arguments(move, home_guess),
		'stage': 'pick',
		'place_robot': vector(home_guess),
		'target': vector((sx, sy, jenga_task.BLOCK_HEIGHT / 2)),
		'target_yaw': syaw,
		'grasp_model': name,
	}
	ok = arm(arguments)
	if not ok and POSE['mode'] != 'truth':
		# 빈손으로 쥐었다 — 그 자리에서 다시 보고 한 번 더. 둘러보기·다른 블록으로
		# 가면 40 s 넘게 들었다 (참값 없는 판에서 첫 블록이 두 실행 연달아 빈손)
		again = locate((sx, sy))
		if again is not None:
			sx, sy, syaw = again
			print(f'  빈손 — 다시 봐서 한 번 더 ({sx:.3f}, {sy:.3f})')
			arguments.update(
				robot_arguments(), target_yaw=syaw,
				target=vector((sx, sy, jenga_task.BLOCK_HEIGHT / 2))
			)
			ok = arm(arguments)
	tick('집기')
	if not ok:
		# 못 쥐었거나 들다 놓쳤다 — 블록은 바닥에 있으니 다시 둘러봐 찾는다
		print('  집기 실패 — 다시 찾는다')
		return ''
	if POSE['mode'] != 'truth':  # 탑 쪽으로 걷는 동안 멀리 보는 자세로
		prepare_look(holding_pose(SCAN_JOINTS))
	# 탑으로: 탑 뒤 LEAD_IN에서 곧게 들어가 선다
	if POSE['mode'] == 'truth':
		if not walk_path(walker, home[:2], home[2], obstacles(known)):
			return None
		home_local = home
	else:
		# 탑에 가까이 가기 전에 멀리서 네모를 보고 탑 자리를 다시 잡는다. 2 m를
		# 다녀오면 odom의 탑 자리가 20 cm 넘게 흘러, 그 좌표로 짠 길이 실제 탑을
		# 0.24 m까지 지나가 다리가 탑을 찼다. 블록을 든 채로도 멀리 보는 자세는
		# 시야가 트인다 (깊이 유효 89 % — 화면이 막혔던 건 블록이 안 붙었을 때)
		# 멀리서 본 값으로는 블록 목록을 옮기지 않는다 (틀리면 목록이 망가져 헛걸음이
		# 이어졌다) — 탑 앞에서 가까이 맞춘 값으로만 (아래 shift_known)
		fixed = recheck_home(walker, home, known)
		tick('탑 다시 보기')
		if fixed is not None:
			home = fixed
		if not walk_path(
			walker, home[:2], home[2], obstacles(known), stop_at_lead=True
		):
			return None
		home_local = change_frame(home, pose, local)
		# 0.7 m에서 못 봤을 때만 들어가기 직전(0.64 m 앞)에 다시 본다 — 거리가
		# 거의 같아 둘 다 보면 한 번은 헛수고였다. 마지막은 탑 앞 네모로 맞춘다
		if fixed is None:
			with open(SCATTER_FILE, encoding='utf-8') as file:
				stacked = len(json.load(file).get('slots', {}))
			if stacked:  # 탑이 섰으면 탑으로
				seen = tower_seen(home_local, stacked)
			else:
				seen = look_far(
					home_local[:2], 'square', home_local[2], holding=True,
					search_deg=RECHECK_SEARCH_DEG
				)
			if seen is not None:
				home_local = seen
		from rospider_task.vision_pick import OBSERVE_JOINTS

		prepare_look(holding_pose(OBSERVE_JOINTS))  # 들어가며 네모 볼 자세로
		walker.go(home_local[:2], home_local[2], source=local)
	tick('걷기(탑)')
	home = align_home(walker, home_local)
	tick('탑 맞추기')
	if home is None and POSE['mode'] != 'truth':
		home = restage(walker, home_local, name, move)
	if home is not None and POSE['mode'] != 'truth':
		# 네모로 고친 만큼 기억해 둔 블록 자리도 옮긴다 (같은 흐름을 겪었다)
		fixed = change_frame(home, local, pose)
		shift_known(known, home_pose_before, fixed)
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
		**move_arguments(move, home),
		'stage': 'place',
		'grasp_model': name,
	}
	ok = arm(arguments)
	tick('놓기')
	if not ok:
		return None
	# 곧게 물러난다 (돌면 발이 탑을 찬다) — 금지 구역 밖까지만, 다음 길은 거기서
	walker.go(
		(home[0] - BACK_OFF * math.cos(home[2]),
			home[1] - BACK_OFF * math.sin(home[2])),
		home[2], tolerance=0.03, sideways=True, source=local
	)
	tick('물러나기')
	return name


def use_pose(mode: str, walker: Walker) -> None:
	"""자세 공급원을 고른다 (truth 참값 / odom 자체 추정 / map 지도 위치 추정)."""
	POSE['mode'] = mode
	POSE.pop('local', None)
	if mode == 'odom':
		walker.listen()
		POSE['fn'] = walker.odom_state
	elif mode == 'map':
		walker.listen_map()
		POSE['fn'] = walker.map_state
		POSE['local'] = walker.odom_state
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
			tick('기타')
			belief_error(home_pose(), f'{number}번째 시작')
			if mode == 'truth':
				known = floor_blocks(placed)
			elif not known:
				# 목록이 비었을 때만 둘러본다 (한 바퀴 60~90 s). 목록 좌표는 탑
				# 네모로 고칠 때마다 함께 옮기고(shift_known), 가까이서 다시 보며
				# 다가가니 수십 cm 틀려도 된다 (예전엔 매번 둘러봤다 — 9개 50분)
				scan(walker, known, len(moves) - len(placed))
				tick('둘러보기')
			print(f'[{number}/{len(moves)}]')
			name = fetch_and_place(walker, moves[number - 1], known)
			if name == '' and misses < MAX_MISSES:  # 못 찾은 후보 — 다음 후보로
				misses += 1
				if POSE['mode'] != 'truth':
					# 헛걸음마다 좌표가 흘러 18 cm까지 틀어진 채 탑 옆을 지나다 탑을
					# 쳤다 — 다음 후보 전에 탑을 멀리서 다시 본다
					recheck_home(walker, home_pose(), known)
				continue
			if not name:
				print(f'{number}번째에서 실패. 멈춘다')
				return 1
			placed.add(name)
			save_placed(placed, number, name)
			print(f'  {name} 놓음 ({time.time() - start:.0f} s)')
			print(f'  [시간] {times_report()}')
			number += 1
	finally:
		walker.close()
		close_arm()
	return check() if last == len(moves) else 0


def task_to_world(point: tuple[float, float]) -> tuple[float, float]:
	"""가까운 일 틀의 점 → 월드 (참값). 로봇 기준으로 바꿔 참값 자세로 놓는다."""
	if POSE['mode'] == 'truth':
		return point
	x, y, *_, yaw = local()
	dx, dy = point[0] - x, point[1] - y
	ahead = math.cos(yaw) * dx + math.sin(yaw) * dy
	left = -math.sin(yaw) * dx + math.cos(yaw) * dy
	tx, ty, *_, tyaw = robot_state()
	return to_world((ahead, left, 0.0), (tx, ty, tyaw))[:2]


def shift_known(
	known: dict[str, Seen],
	old: tuple[float, float, float],
	new: tuple[float, float, float],
) -> None:
	"""탑 앞 자리가 old → new로 고쳐졌을 때, 기억한 블록들도 같은 강체 변환으로."""
	for key, (x, y, yaw) in list(known.items()):
		mx, my, myaw = change_frame(
			(x, y, yaw or 0.0), lambda: (*old[:2], 0, 0, 0, old[2]),
			lambda: (*new[:2], 0, 0, 0, new[2])
		)
		known[key] = (mx, my, None if yaw is None else myaw)


def home_from_square(square: tuple[float, float, float]) -> tuple[float, ...]:
	"""빨간 네모 (중심 x, y, yaw) → 탑 앞에 설 자리 (x, y, yaw)."""
	sx, sy, syaw = square
	yaw = syaw - TOWER_YAW
	return (
		sx - math.cos(yaw) * TOWER_CENTER[0] + math.sin(yaw) * TOWER_CENTER[1],
		sy - math.sin(yaw) * TOWER_CENTER[0] - math.cos(yaw) * TOWER_CENTER[1],
		yaw
	)


_LAST_LOOK: dict = {}


def look(joints: tuple[float, ...]) -> None:
	"""팔을 보기 자세로. 이미 그 자세면 옮기지 않고 흔들림만 짧게 기다린다.

	한 번 볼 때 5.5 s(연결 1 + 이동 2 + 대기 2.5)를 썼다 — 블록 하나에 10번 넘게
	본다. 이동 LOOK_MOVE, 도착 뒤 LOOK_SETTLE (몸이 걸음을 멈춘 뒤 흔들림 포함).
	"""
	if _LAST_LOOK.get('joints') != tuple(joints):
		prepare_look(joints)
	# 도착(미리 보냈으면 걷는 동안 이미) 뒤 LOOK_SETTLE — 걸음을 멈춘 뒤 흔들림도
	arrive = _LAST_LOOK['ready'] - time.time()
	time.sleep(max(0.0, arrive) + LOOK_SETTLE)


def prepare_look(joints: tuple[float, ...]) -> None:
	"""팔을 보기 자세로 보내고 기다리지 않는다 (걷는 동안 옮겨 둔다).

	다음 look(joints)는 도착 시각까지만 기다린다. 띄워 둔 팔 노드의 발행기를 쓴다.
	"""
	from builtin_interfaces.msg import Duration
	from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

	from rospider_manipulation.arm_pick_node import ARM_JOINTS

	if _LAST_LOOK.get('joints') == tuple(joints):
		return
	message = JointTrajectory()
	message.joint_names = list(ARM_JOINTS)
	point = JointTrajectoryPoint()
	point.positions = [float(v) for v in joints]
	point.time_from_start = Duration(
		sec=int(LOOK_MOVE), nanosec=int((LOOK_MOVE % 1) * 1e9)
	)
	message.points = [point]
	arm_node()._arm_pub.publish(message)  # noqa: SLF001 — 같은 팔 제어기
	_LAST_LOOK.update(joints=tuple(joints), ready=time.time() + LOOK_MOVE)


def forget_look() -> None:
	"""팔을 다른 노드(arm_pick_node)가 움직였다 — 다음 보기는 다시 옮긴다."""
	_LAST_LOOK.clear()


def holding_pose(joints: tuple[float, ...]) -> tuple[float, ...]:
	"""블록을 든 채 볼 때의 팔 자세: 손목(joint5)만 90° 돌린다.

	카메라는 손목 회전 앞(link4)에 붙어 있어 보는 곳은 그대로다. 손목 0이면 든
	블록의 긴 축이 카메라가 보는 방향과 나란해 렌즈 쪽으로 뻗는다 — 멀리 보는
	자세에선 화면이 통째로 가려져 빨간 네모를 못 봤다. 90° 돌리면 블록은 화면
	아래쪽에 가로로 걸친다.
	"""
	return (*joints[:4], HOLD_WRIST)


def look_far(
	expected: tuple[float, float],
	what: str,
	home_yaw: float = 0.0,
	holding: bool = False,
	search_deg: float = 45.0,
) -> tuple[float, float, float] | None:
	"""멀리 보는 자세로 앞을 찍어 블록('block') 또는 탑 자리('square')를 다시 찾는다.

	expected와 결과는 가까운 일 틀(local)이다.

	Returns:
		블록이면 (x, y, yaw 또는 0), 네모면 탑 앞에 설 자리 (x, y, yaw). 없으면 None.
	"""
	from rospider_perception.block_finder import (
		capture, coarse_blocks, square_pose
	)

	look(holding_pose(SCAN_JOINTS) if holding else SCAN_JOINTS)
	rgb, intrinsics, camera = capture(local)
	from PIL import Image
	Image.fromarray(rgb).save(LOOK_FAR_IMAGE)  # 마지막으로 멀리 본 영상 (확인용)
	if what == 'square':
		square = square_pose(
			rgb, intrinsics, camera, home_yaw + TOWER_YAW, search_deg
		)
		if square is None:
			return None
		home = home_from_square(square)
		print(
			f'  멀리서 본 탑 앞 자리: 예상과 '
			f'{math.dist(home[:2], expected) * 1000:.0f} mm, '
			f'{math.degrees(wrap(home[2] - home_yaw)):+.1f}°'
		)
		return home
	# 보이는 블록 중 예상 자리에 가장 가까운 것 (거리 제한 없이 — 어느 블록을
	# 가져와도 된다). 1.5 m 밖에서 둘러본 대략 자리는 60 cm까지 틀려 35 cm 안만
	# 보다가 세 번 헛걸음했다. 탑 둘레 블록은 뺀다
	tower = to_world((*TOWER_CENTER, 0.0), home_pose())
	tower = change_frame((tower[0], tower[1], 0.0), pose, local)
	found = [
		b for b in coarse_blocks(rgb, intrinsics, camera)
		if math.dist(b[:2], tower[:2]) >= TOWER_IGNORE
	]
	if not found:
		return None
	x, y, yaw = min(found, key=lambda b: math.dist(b[:2], expected))
	gap = math.dist((x, y), expected) * 1000
	print(f'  멀리서 다시 본 블록: 예상과 {gap:.0f} mm')
	return x, y, yaw or 0.0


def align_home(
	walker: Walker, home: tuple[float, float, float]
) -> tuple[float, float, float] | None:
	"""탑 앞에서 빨간 네모를 보고 탑 자리를 다시 잡아 그 앞에 선다.

	자체 추정은 흐르거나(odom) 튄다(AMCL). 네모가 보이는 자리(관찰 자세)에서 네모의
	중심·방향을 재어 탑 앞 자리를 고치고, 그 자리로 다시 걷는다. home과 결과는
	가까운 일 틀(local).
	참값 모드에선 하지 않는다. **자체 추정 모드는 아직 통과 못 했다** (실험-0015).
	"""
	from rospider_perception.block_finder import capture, square_pose

	if POSE['mode'] == 'truth':  # 참값이면 고칠 것이 없다 (검증된 흐름 그대로)
		return home
	from rospider_task.vision_pick import OBSERVE_JOINTS

	searches = list(SQUARE_SEARCH)
	tries = 0
	while tries < ALIGN_TRIES:
		look(holding_pose(OBSERVE_JOINTS))  # 블록을 든 채다
		rgb, intrinsics, camera = capture(local)
		square = square_pose(
			rgb, intrinsics, camera, home[2] + TOWER_YAW, ALIGN_SEARCH_DEG
		)
		if square is None:
			# 관찰 자세는 앞 0.09~0.34 m만 본다. 돌아보고, 그래도 없으면 물러나 본다
			if not searches:
				print('  빨간 네모를 못 찾았다')
				return None
			turn, back = searches.pop(0)
			x, y, *_, heading = local()
			print(f'  네모 찾기: {math.degrees(turn):+.0f}°, 뒤로 {back:.2f} m')
			walker.go(
				(x - back * math.cos(heading), y - back * math.sin(heading)),
				wrap(home[2] + turn), tolerance=0.02, sideways=True,
				source=local
			)
			continue
		tries += 1
		seen = home_from_square(square)
		shift = math.dist(seen[:2], home[:2])
		turn = wrap(seen[2] - home[2])
		print(
			f'  네모로 본 탑 앞: {shift * 1000:.1f} mm, '
			f'{math.degrees(turn):+.2f}° 어긋남'
		)
		home = seen
		save_home(change_frame(home, local, pose))  # 다음 길 찾기는 전역 틀
		x, y, *_, heading = local()
		if (
			math.dist((x, y), home[:2]) < ALIGN_XY and
			abs(wrap(heading - home[2])) < ALIGN_YAW
		):
			return home
		walker.go(
			home[:2], home[2], tolerance=ALIGN_XY / 2, sideways=True,
			source=local
		)
	return home


def recheck_home(
	walker: Walker, home: tuple[float, float, float], known: dict[str, Seen]
) -> tuple[float, float, float] | None:
	"""탑에서 RECHECK_DISTANCE 떨어진 곳에서 탑 쪽을 보고 네모로 탑 앞 자리를 고친다.

	Returns:
		고친 탑 앞 자리 (전역 틀) 또는 못 봤으면 None.
	"""
	tower = to_world((*TOWER_CENTER, 0.0), home)
	x, y, *_ = pose()
	distance = math.dist((x, y), tower[:2])
	bearing = math.atan2(tower[1] - y, tower[0] - x)
	if distance > RECHECK_DISTANCE + 0.1:
		spot = (
			tower[0] - RECHECK_DISTANCE * math.cos(bearing),
			tower[1] - RECHECK_DISTANCE * math.sin(bearing)
		)
		path = plan_path((x, y), spot, obstacles(known))
		for point in path or []:
			walker.go(point, tolerance=WAYPOINT_TOLERANCE)
	with open(SCATTER_FILE, encoding='utf-8') as file:
		stacked = len(json.load(file).get('slots', {}))
	for turn in (0.0, math.radians(25), math.radians(-25)):
		x, y, *_ = pose()
		face = math.atan2(tower[1] - y, tower[0] - x) + turn
		walker.go((x, y), face, tolerance=0.05)
		guess = change_frame(home, pose, local)
		if stacked:
			# 탑이 섰으면 멀리서는 네모 대신 탑(쌓인 나무 덩어리)으로 자리를 잡는다 —
			# 탑이 네모의 먼 띠를 가려 네모 추정이 20~45 cm 틀렸다. 방향은 기억한 값
			fixed = tower_seen(guess, stacked)
			if fixed is not None:
				fixed = change_frame(fixed, local, pose)
				if math.dist(fixed[:2], home[:2]) <= RECHECK_MAX_SHIFT:
					save_home(fixed)
					return fixed
			continue
		seen = look_far(
			guess[:2], 'square', guess[2], holding=True,
			search_deg=RECHECK_SEARCH_DEG
		)
		if seen is not None:
			fixed = change_frame(seen, local, pose)
			if (
				math.dist(fixed[:2], home[:2]) > RECHECK_MAX_SHIFT or
				abs(wrap(fixed[2] - home[2])) > math.radians(RECHECK_SEARCH_DEG)
			):
				print('  멀리서 본 탑 자리가 너무 다르다 — 버린다')
				continue
			save_home(fixed)
			return fixed
	print('  멀리서 탑 네모를 못 봤다 — 기억한 자리로 간다')
	return None


def tower_seen(
	guess: tuple[float, float, float], stacked: int
) -> tuple[float, float, float] | None:
	"""멀리 보는 자세(든 채)로 탑 덩어리를 찾아 탑 앞 자리 (local 틀)를 낸다.

	쌓인 높이의 절반 평면에 투영한 나무색 덩어리 중 예상 탑 자리에서 가장 가까운
	것 (RECHECK_MAX_SHIFT 안). 방향은 guess 그대로 둔다.
	"""
	from rospider_perception.block_finder import capture, coarse_blocks

	look(holding_pose(SCAN_JOINTS))
	rgb, intrinsics, camera = capture(local)
	layers = (stacked + 2) // 3
	height = max(jenga_task.BLOCK_HEIGHT, layers * jenga_task.BLOCK_HEIGHT / 2)
	tower = to_world((*TOWER_CENTER, 0.0), guess)
	found = [
		b for b in coarse_blocks(rgb, intrinsics, camera, height=height)
		if math.dist(b[:2], tower[:2]) <= RECHECK_MAX_SHIFT
	]
	if not found:
		print('  멀리서 탑 덩어리를 못 봤다')
		return None
	tx, ty, _ = min(found, key=lambda b: math.dist(b[:2], tower[:2]))
	print(f'  멀리서 본 탑: 예상과 {math.dist((tx, ty), tower[:2]) * 1000:.0f} mm')
	yaw = guess[2]
	return (
		tx - math.cos(yaw) * TOWER_CENTER[0] + math.sin(yaw) * TOWER_CENTER[1],
		ty - math.sin(yaw) * TOWER_CENTER[0] - math.cos(yaw) * TOWER_CENTER[1],
		yaw
	)


def restage(
	walker: Walker,
	home: tuple[float, float, float],
	name: str,
	move: jenga_task.Move,
) -> tuple[float, float, float] | None:
	"""네모를 못 찾았을 때: 블록을 잠시 내려놓고 빈손으로 멀리 봐 탑 자리를 다시 잡는다.

	멀리 보는 자세에선 든 블록이 렌즈 바로 앞을 막는다 (깊이 영상이 전부 −inf —
	0.3 m 안). 가까이 보는 자세는 앞 0.09~0.34 m만 봐서, 먼 블록을 가지러 2 m를
	다녀오면 odom이 흘러 네모가 그 밖이었다. 그래서 탑 뒤 진입 지점에서 블록을
	바닥에 두고, 멀리 봐 탑 자리를 고친 뒤, 다시 집어 간다. local 틀.
	"""
	print('  블록을 잠시 내려놓고 멀리 봐 탑 자리를 다시 잡는다')
	lead = behind(home)
	walker.go(lead, home[2], tolerance=0.02, sideways=True, source=local)
	x, y, height, roll, pitch, yaw = local()
	spot = (
		x + PICK_REACH * math.cos(yaw), y + PICK_REACH * math.sin(yaw),
		jenga_task.BLOCK_HEIGHT / 2
	)
	down = {
		**robot_arguments(), 'stage': 'place', 'grasp_model': name,
		'place': vector(spot), 'place_yaw': yaw + math.pi / 2,
		'release_open': RELEASE_OPEN, 'grasp_height': GRASP_HEIGHT,
		'grip_close': GRIP_CLOSE, 'all_models': '[' + ', '.join(BLOCKS) + ']'
	}
	if not arm(down):
		return None
	seen = look_far(home[:2], 'square', home[2])
	if seen is None:
		print('  멀리 봐도 빨간 네모가 없다')
		return None
	home = seen
	block = locate(spot[:2])
	if block is None:
		return None
	up = {
		**robot_arguments(), **move_arguments(move, home),
		'stage': 'pick', 'place_robot': vector(home),
		'target': vector((block[0], block[1], spot[2])),
		'target_yaw': block[2], 'grasp_model': name
	}
	if not arm(up):
		return None
	walker.go(home[:2], home[2], source=local)
	return align_home(walker, home)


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
	"""흩뿌리기·경로 계획·팔 파라미터 변환을 본다."""
	# ros2 run -p 문자열과 같은 값이 되어야 한다 (정수는 선언된 실수로)
	assert parameter_value('[0.1, 2]', [0.0]) == [0.1, 2.0]
	assert parameter_value('true', False) is True
	assert parameter_value(3, 0.0) == 3.0
	assert parameter_value('pick', '') == 'pick'
	assert parameter_value('[jenga_1]', ['a']) == ['jenga_1']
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
	assert plan_path((0.0, 0.0), (0.01, 0.0), wall) == [(0.01, 0.0)]
	# 두 틀 사이 옮기기: 로봇이 틀 A (1, 0, 90°), 틀 B (0, 0, 0°)에 있으면
	# A의 (1, 1, 90°) — 로봇 앞 1 m — 는 B의 (1, 0, 0°)
	moved = change_frame(
		(1.0, 1.0, math.pi / 2), lambda: (1.0, 0.0, 0, 0, 0, math.pi / 2),
		lambda: (0.0, 0.0, 0, 0, 0, 0.0)
	)
	assert all(abs(a - b) < 1e-9 for a, b in zip(moved, (1.0, 0.0, 0.0)))
	# 몸통이 1.6° 앞으로 숙음: 몸통 틀 중력 반작용 (−g sin, 0, g cos) → IMU 틀로
	g, th = 9.81, math.radians(1.6)
	body = (-g * math.sin(th), 0.0, g * math.cos(th))
	c, s_ = math.cos(-IMU_YAW_IN_BASE), math.sin(-IMU_YAW_IN_BASE)
	imu = (c * body[0] - s_ * body[1], s_ * body[0] + c * body[1], body[2])
	roll, pitch = accel_tilt([imu] * 5)
	assert abs(roll) < 1e-9 and abs(pitch - th) < 1e-9, (roll, pitch)
	# 탑 앞 자리가 (0, 0, 0) → (0, 0.1, 0)으로 고쳐지면 블록도 y +0.1
	known = {'a': (1.0, 0.0, None)}
	shift_known(known, (0.0, 0.0, 0.0), (0.0, 0.1, 0.0))
	assert all(abs(a - b) < 1e-9 for a, b in zip(known['a'][:2], (1.0, 0.1)))
	assert known['a'][2] is None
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
		choices=('truth', 'odom', 'map'),
		default='truth',
		help='로봇 자세: truth 시뮬 참값, odom EKF, map 지도+AMCL (둘 다 탑 앞에서 네모로 고침)'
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
