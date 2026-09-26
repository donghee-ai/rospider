#!/usr/bin/env python3
"""바닥 네모 안에 젠가 3층을 쌓는다 (Gazebo). 층마다 3개, 층마다 90° 돌려.

    python3 jenga_task.py setup   # 블록 9개를 로봇 옆 공급 더미 두 곳에 쌓는다
    python3 jenga_task.py build   # 9번 집어 옮긴다 (arm_pick_node를 차례로 돌린다)
    python3 jenga_task.py build --moves 4-9   # 중간부터 (실패 뒤 이어 하기)
    python3 jenga_task.py check   # 블록이 목표 자리에 있는지 본다
    python3 jenga_task.py --selftest

보행 노드(공식 기본 자세)가 떠 있어야 한다. 배치는 **로봇이 실제로 선 자리
기준**이다 — setup이 그때 로봇 위치·방향을 읽어 공급 더미와 바닥 네모를 로봇 앞에
놓는다 (사람이 로봇 앞에 블록을 놓는 것).

로봇 위치·방향은 **Gazebo 참값**을 쓴다 (시뮬 지름길). 실기체라면 상태 추정
(/odom)으로 바꾼다 — arm_pick_node의 use_odom. 옮기기마다 새로 읽는다.

배치 (로봇 base_footprint 기준, m):

- 팔은 어깨에서 수평 0.081~0.156 m 고리 안에서만 수직으로 집는다 (1~5층 높이
  모두 같다, arm_ik). 탑 중심은 어깨 앞 0.115 — 층마다 블록 셋이 이 고리에 든다
- 블록은 **서로 붙인다** (실제 젠가). 손가락이 블록 옆으로 10 mm씩 나와 붙여서는
  놓을 수 없다. 층의 첫 블록은 제자리에, 다음 블록은 15 mm 떨어뜨려 놓고
  그리퍼를 다 닫아 바깥에서 밀어 붙인다
- 밀기는 1·3층은 −y 쪽에서, 2층은 먼 쪽(+x)에서 한다. 가까운 쪽은 팔이 못 접힌다
"""
import argparse
import math
import pathlib
import re
import subprocess
import sys
import time
from typing import Final, NamedTuple

from terrain_test import robot_state

BLOCK_WIDTH: Final[float] = 0.025
BLOCK_HEIGHT: Final[float] = 0.015
TOWER_CENTER: Final[tuple[float, float]] = (0.185, 0.0)  # 어깨 앞 0.12
# 1층 블록 긴 축 (로봇 기준 rad). 45° 돌리면 층마다 블록 셋이 어깨에서 보는
# 거리 차가 0.7배로 줄어 수직 파지 고리(폭 7.5 cm)에 든다. 0°면 2층 먼 블록이
# 고리 밖이다 (tools 밖 배치 탐색 결과, 문서 참고)
TOWER_YAW: Final[float] = -math.pi / 4
# 층마다 미는 방향 (+1/−1). 가까운 쪽(몸통 쪽)에서는 팔이 못 접혀 못 민다
PUSH_SIGNS: Final = (1, -1, 1)
# 같은 층 블록 중심 간격. 폭 25 mm + 0.5 mm (실제 블록도 치수 공차가 있다)
PITCH: Final[float] = 0.0255
# 밀기 전 틈. 놓고 벌린(−0.10) 손가락 바깥면이 블록 옆 14.5 mm까지 나온다.
# 15 mm였을 때는 좁게(−0.16) 벌려야 해서 한쪽 손가락이 블록에 붙은 채 남아
# 이웃과 사이에 낀 블록을 마찰로 다시 들어 올렸다
GAP: Final[float] = 0.020
RELEASE_OPEN: Final[float] = -0.10  # 안쪽 간격 31.2 mm (블록 양옆 3.1 mm)
# 닫는 명령. 손가락이 블록에 닿는 값(−0.22, 표면 간격 25.0 mm)을 조금만 넘긴다
# (쥠 판정 hold_margin 0.01 rad를 넘길 만큼 — −0.225는 판정이 안 돼 빈손으로 멈췄다).
# −0.25로 누르면 막힌 손가락을 손가락 관절(평행사변형 대신 따로 구동)이 비틀어
# 물리 풀이가 깨지고 몸통이 바닥으로 8.5 mm 꺼졌다 (실험-0013). 실기체 쥠 명령
# 450 펄스 = −0.21 rad도 거의 누르지 않는다
GRIP_CLOSE: Final[float] = -0.235
# 2층부터 셋째 블록: GAP만큼 떨어뜨리면 중심이 25.5 + 20 mm로 아래층 끝(37.5 mm)
# 밖이라 기울어 떨어졌다 (실험-0008). 대신 **긴 축으로 SLIDE 비켜** 이웃 옆에
# 바로 놓고(손가락은 이웃 끝 너머), 끝면을 다 닫은 그리퍼로 밀어 맞춘다.
# 쥐는 곳은 블록 중심에서 END_GRIP (손가락 x −6.1~+3.0 mm가 블록 안이고, 이웃
# 끝 37.5 mm보다 3 mm 이상 바깥)
HALF_LENGTH: Final[float] = 0.0375
SLIDE: Final[float] = 0.016
END_GRIP: Final[float] = 0.031
ACROSS_CLEAR: Final[float] = 0.001  # 이웃과 틈 0.5 → 1.5 mm (놓기 오차 여유)
END_PUSH_OPEN: Final[float] = -0.62  # 바깥 폭 24.7 mm = 블록 끝면
# 닫은 손끝은 공구점 26.2 mm 아래 → 블록 중심 3.2 mm 아래 (아래층 위 4 mm)
END_PUSH_HEIGHT: Final[float] = 0.023
# 층마다 셋째 블록을 비킬 쪽 (블록 긴 축 +1/−1, 1층은 GAP 밀기라 안 씀)
SLIDE_SIGNS: Final = (0, -1, -1)
# 밀기 전 손가락 면이 블록 옆면에서 떨어질 거리
PUSH_CLEARANCE: Final[float] = 0.004
# 최종 자리보다 이만큼 더 민다 (이웃에 닿아 면이 맞도록). 블록이 밀리며 옆으로
# 미끄러져 20 mm 중 14 mm만 가고 이웃에 못 닿은 채 돌아 있었다
OVERPUSH: Final[float] = 0.002
# 공구점에서 미는 손가락 면까지 최대 (arm_pick_node FINGER_BACK). 닿는지 볼 때만
FINGER_BACK: Final[float] = 0.0061
# 공급 더미 (중심 x, y, 블록 긴 축 yaw, 블록 수). 앞다리·몸통을 피한 앞쪽
# 초승달(x 0.14~0.22) 안. 몸통 옆(|y| 0.09~0.15)은 앞다리 허벅지가 바닥 위
# 64~137 mm에 있어 손목이 부딪힌다
PILES: Final = (
	(0.165, -0.095, -math.pi / 4, 5),
	(0.165, 0.095, math.pi / 4, 4),
)
# 작업 자세 (공식 발끝 좌표 mm, 다리 1~6). 앞다리(1 LF, 6 RF)를 옆·뒤로
# 벌려 몸 앞을 비운다. 나머지는 공식 DEFAULT_POSE 그대로. 공식 IK로 닿는지 봤다
WORK_STANCE_MM: Final = (
	100.0, 200.0, -70.0,
	0.0, 183.535, -70.0,
	-163.6, 140.805, -70.0,
	-163.6, -140.805, -70.0,
	0.0, -183.535, -70.0,
	100.0, -200.0, -70.0,
)
# 작업 자세의 다리 오도메트리 미끄러짐 배율 (앞뒤, 옆). 기본 자세 값(0.68, 0.51)을
# 쓰면 odom이 실제 거리의 0.78·0.86배만 셌다 (시뮬 참값 대비, 12 s씩 앞뒤·옆 걷기).
# 0.68 / 0.78 = 0.87, 0.51 / 0.86 = 0.59. 실기체는 다시 잰다
WORK_ODOM_SCALE: Final = (0.87, 0.59)
LAYERS: Final[int] = 3
# 판정 허용 오차
TOLERANCE_XY: Final[float] = 0.005
TOLERANCE_Z: Final[float] = 0.002
TOLERANCE_YAW_DEG: Final[float] = 5.0
WORLD: Final[str] = 'rospider'
SQUARE_MODEL: Final[str] = 'stack_square'
# setup 때 로봇 자세를 저장해 build·check가 같은 배치를 쓴다
LAYOUT_FILE: Final[str] = '/tmp/jenga_layout.txt'
# 수직 파지 검사용 (arm_pick_node 기본값과 같게)
BASE_HEIGHT: Final[float] = -0.048
# 집는 높이 (공구점이 블록 중심보다 위, m). 19 mm면 손끝이 더미 아래 블록 윗면(중심 아래
# 7.5 mm)에 닿았다 — 손가락 충돌을 상자·원기둥으로 바꾼 뒤 아래 블록까지 쥐어 두 개가
# 들렸다 (원본 메시는 닿아도 무르게 미끄러졌다). 5 mm 올려 손끝이 아래 블록에서 떨어지게
GRASP_HEIGHT: Final[float] = 0.024
PUSH_HEIGHT: Final[float] = 0.012
TOOL: Final[float] = 0.082
Point = tuple[float, float, float]
Pose = tuple[float, float, float]  # (x, y, yaw)


class Move(NamedTuple):
	"""한 번 집어 옮기기. 좌표는 로봇 기준, 높이는 블록 중심."""

	block: str
	pick: Point
	place: Point  # 놓는 자리 (밀 블록이면 GAP만큼 떨어진 곳)
	final: Point  # 최종 자리
	pick_yaw: float  # 더미 블록 긴 축 (로봇 기준)
	yaw: float  # 놓을 블록 긴 축 (로봇 기준)
	push: tuple[Point, Point] | None  # 미는 손가락 면 시작·끝
	grip: float = 0.0  # 쥐는 곳: 블록 중심에서 긴 축으로 (m, 부호는 yaw 방향)
	end_push: bool = False  # 끝면을 닫은 그리퍼로 민다


def layer_z(layer: int) -> float:
	"""바닥에 놓인 블록 층(1부터)의 중심 높이."""
	return BLOCK_HEIGHT / 2 + BLOCK_HEIGHT * (layer - 1)


def supply_positions() -> dict[str, tuple[Point, float]]:
	"""공급 더미 블록 (자리, yaw). jenga_0부터 첫 더미 아래층부터 채운다."""
	positions = {}
	for x, y, yaw, count in PILES:
		for layer in range(1, count + 1):
			positions[f'jenga_{len(positions)}'] = ((x, y, layer_z(layer)), yaw)
	return positions


def pick_order() -> list[str]:
	"""더미 위에서부터 번갈아 집는다 (한쪽 더미만 낮아지지 않게)."""
	stacks = [[] for _ in PILES]
	index = 0
	for number, (*_, count) in enumerate(PILES):
		stacks[number] = [f'jenga_{index + i}' for i in range(count)]
		index += count
	order = []
	while any(stacks):
		for stack in stacks:
			if stack:
				order.append(stack.pop())
	return order


def plan() -> list[Move]:
	"""9번의 옮기기. 층마다 첫 블록은 제자리, 나머지는 떨어뜨려 놓고 민다."""
	cx, cy = TOWER_CENTER
	supply = supply_positions()
	blocks = iter(pick_order())
	moves = []
	for layer in range(1, LAYERS + 1):
		z = layer_z(layer)
		# 층마다 90° 돌린다. u: 첫 블록에서 나머지 쪽으로 가는 방향 (블록이
		# 나란히 놓이는 방향). 밀기는 u 반대로
		yaw = TOWER_YAW + (0.0 if layer % 2 else math.pi / 2)
		sign = PUSH_SIGNS[layer - 1]
		u = (
			sign * math.cos(yaw + math.pi / 2),
			sign * math.sin(yaw + math.pi / 2)
		)
		v = (math.cos(yaw), math.sin(yaw))  # 블록 긴 축
		for k in (-1, 0, 1):
			final = (cx + k * PITCH * u[0], cy + k * PITCH * u[1], z)
			gap = 0.0 if k == -1 else GAP
			place = (final[0] + gap * u[0], final[1] + gap * u[1], z)
			push = None
			grip = 0.0
			slide = SLIDE_SIGNS[layer - 1] if k == 1 else 0
			if slide:
				# 이웃 옆(틈 1.5 mm)에 긴 축으로 비켜 놓고 끝면을 민다
				final = (
					final[0] + ACROSS_CLEAR * u[0],
					final[1] + ACROSS_CLEAR * u[1], z
				)
				place = (
					final[0] + slide * SLIDE * v[0],
					final[1] + slide * SLIDE * v[1], z
				)
				start = slide * (SLIDE + HALF_LENGTH + PUSH_CLEARANCE)
				end = slide * HALF_LENGTH
				push = (
					(final[0] + start * v[0], final[1] + start * v[1], z),
					(final[0] + end * v[0], final[1] + end * v[1], z),
				)
				grip = slide * END_GRIP
				gap = 0.0
			if gap:
				# 블록 바깥 옆면에서 조금 떨어져 시작해 최종 자리 옆면까지
				side = BLOCK_WIDTH / 2
				start = side + PUSH_CLEARANCE
				end = side - OVERPUSH
				push = (
					(place[0] + start * u[0], place[1] + start * u[1], z),
					(final[0] + end * u[0], final[1] + end * u[1], z),
				)
			block = next(blocks)
			pick, pick_yaw = supply[block]
			moves.append(
				Move(
					block=block,
					pick=pick,
					pick_yaw=pick_yaw,
					place=place,
					final=final,
					yaw=yaw,
					push=push,
					grip=grip,
					end_push=bool(slide),
				)
			)
	return moves


def model_poses() -> dict[str, tuple[float, float, float, float]]:
	"""Gazebo 참값: 모델 이름 → (x, y, z, yaw)."""
	out = subprocess.run(
		['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
		capture_output=True,
		text=True,
		timeout=20
	).stdout
	poses = {}
	for block in out.split('pose {')[1:]:
		name = re.search(r'name: "([^"]+)"', block)
		if not name or name.group(1) in poses:
			continue

		def value(section: str, key: str, default: float = 0.0) -> float:
			part = re.search(section + r' \{([^}]*)\}', block)
			found = re.search(
				key + r': ([-\d.e]+)', part.group(1)
			) if part else None
			return float(found.group(1)) if found else default

		x, y, z = (value('position', axis) for axis in 'xyz')
		qw = value('orientation', 'w', 1.0)
		qx, qy, qz = (value('orientation', axis) for axis in 'xyz')
		yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
		poses[name.group(1)] = (x, y, z, yaw)
	return poses


def set_pose(name: str, position: Point, yaw: float = 0.0) -> None:
	"""모델을 순간이동한다 (시뮬 준비 단계 — 사람이 블록을 놓는 것에 해당)."""
	x, y, z = position
	qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
	subprocess.run(
		[
			'ign', 'service', '-s', f'/world/{WORLD}/set_pose', '--reqtype',
			'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
			'--timeout', '3000', '--req',
			f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
			f'orientation: {{z: {qz}, w: {qw}}}'
		],
		check=True,
		capture_output=True
	)


def to_world(local: tuple[float, float, float],
				robot: Pose) -> tuple[float, float, float]:
	"""로봇 기준 좌표를 월드로 바꾼다."""
	x, y, yaw = robot
	cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
	return (
		x + cos_yaw * local[0] - sin_yaw * local[1],
		y + sin_yaw * local[0] + cos_yaw * local[1], local[2]
	)


def robot_pose() -> Pose:
	"""로봇 참값 (x, y, yaw)."""
	x, y, _, yaw = model_poses()['rospider']
	return x, y, yaw


def saved_layout() -> Pose:
	"""setup 때 저장한 로봇 자세 (배치 기준)."""
	with open(LAYOUT_FILE, encoding='utf-8') as file:
		x, y, yaw = map(float, file.read().split())
	return x, y, yaw


def set_work_stance() -> None:
	"""보행 노드에 작업 자세를 준다. 다리를 하나씩 옮기니 기다린다.

	다리 오도메트리 미끄러짐 배율도 이 자세에서 잰 값으로 바꾼다.
	"""
	stance = ', '.join(map(str, WORK_STANCE_MM))
	for name, value in (
		('stance_feet_mm', f'[{stance}]'),
		('odom_scale_x', str(WORK_ODOM_SCALE[0])),
		('odom_scale_y', str(WORK_ODOM_SCALE[1])),
	):
		subprocess.run(
			['ros2', 'param', 'set', '/gait_node', name, value],
			check=True,
			capture_output=True
		)
	time.sleep(4.0)  # 앞다리 둘 × 1 s + 흔들림 가라앉기


def setup() -> int:
	"""작업 자세로 바꾸고, 공급 더미와 바닥 네모를 로봇 앞에 놓는다."""
	set_work_stance()
	robot = robot_pose()
	with open(LAYOUT_FILE, 'w', encoding='utf-8') as file:
		file.write(' '.join(map(str, robot)))
	set_pose(
		SQUARE_MODEL, to_world((*TOWER_CENTER, 0.0), robot),
		robot[2] + TOWER_YAW
	)
	for name, (position, yaw) in supply_positions().items():
		goal = to_world(position, robot)
		# 순간이동 요청이 가끔 반영되지 않는다 (블록이 x 3 m에 남아 더미가
		# 한 칸 낮아졌다). 옮겼는지 보고 세 번까지 다시 보낸다
		for _ in range(3):
			set_pose(name, goal, robot[2] + yaw)
			time.sleep(0.5)
			x, y, z, _ = model_poses()[name]
			if math.dist((x, y, z), goal) < 0.002:
				break
		else:
			print(f'{name}를 옮기지 못했다')
			return 1
		print(f'{name} → {tuple(round(v, 3) for v in goal)}')
	return 0


def vector(point: Point) -> str:
	"""ROS 파라미터용 [x, y, z] 문자열."""
	return f'[{", ".join(map(str, point))}]'


def build(first: int = 1, last: int = 9) -> int:
	"""계획대로 first~last번째를 집어 옮긴다. 하나라도 실패하면 멈춘다."""
	layout = saved_layout()
	moves = plan()
	for number, move in enumerate(moves, start=1):
		if not first <= number <= last:
			continue
		# 옮기기마다 로봇 자세를 새로 읽는다 (조금 밀려도 다음 옮기기에 반영).
		# 높이·롤·피치까지 — 작업 자세에서 몸통이 4 mm 높고 1.6° 숙는다
		x, y, height, roll, pitch, yaw = robot_state()
		pick, place = to_world(move.pick, layout), to_world(move.place, layout)
		arguments = {
			# 단계 사이 기다림을 시뮬 시계로 (시뮬이 느려져도 팔이 도착한 뒤)
			'use_sim_time': 'true',
			'use_odom': 'false',
			'robot_xy': f'[{x}, {y}]',
			'robot_yaw': yaw,
			'base_height': height,
			'robot_tilt': f'[{roll}, {pitch}]',
			'grasp_model': move.block,
			'target': vector(pick),
			'target_yaw': move.pick_yaw + layout[2],
			'place': vector(place),
			'place_yaw': move.yaw + layout[2],
			'release_open': RELEASE_OPEN,
			'grasp_height': GRASP_HEIGHT,
			'grip_close': GRIP_CLOSE,
		}
		if move.push:
			arguments['push'] = 'true'
			arguments['push_from'] = vector(to_world(move.push[0], layout))
			arguments['push_to'] = vector(to_world(move.push[1], layout))
		if move.end_push:
			arguments['push_open'] = END_PUSH_OPEN
			arguments['push_height'] = END_PUSH_HEIGHT
		if move.grip:
			arguments['grip_offset'] = move.grip
		command = ['ros2', 'run', 'rospider_sim', 'arm_pick_node', '--ros-args']
		for key, value in arguments.items():
			command += ['-p', f'{key}:={value}']
		print(
			f'[{number}/{len(moves)}] {move.block}  로봇 ({x:.3f}, {y:.3f}, '
			f'{math.degrees(yaw):.1f}°)' + ('  밀기' if move.push else '')
		)
		result = subprocess.run(command, capture_output=True, text=True)
		if '완료' not in result.stdout + result.stderr:
			print((result.stdout + result.stderr)[-800:])
			print(f'{move.block}에서 실패. 멈춘다')
			return 1
	return check() if last == len(moves) else 0


def check() -> int:
	"""블록마다 최종 자리와의 차이를 보고, 모두 허용 안이면 0을 돌려준다."""
	poses = model_poses()
	layout = saved_layout()
	has_failed = False
	for move in plan():
		x, y, z, yaw = poses[move.block]
		goal = to_world(move.final, layout)
		error_xy = math.hypot(x - goal[0], y - goal[1])
		error_z = z - goal[2]
		# 블록은 180° 돌려도 같다
		error_yaw = (
			math.degrees(yaw - move.yaw - layout[2]) + 90
		) % 180 - 90
		is_ok = (
			error_xy <= TOLERANCE_XY and abs(error_z) <= TOLERANCE_Z and
			abs(error_yaw) <= TOLERANCE_YAW_DEG
		)
		has_failed |= not is_ok
		mark = '✓' if is_ok else '✗'
		print(
			f'{mark} {move.block}: xy {error_xy * 1000:5.1f} mm'
			f'  z {error_z * 1000:+5.1f} mm  yaw {error_yaw:+5.1f}°'
		)
	return 1 if has_failed else 0


def reach_pitch(point: Point, above: float) -> float | None:
	"""로봇 기준 점 위 above에 공구점을 둘 때 쓸 손끝각 (못 닿으면 None)."""
	# 패키지를 설치하지 않은 채로도 돌도록 소스 폴더에서 읽는다
	sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
	from rospider_sim.arm_ik import solve, to_shoulder
	world = (point[0], point[1], point[2] + above - BASE_HEIGHT)
	return solve(to_shoulder(world), math.pi, tool=TOOL)[1]


def selftest() -> None:
	"""계획이 층·방향·간격을 지키고, 모든 자리에 팔이 닿는지 본다."""
	moves = plan()
	assert len({move.block for move in moves}) == 9 == len(supply_positions())
	for layer in range(LAYERS):
		trio = moves[layer * 3:layer * 3 + 3]
		assert all(abs(m.final[2] - layer_z(layer + 1)) < 1e-9 for m in trio)
		assert len({m.yaw for m in trio}) == 1
		# 최종 자리는 PITCH 간격, 첫 블록만 밀지 않는다
		assert abs(math.dist(trio[0].final, trio[1].final) - PITCH) < 1e-9
		assert trio[0].push is None and trio[1].push and trio[2].push
		for move in trio[1:]:
			start, end = move.push
			travel = math.dist(start, end)
			assert math.dist(end, move.final) < math.dist(start, move.final)
			if move.end_push:
				# 긴 축으로 SLIDE 비켜 놓고 끝면을 민다. 손가락은 블록 안이고
				# 이웃 끝보다 2 mm 넘게 바깥
				assert abs(math.dist(move.place, move.final) - SLIDE) < 1e-9
				assert abs(travel - SLIDE - PUSH_CLEARANCE) < 1e-9
				assert abs(move.grip) + FINGER_BACK <= HALF_LENGTH
				outer = SLIDE + abs(move.grip) - FINGER_BACK
				assert outer >= HALF_LENGTH + 0.002
				continue
			# 놓는 자리는 이웃에서 GAP 더 떨어져 있고, 밀면 최종 자리로 온다
			assert abs(math.dist(move.place, move.final) - GAP) < 1e-9
			assert abs(travel - GAP - PUSH_CLEARANCE - OVERPUSH) < 1e-9
		# 2층부터: 놓은 블록 중심이 아래층 위에 있어야 선다 (아래층은 층 방향 u로
		# 블록 긴 축 반, 긴 축 v로 블록 셋 폭까지)
		if layer:
			yaw = trio[0].yaw
			u = (-math.sin(yaw), math.cos(yaw))
			v = (math.cos(yaw), math.sin(yaw))
			for move in trio:
				dx = move.place[0] - TOWER_CENTER[0]
				dy = move.place[1] - TOWER_CENTER[1]
				assert abs(dx * u[0] + dy * u[1]) <= HALF_LENGTH - 0.005, move
				along = abs(dx * v[0] + dy * v[1])
				assert along <= PITCH + BLOCK_WIDTH / 2 - 0.005, move
	assert moves[0].yaw == moves[6].yaw != moves[3].yaw  # 층마다 90°
	# 공급 더미는 위에서부터 집는다
	supply = supply_positions()
	for x, y, *_ in PILES:
		picks = [m.pick[2] for m in moves if m.pick[:2] == (x, y)]
		assert picks == sorted(picks, reverse=True), picks
	assert all(supply[m.block] == (m.pick, m.pick_yaw) for m in moves)
	assert len(WORK_STANCE_MM) == 18
	# 수직으로 집고 놓는다. 밀기는 조금 기울어도 된다 (블록을 쥐지 않는다)
	for move in moves:
		points = [move.pick, move.place]
		if move.grip:
			# 쥐는 곳은 블록 끝 쪽. 더미 쪽 끝은 로봇 쪽만 수직으로 닿는다
			# (반대 끝은 174°). 더미 yaw가 층 yaw와 같아 손목이 집기·놓기에서
			# 같게 접히므로, arm_pick_node가 놓기와 같은 쪽(로봇 쪽)을 쥔다
			assert math.isclose(move.pick_yaw, move.yaw), move

			def along(point: Point, yaw: float, offset: float) -> Point:
				return (
					point[0] + offset * math.cos(yaw),
					point[1] + offset * math.sin(yaw), point[2]
				)
			points = [
				along(move.pick, move.pick_yaw, move.grip),
				along(move.place, move.yaw, move.grip),
			]
		for point in points:
			pitch = reach_pitch(point, GRASP_HEIGHT)
			assert pitch == math.pi, (move.block, point, pitch)
		for face in move.push or ():
			# 공구점은 손가락 두께만큼 블록 바깥쪽 (최악: 뒷면 6.1 mm)
			away = [(face[i] - move.final[i]) for i in (0, 1)]
			norm = math.hypot(*away)
			point = (
				face[0] + FINGER_BACK * away[0] / norm,
				face[1] + FINGER_BACK * away[1] / norm, face[2]
			)
			height = END_PUSH_HEIGHT if move.end_push else PUSH_HEIGHT
			pitch = reach_pitch(point, height)
			assert pitch is not None and abs(pitch - math.pi) < 0.35, (
				move.block, point, pitch
			)
	# 로봇이 (1, 1)에서 +y를 보면 로봇 앞 0.2 m는 월드 (1, 1.2)
	world = to_world((0.2, 0.0, 0.0), (1.0, 1.0, math.pi / 2))
	assert all(abs(a - b) < 1e-9 for a, b in zip(world, (1.0, 1.2, 0.0)))
	print('selftest OK')


def main(argv: list[str] | None = None) -> int:
	"""명령을 고른다."""
	if (argv or sys.argv[1:]) == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('command', choices=('setup', 'build', 'check'))
	parser.add_argument('--moves', default='1-9', help='build할 범위 (예: 4-9)')
	args = parser.parse_args(argv)
	if args.command == 'build':
		first, _, last = args.moves.partition('-')
		return build(int(first), int(last or first))
	return {'setup': setup, 'check': check}[args.command]()


if __name__ == '__main__':
	sys.exit(main())
