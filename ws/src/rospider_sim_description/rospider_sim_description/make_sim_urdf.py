#!/usr/bin/env python3
"""xacro를 펼치고 **충돌 메시를 삼각형 수만 줄인 메시로 바꾼다.**

왜 필요한가: 공식 URDF는 충돌 형상에 시각 메시를 그대로 쓴다. 메시 41개,
삼각형 104만 개다. 여섯 다리가 바닥에 닿으면 물리 솔버(DART의 LCP)가 그
삼각형들로 접촉을 풀다가 실시간의 0.03%까지 떨어진다. 멈춘 것처럼 보이지만
실제로는 돌고 있다 (docs/5-막힌것/이슈-0001 참고).

무엇으로 바꾸나: **모양은 원본 그대로 두고 삼각형만 줄인다** (이차 오차
간략화, fast-simplification). 모든 링크 — 몸통·다리·팔·손가락·발끝 — 가
원본에 가까운 모양으로 부딪힌다. 로봇이 작업대·벽을 통과하지 않는다.

시도했다가 버린 것 (docs/2-우리가한것/실행방법/ko/SIMULATION.md 막힌 곳 표):
  - 발끝 구만 남기고 나머지 충돌 제거 : 몸통·다리가 작업대를 통과했다.
                                        로봇이 작업대 안에 파묻혀도 몰랐다
  - 링크마다 상자 하나                 : 모양이 원본과 다르다. 정강이 상자가
                                        발과 함께 바닥을 짚었다

발끝은 따로 다룬다: 정강이 메시의 끝은 반지름 9 mm 구(고무 발)인데, 삼각형을
2 %로 줄이면 그 작은 구가 다리마다 다르게 깎인다 (다섯 다리는 8~10 mm 짧아지고
하나는 그대로 — 실험-0026 바닥 접점 조사). 그래서 원본 메시의 끝 캡에 구를
맞춰 **구 충돌을 하나 더 둔다**(메시는 닫힌 채 그대로 — 줄인 발끝은 구 안에 든다).
여섯 발이 같은 길이로 바닥을 짚고, 발 하나에 접촉점도 하나다.

줄인 메시는 캐시에 둔다 (원본·비율이 같으면 다시 만들지 않는다).

    ros2 run rospider_sim_description make_sim_urdf <xacro> [--keep-ratio 0.02]
    # launch에서 비교: ROSPIDER_KEEP_RATIO=1.0 (줄이지 않음, 발끝 구는 둠),
    #                ROSPIDER_KEEP_ALL=1 (원본 그대로, 발끝 구도 없음),
    #                ROSPIDER_NO_FOOT_CAPS=1 (줄인 메시만, 발끝 구 없음 — 10-15 이전)
    # 예전 방식 (비교용)
    ros2 run rospider_sim_description make_sim_urdf <xacro> --feet-only
    ros2 run rospider_sim_description make_sim_urdf --selftest
    # 강화학습·MuJoCo·Isaac Lab용 18자유도: 팔·집게를 보행 자세(앞 보기, ADR-0012)에서
    # 고정 관절로 바꾸고 ros2_control에서 뺀다 (자세 이름은 servo_map.ARM_POSES)
    ros2 run rospider_sim_description make_sim_urdf <xacro> --arm-fixed [자세]
"""
import argparse
import hashlib
import math
import os
import pathlib
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from typing import Final

import fast_simplification
import numpy as np
import yaml

from rospider_sim_description import hardware

# 원본 삼각형 중 남길 비율과 메시당 최소 삼각형 수
DEFAULT_KEEP_RATIO: Final[float] = 0.02
MIN_TRIANGLES: Final[int] = 100
# 이보다 작은 메시는 줄이지 않는다 (손가락·손목 등 9개, 삼각형 1.6만 개).
# 줄이면 닫힌 면에 구멍이 나서 (손가락 모서리 닫힘 83~89%) 손가락이 블록
# 안으로 5 mm씩 파고들고 마찰로 못 들었다
KEEP_BELOW: Final[int] = 6000
DEFAULT_FOOT_RADIUS: Final[float] = 0.012
# --feet-only에서 충돌을 남길 링크 (그리퍼 손가락)
FINGER_LINKS: Final = frozenset(
	('l_link', 'r_link', 'l_in_link', 'l_out_link', 'r_in_link', 'r_out_link')
)
# 발끝 링크. 'end_'로 시작하는 것만 고르면 end_effector_link(그리퍼 끝)까지
# 걸려 손가락 사이에 지름 24 mm 구가 생긴다 — 폭 25 mm 블록과 겹쳐 블록을
# 작업대로 누르고, 놓은 블록을 3~4 mm 띄웠다
FOOT_LINKS: Final = frozenset(
	f'end_{leg}' for leg in ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
)
# 정강이 링크. 발끝 캡(구)을 맞추고 줄이기 전 메시에서 캡을 잘라 낸다
TIBIA_LINKS: Final = frozenset(
	f'tibla_{leg}' for leg in ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
)
# 발끝에서 이 깊이(m)까지의 꼭짓점으로 구를 맞춘다. 원본 캡은 끝 6 mm가 정확히
# 구다 (맞춤 오차 0.00 mm); 더 깊이 잡으면 정강이 몸통이 섞여 반지름이 커진다
FOOT_CAP_DEPTH: Final[float] = 0.006
# 캡을 잘라 낼지. None이면 메시는 닫힌 채 두고 구만 덧댄다 — 줄인 발끝(116 mm 안팎)이
# 구(124 mm) 안에 들어가 바닥엔 구만 닿는다. 잘라 내면(값 = 반지름에 더하는 여유 m)
# 열린 가장자리가 생겨 계단·경사 모서리에 닿을 때 접촉이 터졌다 (실험-0026 험지 A/B)
FOOT_CUT_MARGIN: Final[float | None] = None
STL_HEADER_BYTES: Final[int] = 80
STL_TRIANGLE: Final = struct.Struct('<12fH')  # 법선 3 + 꼭짓점 9 + 속성
# 줄인 메시를 두는 곳. Gazebo 서버가 같은 컨테이너에서 이 경로를 읽는다
CACHE_DIR: Final = (
	pathlib.Path(tempfile.gettempdir()) / 'rospider_sim_collision'
)


def read_stl(path: str) -> np.ndarray:
	"""바이너리 STL을 (삼각형 수, 3, 3) 꼭짓점 배열로 읽는다.

	Raises:
		ValueError: 바이너리 STL이 아닐 때 (크기가 삼각형 수와 안 맞음).
	"""
	data = pathlib.Path(path).read_bytes()
	count = struct.unpack_from('<I', data, STL_HEADER_BYTES)[0]
	body = data[STL_HEADER_BYTES + 4:]
	if len(body) != count * STL_TRIANGLE.size:
		raise ValueError(f'바이너리 STL이 아니다: {path}')
	rows = np.array(list(STL_TRIANGLE.iter_unpack(body)), dtype=np.float64)
	return rows[:, 3:12].reshape(-1, 3, 3)


def write_stl(triangles: np.ndarray, path: pathlib.Path) -> None:
	"""(삼각형 수, 3, 3) 꼭짓점을 바이너리 STL로 쓴다."""
	normals = np.cross(
		triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
	)
	lengths = np.linalg.norm(normals, axis=1, keepdims=True)
	normals = normals / np.where(lengths > 0, lengths, 1.0)
	body = b''.join(
		STL_TRIANGLE.pack(*normal, *triangle.reshape(-1), 0)
		for normal, triangle in zip(normals, triangles)
	)
	path.parent.mkdir(parents=True, exist_ok=True)
	header = b'rospider_sim simplified'.ljust(STL_HEADER_BYTES, b' ')
	path.write_bytes(header + struct.pack('<I', len(triangles)) + body)


def simplify(triangles: np.ndarray, keep_ratio: float) -> np.ndarray:
	"""삼각형 수를 줄인다. 모양은 이차 오차가 작은 쪽으로 유지한다.

	Args:
		triangles: (삼각형 수, 3, 3) 꼭짓점.
		keep_ratio: 남길 비율 (0~1). 최소 MIN_TRIANGLES개는 남긴다.

	Returns:
		줄인 (삼각형 수, 3, 3) 꼭짓점.
	"""
	# STL은 삼각형마다 꼭짓점을 따로 적는다. 같은 점을 하나로 묶어야
	# 이웃 삼각형이 이어진 메시로 간략화된다
	points, faces = np.unique(
		np.round(triangles.reshape(-1, 3), 9), axis=0, return_inverse=True
	)
	faces = faces.reshape(-1, 3)
	if len(faces) <= KEEP_BELOW:
		return triangles
	target = max(MIN_TRIANGLES, int(len(faces) * keep_ratio))
	if target >= len(faces):
		return triangles
	new_points, new_faces = fast_simplification.simplify(
		points.astype(np.float32),
		faces.astype(np.int32),
		target_reduction=1.0 - target / len(faces)
	)
	return np.asarray(new_points, dtype=np.float64)[new_faces]


def simplify_collision(
	collision: ET.Element, keep_ratio: float,
	cut_sphere: tuple[np.ndarray, float] | None = None
) -> int:
	"""충돌 메시를 줄인 메시로 바꾼다. origin·scale은 그대로 둔다.

	Args:
		collision: URDF <collision> 요소. 제자리에서 고친다.
		keep_ratio: 남길 삼각형 비율.
		cut_sphere: (중심, 반지름) — **메시 파일 좌표**로, 이 구 안에 통째로
			든 삼각형은 줄이기 전에 지운다 (발끝 캡은 구 충돌이 맡는다).

	Returns:
		줄인 뒤 삼각형 수. 메시가 아니거나 file:// 경로가 아니면 0.
	"""
	mesh = collision.find('geometry/mesh')
	filename = mesh.get('filename', '') if mesh is not None else ''
	if not filename.startswith('file://'):
		return 0
	source = pathlib.Path(filename[len('file://'):])
	cut = ''
	if cut_sphere is not None:
		center, radius = cut_sphere
		cut = f':cut{np.round(center, 6).tolist()}{radius:.6f}'
	key = hashlib.sha1(
		f'{source}:{source.stat().st_mtime_ns}:{keep_ratio}:{KEEP_BELOW}{cut}'
		.encode()
	).hexdigest()[:12]
	cached = CACHE_DIR / f'{source.stem}_{key}.stl'
	if not cached.exists():
		triangles = read_stl(str(source))
		if cut_sphere is not None:
			inside = np.linalg.norm(triangles - center, axis=2) < radius
			triangles = triangles[~inside.all(axis=1)]
		write_stl(simplify(triangles, keep_ratio), cached)
	mesh.set('filename', f'file://{cached}')
	return struct.unpack_from('<I', cached.read_bytes(), STL_HEADER_BYTES)[0]


def origin_of(element: ET.Element) -> tuple[np.ndarray, np.ndarray]:
	"""<origin xyz rpy>를 (이동, 회전행렬)로. 없으면 항등."""
	origin = element.find('origin')
	xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None
		else '0 0 0').split()]
	r, p, y = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not
		None else '0 0 0').split()]
	cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
	cy, sy = math.cos(y), math.sin(y)
	rotation = np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])
	return np.array(xyz), rotation


def fit_sphere(points: np.ndarray) -> tuple[np.ndarray, float]:
	"""점들에 최소제곱으로 구를 맞춘다 → (중심, 반지름)."""
	design = np.c_[2.0 * points, np.ones(len(points))]
	solution = np.linalg.lstsq(
		design, (points ** 2).sum(axis=1), rcond=None
	)[0]
	center = solution[:3]
	return center, math.sqrt(solution[3] + (center ** 2).sum())


def foot_cap(
	collision: ET.Element, depth: float = FOOT_CAP_DEPTH
) -> tuple[np.ndarray, float, np.ndarray] | None:
	"""정강이 충돌 메시의 발끝 캡에 구를 맞춘다.

	발끝은 링크 원점(무릎 관절)에서 가장 먼 꼭짓점으로 잡고, 거기서 ``depth``
	안쪽까지의 꼭짓점으로 구를 맞춘다.

	Returns:
		(링크 틀 중심, 반지름, 메시 파일 틀 중심). 메시가 아니면 None.
	"""
	mesh = collision.find('geometry/mesh')
	filename = mesh.get('filename', '') if mesh is not None else ''
	if not filename.startswith('file://'):
		return None
	scale = np.array([
		float(v) for v in mesh.get('scale', '1 1 1').split()
	])
	raw = np.unique(read_stl(filename[len('file://'):]).reshape(-1, 3), axis=0)
	xyz, rotation = origin_of(collision)
	points = (rotation @ (raw * scale).T).T + xyz
	distance = np.linalg.norm(points, axis=1)
	axis = points[np.argmax(distance)] / distance.max()
	cap = points[(points @ axis) > distance.max() - depth]
	center, radius = fit_sphere(cap)
	center_mesh = (rotation.T @ (center - xyz)) / scale
	return center, radius, center_mesh


def add_foot_caps(root: ET.Element, keep_ratio: float) -> int:
	"""정강이마다 발끝 구 충돌을 더한다 (FOOT_CUT_MARGIN이 있으면 캡도 잘라 낸다).

	Returns:
		구를 더한 정강이 수.
	"""
	count = 0
	for link in root.iter('link'):
		name = link.get('name') or ''
		if name not in TIBIA_LINKS:
			continue
		for collision in list(link.findall('collision')):
			cap = foot_cap(collision)
			if cap is None:
				continue
			center, radius, center_mesh = cap
			cut = None if FOOT_CUT_MARGIN is None else (
				center_mesh, radius + FOOT_CUT_MARGIN
			)
			simplify_collision(collision, keep_ratio, cut)
			tip = ET.SubElement(link, 'collision')
			tip.set('name', f'{name}_tip')
			ET.SubElement(tip, 'origin').set(
				'xyz', ' '.join(f'{v:.6f}' for v in center)
			)
			ET.SubElement(ET.SubElement(tip, 'geometry'), 'sphere').set(
				'radius', f'{radius:.6f}'
			)
			count += 1
	return count


# 손가락 바깥 링크 충돌을 바꿀 도형 (rospider_sim_description/finger_boxes.py가 만든다)
def config_dir() -> pathlib.Path:
	"""이 패키지의 config 폴더 (설치 공간, 없으면 소스 트리)."""
	try:
		from ament_index_python.packages import get_package_share_directory
		return pathlib.Path(
			get_package_share_directory('rospider_sim_description')
		) / 'config'
	except (ImportError, LookupError):
		return pathlib.Path(__file__).resolve().parents[1] / 'config'


FINGER_SHAPES: Final = config_dir() / 'finger_boxes.yaml'


# 공식 URDF의 발끝 링크(end_*)는 정강이 메시·질량을 같은 자리에 한 번 더 담는다
# (실험-0012). 고정 관절이라 SDF로 바뀔 때 정강이 링크에 합쳐져 **같은 메시 두 벌**이
# 바닥에 닿는다 — 겹치는 접촉은 LCP(Dantzig)를 깨뜨리는 알려진 원인이다 (이슈-0003)
DUPLICATE_COLLISION_LINKS: Final = tuple(
	f'end_{leg}' for leg in ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
)


def drop_duplicate_collisions(root: ET.Element) -> int:
	"""정강이를 겹쳐 담은 발끝 링크의 충돌을 지운다. 지운 수."""
	count = 0
	for link in root.iter('link'):
		if link.get('name') in DUPLICATE_COLLISION_LINKS:
			for collision in link.findall('collision'):
				link.remove(collision)
				count += 1
	return count


def use_finger_shapes(root: ET.Element, path: pathlib.Path) -> int:
	"""바깥 손가락 링크의 충돌 메시를 상자·원기둥으로 바꾼다.

	원본 메시(삼각형 약 5천 개)가 블록에 닿으면 한 쌍에 접촉점이 250개까지 나와
	시뮬이 30~50배 느려졌다 (docs/5-막힌것/이슈-0003). 보이는 모양(visual)은 원본
	그대로다. 도형은 원본에 맞춘 것이다 — 차이는 yaml의 fit 항목.

	Returns:
		바꾼 도형 수.
	"""
	shapes = yaml.safe_load(path.read_text())['boxes']
	count = 0
	for link in root.iter('link'):
		items = shapes.get(link.get('name'))
		if not items:
			continue
		for collision in link.findall('collision'):
			link.remove(collision)
		for index, item in enumerate(items):
			collision = ET.SubElement(link, 'collision')
			collision.set('name', f'{link.get("name")}_shape{index}')
			origin = ET.SubElement(collision, 'origin')
			origin.set('xyz', ' '.join(str(v) for v in item['xyz']))
			origin.set('rpy', ' '.join(str(v) for v in item['rpy']))
			geometry = ET.SubElement(collision, 'geometry')
			if item['type'] == 'cylinder':
				shape = ET.SubElement(geometry, 'cylinder')
				shape.set('radius', str(item['radius']))
				shape.set('length', str(item['length']))
			else:
				ET.SubElement(geometry, 'box').set(
					'size', ' '.join(str(v) for v in item['size'])
				)
			count += 1
	return count


def selftest() -> None:
	"""촘촘한 평면을 줄여도 크기가 그대로인지, STL 왕복이 맞는지 본다."""
	# 1 m × 1 m 평면을 60×60 칸으로 나눈 삼각형 7200개
	grid = np.linspace(0.0, 1.0, 61)
	triangles = []
	for i in range(60):
		for j in range(60):
			a, b = (grid[i], grid[j], 0), (grid[i + 1], grid[j], 0)
			c, d = (grid[i + 1], grid[j + 1], 0), (grid[i], grid[j + 1], 0)
			triangles += [(a, b, c), (a, c, d)]
	triangles = np.array(triangles)
	reduced = simplify(triangles, 0.05)
	assert len(reduced) <= 7200 * 0.05 + 10, len(reduced)
	assert len(simplify(triangles[:KEEP_BELOW], 0.05)) == KEEP_BELOW  # 작은 메시
	flat = reduced.reshape(-1, 3)
	assert np.allclose(flat.min(axis=0), [0, 0, 0], atol=1e-6)
	assert np.allclose(flat.max(axis=0), [1, 1, 0], atol=1e-6)  # 모서리 유지
	with tempfile.TemporaryDirectory() as folder:
		path = pathlib.Path(folder) / 'plane.stl'
		write_stl(reduced, path)
		assert np.allclose(read_stl(str(path)), reduced, atol=1e-6)
	# 발끝 링크의 겹친 충돌을 지운다
	feet = ET.fromstring(
		'<robot name="t"><link name="end_LF"><collision/></link>'
		'<link name="tibla_LF"><collision/></link></robot>'
	)
	assert drop_duplicate_collisions(feet) == 1
	assert feet.find("link[@name='tibla_LF']/collision") is not None
	# 손가락 도형: 두 링크, 원본 메시 대신 상자·원기둥
	robot = ET.fromstring(
		'<robot name="t"><link name="l_out_link"><collision><geometry>'
		'<mesh filename="x"/></geometry></collision></link>'
		'<link name="r_out_link"/></robot>'
	)
	count = use_finger_shapes(robot, FINGER_SHAPES)
	link = robot.find('link')
	assert count > 2 and link.find('collision/geometry/mesh') is None
	assert link.find('collision/geometry/cylinder') is not None
	# 발끝 캡: 막대 끝에 반지름 9 mm 구를 붙인 메시 → 구 중심·반지름이 맞고,
	# 줄인 메시에서 캡이 빠지고, 구 충돌이 더해진다
	theta, phi = np.meshgrid(
		np.linspace(0, math.pi, 25), np.linspace(0, 2 * math.pi, 49)
	)
	tip_center = np.array([0.12, 0.0, 0.0])
	sphere = tip_center + 0.009 * np.stack([
		np.cos(theta), np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi)
	], axis=-1)
	ball = []
	for i in range(24):
		for j in range(48):
			a, b, c, d = (
				sphere[j, i], sphere[j, i + 1], sphere[j + 1, i + 1],
				sphere[j + 1, i]
			)
			ball += [(a, b, c), (a, c, d)]
	rod = np.array(ball)
	back = rod[:, :, 0] < 0.12  # 뒤쪽 반구를 10 cm 끌어 막대로
	rod[:, :, 0] = np.where(back, rod[:, :, 0] - 0.1, rod[:, :, 0])
	with tempfile.TemporaryDirectory() as folder:
		path = pathlib.Path(folder) / 'tibla_T.stl'
		write_stl(rod, path)
		leg = ET.fromstring(
			f'<robot name="t"><link name="tibla_LF"><collision><origin '
			f'xyz="0.01 0 0" rpy="0 0 0"/><geometry><mesh '
			f'filename="file://{path}"/></geometry></collision></link></robot>'
		)
		cap = foot_cap(leg.find('link/collision'))
		assert cap is not None
		assert np.allclose(cap[0], tip_center + [0.01, 0, 0], atol=1e-4), cap
		assert abs(cap[1] - 0.009) < 1e-4, cap[1]
		assert add_foot_caps(leg, 1.0) == 1
		tip = leg.find("link/collision[@name='tibla_LF_tip']")
		assert tip is not None and tip.find('geometry/sphere') is not None
		shank = leg.find('link/collision/geometry/mesh').get('filename')
		trimmed = read_stl(shank[len('file://'):]).reshape(-1, 3)
		if FOOT_CUT_MARGIN is None:  # 메시는 그대로(닫힌 채)
			assert len(trimmed) == rod.size // 3, len(trimmed)
		else:  # 캡이 잘려 끝이 구 안
			assert trimmed[:, 0].max() < 0.12 + 0.001, trimmed[:, 0].max()
	# 고정 관절 수학: origin rpy (0.1, 0.2, 0.3) 뒤 z축 0.5 rad = 합성 회전과 같아야
	joint = ET.fromstring(
		'<joint name="j" type="revolute">'
		'<origin xyz="1 2 3" rpy="0.1 0.2 0.3"/>'
		'<axis xyz="0 0 -1"/><limit lower="-1" upper="1"/></joint>'
	)
	fix_joint(joint, 0.5)
	assert joint.get('type') == 'fixed' and joint.find('axis') is None
	got = rpy_matrix(np.array([
		float(v) for v in joint.find('origin').get('rpy').split()]))
	want = rpy_matrix(np.array([0.1, 0.2, 0.3])) @ axis_matrix(
		np.array([0.0, 0.0, -1.0]), 0.5)
	assert np.allclose(got, want, atol=1e-5), (got, want)
	assert joint.find('origin').get('xyz') == '1 2 3'
	print('selftest OK')


def rpy_matrix(rpy: np.ndarray) -> np.ndarray:
	"""URDF rpy → 회전 행렬 (Rz(yaw)·Ry(pitch)·Rx(roll))."""
	r, p, y = (float(v) for v in rpy)
	cr, sr, cp, sp, cy, sy = (
		math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y),
		math.sin(y)
	)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def matrix_rpy(rot: np.ndarray) -> np.ndarray:
	"""회전 행렬 → URDF rpy."""
	pitch = -math.asin(max(-1.0, min(1.0, float(rot[2, 0]))))
	return np.array([
		math.atan2(rot[2, 1], rot[2, 2]), pitch,
		math.atan2(rot[1, 0], rot[0, 0]),
	])


def axis_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
	"""축 둘레 회전 (로드리게스)."""
	a = axis / np.linalg.norm(axis)
	k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
	return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def fix_joint(joint: ET.Element, angle: float) -> None:
	"""회전 관절을 각도 ``angle``에서 고정 관절로 바꾼다.

	URDF 관절 변환은 origin 뒤에 axis 둘레 회전이므로 고정 자세의 rpy는
	R_origin · R_axis(angle)이다. axis·limit·dynamics·mimic은 지운다.
	"""
	origin = joint.find('origin')
	if origin is None:
		origin = ET.SubElement(joint, 'origin')
		origin.set('xyz', '0 0 0')
	rpy = np.array([float(v) for v in origin.get('rpy', '0 0 0').split()])
	axis_el = joint.find('axis')
	axis = np.array([
		float(v) for v in
		(axis_el.get('xyz') if axis_el is not None else '1 0 0').split()
	])
	rot = rpy_matrix(rpy) @ axis_matrix(axis, angle)
	origin.set('rpy', ' '.join(f'{v:.6f}' for v in matrix_rpy(rot)))
	joint.set('type', 'fixed')
	for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller',
			'calibration'):
		for element in joint.findall(tag):
			joint.remove(element)


def fix_arm(root: ET.Element, pose: str | None) -> tuple[int, dict[str, float]]:
	"""팔·집게 관절을 공식 팔 자세(servo_map.ARM_POSES)에서 고정 관절로.

	ros2_control의 해당 관절도 뺀다. 값은 ws_official의 rospider_virtual_hw
	(servo_map) 한 곳에서 읽는다 — 이 옵션을 쓸 때만 그 작업 공간이 필요하다.
	"""
	try:
		from rospider_virtual_hw import servo_map
	except ImportError as error:
		raise SystemExit(
			'--arm-fixed는 ws_official(rospider_virtual_hw.servo_map)이 '
			f'source돼 있어야 한다: {error}'
		) from error
	angles = servo_map.arm_pose_angles(pose or servo_map.WALK_ARM_POSE)
	fixed = 0
	for joint in root.findall('joint'):
		name = joint.get('name', '')
		if name in angles and joint.get('type') != 'fixed':
			fix_joint(joint, angles[name])
			fixed += 1
	for control in root.findall('ros2_control'):
		for joint in list(control.findall('joint')):
			if joint.get('name') in angles:
				control.remove(joint)
	return fixed, angles


def strip_to_feet(
	root: ET.Element, foot_radius: float, keep_ratio: float
) -> None:
	"""예전 방식: 발끝 구와 손가락만 남기고 나머지 충돌을 지운다 (비교용)."""
	for link in root.iter('link'):
		name = link.get('name') or ''
		for collision in list(link.findall('collision')):
			if name in FINGER_LINKS:
				simplify_collision(collision, keep_ratio)
			else:
				link.remove(collision)
		if name in FOOT_LINKS:
			collision = ET.SubElement(link, 'collision')
			collision.set('name', f'{name}_contact')
			geometry = ET.SubElement(collision, 'geometry')
			ET.SubElement(geometry, 'sphere').set('radius', str(foot_radius))


def main() -> int:
	"""xacro를 펼쳐 충돌을 간략화한 URDF를 stdout으로 쓴다.

	launch의 ``Command()``가 stdout을 그대로 URDF로 쓰므로 stdout에는 URDF만
	나간다.

	Returns:
		종료 코드. 성공하면 0.

	Raises:
		subprocess.CalledProcessError: xacro가 실패한 경우.
	"""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('xacro_file')
	parser.add_argument(
		'--keep-ratio',
		type=float,
		default=DEFAULT_KEEP_RATIO,
		help='원본 삼각형 중 남길 비율'
	)
	parser.add_argument(
		'--keep-all', action='store_true', help='충돌을 원본 그대로 둔다(느리다)'
	)
	parser.add_argument(
		'--finger-mesh',
		action='store_true',
		help='바깥 손가락 충돌을 원본 메시로 둔다 (비교용, 느리다)'
	)
	parser.add_argument(
		'--feet-only',
		action='store_true',
		help='예전 방식: 발끝 구·손가락만 남긴다 (겹침을 못 막는다, 비교용)'
	)
	parser.add_argument(
		'--foot-radius',
		type=float,
		default=DEFAULT_FOOT_RADIUS,
		help='--feet-only의 발끝 구 반지름(m)'
	)
	# launch의 Command()는 stderr가 한 줄만 있어도 실패로 본다. 기본은
	# 조용히 간다
	parser.add_argument(
		'--arm-fixed',
		nargs='?',
		const='',
		default=None,
		metavar='POSE',
		help='팔·집게를 공식 팔 자세에서 고정 관절로 (기본 보행 자세 — '
			'servo_map.WALK_ARM_POSE). 강화학습·MuJoCo·Isaac Lab용 18자유도'
	)
	parser.add_argument(
		'--verbose', action='store_true', help='무엇을 바꿨는지 stderr로 알린다'
	)
	args, extra = parser.parse_known_args()
	# launch(Command)로 띄울 때 비교하려고 환경변수로도 받는다
	if os.environ.get('ROSPIDER_KEEP_RATIO'):
		args.keep_ratio = float(os.environ['ROSPIDER_KEEP_RATIO'])
	if os.environ.get('ROSPIDER_KEEP_ALL'):
		args.keep_all = True

	urdf = subprocess.run(
		['xacro', args.xacro_file] + extra,
		capture_output=True,
		text=True,
		check=True
	).stdout
	if args.keep_all:
		sys.stdout.write(urdf)
		return 0

	root = ET.fromstring(urdf)
	# 관절마다 실제 서보 한계, 서보·배터리 질량, 공식 URDF의 중복 질량 제거
	hardware.apply(root)
	if args.arm_fixed is not None:
		fixed, angles = fix_arm(root, args.arm_fixed or None)
		if args.verbose:
			print(
				f'팔·집게 관절 {fixed}개를 고정: ' + ', '.join(
					f'{k} {v:.2f}' for k, v in angles.items()),
				file=sys.stderr
			)
	if args.feet_only:
		strip_to_feet(root, args.foot_radius, args.keep_ratio)
	else:
		meshes = triangles = 0
		# launch에서도 비교할 수 있게 환경변수로도 끈다 (ROSPIDER_FINGER_MESH=1)
		drop_duplicate_collisions(root)
		if not (args.finger_mesh or os.environ.get('ROSPIDER_FINGER_MESH')):
			use_finger_shapes(root, FINGER_SHAPES)
		caps = 0
		if not os.environ.get('ROSPIDER_NO_FOOT_CAPS'):  # 비교용: 전처럼 메시만
			caps = add_foot_caps(root, args.keep_ratio)
		for collision in root.iter('collision'):
			count = simplify_collision(collision, args.keep_ratio)
			meshes += count > 0
			triangles += count
		if args.verbose:
			print(
				f'충돌 메시 {meshes}개를 삼각형 {triangles}개로 줄임, '
				f'발끝 구 {caps}개',
				file=sys.stderr
			)
	sys.stdout.write(ET.tostring(root, encoding='unicode'))
	return 0


if __name__ == '__main__':
	sys.exit(main())
