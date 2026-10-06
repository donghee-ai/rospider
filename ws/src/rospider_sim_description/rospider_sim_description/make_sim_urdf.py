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

줄인 메시는 캐시에 둔다 (원본·비율이 같으면 다시 만들지 않는다).

    ros2 run rospider_sim_description make_sim_urdf <xacro> [--keep-ratio 0.02]
    # 예전 방식 (비교용)
    ros2 run rospider_sim_description make_sim_urdf <xacro> --feet-only
    ros2 run rospider_sim_description make_sim_urdf --selftest
"""
import argparse
import hashlib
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


def simplify_collision(collision: ET.Element, keep_ratio: float) -> int:
	"""충돌 메시를 줄인 메시로 바꾼다. origin·scale은 그대로 둔다.

	Args:
		collision: URDF <collision> 요소. 제자리에서 고친다.
		keep_ratio: 남길 삼각형 비율.

	Returns:
		줄인 뒤 삼각형 수. 메시가 아니거나 file:// 경로가 아니면 0.
	"""
	mesh = collision.find('geometry/mesh')
	filename = mesh.get('filename', '') if mesh is not None else ''
	if not filename.startswith('file://'):
		return 0
	source = pathlib.Path(filename[len('file://'):])
	key = hashlib.sha1(
		f'{source}:{source.stat().st_mtime_ns}:{keep_ratio}:{KEEP_BELOW}'.
		encode()
	).hexdigest()[:12]
	cached = CACHE_DIR / f'{source.stem}_{key}.stl'
	if not cached.exists():
		write_stl(simplify(read_stl(str(source)), keep_ratio), cached)
	mesh.set('filename', f'file://{cached}')
	return struct.unpack_from('<I', cached.read_bytes(), STL_HEADER_BYTES)[0]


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
	print('selftest OK')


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
		'--verbose', action='store_true', help='무엇을 바꿨는지 stderr로 알린다'
	)
	args, extra = parser.parse_known_args()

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
	if args.feet_only:
		strip_to_feet(root, args.foot_radius, args.keep_ratio)
	else:
		meshes = triangles = 0
		# launch에서도 비교할 수 있게 환경변수로도 끈다 (ROSPIDER_FINGER_MESH=1)
		drop_duplicate_collisions(root)
		if not (args.finger_mesh or os.environ.get('ROSPIDER_FINGER_MESH')):
			use_finger_shapes(root, FINGER_SHAPES)
		for collision in root.iter('collision'):
			count = simplify_collision(collision, args.keep_ratio)
			meshes += count > 0
			triangles += count
		if args.verbose:
			print(
				f'충돌 메시 {meshes}개를 삼각형 {triangles}개로 줄임',
				file=sys.stderr
			)
	sys.stdout.write(ET.tostring(root, encoding='unicode'))
	return 0


if __name__ == '__main__':
	sys.exit(main())
