#!/usr/bin/env python3
"""xacro를 펼치고 **충돌 형상을 단순 도형으로 바꾼다.**

왜 필요한가: 공식 URDF는 충돌 형상에 시각 메시를 그대로 쓴다. 삼각형이
158만 개다. 여섯 다리가 바닥에 닿으면 물리 솔버(DART의 LCP)가 그
삼각형들로 접촉을 풀다가 실시간의 0.03%까지 떨어진다. 멈춘 것처럼 보이지만
실제로는 돌고 있다 (docs/5-막힌것/이슈-0001 참고).

무엇으로 바꾸나:
  - 발끝(end_LF…RR): 작은 구. 실제로 바닥에 닿는 곳은 여기뿐이다
  - 그리퍼 손가락  : 메시에 **맞춰 돌린 상자**(주축 방향 경계 상자, OBB).
                     물건을 잡으려면 충돌이 있어야 한다 (지웠더니 팔이
                     블록을 통과했다). 시도한 것:
                       원본 메시   손가락이 닿는 동안 실시간 계수 0.02
                       볼록 껍질   메시라서 여전히 무겁다 — 0.007
                       축 정렬 상자 기울어진 손가락을 부풀려, 들고 있는
                                   블록 바닥보다 13.5 mm 아래까지 내려와
                                   받침 블록을 쳤다
                     원본이 필요하면 --keep-mesh
  - 그 밖 링크     : 충돌 제거. 몸통끼리 부딪히는 상황은 이 시뮬 범위 밖이다

정확도를 버리고 속도를 얻는 맞바꿈이다. 험지·자기충돌을 볼 때는 되돌려야
한다.

    python3 make_sim_urdf.py <xacro 경로> [--foot-radius 0.012]
    python3 make_sim_urdf.py --selftest
"""
import argparse
import pathlib
import struct
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from typing import Final

import numpy as np

DEFAULT_FOOT_RADIUS: Final[float] = 0.012
# 충돌을 남길 링크. 그리퍼 손가락이다
DEFAULT_KEEP_LINKS: Final[str] = (
	'l_link,r_link,l_in_link,l_out_link,r_in_link,r_out_link'
)
# 발끝 링크. 'end_'로 시작하는 것만 고르면 end_effector_link(그리퍼 끝)까지
# 걸려 손가락 사이에 지름 24 mm 구가 생긴다 — 폭 25 mm 블록과 겹쳐 블록을
# 작업대로 누르고, 놓은 블록을 3~4 mm 띄웠다
FOOT_LINKS: Final = frozenset(
	f'end_{leg}' for leg in ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
)
STL_HEADER_BYTES: Final[int] = 80
STL_TRIANGLE: Final = struct.Struct('<12fH')  # 법선 3 + 꼭짓점 9 + 속성


def read_stl(path: str) -> np.ndarray:
	"""바이너리 STL의 꼭짓점을 (삼각형 수 × 3, 3) 배열로 읽는다.

	Raises:
		ValueError: 바이너리 STL이 아닐 때 (크기가 삼각형 수와 안 맞음).
	"""
	data = pathlib.Path(path).read_bytes()
	count = struct.unpack_from('<I', data, STL_HEADER_BYTES)[0]
	body = data[STL_HEADER_BYTES + 4:]
	if len(body) != count * STL_TRIANGLE.size:
		raise ValueError(f'바이너리 STL이 아니다: {path}')
	rows = np.array(list(STL_TRIANGLE.iter_unpack(body)), dtype=np.float64)
	return rows[:, 3:12].reshape(-1, 3)


def rotation_to_rpy(rotation: np.ndarray) -> tuple[float, float, float]:
	"""회전 행렬을 URDF rpy(고정축 x→y→z)로 바꾼다."""
	pitch = float(np.arcsin(np.clip(-rotation[2, 0], -1.0, 1.0)))
	roll = float(np.arctan2(rotation[2, 1], rotation[2, 2]))
	yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
	return roll, pitch, yaw


def rpy_to_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""URDF rpy를 회전 행렬로 바꾼다."""
	cr, sr = np.cos(roll), np.sin(roll)
	cp, sp = np.cos(pitch), np.sin(pitch)
	cy, sy = np.cos(yaw), np.sin(yaw)
	return np.array(
		[
			[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
			[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
			[-sp, cp * sr, cp * cr],
		]
	)


def oriented_box(
	points: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
	"""점들을 감싸는 주축 방향 상자(OBB)를 구한다.

	Args:
		points: (N, 3) 꼭짓점.

	Returns:
		(중심, 변 길이 3개, 회전 행렬). 회전 행렬의 열이 상자 축이다.
	"""
	mean = points.mean(axis=0)
	_, vectors = np.linalg.eigh(np.cov((points - mean).T))
	if np.linalg.det(vectors) < 0:  # 오른손 좌표계로
		vectors[:, 0] = -vectors[:, 0]
	local = (points - mean) @ vectors
	low, high = local.min(axis=0), local.max(axis=0)
	center = mean + vectors @ ((low + high) / 2)
	return center, high - low, vectors


def mesh_to_box(collision: ET.Element) -> bool:
	"""충돌 메시를 그 주축 방향 상자로 바꾼다.

	Args:
		collision: URDF <collision> 요소. 제자리에서 고친다.

	Returns:
		바꿨으면 True. 메시가 아니거나 file:// 경로가 아니면 False.
	"""
	geometry = collision.find('geometry')
	mesh = geometry.find('mesh') if geometry is not None else None
	filename = mesh.get('filename', '') if mesh is not None else ''
	if not filename.startswith('file://'):
		return False
	scale = np.array([float(v) for v in (mesh.get('scale') or '1 1 1').split()])
	points = read_stl(filename[len('file://'):]) * scale
	center, size, axes = oriented_box(points)
	origin = collision.find('origin')
	if origin is None:
		origin = ET.SubElement(collision, 'origin')
	xyz = np.array([float(v) for v in (origin.get('xyz') or '0 0 0').split()])
	rpy = [float(v) for v in (origin.get('rpy') or '0 0 0').split()]
	parent = rpy_to_rotation(*rpy)
	origin.set('xyz', ' '.join(f'{v:.6f}' for v in xyz + parent @ center))
	origin.set(
		'rpy', ' '.join(f'{v:.6f}' for v in rotation_to_rpy(parent @ axes))
	)
	geometry.remove(mesh)
	ET.SubElement(geometry,
					'box').set('size', ' '.join(f'{v:.6f}' for v in size))
	return True


def selftest() -> None:
	"""기울어진 막대를 딱 맞는 상자로 감싸는지, rpy 왕복이 맞는지 본다."""
	# z축에 30° 기울인 40×4×2 mm 막대의 꼭짓점
	corners = np.array(
		[
			(x, y, z)
			for x in (-0.02, 0.02)
			for y in (-0.002, 0.002)
			for z in (-0.001, 0.001)
		]
	)
	tilt = rpy_to_rotation(0.0, 0.0, np.radians(30))
	center, size, axes = oriented_box(corners @ tilt.T + [0.1, 0.0, 0.0])
	assert np.allclose(sorted(size), [0.002, 0.004, 0.04], atol=1e-6), size
	assert np.allclose(center, [0.1, 0.0, 0.0], atol=1e-6), center
	rpy = rotation_to_rpy(tilt)
	assert np.allclose(rpy_to_rotation(*rpy), tilt), rpy
	with tempfile.TemporaryDirectory() as folder:
		path = pathlib.Path(folder) / 'tri.stl'
		triangle = STL_TRIANGLE.pack(0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0)
		path.write_bytes(
			b' ' * STL_HEADER_BYTES + struct.pack('<I', 1) + triangle
		)
		assert read_stl(str(path)).shape == (3, 3)
	print('selftest OK')


def main() -> int:
	"""xacro를 펼쳐 충돌을 단순화한 URDF를 stdout으로 쓴다.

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
		'--foot-radius',
		type=float,
		default=DEFAULT_FOOT_RADIUS,
		help='발끝 구 반지름(m)'
	)
	parser.add_argument(
		'--keep',
		default=DEFAULT_KEEP_LINKS,
		help='충돌을 남길 링크 (쉼표 구분). 기본은 그리퍼 손가락'
	)
	parser.add_argument(
		'--keep-all', action='store_true', help='충돌을 그대로 둔다(느리다)'
	)
	parser.add_argument(
		'--keep-mesh',
		action='store_true',
		help='--keep 링크의 원본 메시를 상자로 바꾸지 않는다'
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
	keep_links = {name.strip() for name in args.keep.split(',') if name.strip()}
	feet = replaced = kept = boxes = 0
	for link in root.iter('link'):
		name = link.get('name') or ''
		if name in keep_links:
			for collision in link.findall('collision'):
				if not args.keep_mesh and mesh_to_box(collision):
					boxes += 1
				else:
					kept += 1
			continue
		for collision in list(link.findall('collision')):
			link.remove(collision)
			replaced += 1
		if name in FOOT_LINKS:
			collision = ET.SubElement(link, 'collision')
			collision.set('name', f'{name}_contact')
			geometry = ET.SubElement(collision, 'geometry')
			sphere = ET.SubElement(geometry, 'sphere')
			sphere.set('radius', str(args.foot_radius))
			feet += 1

	if args.verbose:
		print(
			f'충돌 {replaced}개 제거, 발끝 구 {feet}개 추가, '
			f'손가락 상자 {boxes}개, 원본 유지 {kept}개',
			file=sys.stderr
		)
	sys.stdout.write(ET.tostring(root, encoding='unicode'))
	return 0


if __name__ == '__main__':
	sys.exit(main())
