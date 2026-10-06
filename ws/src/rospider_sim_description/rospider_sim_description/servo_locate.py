#!/usr/bin/env python3
"""공식 CAD 메시에서 서보 몸체를 찾아 링크별 위치를 낸다 (rospider_sim_description/hardware.py의 근거).

메시는 SolidWorks에서 링크마다 뽑은 STL이라 서보 케이스가 **따로 떨어진 덩어리**
(연결 성분)로 남아 있다. 성분의 축 정렬 치수를 제조사 치수와 맞춘다:

- HX-35H: 45.2×35.7×24.7 mm 한 덩어리 (몸 45.2×24.7, 축 포함 35.7). 5° 간격으로
  돌려 가며 맞춘다 (몸통 모서리 다리 서보는 45° 돌아 있다)
- HX-12H: 바닥 35.2×26.2 mm인 케이스 조각 2~3개 (두께 8~15 mm)가 겹친 것
- HTS-20H: 바닥 39.9×20.0 mm 몸체 + 귀 포함 54.4×19.9 mm 조각이 세로로 겹친 것

    ros2 run rospider_sim_description servo_locate <rospider_description/meshes>
    ros2 run rospider_sim_description servo_locate --selftest

좌표는 **메시 좌표**(mm)다. 링크의 visual origin이 0이 아니면 (link3: rpy π 0 0)
링크 좌표로 옮겨야 한다.
"""
import glob
import math
import struct
import sys
from collections.abc import Iterator
from typing import Final

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

HX35H: Final = np.array([45.2, 35.7, 24.7])
HX35H_TOLERANCE: Final = np.array([1.5, 1.5, 1.0])
HX12H_FOOT: Final = np.array([35.2, 26.2])
HTS20H_FOOT: Final = np.array([39.9, 20.0])
FOOT_TOLERANCE: Final[float] = 1.8  # mm
GROUP_DISTANCE: Final[float] = 20.0  # mm, 같은 서보의 케이스 조각
MIN_POINTS: Final[int] = 300


def read_stl(path: str) -> np.ndarray:
	"""이진 STL → (삼각형, 3, 3) [mm]."""
	data = open(path, 'rb').read()
	count = struct.unpack_from('<I', data, 80)[0]
	record = np.dtype([('n', '<f4', 3), ('v', '<f4', 9), ('a', '<u2')])
	triangles = np.frombuffer(data[84:84 + count * 50], dtype=record)['v']
	return triangles.reshape(-1, 3, 3).astype(float) * 1000.0


def components(triangles: np.ndarray) -> Iterator[np.ndarray]:
	"""꼭짓점을 합쳐 연결 성분마다 점들을 낸다."""
	key = np.round(triangles.reshape(-1, 3), 3)
	points, inverse = np.unique(key, axis=0, return_inverse=True)
	faces = inverse.ravel().reshape(-1, 3)
	rows = np.r_[faces[:, 0], faces[:, 1]]
	cols = np.r_[faces[:, 1], faces[:, 2]]
	size = len(points)
	graph = coo_matrix((np.ones(len(rows)), (rows, cols)), shape=(size, size))
	_, labels = connected_components(graph, directed=False)
	for label in np.unique(labels):
		part = points[labels == label]
		if len(part) >= MIN_POINTS:
			yield part


def is_hx35h(points: np.ndarray) -> bool:
	"""어느 축으로 돌려도 HX-35H 치수에 맞는 덩어리인가."""
	for angle in np.radians(np.arange(0, 90, 5)):
		for axis in range(3):
			i, j = [k for k in range(3) if k != axis]
			rotation = np.eye(3)
			rotation[i, i] = rotation[j, j] = math.cos(angle)
			rotation[i, j], rotation[j, i] = -math.sin(angle), math.sin(angle)
			extent = np.sort(np.ptp(points @ rotation.T, axis=0))[::-1]
			if np.all(np.abs(extent - HX35H) < HX35H_TOLERANCE):
				return True
	return False


def footprint(points: np.ndarray) -> tuple[np.ndarray, float]:
	"""축 정렬 치수에서 (큰 두 변, 가장 작은 변)."""
	extent = np.sort(np.ptp(points, axis=0))[::-1]
	return extent[:2], extent[2]


def grouped(centers: list[np.ndarray]) -> list[np.ndarray]:
	"""가까운 조각끼리 묶어 서보 하나의 중심으로."""
	groups: list[list[np.ndarray]] = []
	for center in centers:
		for group in groups:
			if np.linalg.norm(group[0] - center) < GROUP_DISTANCE:
				group.append(center)
				break
		else:
			groups.append([center])
	return [np.mean(group, axis=0) for group in groups if len(group) >= 2]


def locate(triangles: np.ndarray) -> dict[str, list[np.ndarray]]:
	"""메시 하나에서 서보 모델별 중심 목록 [mm]."""
	found: dict[str, list[np.ndarray]] = {'HX-35H': []}
	hx12h, hts20h = [], []
	for part in components(triangles):
		center = part.mean(axis=0)
		if is_hx35h(part):
			found['HX-35H'].append(center)
			continue
		foot, thin = footprint(part)
		if np.all(np.abs(foot - HX12H_FOOT) < FOOT_TOLERANCE) and thin < 16:
			hx12h.append(center)
		elif np.all(np.abs(foot - HTS20H_FOOT) < FOOT_TOLERANCE):
			hts20h.append(center)
	found['HX-12H'] = grouped(hx12h)
	found['HTS-20H'] = grouped(hts20h)
	return {name: centers for name, centers in found.items() if centers}


def box(center: tuple[float, ...], size: tuple[float, ...]) -> np.ndarray:
	"""닫힌 상자 삼각형 12개 [mm] (selftest용)."""
	corners = np.array(
		[[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float
	) * np.array(size) / 2 + center
	faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
		(2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
	return corners[np.array(faces)]


def selftest() -> None:
	"""HX-35H 상자 하나와 HX-12H 조각 둘을 찾는다."""
	global MIN_POINTS
	MIN_POINTS = 1
	mesh = np.concatenate([
		box((0, 0, 0), (45.2, 35.7, 24.7)),
		box((100, 0, 0), (35.2, 26.2, 12.0)),
		box((100, 0, 13), (35.2, 26.2, 9.0)),
		box((0, 100, 0), (20.0, 20.0, 5.0)),  # 혼 — 무시
	])
	found = locate(mesh)
	assert len(found['HX-35H']) == 1 and np.allclose(found['HX-35H'][0], 0)
	assert len(found['HX-12H']) == 1
	assert abs(found['HX-12H'][0][0] - 100) < 1e-9
	assert 'HTS-20H' not in found
	print('selftest OK')


def main() -> int:
	"""메시 폴더의 모든 STL."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	if len(sys.argv) != 2:
		print(__doc__)
		return 2
	for path in sorted(glob.glob(sys.argv[1] + '/*/*.STL')):
		for name, centers in locate(read_stl(path)).items():
			where = ' '.join(
				f'({c[0]:.1f},{c[1]:.1f},{c[2]:.1f})' for c in centers
			)
			mesh = path.split('/')[-1]
			print(f'{mesh:22s} {name:8s} {len(centers)}개 {where}')
	return 0


if __name__ == '__main__':
	sys.exit(main())
