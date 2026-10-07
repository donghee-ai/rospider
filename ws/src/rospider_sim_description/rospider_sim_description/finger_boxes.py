#!/usr/bin/env python3
"""손가락 바깥 링크의 충돌 메시를 **기울어진 상자들 + 양 끝 원기둥**으로 맞춘다.

왜: 원본 메시(삼각형 약 5천 개)끼리 블록에 닿으면 한 쌍에 접촉점이 250개(DART의
상한)까지 나와 시뮬이 30~50배 느려졌다 (docs/5-막힌것/이슈-0003). 파지 벤치마크들처럼
닿는 부분을 상자로 바꾸되, 모양은 원본에 맞춘다.

어떻게:
1. 원본 메시를 0.25 mm 격자로 속까지 채운다 (세로 광선의 홀짝 판정)
2. 손가락은 두께 약 6 mm인 판이고 **양 끝이 반원**이다. 상자로는 반원 모서리가 2.5 mm
   튀어나와서, 양 끝은 판 두께 방향 원기둥(반지름 = 끝의 반폭)으로 둔다
3. 나머지 점들에 부피가 가장 작은 상자를 씌우고, 상자 부피 중 메시 밖이 EXCESS_MAX를
   넘으면 가장 긴 축에서 두 상자 부피 합이 가장 작아지는 곳으로 나눈다 (MAX_BOXES까지)
4. 원본과의 차이를 잰다: 덮지 못한 메시 부피, 메시 밖으로 나온 부피, 가장 두꺼운 곳

    ros2 run rospider_sim_description finger_boxes <meshes/gripper 폴더> \
        [--out config/finger_boxes.yaml]
    ros2 run rospider_sim_description finger_boxes --selftest

결과 yaml은 make_sim_urdf.py가 읽어 두 링크의 충돌을 바꾼다. 좌표는 링크 좌표(m)다
(두 링크 모두 충돌 origin이 0).
"""
import argparse
import math
import pathlib
import struct
import sys
from typing import Final, NamedTuple

import numpy as np
import yaml
from scipy import ndimage

LINKS: Final = ('l_out_link', 'r_out_link')
RESOLUTION: Final[float] = 0.25  # mm
EXCESS_MAX: Final[float] = 0.06  # 상자 부피 중 메시 밖 비율 상한
MAX_BOXES: Final[int] = 16
# 날(블록에 닿는 얇은 쪽, 두께 6 mm)과 축 쪽(두께 8.75 mm)을 가르는 두께 (mm)
BLADE_THICKNESS: Final[float] = 7.0
MIN_POINTS: Final[int] = 200
SPLIT_CANDIDATES: Final[int] = 24
CAP_TOLERANCE: Final[float] = 0.3  # mm, 끝 원기둥이 윤곽 밖으로 나갈 수 있는 거리


class Box(NamedTuple):
	"""기울어진 상자 (mm)."""

	center: np.ndarray
	axes: np.ndarray  # 행이 상자 축 (단위 벡터)
	size: np.ndarray


class Cylinder(NamedTuple):
	"""원기둥 (mm). axes의 셋째 행이 원기둥 축."""

	center: np.ndarray
	axes: np.ndarray
	radius: float
	length: float


def read_stl(path: pathlib.Path) -> np.ndarray:
	"""이진 STL → (삼각형, 3, 3) mm."""
	data = path.read_bytes()
	count = struct.unpack_from('<I', data, 80)[0]
	record = np.dtype([('n', '<f4', 3), ('v', '<f4', 9), ('a', '<u2')])
	triangles = np.frombuffer(data[84:84 + count * 50], dtype=record)['v']
	return triangles.reshape(-1, 3, 3).astype(float) * 1000.0


def voxelize(triangles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
	"""닫힌 메시 속을 채운 점 (칸 중심, mm)과 격자 불리언.

	격자 기둥마다 세로(z) 광선이 삼각형과 만나는 높이를 모아 짝수 번째 사이를 채운다.
	"""
	low = triangles.reshape(-1, 3).min(axis=0) - RESOLUTION
	high = triangles.reshape(-1, 3).max(axis=0) + RESOLUTION
	shape = np.ceil((high - low) / RESOLUTION).astype(int)
	hits: dict[tuple[int, int], list[float]] = {}
	for a, b, c in triangles:
		xs = np.array([a[0], b[0], c[0]])
		ys = np.array([a[1], b[1], c[1]])
		i0 = max(int(math.floor((xs.min() - low[0]) / RESOLUTION)), 0)
		i1 = min(int(math.ceil((xs.max() - low[0]) / RESOLUTION)), shape[0] - 1)
		j0 = max(int(math.floor((ys.min() - low[1]) / RESOLUTION)), 0)
		j1 = min(int(math.ceil((ys.max() - low[1]) / RESOLUTION)), shape[1] - 1)
		det = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
		if abs(det) < 1e-12:
			continue
		for i in range(i0, i1 + 1):
			x = low[0] + (i + 0.5) * RESOLUTION
			for j in range(j0, j1 + 1):
				y = low[1] + (j + 0.5) * RESOLUTION
				dx, dy = x - c[0], y - c[1]
				w1 = ((b[1] - c[1]) * dx + (c[0] - b[0]) * dy) / det
				w2 = ((c[1] - a[1]) * dx + (a[0] - c[0]) * dy) / det
				w3 = 1.0 - w1 - w2
				if min(w1, w2, w3) < 0:
					continue
				z = w1 * a[2] + w2 * b[2] + w3 * c[2]
				hits.setdefault((i, j), []).append(z)
	grid = np.zeros(shape, bool)
	for (i, j), zs in hits.items():
		zs = sorted(zs)
		for z0, z1 in zip(zs[0::2], zs[1::2]):
			k0 = int(math.ceil((z0 - low[2]) / RESOLUTION - 0.5))
			k1 = int(math.floor((z1 - low[2]) / RESOLUTION - 0.5))
			grid[i, j, max(k0, 0):k1 + 1] = True
	points = low + (np.argwhere(grid) + 0.5) * RESOLUTION
	return points, grid


def box_on_axes(points: np.ndarray, axes: np.ndarray) -> Box:
	"""주어진 축의 외접 상자. 칸 반 개씩 넓혀 칸 중심이 아니라 칸 경계를 덮는다."""
	center = points.mean(axis=0)
	local = (points - center) @ axes.T
	low, high = local.min(axis=0), local.max(axis=0)
	mid = (low + high) / 2
	return Box(center + mid @ axes, axes, high - low + RESOLUTION)


def oriented_box(points: np.ndarray) -> Box:
	"""부피가 가장 작은 상자.

	주성분으로 가장 얇은 축(판의 두께 방향)을 잡고, 그 축 둘레로 2°씩 돌려 평면 안
	방향을 고른다. 주성분 축만 쓰면 L자 조각에서 상자가 비스듬히 기울어 2 mm 넘게
	삐져나왔다.
	"""
	center = points.mean(axis=0)
	_, _, pca = np.linalg.svd(points - center, full_matrices=False)
	normal = pca[2]
	first = pca[0]
	second = np.cross(normal, first)
	best = box_on_axes(points, np.array([first, second, normal]))
	for angle in np.radians(np.arange(2, 90, 2)):
		u = math.cos(angle) * first + math.sin(angle) * second
		v = np.cross(normal, u)
		box = box_on_axes(points, np.array([u, v, normal]))
		if volume(box) < volume(best):
			best = box
	return best


def volume(box: Box) -> float:
	"""mm³."""
	return float(np.prod(box.size))


def fit(points: np.ndarray, budget: int) -> list[Box]:
	"""EXCESS_MAX를 넘으면 나눠 가며 상자들로 덮는다."""
	box = oriented_box(points)
	filled = len(points) * RESOLUTION ** 3
	excess = 1.0 - filled / volume(box)
	if excess <= EXCESS_MAX or budget <= 1 or len(points) < 2 * MIN_POINTS:
		return [box]
	axis = int(np.argmax(box.size))
	along = (points - box.center) @ box.axes[axis]
	best = None
	cuts = np.linspace(along.min(), along.max(), SPLIT_CANDIDATES + 2)[1:-1]
	for cut in cuts:
		left, right = points[along < cut], points[along >= cut]
		if len(left) < MIN_POINTS or len(right) < MIN_POINTS:
			continue
		total = volume(oriented_box(left)) + volume(oriented_box(right))
		if best is None or total < best[0]:
			best = (total, left, right)
	if best is None:
		return [box]
	_, left, right = best
	share = max(1, round(budget * len(left) / len(points)))
	share = min(share, budget - 1)
	return fit(left, share) + fit(right, budget - share)


def inside(shapes: list, points: np.ndarray) -> np.ndarray:
	"""점이 어느 도형(상자·원기둥) 안인가."""
	result = np.zeros(len(points), bool)
	for shape in shapes:
		local = (points - shape.center) @ shape.axes.T
		if isinstance(shape, Cylinder):
			radial = np.hypot(local[:, 0], local[:, 1])
			result |= (radial <= shape.radius + 1e-9) & (
				np.abs(local[:, 2]) <= shape.length / 2 + 1e-9
			)
		else:
			result |= np.all(np.abs(local) <= shape.size / 2 + 1e-9, axis=1)
	return result


def inscribed(local: np.ndarray, u: float, v: float, radius: float) -> float:
	"""원이 판 윤곽 밖으로 CAP_TOLERANCE 넘게 나가지 않을 때까지 반지름을 줄인다.

	끝이 완전한 반원이 아니라 한쪽이 덜 둥글어, 반폭 원을 그대로 쓰면 1 mm 넘게
	튀어나왔다. 줄인 뒤 남는 부분은 상자가 덮는다.
	"""
	from scipy.spatial import cKDTree
	outline = cKDTree(local[:, :2])
	angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)
	while radius > 1.0:
		rim = np.stack(
			[u + radius * np.cos(angles), v + radius * np.sin(angles)], 1
		)
		gap, _ = outline.query(rim)
		if gap.max() <= CAP_TOLERANCE:
			return float(radius)
		radius -= 0.1
	return float(radius)


def end_caps(points: np.ndarray) -> list[Cylinder]:
	"""판의 양 끝 반원을 원기둥으로.

	긴 축(주성분 1)을 따라 끝에서 거리 d인 단면의 반폭이 d와 같아지는 곳을 원의
	중심으로 잡는다 (반원이면 끝에서 반지름만큼 들어간 곳의 폭이 지름이다).
	두께는 원 안 점들의 두께 방향 범위.
	"""
	center = points.mean(axis=0)
	_, _, pca = np.linalg.svd(points - center, full_matrices=False)
	local = (points - center) @ pca.T
	caps = []
	for sign in (1.0, -1.0):
		along = sign * local[:, 0]
		end = along.max()
		best = None
		for d in np.arange(1.0, 12.0, RESOLUTION):
			band = np.abs(along - (end - d)) < RESOLUTION
			if band.sum() < 5:
				continue
			half = np.ptp(local[band, 1]) / 2 + RESOLUTION / 2
			if best is None or abs(half - d) < best[0]:
				mid = (local[band, 1].max() + local[band, 1].min()) / 2
				best = (abs(half - d), d, mid)
		_, radius, mid = best
		u = sign * (end - radius)
		radius = inscribed(local, u, mid, radius)
		near = np.hypot(local[:, 0] - u, local[:, 1] - mid) <= radius
		low, high = local[near, 2].min(), local[near, 2].max()
		c_local = np.array([u, mid, (low + high) / 2])
		caps.append(Cylinder(
			center + c_local @ pca, pca, float(radius),
			float(high - low + RESOLUTION)
		))
	return caps


def compare(
	boxes: list[Box], points: np.ndarray, grid: np.ndarray, low: np.ndarray
) -> dict[str, float]:
	"""원본(채운 격자)과 상자 합집합의 차이."""
	covered = inside(boxes, points).mean()
	# 상자 합집합을 같은 격자(조금 넓힌)에 그려 메시 밖으로 나온 칸을 센다
	margin = 8
	shape = np.array(grid.shape) + 2 * margin
	origin = low - margin * RESOLUTION
	cells = np.argwhere(np.ones(shape, bool))
	centers = origin + (cells + 0.5) * RESOLUTION
	box_grid = inside(boxes, centers).reshape(shape)
	mesh_grid = np.zeros(shape, bool)
	mesh_grid[margin:-margin, margin:-margin, margin:-margin] = grid
	outside = box_grid & ~mesh_grid
	distance = ndimage.distance_transform_edt(~mesh_grid) * RESOLUTION
	# 날 쪽: 튀어나온 칸에서 가장 가까운 메시 칸이 얇은(6 mm) 부분인 것
	_, (ii, jj, kk) = ndimage.distance_transform_edt(
		~mesh_grid, return_indices=True
	)
	thin = blade_mask(mesh_grid)
	near_blade = thin[ii, jj, kk]
	blade_out = outside & near_blade
	return {
		'shapes': len(boxes),
		'mesh_mm3': float(grid.sum() * RESOLUTION ** 3),
		'covered': float(covered),
		'excess_ratio': float(outside.sum() / max(grid.sum(), 1)),
		'excess_max_mm': float(distance[outside].max())
		if outside.any() else 0.0,
		'blade_excess_max_mm': float(distance[blade_out].max())
		if blade_out.any() else 0.0,
	}


def blade_mask(mesh_grid: np.ndarray) -> np.ndarray:
	"""판 두께가 BLADE_THICKNESS보다 얇은 칸 (두께는 주성분 3축 방향 범위)."""
	cells = np.argwhere(mesh_grid).astype(float)
	center = cells.mean(axis=0)
	_, _, pca = np.linalg.svd(cells - center, full_matrices=False)
	local = (cells - center) @ pca.T
	key = np.round(local[:, :2]).astype(int)
	low = key.min(axis=0)
	shape = key.max(axis=0) - low + 1
	top = np.full(shape, -np.inf)
	bottom = np.full(shape, np.inf)
	idx = tuple((key - low).T)
	np.maximum.at(top, idx, local[:, 2])
	np.minimum.at(bottom, idx, local[:, 2])
	thickness = (top - bottom + 1) * RESOLUTION
	mask = np.zeros_like(mesh_grid)
	cells_int = np.argwhere(mesh_grid)
	mask[tuple(cells_int.T)] = thickness[idx] < BLADE_THICKNESS
	return mask


def rpy(axes: np.ndarray) -> tuple[float, float, float]:
	"""행이 상자 축인 회전 → URDF rpy (R = Rz·Ry·Rx, 열이 상자 축)."""
	rotation = axes.T.copy()
	if np.linalg.det(rotation) < 0:
		rotation[:, 2] *= -1
	pitch = math.asin(-max(-1.0, min(1.0, rotation[2, 0])))
	roll = math.atan2(rotation[2, 1], rotation[2, 2])
	yaw = math.atan2(rotation[1, 0], rotation[0, 0])
	return roll, pitch, yaw


def describe(shape: Box | Cylinder) -> dict:
	"""yaml 한 항목 (m, rad). 원기둥 축은 URDF 원기둥처럼 로컬 z."""
	item = {
		'type': 'cylinder' if isinstance(shape, Cylinder) else 'box',
		'xyz': [round(float(v) / 1000, 6) for v in shape.center],
		'rpy': [round(v, 6) for v in rpy(shape.axes)],
	}
	if isinstance(shape, Cylinder):
		item['radius'] = round(shape.radius / 1000, 6)
		item['length'] = round(shape.length / 1000, 6)
	else:
		item['size'] = [round(float(v) / 1000, 6) for v in shape.size]
	return item


def run(mesh_dir: pathlib.Path) -> tuple[dict, dict]:
	"""두 링크를 맞춰 (yaml용 상자, 비교 수치)."""
	out, stats = {}, {}
	for link in LINKS:
		triangles = read_stl(mesh_dir / f'{link}.STL')
		points, grid = voxelize(triangles)
		caps = end_caps(points)
		rest = points[~inside(caps, points)]
		shapes = caps + fit(rest, MAX_BOXES)
		low = triangles.reshape(-1, 3).min(axis=0) - RESOLUTION
		stats[link] = compare(shapes, points, grid, low)
		out[link] = [describe(shape) for shape in shapes]
	return out, stats


def selftest() -> None:
	"""L자 판을 상자 둘로 거의 정확히 덮는다."""
	def slab(x0: float, x1: float, y0: float, y1: float) -> np.ndarray:
		c = np.array(
			[[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (0, 4)]
		)
		faces = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5),
			(0, 5, 1),
			(2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
		return c[np.array(faces)]
	# 겹치지 않는 두 판: 가로 20×6, 세로 6×14 (L자)
	mesh = np.concatenate([slab(0, 20, 0, 6), slab(0, 6, 6, 20)])
	points, grid = voxelize(mesh)
	assert abs(len(points) * RESOLUTION ** 3 - (20 * 6 + 6 * 14) * 4) < 20
	boxes = fit(points, 4)
	low = mesh.reshape(-1, 3).min(0) - RESOLUTION
	stats = compare(boxes, points, grid, low)
	assert stats['covered'] > 0.999, stats
	assert stats['excess_max_mm'] <= 0.5, stats
	# rpy: 축이 그대로면 0
	assert np.allclose(rpy(np.eye(3)), (0, 0, 0))
	print('selftest OK', stats)


def main() -> int:
	"""진입점."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('mesh_dir', type=pathlib.Path)
	parser.add_argument('--out', type=pathlib.Path)
	args = parser.parse_args()
	boxes, stats = run(args.mesh_dir)
	for link, s in stats.items():
		print(
			f'{link}: 도형 {s["shapes"]}개, 메시 {s["mesh_mm3"]:.0f} mm³, '
			f'덮음 {s["covered"] * 100:.2f}%, 밖으로 나온 부피 '
			f'{s["excess_ratio"] * 100:.1f}%, '
			f'가장 두꺼운 곳 {s["excess_max_mm"]:.2f} mm '
			f'(블록에 닿는 날 {s["blade_excess_max_mm"]:.2f} mm)'
		)
	if args.out:
		header = (
			'# rospider_sim_description/finger_boxes.py가 만든다. 손으로 고치지 말 것.\n'
			'# 손가락 바깥 링크 충돌 = 원본 메시를 맞춘 기울어진 상자들 (링크 좌표, m)\n'
		)
		body = {'boxes': boxes, 'fit': stats}
		args.out.write_text(header + yaml.safe_dump(body, sort_keys=False))
	return 0


if __name__ == '__main__':
	sys.exit(main())
