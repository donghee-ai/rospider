"""깊이 영상에서 앞에 있는 단(문턱·계단 첫 단)을 찾는다 — 거리·높이·모서리 방향 (ADR-0017).

깊이 영상(앞 축 거리, m) + 카메라 내부 파라미터 + 카메라→몸 자세로 몸 앞 높이 지도를 만들고,
바닥보다 ``min_height`` 이상 올라서는 첫 모서리를 찾는다. 틀은 ``block_finder``와 같다
(카메라: x 앞·y 왼·z 위; 몸 틀 z=0이 발끝 바닥).

    python3 -m rospider_perception.stair_finder   # 합성 깊이로 자기 시험
"""
from typing import Final, NamedTuple

import numpy as np

from .block_finder import pixel_rays, rpy_matrix

X_RANGE: Final[tuple[float, float]] = (0.10, 0.80)  # m, 몸 앞
Y_RANGE: Final[tuple[float, float]] = (-0.25, 0.25)  # m, 왼쪽 +
CELL: Final[float] = 0.025  # m, 격자
MIN_HEIGHT: Final[float] = 0.02  # m, 이보다 낮으면 단이 아니라 요철
MIN_RUN: Final[int] = 2  # 연속 격자 수 — 한 칸짜리 튐은 무시
FLOOR_FRACTION: Final[float] = 0.3  # 바닥 = 낮은 쪽 30 % 격자의 중앙값
TOP_PERCENTILE: Final[float] = 80.0  # 격자 높이 = 점들의 80 % 분위 (윗면)


class Step(NamedTuple):
	"""찾은 단. 몸 틀 기준."""

	distance: float  # m, 몸 원점에서 모서리까지 (x)
	height: float  # m, 바닥 위
	yaw: float  # rad, 모서리에 직각이 되려면 몸을 돌려야 하는 각 (+ 왼쪽)
	lanes: int  # 모서리를 본 y 줄 수 (신뢰도)


def depth_to_points(
	depth: np.ndarray, intrinsics: tuple[float, float, float, float],
	pose: tuple[np.ndarray, np.ndarray], stride: int = 2,
) -> np.ndarray:
	"""깊이 영상 → 몸 틀 점 (N, 3). ``depth``는 앞 축 거리(m), 0·nan·inf는 버린다.

	Args:
		depth: (H, W) float.
		intrinsics: (fx, fy, cx, cy).
		pose: (rotation 3×3 카메라→몸, origin 3 — 카메라 원점, 몸 틀).
		stride: 픽셀 건너뛰기 (속도).
	"""
	rotation, origin = pose
	vs, us = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
	d = depth[::stride, ::stride].astype(float).ravel()
	ok = np.isfinite(d) & (d > 0.05)
	rays = pixel_rays(us.ravel()[ok], vs.ravel()[ok], *intrinsics)
	cam = rays * d[ok][:, None]  # 광선의 x 성분이 1이라 d가 앞 축 거리
	return cam @ rotation.T + origin


def height_map(points: np.ndarray) -> np.ndarray:
	"""몸 앞 격자의 윗면 높이 (nx, ny), 점이 없으면 nan. x가 행, y가 열."""
	nx = int(round((X_RANGE[1] - X_RANGE[0]) / CELL))
	ny = int(round((Y_RANGE[1] - Y_RANGE[0]) / CELL))
	grid = np.full((nx, ny), np.nan)
	ix = np.floor((points[:, 0] - X_RANGE[0]) / CELL).astype(int)
	iy = np.floor((points[:, 1] - Y_RANGE[0]) / CELL).astype(int)
	ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
	ix, iy, z = ix[ok], iy[ok], points[ok, 2]
	order = np.lexsort((z, iy, ix))
	ix, iy, z = ix[order], iy[order], z[order]
	key = ix * ny + iy
	starts = np.flatnonzero(np.r_[True, key[1:] != key[:-1]])
	ends = np.r_[starts[1:], len(key)]
	for s, e in zip(starts, ends):
		grid[ix[s], iy[s]] = np.percentile(z[s:e], TOP_PERCENTILE)
	return grid


def find_step(grid: np.ndarray, min_height: float = MIN_HEIGHT) -> Step | None:
	"""높이 지도에서 바닥 위로 올라서는 첫 모서리. 없으면 None."""
	valid = grid[np.isfinite(grid)]
	if valid.size < 20:
		return None
	low = np.sort(valid)[:max(5, int(valid.size * FLOOR_FRACTION))]
	floor = float(np.median(low))
	rise = grid - floor
	lane_edges: list[tuple[float, float]] = []  # (y, x_edge) — y 줄마다 모서리
	for iy in range(grid.shape[1]):
		lane = rise[:, iy]
		high = np.isfinite(lane) & (lane >= min_height)
		run = 0
		for ix, h in enumerate(high):
			run = run + 1 if h else 0
			if run >= MIN_RUN:
				x_edge = X_RANGE[0] + (ix - MIN_RUN + 1) * CELL
				y = Y_RANGE[0] + (iy + 0.5) * CELL
				lane_edges.append((y, x_edge))
				break
	if len(lane_edges) < 3:
		return None
	ys = np.array([y for y, _ in lane_edges])
	xs = np.array([x for _, x in lane_edges])
	# 모서리 x = a + b·y 직선 — 바깥값은 중앙값 거리로 버린다
	b, a = np.polyfit(ys, xs, 1)
	resid = np.abs(xs - (a + b * ys))
	keep = resid <= max(CELL, 2.0 * np.median(resid))
	if keep.sum() >= 3:
		b, a = np.polyfit(ys[keep], xs[keep], 1)
	distance = float(a)  # y = 0 (몸 중심선)에서의 모서리
	# 단 높이: 모서리 뒤 0.05~0.2 m 구간의 중앙값
	nx = grid.shape[0]
	ix0 = int(np.clip((distance + 0.05 - X_RANGE[0]) / CELL, 0, nx - 1))
	ix1 = int(np.clip((distance + 0.20 - X_RANGE[0]) / CELL, ix0 + 1, nx))
	top = rise[ix0:ix1][np.isfinite(rise[ix0:ix1])]
	if top.size == 0:
		return None
	height = float(np.median(top))
	return Step(distance, height, float(-np.arctan(b)), int(keep.sum()))


def synthetic_depth(
	intrinsics: tuple[float, float, float, float], size: tuple[int, int],
	pose: tuple[np.ndarray, np.ndarray], edge_x: float, height: float,
	edge_yaw: float,
) -> np.ndarray:
	"""바닥 z=0 + 모서리 x = edge_x + tan(edge_yaw)·y 너머 높이 ``height`` 단의 깊이 영상."""
	rotation, origin = pose
	h, w = size
	vs, us = np.mgrid[0:h, 0:w]
	rays = pixel_rays(us.ravel(), vs.ravel(), *intrinsics) @ rotation.T
	depth = np.full(rays.shape[0], np.nan)
	normal = np.array([1.0, -np.tan(edge_yaw), 0.0])  # 모서리 수직선: n·p = edge_x
	for i, ray in enumerate(rays):
		if ray[2] >= 0:
			continue
		t_floor = -origin[2] / ray[2]
		p = origin + ray * t_floor
		if normal @ p < edge_x:
			t = t_floor
		else:
			t_top = (height - origin[2]) / ray[2]
			p = origin + ray * t_top
			if normal @ p >= edge_x:
				t = t_top
			else:  # 옆면에 맞는다
				t = (edge_x - normal @ origin) / (normal @ ray)
		cam = rotation.T @ (ray * t)
		depth[i] = cam[0]
	return depth.reshape(h, w)


def selftest() -> None:
	"""합성 장면: 0.55 m 앞에 6 cm 단, 모서리가 10° 비스듬히."""
	fx = fy = 448.7
	w, h = 320, 240
	intrinsics = (fx * w / 640, fy * h / 480, w / 2, h / 2)
	rotation = rpy_matrix(0.0, np.radians(30.0), 0.0)  # 30° 아래로
	origin = np.array([0.10, 0.0, 0.14])
	pose = (rotation, origin)
	depth = synthetic_depth(
		intrinsics, (h, w), pose, edge_x=0.55, height=0.06,
		edge_yaw=np.radians(10.0))
	rng = np.random.default_rng(0)
	depth = depth * (1.0 + rng.normal(0.0, 0.005, depth.shape))
	step = find_step(height_map(depth_to_points(depth, intrinsics, pose)))
	assert step is not None, '단을 못 찾았다'
	print(f'거리 {step.distance:.3f} m (참 0.55), 높이 {step.height:.3f} m '
		f'(참 0.06), 돌 각 {np.degrees(step.yaw):+.1f}° (참 −10), 줄 {step.lanes}')
	assert abs(step.distance - 0.55) < 0.04 and abs(step.height - 0.06) < 0.015
	assert abs(np.degrees(step.yaw) + 10.0) < 4.0
	flat = find_step(height_map(depth_to_points(
		synthetic_depth(intrinsics, (h, w), pose, 5.0, 0.0, 0.0),
		intrinsics, pose)))
	assert flat is None, f'평지에서 단을 봤다: {flat}'
	print('ok')


if __name__ == '__main__':
	selftest()
