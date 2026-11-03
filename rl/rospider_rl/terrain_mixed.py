"""단마다 높이가 다른 피라미드 계단 — 사람 계단은 균일하지 않다.

Isaac Lab ``pyramid_stairs_terrain``은 한 지형 안의 모든 단이 같은 높이라, 정책이
"첫 단 높이 = 나머지 단 높이"를 외울 수 있다. 여기서는 단(고리)마다 높이를
``[step_height_range[0], 난이도 높이]``에서 새로 뽑고, 고리 하나는 높이 0(참, landing)으로
둔다. 가운데 받침이 꼭대기면 내려가는 계단, 바닥이면(``inverted``) 올라가는 계단이다
(Isaac Lab 규칙과 같다: 로봇은 받침에서 바깥으로 걷는다).
"""
from dataclasses import MISSING

import numpy as np
import trimesh
from isaaclab.terrains.sub_terrain_cfg import SubTerrainBaseCfg
from isaaclab.terrains.trimesh.utils import make_border
from isaaclab.utils import configclass


def mixed_stairs_terrain(
	difficulty: float, cfg: 'MeshMixedStairsTerrainCfg',
) -> tuple[list[trimesh.Trimesh], np.ndarray]:
	"""고리마다 높이가 다른 피라미드 계단 메시와 원점을 만든다."""
	lo, hi = cfg.step_height_range
	top_h = lo + difficulty * (hi - lo)
	w = cfg.step_width
	inner = (cfg.size[0] - 2 * cfg.border_width,
		cfg.size[1] - 2 * cfg.border_width)
	n = int(min(
		(inner[0] - cfg.platform_width) // (2 * w) + 1,
		(inner[1] - cfg.platform_width) // (2 * w) + 1))
	# 고리 0(바깥)부터 가운데 받침까지 n + 1개의 단 높이
	heights = np.random.uniform(lo, max(top_h, lo + 1e-3), size=n + 1)
	if cfg.landing and n >= 3:
		if cfg.landing_every > 0:  # 참을 k고리마다 (사용자 2026-10-27: 피라미드 중간에 평지)
			heights[cfg.landing_every::cfg.landing_every] = 0.0
		else:
			heights[np.random.randint(1, n)] = 0.0
	cum = np.cumsum(heights)
	sign = -1.0 if cfg.inverted else 1.0
	tops = sign * cum
	floor = min(0.0, float(tops.min())) - 0.5
	center = (0.5 * cfg.size[0], 0.5 * cfg.size[1])
	meshes: list[trimesh.Trimesh] = []
	if cfg.border_width > 0.0:
		meshes += make_border(
			cfg.size, inner, 0.5, [center[0], center[1], -0.25])

	def box(dims_xy: tuple[float, float], pos_xy: tuple[float, float],
			top: float) -> trimesh.Trimesh:
		h = top - floor
		return trimesh.creation.box(
			(dims_xy[0], dims_xy[1], h),
			trimesh.transformations.translation_matrix(
				(pos_xy[0], pos_xy[1], floor + h / 2)))

	for k in range(n):
		size = (inner[0] - 2 * k * w, inner[1] - 2 * k * w)
		off = (k + 0.5) * w
		t = float(tops[k])
		meshes += [
			box((size[0], w), (center[0], center[1] + inner[1] / 2 - off), t),
			box((size[0], w), (center[0], center[1] - inner[1] / 2 + off), t),
			box((w, size[1] - 2 * w),
				(center[0] + inner[0] / 2 - off, center[1]), t),
			box((w, size[1] - 2 * w),
				(center[0] - inner[0] / 2 + off, center[1]), t),
		]
	mid = (inner[0] - 2 * n * w, inner[1] - 2 * n * w)
	meshes.append(box(mid, center, float(tops[n])))
	origin = np.array([center[0], center[1], float(tops[n])])
	return meshes, origin


@configclass
class MeshMixedStairsTerrainCfg(SubTerrainBaseCfg):
	"""고리마다 높이가 다른 피라미드 계단 설정."""

	function = mixed_stairs_terrain
	border_width: float = 0.0
	step_height_range: tuple[float, float] = MISSING
	step_width: float = MISSING
	platform_width: float = 1.0
	inverted: bool = False
	"""True면 가운데가 바닥 — 로봇이 받침에서 바깥으로 올라간다."""
	landing: bool = True
	"""고리 하나를 높이 0으로 둬 참(landing)을 만든다."""
	landing_every: int = 0
	"""0보다 크면 그 고리마다 참 (예: 3이면 단 3개 → 참 → 단 3개 …)."""


def stair_track_terrain(
	difficulty: float, cfg: 'MeshStairTrackTerrainCfg',
) -> tuple[list[trimesh.Trimesh], np.ndarray]:
	"""십자 모양 직선 계단 트랙 — 양옆이 뚫린 폭 ``track_width`` 길이 네 가닥.

	가운데 받침에서 네 방향으로 "평지 → 계단 n단 → 평지 → 계단 …"이 이어지고 트랙 밖은 바닥
	높이(0)다. 옆으로 흐르면 트랙에서 떨어진다 — 집 계단(폭 1 m, 양옆 뚫림)과 같은 꼴
	(사용자 2026-10-27: 양옆 계단을 없애 직선으로 가게, 평지 전진 → 계단 → 평지 → 계단).
	"""
	lo, hi = cfg.step_height_range
	top_h = lo + difficulty * (hi - lo)
	center = (0.5 * cfg.size[0], 0.5 * cfg.size[1])
	half = min(cfg.size) / 2 - cfg.border_width
	floor = -0.5
	meshes: list[trimesh.Trimesh] = []

	def box(cx: float, cy: float, lx: float, ly: float, top: float) -> None:
		h = top - floor
		meshes.append(trimesh.creation.box(
			(lx, ly, h),
			trimesh.transformations.translation_matrix(
				(cx, cy, floor + h / 2))))

	# 바닥 전체 (트랙 밖은 0)
	box(center[0], center[1], cfg.size[0], cfg.size[1], 0.0)
	w = cfg.track_width
	box(center[0], center[1], cfg.platform_width, cfg.platform_width, 0.0)
	for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
		d = cfg.platform_width / 2
		z = 0.0
		k = 0
		while d < half:
			if k % 2 == 0:  # 평지
				length = min(cfg.flat_length, half - d)
				cx = center[0] + dx * (d + length / 2)
				cy = center[1] + dy * (d + length / 2)
				box(cx, cy, length if dx else w, length if dy else w, z)
				d += length
			else:  # 계단 n단 (단마다 높이 조금씩 다름)
				for _ in range(cfg.steps_per_flight):
					if d + cfg.step_width > half:
						break
					z += float(np.random.uniform(lo, max(top_h, lo + 1e-3)))
					cx = center[0] + dx * (d + cfg.step_width / 2)
					cy = center[1] + dy * (d + cfg.step_width / 2)
					box(cx, cy, cfg.step_width if dx else w,
						cfg.step_width if dy else w, z)
					d += cfg.step_width
			k += 1
	origin = np.array([center[0], center[1], 0.0])
	return meshes, origin


@configclass
class MeshStairTrackTerrainCfg(SubTerrainBaseCfg):
	"""십자 직선 계단 트랙 설정."""

	function = stair_track_terrain
	border_width: float = 0.0
	step_height_range: tuple[float, float] = MISSING
	step_width: float = MISSING
	platform_width: float = 1.0
	track_width: float = 1.0
	flat_length: float = 1.0
	steps_per_flight: int = 4


def column_sub_terrains(generator: object) -> list[int]:
	"""열마다 어떤 하위 지형인지 (``sub_terrains`` 순번) — 생성기와 같은 계산.

	``terrain_types``는 하위 지형 번호가 아니라 **열 번호**다. 비율대로 열을 나눠
	주므로 번호가 다르다 (eval_terrain이 이름을 잘못 붙였다, 2026-11-03).
	"""
	shares = np.array(
		[c.proportion for c in generator.sub_terrains.values()], dtype=float)
	shares = np.cumsum(shares / shares.sum())
	return [int(np.min(np.where(i / generator.num_cols + 0.001 < shares)[0]))
		for i in range(generator.num_cols)]


def course_layout(
	cfg: 'MeshCourseTerrainCfg',
) -> list[tuple[str, float, float]]:
	"""코스 한 가닥의 구간 (이름, 시작, 끝) — 가운데서 잰 거리 m. 마지막 구간은 끝까지."""
	end = min(cfg.size) / 2 - cfg.border_width
	lengths = {'flat': cfg.flat_length, 'rough': cfg.rough_length,
		'stairs': cfg.steps * cfg.step_width}
	layout = []
	d = cfg.platform_width / 2
	for i, name in enumerate(cfg.sections):
		last = i == len(cfg.sections) - 1
		stop = end if last else d + lengths[name]
		layout.append((name, d, stop))
		d = stop
	return layout


def course_terrain(
	difficulty: float, cfg: 'MeshCourseTerrainCfg',
) -> tuple[list[trimesh.Trimesh], np.ndarray]:
	"""십자 코스 — 네 가닥마다 ``sections`` 순서로 평지·험지·계단을 잇는다.

	사용자 2026-11-03: 평지 → 험지 → 평지 → 계단 → 평지로 놓아 계단을 오른 뒤의 평지까지
	배우게. 폭 ``track_width``, 트랙 밖은 바닥 높이(0)라 옆으로 흐르면 떨어진다.
	"""
	lo, hi = cfg.step_height_range
	top_h = lo + difficulty * (hi - lo)
	rough_h = cfg.rough_height_range[0] + difficulty * (
		cfg.rough_height_range[1] - cfg.rough_height_range[0])
	center = (0.5 * cfg.size[0], 0.5 * cfg.size[1])
	floor = -0.5
	w = cfg.track_width
	meshes: list[trimesh.Trimesh] = []

	def box(cx: float, cy: float, lx: float, ly: float, top: float) -> None:
		h = top - floor
		meshes.append(trimesh.creation.box(
			(lx, ly, h),
			trimesh.transformations.translation_matrix(
				(cx, cy, floor + h / 2))))

	def piece(dx: int, dy: int, d: float, length: float, side: float,
			width: float, top: float) -> None:
		"""가닥 방향 d~d+length, 옆 side(가운데 기준) 칸 하나."""
		along = d + length / 2
		cx = center[0] + dx * along - dy * side
		cy = center[1] + dy * along + dx * side
		box(cx, cy, length if dx else width, length if dy else width, top)

	box(center[0], center[1], cfg.size[0], cfg.size[1], 0.0)
	box(center[0], center[1], cfg.platform_width, cfg.platform_width, 0.0)
	cell = cfg.rough_cell
	n_side = int(round(w / cell))
	for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
		z = 0.0
		for name, start, stop in course_layout(cfg):
			if name == 'flat':
				piece(dx, dy, start, stop - start, 0.0, w, z)
			elif name == 'rough':
				n_along = int(round((stop - start) / cell))
				for i in range(n_along):
					for j in range(n_side):
						piece(dx, dy, start + i * cell, cell,
							(j + 0.5) * cell - w / 2, cell,
							z + float(np.random.uniform(0.0, rough_h)))
			else:
				for i in range(cfg.steps):
					z += float(np.random.uniform(lo, max(top_h, lo + 1e-3)))
					piece(dx, dy, start + i * cfg.step_width,
						cfg.step_width, 0.0, w, z)
	origin = np.array([center[0], center[1], 0.0])
	return meshes, origin


@configclass
class MeshCourseTerrainCfg(SubTerrainBaseCfg):
	"""십자 코스 설정."""

	function = course_terrain
	border_width: float = 0.0
	step_height_range: tuple[float, float] = MISSING
	step_width: float = MISSING
	rough_height_range: tuple[float, float] = (0.01, 0.07)
	sections: tuple[str, ...] = ('flat', 'rough', 'flat', 'stairs', 'flat')
	platform_width: float = 0.7
	track_width: float = 1.0
	flat_length: float = 0.5
	rough_length: float = 0.7
	rough_cell: float = 0.1
	steps: int = 3
	stop_margin: float = 0.35
	"""가닥 끝에서 이만큼 앞이면 명령을 0으로 — 도착 후 정지를 배운다."""
