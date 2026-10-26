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
