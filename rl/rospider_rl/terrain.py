"""지형 교육과정 — 다리 길이에 맞춰 줄인 Isaac Lab 험지.

Isaac Lab 기본(``ROUGH_TERRAINS_CFG``)은 ANYmal(다리 ~0.5 m) 기준: 계단 0.05~0.23 m.
ROSpider 다리는 0.237 m(``robot.LEG_LENGTH``)라 비율로 줄인다. 근거(리서치-RL보행문헌 7절):
Rudin 2022 블라인드 최대 ≈0.45 L, Qu 2024 SpiderPi(같은 회사 육족, 비전) 18 cm ≈ 0.9 L,
Siekmann 블라인드 2족 0.2 L. 블라인드 1차 목표는 0.5~0.7 L → 계단 상한 0.14 m.
공식 보행이 이미 되는 단 40~50 mm(실험-0010)는 교육과정 아래쪽에 들어간다.

행(level)이 난이도다: 10단계, 열 20개(지형 종류). 교육과정(``terrain_levels_vel``)이
명령 거리의 절반 이상 걸으면 올리고, 덜 걸으면 내린다.
"""
from dataclasses import replace
from typing import Final

import isaaclab.terrains as terrain_gen
from isaaclab.terrains import TerrainGeneratorCfg

from .robot import LEG_LENGTH
from .terrain_mixed import (
	MeshCourseTerrainCfg, MeshMixedStairsTerrainCfg,
	MeshStairTrackTerrainCfg)

L: Final[float] = LEG_LENGTH
COURSE_SHARE: Final[float] = 0.5
COURSE_ORDERS: Final[dict] = {
	'rough_first': ('flat', 'rough', 'flat', 'stairs', 'flat'),
	'stairs_first': ('flat', 'stairs', 'flat', 'rough', 'flat'),
}
STEP_MIN: Final[float] = 0.1 * L  # 0.024 m — 공식 보행이 되는 높이
STEP_MAX: Final[float] = 0.6 * L  # 0.142 m — 블라인드 장기 상한
# 1차 목표(2026-10-24 결정): 5~6 cm 단을 안정적으로 — 몸 높이(robot.STAND_HEIGHT 7.7 cm) 아래,
# 공식 보행 한계(4~5 cm, 실험-0010) 바로 위. 교육과정 상한을 0.3 L로 낮춰 10단계가 2.4~7.1 cm를 촘촘히 덮는다
STEP_TARGET: Final[float] = 0.06
STEP_CAP: Final[float] = 0.3 * L  # 0.071 m
# 2차 목표(ADR-0016): 보도 턱·현관 단차 10 cm → 건물 계단 15~18 cm. 기구 한계(URDF 정운동학)는 발끝이
# 몸 위 0.19 m, 몸 높이 0.187 m까지라 둘 다 작업 공간 안이다
STEP_CAP_10: Final[float] = 0.45 * L  # 0.107 m
STEP_CAP_16: Final[float] = 0.7 * L  # 0.166 m
# 3단계(2026-10-26): 건물 계단 18 cm까지 — 상한 0.8 L, 기구 한계(발끝 +19 cm) 바로 아래
STEP_CAP_19: Final[float] = 0.8 * L  # 0.190 m
STEP_WIDTH: Final[float] = 0.25  # m, 디딤판 — 몸 길이 0.22 m에 맞춤
# 계단 가운데 받침: 2.0 m면 0.2 m/s 로봇이 첫 단까지 1 m를 걸어야 해 에피소드 대부분이 평지였다
# (리서치-RL보상설계 §0) → 0.7 m (로봇이 받침에 서면 앞발이 첫 단 앞)
PLATFORM: Final[float] = 0.7


def rough_terrains(
	stairs_weight: float = 1.0, step_max: float = STEP_MAX,
	plane_share: float = 0.0,
) -> TerrainGeneratorCfg:
	"""험지 교육과정. ``stairs_weight``로 단·계단 비중을, ``step_max``로 단 높이 상한을,
	``plane_share``로 완전 평지 비중을 정한다 (sim2sim: 평지를 안 본 정책은 Gazebo 평지에서 떨었다)."""
	flat_share = 0.2 / stairs_weight
	stairs_share = 0.2 * stairs_weight
	plane = {'plane': terrain_gen.MeshPlaneTerrainCfg(proportion=plane_share)} \
		if plane_share > 0 else {}
	return TerrainGeneratorCfg(
		size=(8.0, 8.0),
		border_width=20.0,
		num_rows=10,
		num_cols=20,
		horizontal_scale=0.05,  # 발끝 구 지름(2 cm)보다 촘촘하게
		vertical_scale=0.005,
		slope_threshold=0.75,
		use_cache=False,
		sub_terrains={
			**plane,
			'pyramid_stairs': terrain_gen.MeshPyramidStairsTerrainCfg(
				proportion=stairs_share,
				step_height_range=(STEP_MIN, step_max),
				step_width=STEP_WIDTH,
				platform_width=PLATFORM,
				border_width=1.0,
				holes=False,
			),
			'pyramid_stairs_inv':
			terrain_gen.MeshInvertedPyramidStairsTerrainCfg(
				proportion=stairs_share,
				step_height_range=(STEP_MIN, step_max),
				step_width=STEP_WIDTH,
				platform_width=PLATFORM,
				border_width=1.0,
				holes=False,
			),
			'boxes': terrain_gen.MeshRandomGridTerrainCfg(
				proportion=0.2,
				grid_width=0.3,
				grid_height_range=(STEP_MIN, min(0.4 * L, step_max)),
				platform_width=1.0,
			),
			'random_rough': terrain_gen.HfRandomUniformTerrainCfg(
				proportion=flat_share,
				noise_range=(0.01, 0.2 * L),
				noise_step=0.01,
				border_width=0.25,
			),
			'hf_pyramid_slope': terrain_gen.HfPyramidSlopedTerrainCfg(
				proportion=0.1, slope_range=(0.0, 0.45),
				platform_width=1.5, border_width=0.25,
			),
			'hf_pyramid_slope_inv':
			terrain_gen.HfInvertedPyramidSlopedTerrainCfg(
				proportion=0.1, slope_range=(0.0, 0.45),
				platform_width=1.5, border_width=0.25,
			),
		},
	)


ROSPIDER_ROUGH_CFG = rough_terrains()
ROSPIDER_STAIRS_CFG = rough_terrains(stairs_weight=1.8)
# 1차 목표용: 단 상한 7.1 cm, 단 비중 확대
ROSPIDER_STEP_CFG = rough_terrains(stairs_weight=1.8, step_max=STEP_CAP)
ROSPIDER_STAIRS10_CFG = rough_terrains(stairs_weight=1.8, step_max=STEP_CAP_10)


def robust_terrains(step_max: float = STEP_CAP) -> TerrainGeneratorCfg:
	"""한 계단 모양에 과적합하지 않게: 단 너비 0.20·0.25·0.32 m 계단(오르막·내리막),
	한 개짜리 단(상자), 울퉁불퉁, 경사, 평지. 높이는 STEP_MIN~step_max 교육과정
	(2026-10-25 사용자 요구, 실험-0028 r35)."""
	cfg = rough_terrains(stairs_weight=1.8, step_max=step_max, plane_share=0.1)
	stairs = cfg.sub_terrains['pyramid_stairs']
	stairs_inv = cfg.sub_terrains['pyramid_stairs_inv']
	extra = {}
	for width in (0.20, 0.32):
		tag = f'{int(width * 100)}'
		extra[f'pyramid_stairs_w{tag}'] = replace(
			stairs, step_width=width, proportion=stairs.proportion * 0.5)
		extra[f'pyramid_stairs_inv_w{tag}'] = replace(
			stairs_inv, step_width=width,
			proportion=stairs_inv.proportion * 0.5)
	# 한 개짜리 단: 바닥 곳곳의 넓은 상자 (문턱·보도 턱 꼴)
	extra['single_steps'] = terrain_gen.MeshRepeatedBoxesTerrainCfg(
		proportion=0.2, platform_width=1.0,
		object_params_start=terrain_gen.MeshRepeatedBoxesTerrainCfg.ObjectCfg(
			num_objects=4, height=STEP_MIN, size=(0.6, 1.2)),
		object_params_end=terrain_gen.MeshRepeatedBoxesTerrainCfg.ObjectCfg(
			num_objects=8, height=step_max, size=(0.4, 1.5)),
		max_height_noise=0.01)
	cfg.sub_terrains = {**cfg.sub_terrains, **extra}
	return cfg


ROSPIDER_STEP_ROBUST_CFG = robust_terrains()
ROSPIDER_STAIRS10_ROBUST_CFG = robust_terrains(step_max=STEP_CAP_10)
ROSPIDER_STAIRS16_ROBUST_CFG = robust_terrains(step_max=STEP_CAP_16)


def mixed_terrains(step_max: float = STEP_CAP_19) -> TerrainGeneratorCfg:
	"""Robust + 단마다 높이가 다른 계단(참 포함, 오르막·내리막, 너비 0.25·0.30 m).
	사람 계단은 균일하지 않고 집마다 다르다 (2026-10-26, 실험-0028 r46)."""
	cfg = robust_terrains(step_max=step_max)
	extra = {}
	for width in (0.25, 0.30):
		tag = f'{int(width * 100)}'
		for inverted in (False, True):
			name = f'mixed_stairs{"_inv" if inverted else ""}_w{tag}'
			extra[name] = MeshMixedStairsTerrainCfg(
				proportion=0.15, step_height_range=(STEP_MIN, step_max),
				step_width=width, platform_width=PLATFORM, border_width=1.0,
				inverted=inverted)
	cfg.sub_terrains = {**cfg.sub_terrains, **extra}
	return cfg


ROSPIDER_STAIRS19_MIXED_CFG = mixed_terrains()


def track_terrains(step_max: float = STEP_CAP_19) -> TerrainGeneratorCfg:
	"""Mixed + 직선 계단 트랙(양옆 뚫림, 평지 → 계단 → 평지 → 계단) + 참 있는 피라미드.
	사용자 2026-10-27: 평지에서 직선으로 가고, 중간 평지에서 다시 출발하는 것을 배우게."""
	cfg = mixed_terrains(step_max=step_max)
	extra = {}
	for width in (0.25, 0.30):
		tag = f'{int(width * 100)}'
		extra[f'stair_track_w{tag}'] = MeshStairTrackTerrainCfg(
			proportion=0.4, step_height_range=(STEP_MIN, step_max),
			step_width=width, platform_width=PLATFORM, border_width=0.5,
			track_width=1.0, flat_length=0.7, steps_per_flight=3)
		extra[f'mixed_stairs_land3_w{tag}'] = MeshMixedStairsTerrainCfg(
			proportion=0.15, step_height_range=(STEP_MIN, step_max),
			step_width=width, platform_width=PLATFORM, border_width=1.0,
			inverted=True, landing_every=3)
	cfg.sub_terrains = {**cfg.sub_terrains, **extra}
	return cfg


ROSPIDER_STAIRS19_TRACK_CFG = track_terrains()


def course_terrains(step_max: float = STEP_CAP_19) -> TerrainGeneratorCfg:
	"""Mixed + 평지·험지·계단을 이은 코스 (사용자 2026-11-03). 계단 뒤 험지도 넣어 순서를
	외우지 못하게 한다. 학습 열의 절반쯤이 코스다 (``COURSE_SHARE``)."""
	cfg = mixed_terrains(step_max=step_max)
	others = sum(c.proportion for c in cfg.sub_terrains.values())
	share = others * COURSE_SHARE / (1.0 - COURSE_SHARE) / 4
	extra = {}
	for width in (0.25, 0.30):
		tag = f'{int(width * 100)}'
		for order, sections in COURSE_ORDERS.items():
			extra[f'course_{order}_w{tag}'] = MeshCourseTerrainCfg(
				proportion=share, step_height_range=(STEP_MIN, step_max),
				step_width=width, platform_width=PLATFORM, border_width=0.25,
				sections=sections)
	cfg.sub_terrains = {**extra, **cfg.sub_terrains}
	return cfg


ROSPIDER_COURSE_CFG = course_terrains()
# sim2sim용: 평지 15 % (실험-0028 r21 Gazebo 전이 실패)
ROSPIDER_STEP_TRANSFER_CFG = rough_terrains(
	stairs_weight=1.8, step_max=STEP_CAP, plane_share=0.15)
ROSPIDER_STAIRS16_CFG = rough_terrains(stairs_weight=1.8, step_max=STEP_CAP_16)
