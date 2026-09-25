#!/usr/bin/env python3
"""험지 시험장에 넣을 줄(계단 오르내리기·울퉁불퉁한 바닥)의 SDF를 만든다.

    python3 terrain_lanes.py > /tmp/lanes.sdf   # rospider_terrain.sdf 끝에 붙인다
    python3 terrain_lanes.py --selftest

- 계단 오르내리기: 앞면 x 0.5에서 STAIR_STEPS단 올라 평지(LANDING)를 지나 같은 수만큼
  내려온다. 디딤 TREAD. 가정집 계단(단 15~18 cm)은 이 로봇에 너무 높다 — 로봇 크기에
  맞춘 작은 계단이다
- 울퉁불퉁한 바닥: TILE 칸마다 0~최대 높이 무작위 (seed 고정). 칸 높이 차가 곧 발이
  디딜 턱이다. 돌·보도블록이 깔린 바닥을 흉내 낸 것 (실측 아님)

모든 면 마찰 0.8 (기존 줄과 같은 추정값).
"""
import random
import sys
from typing import Final

FRONT_X: Final[float] = 0.5
WIDTH: Final[float] = 0.7  # 줄 폭 (y)
TREAD: Final[float] = 0.25
STAIR_STEPS: Final[int] = 3
LANDING: Final[float] = 0.6
TILE: Final[float] = 0.1
ROUGH_LENGTH: Final[float] = 1.6
SEED: Final[int] = 7
COLOR: Final[str] = '0.55 0.5 0.45 1'
# (이름, 줄 y, 한 단 높이) / (이름, 줄 y, 칸 최대 높이)
STAIRS: Final = (
	('updown_30mm', -5.0, 0.03), ('updown_40mm', -5.8, 0.04),
	('updown_50mm', -6.6, 0.05)
)
ROUGH: Final = (
	('rough_20mm', 5.0, 0.02), ('rough_35mm', 5.8, 0.035),
	('rough_50mm', 6.6, 0.05)
)


def box(name: str, center: tuple[float, float, float],
		size: tuple[float, float, float]) -> str:
	"""정적 상자 모델 하나."""
	x, y, z = center
	sx, sy, sz = size
	geometry = (
		f'<geometry><box><size>{sx:g} {sy:g} {sz:g}</size></box>'
		'</geometry>'
	)
	return (
		f'    <model name="{name}">\n'
		f'      <static>true</static>\n'
		f'      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>\n'
		f'      <link name="link">\n'
		f'        <collision name="c">{geometry}\n'
		f'          <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode>'
		f'</friction></surface>\n'
		f'        </collision>\n'
		f'        <visual name="v">{geometry}\n'
		f'          <material><ambient>{COLOR}</ambient><diffuse>{COLOR}'
		f'</diffuse></material>\n'
		f'        </visual>\n'
		f'      </link>\n'
		f'    </model>\n'
	)


def stair_boxes(y: float, rise: float) -> list[tuple[tuple, tuple]]:
	"""(중심, 크기) 목록. 단마다 아래부터 쌓은 상자 하나."""
	boxes = []
	top = STAIR_STEPS * TREAD + LANDING  # 가장 높은 곳 끝 (앞면 기준)
	for level in range(1, STAIR_STEPS + 1):
		# level단 높이인 구간: 오르막 level번째 단 앞면부터 내리막 같은 단 끝까지
		start = FRONT_X + (level - 1) * TREAD
		end = FRONT_X + top + (STAIR_STEPS - level + 1) * TREAD
		length = end - start
		boxes.append((
			(start + length / 2, y, level * rise - rise / 2),
			(length, WIDTH, rise),
		))
	return boxes


def stair_end() -> float:
	"""계단 줄 내리막이 끝나는 x."""
	return FRONT_X + 2 * STAIR_STEPS * TREAD + LANDING


def rough_heights(peak: float, seed: int = SEED) -> list[list[float]]:
	"""[x칸][y칸] 높이 (m). 1 mm 단위."""
	rng = random.Random(seed)
	columns = round(ROUGH_LENGTH / TILE)
	rows = round(WIDTH / TILE)
	return [
		[round(rng.uniform(0.0, peak), 3) for _ in range(rows)]
		for _ in range(columns)
	]


def lanes_sdf() -> str:
	"""붙일 모델 전부."""
	parts = []
	for name, y, rise in STAIRS:
		for index, (center, size) in enumerate(stair_boxes(y, rise), start=1):
			parts.append(box(f'{name}_{index}', center, size))
	for name, y, peak in ROUGH:
		heights = rough_heights(peak)
		rows = len(heights[0])
		for i, column in enumerate(heights):
			for j, height in enumerate(column):
				if height < 0.001:
					continue
				x = FRONT_X + (i + 0.5) * TILE
				ty = y - WIDTH / 2 + (j + 0.5) * TILE
				parts.append(
					box(f'{name}_{i}_{j}', (x, ty, height / 2),
						(TILE, TILE, height))
				)
		assert rows == round(WIDTH / TILE)
	return ''.join(parts)


def selftest() -> None:
	"""계단 높이가 오르고 내리는지, 바닥 칸이 고정인지 본다."""

	def height_at(x: float, rise: float) -> float:
		top = 0.0
		for (cx, _, cz), (sx, _, sz) in stair_boxes(0.0, rise):
			if cx - sx / 2 <= x < cx + sx / 2:
				top = max(top, cz + sz / 2)
		return top

	rise = 0.03
	assert height_at(FRONT_X - 0.01, rise) == 0.0
	assert abs(height_at(FRONT_X + 0.01, rise) - 0.03) < 1e-9
	middle = FRONT_X + STAIR_STEPS * TREAD + LANDING / 2
	assert abs(height_at(middle, rise) - 0.09) < 1e-9
	assert abs(height_at(stair_end() - 0.01, rise) - 0.03) < 1e-9
	assert height_at(stair_end() + 0.01, rise) == 0.0
	assert rough_heights(0.02) == rough_heights(0.02)
	assert max(max(c) for c in rough_heights(0.02)) <= 0.02
	print('selftest OK')


if __name__ == '__main__':
	if sys.argv[1:] == ['--selftest']:
		selftest()
	else:
		print(lanes_sdf(), end='')
