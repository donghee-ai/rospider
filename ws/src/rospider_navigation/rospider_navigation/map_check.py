#!/usr/bin/env python3
"""저장한 지도(pgm+yaml)를 월드 참값(정적 상자)과 비교한다.

지도 원점은 SLAM을 시작한 로봇 자리다. 로봇이 월드 원점(yaw 0)에서 지도를
시작했다고 본다 (실험-0011의 지도는 모두 그렇다).

    python3 map_check.py maps/room.yaml worlds/rospider_room.sdf
    python3 map_check.py --selftest

출력: 점유 칸이 참값 표면에서 떨어진 거리 분포, 10 cm 밖(유령) 비율,
상자마다 방 안쪽을 향한 면을 지도가 덮는 비율.
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Final

import numpy as np
import yaml

TOLERANCE: Final[float] = 0.10  # m, 이 밖의 점유 칸은 유령으로 센다
FACE_STEP: Final[float] = 0.02  # m, 덮음을 볼 때 면을 뽑는 간격
BINS: Final = (0.0, 0.05, 0.1, 0.2, 0.3, 0.5, 1.0, 99.0)
MIN_HEIGHT: Final[float] = 0.2  # m, 이보다 낮은 상자는 라이다가 못 본다

Box = tuple[str, float, float, float, float]  # 이름, 중심 x, y, 크기 x, y


def world_boxes(sdf_path: str) -> list[Box]:
	"""정적 모델 중 라이다 높이까지 서 있는 상자 (회전 없는 것만)."""
	boxes = []
	for model in ET.parse(sdf_path).getroot().iter('model'):
		if model.findtext('static', '').strip() != 'true':
			continue
		pose = [float(v) for v in model.findtext('pose', '0 0 0').split()]
		size = model.find('.//collision/geometry/box/size')
		if size is None:
			continue
		sx, sy, sz = (float(v) for v in size.text.split())
		if sz < MIN_HEIGHT:
			continue
		boxes.append((model.get('name'), pose[0], pose[1], sx, sy))
	return boxes


def distance(boxes: list[Box], x: np.ndarray, y: np.ndarray) -> np.ndarray:
	"""점들에서 가장 가까운 상자 표면까지 [m]."""
	d = np.full(x.shape, np.inf)
	for _, cx, cy, sx, sy in boxes:
		dx = np.maximum(abs(x - cx) - sx / 2, 0.0)
		dy = np.maximum(abs(y - cy) - sy / 2, 0.0)
		d = np.minimum(d, np.hypot(dx, dy))
	return d


def occupied(map_yaml: str) -> tuple[np.ndarray, np.ndarray]:
	"""지도에서 점유 칸 중심의 (x, y) [m]."""
	meta = yaml.safe_load(Path(map_yaml).read_text())
	raw = (Path(map_yaml).parent / meta['image']).read_bytes()
	fields = raw.split(maxsplit=4)  # P5 w h maxval data (map_saver는 주석 없음)
	width, height = int(fields[1]), int(fields[2])
	image = np.frombuffer(raw[-width * height:], np.uint8)
	image = image.reshape(height, width)[::-1]  # pgm은 위 줄이 먼저
	iy, ix = np.nonzero(image < 50)  # map_saver: 점유 0, 빈 254, 모름 205
	res = meta['resolution']
	ox, oy = meta['origin'][:2]
	return ox + (ix + 0.5) * res, oy + (iy + 0.5) * res


def face_cover(box: Box, x: np.ndarray, y: np.ndarray) -> float:
	"""상자에서 원점 쪽을 향한 긴 면을 지도 점유 칸이 덮는 비율."""
	_, cx, cy, sx, sy = box
	if sx < sy:
		ys = np.arange(cy - sy / 2, cy + sy / 2, FACE_STEP)
		xs = np.full_like(ys, cx - math.copysign(sx / 2, cx))
	else:
		xs = np.arange(cx - sx / 2, cx + sx / 2, FACE_STEP)
		ys = np.full_like(xs, cy - math.copysign(sy / 2, cy))
	near = [np.any(np.hypot(x - a, y - b) < TOLERANCE) for a, b in zip(xs, ys)]
	return float(np.mean(near))


def report(map_yaml: str, sdf_path: str) -> None:
	"""분포·유령 비율·면 덮음을 출력한다."""
	boxes = world_boxes(sdf_path)
	x, y = occupied(map_yaml)
	d = distance(boxes, x, y)
	counts = np.histogram(d, bins=BINS)[0]
	labels = [f'{a * 100:.0f}~{b * 100:.0f}' for a, b in zip(BINS, BINS[1:])]
	labels[-1] = f'{BINS[-2] * 100:.0f}+'
	print(
		f'점유 칸 {len(d)}, 참값 {TOLERANCE * 100:.0f} cm 밖 '
		f'{np.mean(d > TOLERANCE) * 100:.1f}%, 최대 {d.max():.2f} m'
	)
	pairs = zip(labels, counts)
	print('거리 [cm]: ' + ', '.join(f'{lab} {n}' for lab, n in pairs))
	covers = (f'{b[0]} {face_cover(b, x, y) * 100:.0f}%' for b in boxes)
	print('면 덮음: ' + ', '.join(covers))


def selftest() -> None:
	"""거리·덮음 계산."""
	box = ('wall', 1.0, 0.0, 0.1, 2.0)
	x = np.array([0.95, 0.5, 1.0])
	y = np.array([0.0, 0.0, 3.0])
	d = distance([box], x, y)
	assert abs(d[0]) < 1e-9 and abs(d[1] - 0.45) < 1e-9
	assert abs(d[2] - 2.0) < 1e-9
	xs = np.full(100, 0.95)
	ys = np.linspace(-1.0, 1.0, 100)
	assert face_cover(box, xs, ys) > 0.99
	assert face_cover(box, xs[:50], ys[:50]) < 0.6
	print('selftest OK')


def main() -> int:
	"""진입점."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	if len(sys.argv) != 3:
		print(__doc__)
		return 2
	report(sys.argv[1], sys.argv[2])
	return 0


if __name__ == '__main__':
	sys.exit(main())
