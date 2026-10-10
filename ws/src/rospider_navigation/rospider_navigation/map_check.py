#!/usr/bin/env python3
"""저장한 지도(pgm+yaml)를 월드 참값(정적 상자)과 비교한다.

지도 원점은 SLAM을 시작한 로봇 자리다. 로봇이 월드 원점(yaw 0)에서 지도를
시작했다고 본다 (실험-0011의 지도는 모두 그렇다).

    ros2 run rospider_navigation map_check maps/room.yaml \
        worlds/rospider_room.sdf
    ros2 run rospider_navigation map_check --selftest

출력: 점유 칸이 참값 표면에서 떨어진 거리 분포, 10 cm 밖(유령) 비율,
상자마다 방 안쪽을 향한 면을 지도가 덮는 비율.

정밀도·재현율 (회전된 벽·여러 링크 월드, 공개 지도와 비교):

    map_check 우리.yaml --world worlds/rospider_tb3_house.sdf [--start x y yaw]
    map_check 우리.yaml --reference aws_map.yaml [--start x y yaw]

정답 지도 쓰기 (SLAM과 떼어 Nav2·AMCL만 볼 때. 틀은 `--start` 원점 = SLAM 지도와 같다):

    map_check 정답.yaml --world worlds/rospider_tb3_house.sdf \\
        --start x y yaw --write

정답은 월드 충돌 상자·원기둥을 라이다 높이(SLICE_Z)에서 자른 외곽선, 또는 공개
지도의 점유 칸이다. `--start`는 SLAM을 시작한 로봇의 월드 자세 (지도 원점).
정밀도 = 우리 점유 칸 중 정답 10 cm 안 비율, 재현율 = 정답 중 우리 칸 10 cm 안 비율.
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
# 라이다 높이 (월드 z). 서 있을 때 base_footprint −0.05 + lidar_frame 0.151 (TF점검)
SLICE_Z: Final[float] = 0.10
# 정답에서 뺄 모델 — 시험 때만 길 위로 옮기는 장애물 (평소 집 밖에 둔다)
SKIP_MODELS: Final[tuple[str, ...]] = ('obstacle_box',)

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
	# P5 w h maxval data. 다른 도구가 만든 지도(AWS 공개 지도)는 '#' 주석 줄이 있다
	header = [
		line for line in raw[:200].split(b'\n') if not line.startswith(b'#')
	]
	fields = b' '.join(header).split()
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


def _rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def _pose(element: ET.Element) -> np.ndarray:
	values = [float(v) for v in (element.findtext('pose') or '0 0 0 0 0 0')
		.split()]
	values += [0.0] * (6 - len(values))
	matrix = np.eye(4)
	matrix[:3, :3] = _rotation(*values[3:])
	matrix[:3, 3] = values[:3]
	return matrix


def outline_points(sdf_path: str) -> np.ndarray:
	"""정적 모델 충돌 상자·원기둥 중 라이다 높이를 지나는 것의 외곽선 점 (N×2).

	요만 돈 도형만 정확하다 (우리 월드는 요뿐이다).
	"""
	points = []
	for model in ET.parse(sdf_path).getroot().iter('model'):
		if model.findtext('static', '').strip() not in ('true', '1'):
			continue
		if model.get('name') in SKIP_MODELS:
			continue
		model_frame = _pose(model)
		for link in model.iter('link'):
			link_frame = model_frame @ _pose(link)
			for collision in link.iter('collision'):
				frame = link_frame @ _pose(collision)
				shape = collision.find('geometry')[0]
				if shape.tag == 'box':
					size = shape.findtext('size').split()
					sx, sy, sz = (float(v) for v in size)
					corners = [(-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1)]
					local = []
					for (ax, ay), (bx, by) in zip(corners, corners[1:]):
						steps = max(2, int(math.hypot(
							(bx - ax) * sx / 2, (by - ay) * sy / 2
						) / FACE_STEP))
						for s in np.linspace(0, 1, steps, endpoint=False):
							local.append((
								(ax + (bx - ax) * s) * sx / 2,
								(ay + (by - ay) * s) * sy / 2
							))
				elif shape.tag == 'cylinder':
					radius = float(shape.findtext('radius'))
					sz = float(shape.findtext('length'))
					angles = np.linspace(0, 2 * math.pi, max(
						8, int(2 * math.pi * radius / FACE_STEP)
					), endpoint=False)
					local = [(radius * math.cos(a), radius * math.sin(a))
						for a in angles]
				else:
					continue
				z = frame[2, 3]
				if not z - sz / 2 <= SLICE_Z <= z + sz / 2:
					continue
				for lx, ly in local:
					world = frame @ np.array([lx, ly, 0.0, 1.0])
					points.append(world[:2])
	return np.array(points).reshape(-1, 2)


def to_world(
	x: np.ndarray, y: np.ndarray, start: tuple[float, float, float]
) -> np.ndarray:
	"""지도 틀(시작 자세 원점) 점 → 월드 틀 (N×2)."""
	sx, sy, yaw = start
	c, s = math.cos(yaw), math.sin(yaw)
	return np.stack([sx + c * x - s * y, sy + s * x + c * y], axis=1)


def precision_recall(
	ours: np.ndarray, reference: np.ndarray
) -> tuple[float, float]:
	"""(정밀도, 재현율) — 서로 TOLERANCE 안에 있는 점 비율."""
	from scipy.spatial import cKDTree
	if len(ours) == 0 or len(reference) == 0:
		return 0.0, 0.0
	near_ref = cKDTree(reference).query(ours)[0] <= TOLERANCE
	near_ours = cKDTree(ours).query(reference)[0] <= TOLERANCE
	return float(near_ref.mean()), float(near_ours.mean())


def align(
	map_yaml: str, reference: np.ndarray, start: tuple[float, float, float],
	rounds: int = 30
) -> tuple[float, float, float]:
	"""시작 자세를 ICP로 다듬는다 — 지도 전체를 굳게 옮기고 돌린 만큼은 흠이 아니다.

	SLAM 지도 원점은 로봇이 일어선 뒤의 자세라 스폰 자세와 몇 도 다르다.
	"""
	from scipy.spatial import cKDTree
	tree = cKDTree(reference)
	local = np.stack(occupied(map_yaml), axis=1)
	sx, sy, yaw = start
	for gate in np.linspace(0.5, TOLERANCE, rounds):
		ours = to_world(local[:, 0], local[:, 1], (sx, sy, yaw))
		dist, index = tree.query(ours)
		near = dist < gate
		if near.sum() < 3:
			break
		a, b = ours[near], reference[index[near]]
		ma, mb = a.mean(axis=0), b.mean(axis=0)
		h = (a - ma).T @ (b - mb)
		turn = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
		c, s = math.cos(turn), math.sin(turn)
		rot = np.array([[c, -s], [s, c]])
		sx, sy = rot @ (np.array([sx, sy]) - ma) + mb
		yaw += turn
	return float(sx), float(sy), float(yaw)


def score(
	map_yaml: str, reference: np.ndarray, start: tuple[float, float, float]
) -> tuple[float, float]:
	"""우리 지도 대 정답 점 — 출력하고 (정밀도, 재현율)을 돌려준다."""
	ours = to_world(*occupied(map_yaml), start)
	precision, recall = precision_recall(ours, reference)
	print(
		f'우리 점유 칸 {len(ours)}, 정답 점 {len(reference)}: '
		f'정밀도 {precision * 100:.1f}%, 재현율 {recall * 100:.1f}% '
		f'({TOLERANCE * 100:.0f} cm 안)'
	)
	return precision, recall


def write_map(
	map_yaml: str, reference: np.ndarray, start: tuple[float, float, float],
	resolution: float = 0.05
) -> None:
	"""정답 점을 시작 자세 틀 점유 격자(pgm+yaml)로 쓴다. 나머지는 빈 칸."""
	sx, sy, yaw = start
	c, s = math.cos(yaw), math.sin(yaw)
	dx, dy = reference[:, 0] - sx, reference[:, 1] - sy
	x, y = c * dx + s * dy, -s * dx + c * dy
	ox, oy = x.min() - 1.0, y.min() - 1.0
	ix = ((x - ox) / resolution).astype(int)
	iy = ((y - oy) / resolution).astype(int)
	image = np.full((iy.max() + 21, ix.max() + 21), 254, np.uint8)
	image[iy, ix] = 0
	path = Path(map_yaml)
	height, width = image.shape
	path.with_suffix('.pgm').write_bytes(
		f'P5\n{width} {height}\n255\n'.encode() + image[::-1].tobytes()
	)
	path.write_text(yaml.safe_dump({
		'image': path.with_suffix('.pgm').name, 'mode': 'trinary',
		'resolution': resolution, 'origin': [float(ox), float(oy), 0.0],
		'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
	}))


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
	# 외곽선: 요 90° 돈 1×0.2 상자 → x 폭 0.2, y 폭 1
	import tempfile
	with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
		f.write(
			'<sdf><world><model name="w"><static>true</static>'
			'<pose>2 0 0 0 0 1.5708</pose><link name="l"><collision name="c">'
			'<pose>0 0 0.5 0 0 0</pose><geometry><box><size>1 0.2 1</size>'
			'</box></geometry></collision></link></model></world></sdf>'
		)
	points = outline_points(f.name)
	assert np.allclose(points[:, 0].min(), 1.9, atol=1e-3)
	assert np.allclose(points[:, 1].max(), 0.5, atol=1e-3)
	assert precision_recall(points, points) == (1.0, 1.0)
	moved = to_world(np.array([1.0]), np.array([0.0]), (1.0, 2.0, math.pi / 2))
	assert np.allclose(moved, [[1.0, 3.0]])
	map_yaml = Path(tempfile.mkdtemp()) / 'ref.yaml'
	write_map(str(map_yaml), points, (1.0, 2.0, 0.3))
	back = to_world(*occupied(str(map_yaml)), (1.0, 2.0, 0.3))
	assert precision_recall(back, points) == (1.0, 1.0)
	# 5° 틀린 시작 자세를 정렬이 되찾는다
	fixed = align(str(map_yaml), points, (1.03, 1.98, 0.3 + math.radians(5)))
	assert abs(fixed[2] - 0.3) < math.radians(0.5), fixed
	print('selftest OK')


def main() -> int:
	"""진입점."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	if len(sys.argv) == 3 and not sys.argv[2].startswith('--'):
		report(sys.argv[1], sys.argv[2])
		return 0
	import argparse
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('map_yaml')
	parser.add_argument('--world', help='정답: 월드 SDF 외곽선')
	parser.add_argument('--reference', help='정답: 공개 지도 yaml (점유 칸)')
	parser.add_argument(
		'--start', type=float, nargs=3, default=(0.0, 0.0, 0.0),
		metavar=('X', 'Y', 'YAW'), help='SLAM을 시작한 로봇 월드 자세'
	)
	parser.add_argument(
		'--align', action='store_true',
		help='--start를 ICP로 다듬은 뒤 잰다 (지도 전체의 굳은 어긋남은 빼고)'
	)
	parser.add_argument(
		'--write', action='store_true',
		help='비교 대신 정답을 map_yaml로 쓴다 (--world와 함께)'
	)
	args = parser.parse_args()
	if bool(args.world) == bool(args.reference):
		parser.error('--world와 --reference 중 하나만')
	if args.world:
		reference = outline_points(args.world)
	else:
		reference = np.stack(occupied(args.reference), axis=1)
	if args.write:
		write_map(args.map_yaml, reference, tuple(args.start))
		print(f'정답 지도 {args.map_yaml}')
		return 0
	start = tuple(args.start)
	if args.align:
		start = align(args.map_yaml, reference, start)
		print(
			f'정렬한 시작 자세 ({start[0]:.3f}, {start[1]:.3f}, '
			f'{math.degrees(start[2]):.1f}°)'
		)
	score(args.map_yaml, reference, start)
	return 0


if __name__ == '__main__':
	sys.exit(main())
