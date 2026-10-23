"""콘솔의 지도 그림과 시뮬 전용 채점.

``render_map``은 점유 격자 + 로봇 + 기억한 물건을 PNG로 그린다 (실기체도 씀).
``MapScorer``는 정답 벽(월드 SDF)과 참값(``/sim/ground_truth``)으로 지도를 채점하고
참값을 지도 틀로 돌린다 — **시뮬에만 있다**. 노드는 ``world_sdf`` 파라미터가 비어
있으면 만들지 않는다 (시뮬/실기체 분기는 launch 파라미터로, 규칙.md 6절).
"""
import math
import time
from typing import Any, Final

import cv2
import numpy as np
from nav_msgs.msg import OccupancyGrid
from rospider_navigation import map_check

MAP_MAX_PX: Final[int] = 960
MAP_MAX_LABELS: Final[int] = 25
MIN_CELLS_TO_SCORE: Final[int] = 50
COLOR_MEMORY: Final[tuple[int, int, int]] = (40, 120, 230)  # BGR 주황
COLOR_WALL: Final[tuple[int, int, int]] = (150, 150, 150)
COLOR_TRUTH: Final[tuple[int, int, int]] = (200, 120, 40)  # 파랑
COLOR_POSE: Final[tuple[int, int, int]] = (60, 170, 60)  # 초록


def render_map(
	grid: OccupancyGrid, memory: dict[str, Any] | None,
	pose: dict[str, float] | None, walls_map: np.ndarray | None = None,
	truth_map: dict[str, float] | None = None,
) -> bytes | None:
	"""점유 격자(검정) + 정답 벽(회색) + 추정(초록) + 참값(파랑) + 기억(주황) → PNG.

	그림 범위는 지도 격자 ∪ 정답 벽이라 지도가 아직 작아도 집 전체가 보인다.
	"""
	gw, gh = grid.info.width, grid.info.height
	data = np.array(grid.data, dtype=np.int16).reshape(gh, gw)
	res = grid.info.resolution
	gx, gy = grid.info.origin.position.x, grid.info.origin.position.y
	x0, y0 = gx, gy
	x1, y1 = gx + gw * res, gy + gh * res
	if walls_map is not None:
		x0 = min(x0, walls_map[:, 0].min() - 0.5)
		y0 = min(y0, walls_map[:, 1].min() - 0.5)
		x1 = max(x1, walls_map[:, 0].max() + 0.5)
		y1 = max(y1, walls_map[:, 1].max() + 0.5)
	ox, oy = x0, y0
	w, h = int((x1 - x0) / res) + 1, int((y1 - y0) / res) + 1
	img = np.full((h, w), 128, np.uint8)
	col, row = int((gx - ox) / res), int((gy - oy) / res)
	cell = np.full((gh, gw), 128, np.uint8)
	cell[data == 0] = 235
	cell[data > 50] = 30
	img[row:row + gh, col:col + gw] = cell[:h - row, :w - col]
	img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

	def px(x: float, y: float) -> tuple[int, int]:
		return int((x - ox) / res), int((y - oy) / res)

	def inside(cx: int, cy: int) -> bool:
		return 0 <= cx < w and 0 <= cy < h

	objects = sorted(
		(memory or {}).get('objects', []),
		key=lambda o: -int(o.get('seen', 1))
	)
	labels: list[tuple[int, int, str]] = []  # 이름표는 뒤집은 뒤에 쓴다
	for rank, item in enumerate(objects):
		cx, cy = px(float(item['x']), float(item['y']))
		if not inside(cx, cy):
			continue
		cv2.circle(img, (cx, cy), 3, COLOR_MEMORY, -1)
		if rank < MAP_MAX_LABELS:  # 많이 본 것만 이름표 (겹침 방지)
			labels.append((cx, cy, str(item['name'])[:14]))
	if walls_map is not None:  # 정답 벽 — 1:1 비교
		for mx, my in walls_map:
			cx, cy = px(float(mx), float(my))
			if inside(cx, cy):
				img[cy, cx] = COLOR_WALL
	if truth_map is not None:  # 참값 — 추정과의 차이가 곧 오차
		cx, cy = px(truth_map['x'], truth_map['y'])
		if inside(cx, cy):
			cv2.circle(img, (cx, cy), 5, COLOR_TRUTH, 2)
	if pose is not None and pose['frame'] == 'map':
		cx, cy = px(pose['x'], pose['y'])
		tip = (
			int(cx + 10 * math.cos(pose['yaw'])),
			int(cy + 10 * math.sin(pose['yaw']))
		)
		cv2.circle(img, (cx, cy), 6, COLOR_POSE, -1)
		cv2.line(img, (cx, cy), tip, COLOR_POSE, 2)
	img = cv2.flip(img, 0)  # 격자 y는 위로, 화면은 아래로
	scale = MAP_MAX_PX / max(w, h)  # 큰 지도는 줄이고 작은 지도는 키운다
	if abs(scale - 1.0) > 0.05:
		img = cv2.resize(img, None, fx=scale, fy=scale,
			interpolation=cv2.INTER_NEAREST)
	# 이름표: 뒤집기·배율 뒤 화면 좌표에 바로 쓴다 (글자가 거꾸로·늘어나지 않게).
	# 오른쪽 끝에 걸리면 점 왼쪽에 쓴다
	font, size, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1
	iw = img.shape[1]
	for cx, cy, name in labels:
		sx, sy = int(cx * scale), int((h - 1 - cy) * scale)
		(tw, _), _ = cv2.getTextSize(name, font, size, thick)
		x = sx + 6 if sx + 6 + tw < iw else max(0, sx - 6 - tw)
		cv2.putText(
			img, name, (x, max(12, sy - 4)), font, size, COLOR_MEMORY, thick,
			cv2.LINE_AA
		)
	ok, buf = cv2.imencode('.png', img)
	return buf.tobytes() if ok else None


class MapScorer:
	"""정답 벽과 참값으로 지도를 채점한다 (시뮬 전용).

	지도 틀의 원점은 지도를 시작한 월드 자세 ``start``다 (map_check와 같은 규칙).
	"""

	def __init__(self, world_sdf: str, start: tuple[float, float, float]):
		self.start = start
		self.walls = map_check.outline_points(world_sdf)
		self.score: dict[str, Any] = {}

	def reset(self) -> None:
		"""지도 세션을 새로 시작할 때 점수를 비운다."""
		self.score = {}

	def truth_in_map(self, truth: dict[str, float]) -> dict[str, float]:
		"""참값(월드 틀) → 지도 틀."""
		sx, sy, syaw = self.start
		c, sn = math.cos(-syaw), math.sin(-syaw)
		tx, ty = truth['x'] - sx, truth['y'] - sy
		return {
			'frame': 'map', 'x': c * tx - sn * ty, 'y': sn * tx + c * ty,
			'yaw': (truth['yaw'] - syaw + math.pi) % (2 * math.pi) - math.pi,
		}

	def walls_in_map(self) -> np.ndarray:
		"""정답 벽 점을 지도 틀로."""
		sx, sy, syaw = self.start
		c, sn = math.cos(-syaw), math.sin(-syaw)
		dx, dy = self.walls[:, 0] - sx, self.walls[:, 1] - sy
		return np.stack([c * dx - sn * dy, sn * dx + c * dy], axis=1)

	@staticmethod
	def error(
		pose: dict[str, float], truth_map: dict[str, float]
	) -> dict[str, float]:
		"""추정(map 틀)과 참값(map 틀)의 차이."""
		dyaw = (pose['yaw'] - truth_map['yaw'] + math.pi) % (2 * math.pi) \
			- math.pi
		dx, dy = pose['x'] - truth_map['x'], pose['y'] - truth_map['y']
		return {
			'dx': dx, 'dy': dy, 'dist': math.hypot(dx, dy),
			'yaw_deg': math.degrees(dyaw),
		}

	def update(self, grid: OccupancyGrid) -> None:
		"""지금 지도를 정답 벽과 견준다 (ICP 정렬 뒤 정밀도·재현율)."""
		w, h = grid.info.width, grid.info.height
		data = np.array(grid.data, dtype=np.int16).reshape(h, w)
		ys, xs = np.nonzero(data > 50)
		if len(xs) < MIN_CELLS_TO_SCORE:
			return
		res = grid.info.resolution
		local = np.stack([
			grid.info.origin.position.x + (xs + 0.5) * res,
			grid.info.origin.position.y + (ys + 0.5) * res
		], axis=1)
		ours = map_check.to_world(local[:, 0], local[:, 1], self.start)
		precision, recall = map_check.precision_recall(ours, self.walls)
		self.score = {
			'precision': precision, 'recall': recall, 'cells': int(len(xs)),
			'time': time.time(),
		}
