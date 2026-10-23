#!/usr/bin/env python3
"""지도를 보면서 손으로 모는 조종석 (시험 도구, 컨테이너 안에서).

사람이 RViz를 보며 조이스틱을 잡는 것과 같은 정보만 쓴다: /map, SLAM이 낸 map→base_footprint,
/scan. 시뮬 참값은 쓰지 않는다.

  python3 pilot.py peek [이름]        지도+내 위치 그림(PNG)과 미탐색 경계 목록을 낸다
  python3 pilot.py goto X Y [X Y …]   map 틀 좌표로 걸어간다 (SLAM 위치로 닫힌 루프)
  python3 pilot.py turn DEG           제자리 회전 (SLAM yaw로 닫힌 루프)
  python3 pilot.py stop               정지 명령 한 번
"""
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw
from rclpy.node import Node
from rclpy.qos import (
	DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# 결과 폴더
OUT = os.environ.get('OUT', os.path.expanduser('~/ws_official/compare'))
TRAIL = os.path.join(OUT, 'pilot_trail.json')
# 직진은 config/walk.yaml 값, 회전은 그 절반 (제자리 급회전이 지도를 무너뜨림)
SPEED, TURN = 0.027, 0.12
HEADING_GAIN, TURN_FIRST = 1.0, math.radians(50)  # 50° 안이면 걸으면서 돈다 (곡선)
REACH, STALL_S, FRONT_STOP = 0.15, 25.0, 0.45
FRONT_IGNORE = 0.3  # 이 아래는 자기 다리 (Cartographer min_range 0.2와 같은 취지)

MAP_QOS = QoSProfile(
	depth=1, reliability=ReliabilityPolicy.RELIABLE,
	durability=DurabilityPolicy.TRANSIENT_LOCAL,
	history=HistoryPolicy.KEEP_LAST)


def wrap(a: float) -> float:
	"""각도를 -pi..pi로."""
	return (a + math.pi) % (2 * math.pi) - math.pi


class Pilot(Node):
	"""조종석 노드."""

	def __init__(self) -> None:
		super().__init__('pilot')
		self.map_msg = None
		self.scan = None
		self.buffer = Buffer()
		self.listener = TransformListener(self.buffer, self)
		self.create_subscription(
			OccupancyGrid, '/map', self._on_map, MAP_QOS)
		self.create_subscription(LaserScan, '/scan', self._on_scan, 10)
		self.pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)

	def _on_map(self, msg: OccupancyGrid) -> None:
		self.map_msg = msg

	def _on_scan(self, msg: LaserScan) -> None:
		self.scan = msg

	def spin_for(self, seconds: float) -> None:
		"""잠깐 돌린다."""
		end = time.time() + seconds
		while time.time() < end:
			rclpy.spin_once(self, timeout_sec=0.05)

	def pose(self) -> tuple[float, float, float] | None:
		"""SLAM 위치 (x, y, yaw) in map. 없으면 None."""
		try:
			t = self.buffer.lookup_transform(
				'map', 'base_footprint', rclpy.time.Time())
		except Exception:
			return None
		q = t.transform.rotation
		yaw = math.atan2(
			2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
		return t.transform.translation.x, t.transform.translation.y, yaw

	def front_range(self) -> float:
		"""정면 ±15° 최소 거리 (m). 스캔 없으면 inf."""
		if self.scan is None:
			return math.inf
		s = self.scan
		best = math.inf
		for i, r in enumerate(s.ranges):
			a = wrap(s.angle_min + i * s.angle_increment)
			if abs(a) < math.radians(15) and FRONT_IGNORE < r < s.range_max:
				best = min(best, r)
		return best

	def side_ranges(self) -> tuple[float, float]:
		"""(왼쪽 30~90° 평균 거리, 오른쪽 평균 거리). 스캔 없으면 (0, 0)."""
		if self.scan is None:
			return 0.0, 0.0
		s = self.scan
		left, right = [], []
		for i, r in enumerate(s.ranges):
			if not (FRONT_IGNORE < r < s.range_max):
				continue
			a = math.degrees(wrap(s.angle_min + i * s.angle_increment))
			if 30 < a < 90:
				left.append(min(r, 4.0))
			elif -90 < a < -30:
				right.append(min(r, 4.0))
		return (sum(left) / len(left) if left else 0.0,
			sum(right) / len(right) if right else 0.0)

	def send(self, vx: float, wz: float) -> None:
		"""속도 명령."""
		m = Twist()
		m.linear.x, m.angular.z = float(vx), float(wz)
		self.pub.publish(m)

	def stop(self) -> None:
		"""정지 (공식 걷기 노드는 시간 제한이 없다)."""
		for _ in range(3):
			self.send(0.0, 0.0)
			self.spin_for(0.1)


def load_trail() -> list:
	"""지나온 자리."""
	try:
		with open(TRAIL) as f:
			return json.load(f)
	except (OSError, ValueError):
		return []


def save_trail(trail: list) -> None:
	"""지나온 자리 저장."""
	with open(TRAIL, 'w') as f:
		json.dump(trail, f)


def frontiers(grid: np.ndarray) -> np.ndarray:
	"""미탐색 경계 셀 마스크: 빈 칸(0)인데 이웃에 모름(-1)이 있는 곳."""
	free = (grid >= 0) & (grid < 50)
	unknown = grid == -1
	near = np.zeros_like(unknown)
	near[1:, :] |= unknown[:-1, :]
	near[:-1, :] |= unknown[1:, :]
	near[:, 1:] |= unknown[:, :-1]
	near[:, :-1] |= unknown[:, 1:]
	return free & near


def clusters(
	mask: np.ndarray, res: float, ox: float, oy: float
) -> list:
	"""경계 셀을 거칠게 묶는다 (0.5 m 격자). (x, y, 셀 수) 목록."""
	ys, xs = np.nonzero(mask)
	if len(xs) == 0:
		return []
	cell = max(1, int(round(0.5 / res)))
	bins = {}
	for x, y in zip(xs, ys):
		k = (x // cell, y // cell)
		bins.setdefault(k, []).append((x, y))
	out = []
	for pts in bins.values():
		if len(pts) < 4:
			continue
		mx = sum(p[0] for p in pts) / len(pts)
		my = sum(p[1] for p in pts) / len(pts)
		out.append((ox + (mx + 0.5) * res, oy + (my + 0.5) * res, len(pts)))
	return out


def peek(node: Pilot, name: str) -> int:
	"""지도 그림과 경계 목록."""
	node.spin_for(3.0)
	if node.map_msg is None:
		print('지도 없음 (/map)')
		return 1
	m = node.map_msg
	w, h, res = m.info.width, m.info.height, m.info.resolution
	ox, oy = m.info.origin.position.x, m.info.origin.position.y
	grid = np.array(m.data, dtype=np.int16).reshape(h, w)
	img = np.full((h, w, 3), 128, dtype=np.uint8)
	img[grid == 0] = 255
	img[grid > 50] = 0
	img[(grid > 0) & (grid <= 50)] = 200
	fr = frontiers(grid)
	img[fr] = (80, 140, 255)
	scale = max(1, int(round(0.05 / res)))  # 보기 좋게 5 cm/px 정도로
	im = Image.fromarray(img[::-1]).resize((w // scale, h // scale))
	d = ImageDraw.Draw(im)

	def px(x: float, y: float):
		return ((x - ox) / res / scale, (h - (y - oy) / res) / scale)

	# 1 m 격자와 좌표
	for gx in range(int(math.floor(ox)), int(math.ceil(ox + w * res)) + 1):
		x0, _ = px(gx, 0)
		d.line([(x0, 0), (x0, im.height)], fill=(230, 230, 180))
		d.text((x0 + 2, 2), str(gx), fill=(120, 0, 0))
	for gy in range(int(math.floor(oy)), int(math.ceil(oy + h * res)) + 1):
		_, y0 = px(0, gy)
		d.line([(0, y0), (im.width, y0)], fill=(230, 230, 180))
		d.text((2, y0 + 2), str(gy), fill=(120, 0, 0))
	trail = load_trail()
	if len(trail) > 1:
		d.line([px(x, y) for x, y in trail], fill=(0, 160, 0), width=2)
	p = node.pose()
	if p:
		x, y, yaw = p
		cx, cy = px(x, y)
		d.ellipse([cx - 5, cy - 5, cx + 5, cy + 5], fill=(255, 0, 0))
		ex, ey = px(x + 0.4 * math.cos(yaw), y + 0.4 * math.sin(yaw))
		d.line([(cx, cy), (ex, ey)], fill=(255, 0, 0), width=3)
		trail.append([x, y])
		save_trail(trail)
	path = os.path.join(OUT, f'{name}.png')
	im.save(path)
	known = int((grid != -1).sum())
	print(f'그림 {path}  크기 {im.width}x{im.height}px  '
		f'{w*res:.1f}x{h*res:.1f} m  원점 ({ox:.1f},{oy:.1f})  '
		f'아는 칸 {known*res*res:.1f} m2')
	if p:
		print(f'내 위치 x={p[0]:.2f} y={p[1]:.2f} yaw={math.degrees(p[2]):.0f}°  '
			f'정면 {node.front_range():.2f} m')
	else:
		print('내 위치: TF map→base_footprint 없음')
	cl = clusters(fr, res, ox, oy)
	if p:
		cl.sort(key=lambda c: math.hypot(c[0] - p[0], c[1] - p[1]))
	print(f'미탐색 경계 {len(cl)}곳 (가까운 순, 최대 12):')
	for x, y, n in cl[:12]:
		if p:
			dist = math.hypot(x - p[0], y - p[1])
			bear = math.degrees(wrap(math.atan2(y - p[1], x - p[0]) - p[2]))
			print(f'  ({x:5.2f},{y:5.2f}) 셀 {n:3d}  거리 {dist:4.1f} m  '
				f'방위 {bear:+4.0f}°')
		else:
			print(f'  ({x:5.2f},{y:5.2f}) 셀 {n:3d}')
	return 0


def goto(node: Pilot, goals: list, limit: float) -> int:
	"""SLAM 위치로 목표까지 걷는다."""
	t0 = time.time()
	trail = load_trail()
	for gx, gy in goals:
		best, best_t = math.inf, time.time()
		backs = 0
		while True:
			node.spin_for(0.1)
			p = node.pose()
			if p is None:
				print('TF 없음, 대기'); node.stop(); node.spin_for(1); continue
			x, y, yaw = p
			dist = math.hypot(gx - x, gy - y)
			if dist < REACH:
				print(f'도착 ({gx:.2f},{gy:.2f})  지금 ({x:.2f},{y:.2f})  '
					f'{time.time()-t0:.0f}s')
				node.stop(); node.spin_for(2.0)
				break
			if dist < best - 0.05:
				best, best_t = dist, time.time()
			elif time.time() - best_t > STALL_S:
				print(f'정체 {STALL_S:.0f}s: 남은 {dist:.2f} m, 포기'); node.stop()
				save_trail(trail); return 2
			if time.time() - t0 > limit:
				print('시간 한도'); node.stop(); save_trail(trail); return 3
			err = wrap(math.atan2(gy - y, gx - x) - yaw)
			wz = max(-TURN, min(TURN, HEADING_GAIN * err))
			vx = 0.0 if abs(err) > TURN_FIRST else SPEED * math.cos(err)
			if vx > 0 and node.front_range() < FRONT_STOP:
				backs += 1
				print(f'정면 {node.front_range():.2f} m — 후진 {backs}회')
				if backs > 3:
					node.stop(); save_trail(trail); return 4
				end = time.time() + 3.0
				while time.time() < end:
					node.send(-SPEED, 0.0); node.spin_for(0.1)
				# 더 트인 쪽으로 틀며 반 걸음 (좌 30~90° 대 우 270~330°)
				side = node.side_ranges()
				wz = TURN if side[0] >= side[1] else -TURN
				print(f'  좌 {side[0]:.1f} m 우 {side[1]:.1f} m → '
					f'{"좌" if wz > 0 else "우"}로 틀며 전진')
				end = time.time() + 12.0
				while time.time() < end:
					node.send(SPEED * 0.7, wz); node.spin_for(0.1)
				node.stop(); best_t = time.time()
				continue
			node.send(vx, wz)
			far = not trail or math.hypot(
				x - trail[-1][0], y - trail[-1][1]) > 0.1
			if far:
				trail.append([x, y])
	node.stop()
	save_trail(trail)
	return 0


def turn(node: Pilot, deg: float, limit: float) -> int:
	"""제자리 회전."""
	t0 = time.time()
	node.spin_for(0.5)
	p = node.pose()
	if p is None:
		print('TF 없음'); return 1
	target = wrap(p[2] + math.radians(deg))
	while time.time() - t0 < limit:
		node.spin_for(0.1)
		p = node.pose()
		err = wrap(target - p[2])
		if abs(err) < math.radians(5):
			node.stop()
			print(f'회전 끝 yaw={math.degrees(p[2]):.0f}°  {time.time()-t0:.0f}s')
			return 0
		node.send(0.0, math.copysign(TURN, err))
	node.stop()
	print('시간 한도'); return 3


def main() -> int:
	"""명령줄."""
	if len(sys.argv) < 2:
		print(__doc__); return 2
	rclpy.init()
	node = Pilot()
	try:
		cmd = sys.argv[1]
		if cmd == 'peek':
			return peek(node, sys.argv[2] if len(sys.argv) > 2 else 'pilot_map')
		if cmd == 'goto':
			vals = [float(v) for v in sys.argv[2:]]
			goals = list(zip(vals[0::2], vals[1::2]))
			return goto(node, goals, limit=float(os.environ.get('LIMIT', 480)))
		if cmd == 'turn':
			return turn(node, float(sys.argv[2]), limit=120)
		if cmd == 'cmd':  # cmd VX WZ SEC — 열린 루프 (뒤로 빠질 때)
			vx, wz, sec = (float(v) for v in sys.argv[2:5])
			end = time.time() + sec
			while time.time() < end:
				node.send(vx, wz); node.spin_for(0.1)
			node.stop(); return 0
		if cmd == 'probe':  # probe SEC — 걸으면서 정면 ±15° 거리 분포 (자기 다리 대역 찾기)
			sec = float(sys.argv[2]); bins = {}
			end = time.time() + sec
			while time.time() < end:
				node.send(SPEED, 0.0); node.spin_for(0.2)
				r = node.front_range()
				k = 'inf' if r == math.inf else f'{int(r * 20) / 20:.2f}'
				bins[k] = bins.get(k, 0) + 1
			node.stop()
			for k in sorted(bins): print(k, bins[k])
			return 0
		if cmd == 'stop':
			node.spin_for(0.5); node.stop(); return 0
		print(__doc__); return 2
	finally:
		node.stop()
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	sys.exit(main())
