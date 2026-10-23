#!/usr/bin/env python3
"""탐색 진단 — 삼값 지도와 로봇 칸을 explore_lite가 보는 대로 찍는다.

	python3 explore_probe.py
	# /map_trinary 크기·원점·빈/벽 칸 수, 로봇 칸 값,
	# 로봇 칸에서 BFS로 가장 가까운 빈 칸까지 거리
"""
import collections
import math
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

TOPIC = '/map_trinary'


def nearest_free(data: list[int], w: int, h: int, start: int) -> int | None:
	"""explore_lite nearestCell과 같은 8방향 BFS — 빈 칸(0)까지 칸 수."""
	if not 0 <= start < w * h:
		return None
	seen = [False] * (w * h)
	queue: collections.deque = collections.deque([(start, 0)])
	seen[start] = True
	while queue:
		idx, dist = queue.popleft()
		if data[idx] == 0:
			return dist
		x, y = idx % w, idx // w
		for dx in (-1, 0, 1):
			for dy in (-1, 0, 1):
				nx, ny = x + dx, y + dy
				if 0 <= nx < w and 0 <= ny < h:
					nidx = ny * w + nx
					if not seen[nidx]:
						seen[nidx] = True
						queue.append((nidx, dist + 1))
	return None


def main() -> int:
	"""한 번 찍는다."""
	rclpy.init()
	node = Node('explore_probe')
	got: dict[str, OccupancyGrid] = {}
	qos = QoSProfile(
		depth=1, reliability=ReliabilityPolicy.RELIABLE,
		durability=DurabilityPolicy.TRANSIENT_LOCAL)
	node.create_subscription(
		OccupancyGrid, TOPIC, lambda m: got.__setitem__('m', m), qos)
	buffer = Buffer()
	TransformListener(buffer, node)
	deadline = time.monotonic() + 12.0
	while time.monotonic() < deadline:
		rclpy.spin_once(node, timeout_sec=0.2)
	grid = got.get('m')
	if grid is None:
		print(f'{TOPIC} 없음')
		return 1
	w, h, res = grid.info.width, grid.info.height, grid.info.resolution
	ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
	data = list(grid.data)
	counts = collections.Counter(data)
	print(f'지도 {w}x{h} @ {res} m, 원점 ({ox:.2f}, {oy:.2f}), 틀 '
		f'{grid.header.frame_id}, 빈 {counts.get(0, 0)} 벽 '
		f'{counts.get(100, 0)} 모름 {counts.get(-1, 0)}')
	try:
		tf = buffer.lookup_transform(
			grid.header.frame_id, 'base_footprint', rclpy.time.Time(),
			timeout=rclpy.duration.Duration(seconds=3))
	except Exception as error:  # noqa: BLE001
		print(f'TF 없음: {error}')
		return 1
	x, y = tf.transform.translation.x, tf.transform.translation.y
	mx, my = int((x - ox) / res), int((y - oy) / res)
	inside = 0 <= mx < w and 0 <= my < h
	value = data[my * w + mx] if inside else None
	print(f'로봇 ({x:.2f}, {y:.2f}) → 칸 ({mx}, {my}) 안={inside} 값={value}')
	if inside:
		dist = nearest_free(data, w, h, my * w + mx)
		print(f'가장 가까운 빈 칸까지 {dist} 칸'
			+ (f' ({dist * res:.2f} m)' if dist is not None else ''))
	node.destroy_node()
	rclpy.try_shutdown()
	return 0


if __name__ == '__main__':
	sys.exit(main())
