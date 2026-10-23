#!/usr/bin/env python3
"""시간 기반 걷기 한 번에 — 명령을 보내고 끝(stop)까지 기다려 결과를 찍는다.

	move.py "forward 3"            # 한 번의 exec로 끝. 에이전트가 상태를 여러 번 물을 필요 없음
	move.py "forward 3, left 2"

출력 한 줄(JSON): sent, done, seconds, front_before_m, front_after_m
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rospider_virtual_hw import topics

SERVICE_STATUS = '/claw_move_control/move_status'


class Mover(Node):
	"""발행 + 상태 폴링 + 앞 거리."""

	def __init__(self) -> None:
		super().__init__('move_once')
		self._pub = self.create_publisher(
			String, topics.TOPIC_CHASSIS_COMMAND, 1)
		self._status = self.create_client(Trigger, SERVICE_STATUS)
		self._front: float | None = None
		self.create_subscription(
			LaserScan, topics.TOPIC_SCAN, self.scan_callback, 1)

	def scan_callback(self, msg: LaserScan) -> None:
		"""앞 ±30° 최단."""
		best = None
		for i, v in enumerate(msg.ranges):
			a = math.degrees(msg.angle_min + i * msg.angle_increment)
			d = (a + 180.0) % 360.0 - 180.0
			if abs(d) <= 30.0 and math.isfinite(v) and v >= msg.range_min:
				best = v if best is None else min(best, v)
		self._front = round(best, 2) if best is not None else None

	def front(self, seconds: float = 1.0) -> float | None:
		"""잠깐 돌려 최신 앞 거리."""
		t0 = time.monotonic()
		while time.monotonic() - t0 < seconds:
			rclpy.spin_once(self, timeout_sec=0.1)
		return self._front

	def status(self) -> str:
		"""move_status."""
		if not self._status.wait_for_service(timeout_sec=3.0):
			return 'no-service'
		future = self._status.call_async(Trigger.Request())
		rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
		return future.result().message if future.result() else 'no-reply'

	def run(self, command: str, timeout: float) -> dict:
		"""보내고 끝까지."""
		before = self.front()
		msg = String()
		msg.data = command
		self._pub.publish(msg)
		t0 = time.monotonic()
		time.sleep(1.0)
		while time.monotonic() - t0 < timeout:
			if self.status() == 'stop':
				break
			time.sleep(0.5)
		after = self.front()
		return {'sent': command, 'done': self.status() == 'stop',
			'seconds': round(time.monotonic() - t0, 1),
			'front_before_m': before, 'front_after_m': after}


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('command', help='예: "forward 3, left 2"')
	parser.add_argument('--timeout', type=float, default=60.0)
	args = parser.parse_args()
	rclpy.init()
	node = Mover()
	try:
		print(json.dumps(node.run(args.command, args.timeout)))
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
