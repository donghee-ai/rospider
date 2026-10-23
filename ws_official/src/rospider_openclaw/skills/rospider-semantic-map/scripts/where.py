#!/usr/bin/env python3
"""의미 지도 기억 조회 — semantic_mapper 서비스를 한 줄로.

	where.py "red box"        찾기 (JSON)
	where.py --list           전부
	where.py --look           지금 한 번 보기
	where.py --goto "red box" 그 앞 0.6 m 지점을 Nav2 목표로 보내 도착까지 기다림
	                          (Nav2 액션 직접, 최대 7분)
"""
import argparse
import json
import math
import sys
import time
from typing import Any

import rclpy
from interfaces.srv import SetString
from rclpy.node import Node
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

STAND_OFF_M = 0.6


class Client(Node):
	"""서비스 호출만."""

	def __init__(self) -> None:
		super().__init__('semantic_where')
		self._tf_buffer = Buffer()
		self._tf = TransformListener(self._tf_buffer, self)

	def call(self, name: str, request: Any, kind: Any) -> Any:
		"""서비스 하나."""
		client = self.create_client(kind, name)
		if not client.wait_for_service(timeout_sec=5.0):
			print(f'{name} 없음 — 노드가 떠 있나?', file=sys.stderr)
			sys.exit(2)
		future = client.call_async(request)
		rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
		return future.result()

	def robot_xy(self) -> tuple[float, float]:
		"""지도 틀 로봇 자리."""
		deadline = self.get_clock().now().nanoseconds + int(3e9)
		while self.get_clock().now().nanoseconds < deadline:
			rclpy.spin_once(self, timeout_sec=0.1)
			try:
				t = self._tf_buffer.lookup_transform(
					'map', 'base_footprint', rclpy.time.Time())
				return t.transform.translation.x, t.transform.translation.y
			except Exception:  # noqa: BLE001
				continue
		print('map→base_footprint TF 없음', file=sys.stderr)
		sys.exit(2)


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('name', nargs='?', help='물건 이름')
	parser.add_argument('--list', action='store_true')
	parser.add_argument('--look', action='store_true')
	parser.add_argument('--goto', type=str, help='그 물건 앞으로 Nav2 목표')
	args = parser.parse_args()
	rclpy.init()
	node = Client()
	try:
		if args.list:
			print(node.call(
				'/semantic_mapper/list', Trigger.Request(), Trigger).message)
		elif args.look:
			print(node.call(
				'/semantic_mapper/look', Trigger.Request(), Trigger).message)
		elif args.goto or args.name:
			request = SetString.Request()
			request.data = args.goto or args.name
			result = node.call('/semantic_mapper/find', request, SetString)
			print(result.message)
			if not args.goto or not result.success:
				return 0 if result.success else 1
			target = json.loads(result.message)
			rx, ry = node.robot_xy()
			dx, dy = target['x'] - rx, target['y'] - ry
			dist = math.hypot(dx, dy)
			if dist < 1e-3:
				return 0
			ratio = max(dist - STAND_OFF_M, 0.0) / dist
			gx, gy = rx + dx * ratio, ry + dy * ratio
			yaw = math.atan2(dy, dx)
			# Nav2 액션으로 직접. 공식 navigation_controller는 AMCL을 기다려
			# SLAM(지도 없음) 모드에선 응답하지 않는다 (10-14 5판 질의 실패).
			# localizer=robot_localization이면 AMCL 대기를 건너뛴다
			from nav2_simple_commander.robot_navigator import BasicNavigator
			from nav2_simple_commander.robot_navigator import TaskResult
			from geometry_msgs.msg import PoseStamped
			# waitUntilNav2Active는 쓰지 않는다 — Humble은 localizer 이름의 lifecycle 노드를
			# 끝없이 기다린다(10-14 6판 질의가 4시간 멈춤). goToPose가 액션 서버를 스스로 기다린다
			nav = BasicNavigator()
			pose = PoseStamped()
			pose.header.frame_id = 'map'
			pose.header.stamp = nav.get_clock().now().to_msg()
			pose.pose.position.x, pose.pose.position.y = gx, gy
			pose.pose.orientation.z = math.sin(yaw / 2)
			pose.pose.orientation.w = math.cos(yaw / 2)
			print(json.dumps({'goal_x': round(gx, 2), 'goal_y': round(gy, 2),
				'yaw_deg': round(math.degrees(yaw), 1), 'sent': True}),
				flush=True)
			nav.goToPose(pose)
			started = time.monotonic()
			while not nav.isTaskComplete():
				time.sleep(1.0)
				if time.monotonic() - started > 420:
					nav.cancelTask()
					print(json.dumps({'arrived': False, 'reason': 'timeout'}))
					return 1
			result = nav.getResult()
			print(json.dumps({'arrived': result == TaskResult.SUCCEEDED,
				'seconds': round(time.monotonic() - started)}))
			return 0 if result == TaskResult.SUCCEEDED else 1
		else:
			parser.print_help()
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
