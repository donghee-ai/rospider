#!/usr/bin/env python3
"""장소 이름 길찾기 도우미 — claw_navigation_manager 서비스 셋을 한 줄로.

	navigate.py --list
	navigate.py --status
	navigate.py --go "northeast room" [--wait [초]]

원본: Hiwonder/OpenClaw skills/claw_navigation_manager/scripts/navigate.py.
"""
import argparse
import sys
import time
from typing import Any

import rclpy
from interfaces.srv import SetString
from rclpy.node import Node
from std_srvs.srv import Trigger

PREFIX = '/claw_navigation_manager/'


class NavigationClient(Node):
	"""서비스 호출만 한다."""

	def __init__(self) -> None:
		super().__init__('navigation_client')

	def call(self, name: str, request: Any, kind: Any) -> Any:
		"""서비스 하나를 부르고 응답을 돌려준다."""
		client = self.create_client(kind, PREFIX + name)
		if not client.wait_for_service(timeout_sec=5.0):
			print(f'{PREFIX}{name} 없음 — 노드가 떠 있나?', file=sys.stderr)
			sys.exit(2)
		future = client.call_async(request)
		rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
		return future.result()


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('--list', action='store_true')
	parser.add_argument('--status', action='store_true')
	parser.add_argument('--go', type=str, help='장소 이름')
	parser.add_argument('--wait', type=float, nargs='?', const=360.0,
		help='도착까지 기다린다 (초, 기본 360)')
	args = parser.parse_args()
	rclpy.init()
	node = NavigationClient()
	try:
		if args.list:
			print(node.call(
				'list_positions', Trigger.Request(), Trigger).message)
		elif args.status:
			print(node.call(
				'navigation_status', Trigger.Request(), Trigger).message)
		elif args.go:
			request = SetString.Request()
			request.data = args.go
			result = node.call('set_pose', request, SetString)
			print(f'success={result.success} message={result.message}')
			if not result.success:
				return 1
			if args.wait is not None:
				deadline = time.monotonic() + args.wait
				while time.monotonic() < deadline:
					status = node.call(
						'navigation_status', Trigger.Request(), Trigger).message
					print(status, flush=True)
					if status == 'finish':
						return 0
					time.sleep(5.0)
				print('시간 초과 — 아직 가는 중', file=sys.stderr)
				return 1
		else:
			parser.print_help()
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
