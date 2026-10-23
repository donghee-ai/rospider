#!/usr/bin/env python3
"""임무 감독(mission_director) 조작 — OpenClaw 스킬·터미널에서 한 줄로.

	mission.py --list | --start <이름> | --status | --next | --abort
"""
import argparse
import json
import pathlib
import sys
import time
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from interfaces.srv import SetString
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

PREFIX = '/mission_director/'
TOPIC_STATUS = '/rospider/mission/status'


class MissionClient(Node):
	"""서비스 호출만."""

	def __init__(self) -> None:
		super().__init__('mission_client')

	def call(
		self, name: str, request: Any, kind: Any, timeout: float = 20.0,
	) -> Any:
		"""서비스 하나."""
		client = self.create_client(kind, PREFIX + name)
		if not client.wait_for_service(timeout_sec=5.0):
			print(f'{PREFIX}{name} 없음 — mission_director가 떠 있나?',
				file=sys.stderr)
			sys.exit(2)
		future = client.call_async(request)
		rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
		return future.result()

	def status(self) -> dict[str, Any]:
		"""상태 JSON."""
		result = self.call('status', Trigger.Request(), Trigger)
		return json.loads(result.message)


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('--list', action='store_true')
	parser.add_argument('--start', type=str)
	parser.add_argument('--status', action='store_true')
	parser.add_argument('--next', action='store_true')
	parser.add_argument('--abort', action='store_true')
	args = parser.parse_args()
	if args.list:
		share = pathlib.Path(get_package_share_directory('rospider_mission'))
		for path in sorted((share / 'scenarios').glob('*.yaml')):
			print(path.stem)
		return 0
	rclpy.init()
	node = MissionClient()
	try:
		if args.start:
			request = SetString.Request()
			request.data = args.start
			result = node.call('start', request, SetString)
			print(result.message)
			return 0 if result.success else 1
		if args.next:
			before = node.status()
			result = node.call('next', Trigger.Request(), Trigger)
			print(result.message)
			if not result.success:
				return 1
			step = before['step']
			deadline = time.monotonic() + 480
			while time.monotonic() < deadline:
				time.sleep(2.0)
				now = node.status()
				done = [r for r in now['results'] if r['step'] == step]
				if done or now['state'] in ('done', 'aborted'):
					print(json.dumps(
						done[-1] if done else now, ensure_ascii=False))
					return 0
			print('단계가 8분 안에 안 끝남', file=sys.stderr)
			return 1
		if args.abort:
			print(node.call('abort', Trigger.Request(), Trigger).message)
			return 0
		print(json.dumps(node.status(), ensure_ascii=False))
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
