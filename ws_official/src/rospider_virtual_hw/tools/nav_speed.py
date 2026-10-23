#!/usr/bin/env python3
"""덧씌우기 Nav2의 주행 속도 한계를 돌고 있는 노드에 바로 바꾼다 (파일 수정 없음).

	python3 nav_speed.py 0.05 0.35      # 직진 m/s, 회전 rad/s
	python3 nav_speed.py                # 기본값으로 (nav2_legged.yaml: 0.027, 0.25)

바꾸는 파라미터: controller_server ``FollowPath.desired_linear_vel``,
``FollowPath.rotate_to_heading_angular_vel``; velocity_smoother ``max_velocity``
``min_velocity``. 공식 cmd_vel 한계(앞뒤 0.12 m/s, 회전 0.6 rad/s) 안에서.
공식 보행은 명령의 약 1.9배로 걷는다(실험-0016) — 0.05면 약 95 mm/s.
"""
import argparse
import sys

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node

DEFAULT_LINEAR = 0.027  # nav2_legged.yaml desired_linear_vel
DEFAULT_ANGULAR = 0.25


def param(name: str, value: float | list[float]) -> Parameter:
	"""Parameter 메시지."""
	p = Parameter()
	p.name = name
	if isinstance(value, list):
		p.value = ParameterValue(
			type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=value)
	else:
		p.value = ParameterValue(
			type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))
	return p


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument(
		'linear', nargs='?', type=float, default=DEFAULT_LINEAR)
	parser.add_argument(
		'angular', nargs='?', type=float, default=DEFAULT_ANGULAR)
	args = parser.parse_args()
	v, w = min(args.linear, 0.12), min(args.angular, 0.6)
	rclpy.init()
	node = Node('nav_speed')
	targets = {
		'/controller_server': [
			param('FollowPath.desired_linear_vel', v),
			param('FollowPath.rotate_to_heading_angular_vel', w)],
		'/velocity_smoother': [
			param('max_velocity', [v, 0.0, w]),
			param('min_velocity', [0.0, 0.0, -w])],
	}
	ok = True
	for name, params in targets.items():
		client = node.create_client(SetParameters, f'{name}/set_parameters')
		if not client.wait_for_service(timeout_sec=5.0):
			print(f'{name} 없음', file=sys.stderr)
			ok = False
			continue
		request = SetParameters.Request(parameters=params)
		future = client.call_async(request)
		rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
		result = future.result()
		bad = (['응답 없음'] if result is None else
			[r.reason for r in result.results if not r.successful])
		print(f'{name}: {"OK" if not bad else bad}')
		ok = ok and not bad
	print(f'Nav2 속도 한계: 직진 {v} m/s, 회전 {w} rad/s')
	node.destroy_node()
	rclpy.try_shutdown()
	return 0 if ok else 1


if __name__ == '__main__':
	sys.exit(main())
