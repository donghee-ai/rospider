#!/usr/bin/env python3
"""로봇을 방 가운데로 순간이동한다 (시뮬 전용, /sim/set_model_pose). 시험마다 같은 자리에서 시작하게.

    python3 reset_pose.py [x y yaw [z]]
"""
import math
import sys

import rclpy
from rospider_interfaces.srv import SetModelPose


def main() -> None:
	"""순간이동 한 번."""
	x, y, yaw = (float(v) for v in (sys.argv[1:4] or (0, 0, 0)))
	z = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
	rclpy.init()
	node = rclpy.create_node('reset_pose')
	client = node.create_client(SetModelPose, '/sim/set_model_pose')
	client.wait_for_service(timeout_sec=10)
	request = SetModelPose.Request()
	request.name = 'rospider'
	request.pose.position.x, request.pose.position.y = x, y
	# 모델 원점(base_footprint)은 서 있을 때 바닥 아래 약 5 cm — 조금 위에 놓아 떨어뜨린다
	request.pose.position.z = z
	request.pose.orientation.z = math.sin(yaw / 2)
	request.pose.orientation.w = math.cos(yaw / 2)
	future = client.call_async(request)
	rclpy.spin_until_future_complete(node, future, timeout_sec=10)
	print(future.result())
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
