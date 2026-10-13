#!/usr/bin/env python3
"""/cmd_vel → /controller/cmd_vel 중계 (시험 도구 연결용).

예전 스택의 도구(route_drive 등)는 /cmd_vel로 낸다. 공식 move_controller는 /controller/cmd_vel을
받는다. 공식 노드를 고치지 않고 시험 도구만 잇는다.
"""
import rclpy
from geometry_msgs.msg import Twist


def main() -> None:
	"""중계 노드."""
	rclpy.init()
	node = rclpy.create_node('cmd_relay')
	pub = node.create_publisher(Twist, '/controller/cmd_vel', 10)
	node.create_subscription(Twist, '/cmd_vel', pub.publish, 10)
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass


if __name__ == '__main__':
	main()
