"""``/cmd_vel`` → ``/controller/cmd_vel`` 중계.

표준 Nav2(``nav2_bringup``)와 예전 스택 도구는 ``/cmd_vel``로 낸다. 공식 move_controller는
``/controller/cmd_vel``을 받는다 (공식 navigation launch도 제어기 출력을 그리로 remap한다).
"""
import rclpy
from geometry_msgs.msg import Twist


def main() -> None:
	"""중계 노드."""
	rclpy.init()
	node = rclpy.create_node('cmd_vel_relay')
	pub = node.create_publisher(Twist, '/controller/cmd_vel', 10)
	node.create_subscription(Twist, '/cmd_vel', pub.publish, 10)
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
