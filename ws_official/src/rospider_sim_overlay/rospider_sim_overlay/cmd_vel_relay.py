"""``/cmd_vel`` → ``/controller/cmd_vel`` 중계 — 중계는 이것 하나다.

표준 Nav2(``nav2_bringup``)와 예전 스택 도구(route_drive 등)는 ``/cmd_vel``로 낸다.
공식 move_controller는 ``/controller/cmd_vel``을 받는다 (공식 navigation launch도
제어기 출력을 그리로 remap한다). 공식 노드를 고치지 않고 잇는다.

파라미터 ``linear_scale``·``angular_scale``(기본 1.0)로 한 판만 천천히 돌릴 수 있다
(공용 walk.yaml을 건드리지 않고). 예전 compare/cmd_relay_slow.py·tools/cmd_relay.py를
이것으로 합쳤다 (2026-10-23).

	ros2 run rospider_sim_overlay cmd_vel_relay
	ros2 run rospider_sim_overlay cmd_vel_relay --ros-args \\
		-p linear_scale:=0.7 -p angular_scale:=0.5
"""
import rclpy
from geometry_msgs.msg import Twist
from rospider_virtual_hw import topics


def main() -> None:
	"""중계 노드."""
	rclpy.init()
	node = rclpy.create_node('cmd_vel_relay')
	node.declare_parameter('linear_scale', 1.0)
	node.declare_parameter('angular_scale', 1.0)
	lin = float(node.get_parameter('linear_scale').value)
	ang = float(node.get_parameter('angular_scale').value)
	pub = node.create_publisher(Twist, topics.TOPIC_CMD_VEL, 10)

	def relay(msg: Twist) -> None:
		if lin != 1.0 or ang != 1.0:
			msg.linear.x *= lin
			msg.linear.y *= lin
			msg.angular.z *= ang
		pub.publish(msg)

	node.create_subscription(Twist, topics.TOPIC_CMD_VEL_STD, relay, 10)
	if lin != 1.0 or ang != 1.0:
		node.get_logger().info(f'배율 직진 {lin} 회전 {ang}')
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
