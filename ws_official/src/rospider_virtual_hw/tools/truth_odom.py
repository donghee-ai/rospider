#!/usr/bin/env python3
"""진단용: 시뮬 정답을 오도메트리로 (``/odom`` + TF ``odom → base_footprint``).
시뮬 전용 (실험-0025).

EKF 대신 띄운다 (``robot.launch.py official_ekf:=false``, 덧씌우기 ``odom:=`` 없이).
SLAM이 오도메트리 탓인지 스캔·시각 쪽 탓인지 가른다 — 정답 오도메트리로도 지도가 나쁘면 오도메트리 탓이 아니다.
시각은 공식 노드처럼 받은 순간의 시스템 시각. 첫 자세를 odom 원점으로.

    python3 truth_odom.py
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from rospider_virtual_hw import topics


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


def main() -> None:
	"""정답을 받을 때마다 첫 자세 기준으로 다시 낸다."""
	rclpy.init()
	node = rclpy.create_node('truth_odom')
	pub = node.create_publisher(Odometry, '/odom', 10)
	tf = TransformBroadcaster(node)
	origin: dict = {}

	def on_truth(msg: Odometry) -> None:
		p = msg.pose.pose
		yaw = yaw_of(p.orientation)
		if not origin:
			origin.update(x=p.position.x, y=p.position.y, yaw=yaw)
		c, s = math.cos(-origin['yaw']), math.sin(-origin['yaw'])
		dx, dy = p.position.x - origin['x'], p.position.y - origin['y']
		x, y = c * dx - s * dy, s * dx + c * dy
		a = yaw - origin['yaw']
		stamp = node.get_clock().now().to_msg()
		out = Odometry()
		out.header.stamp = stamp
		out.header.frame_id = 'odom'
		out.child_frame_id = 'base_footprint'
		out.pose.pose.position.x, out.pose.pose.position.y = x, y
		out.pose.pose.orientation.z = math.sin(a / 2)
		out.pose.pose.orientation.w = math.cos(a / 2)
		pub.publish(out)
		t = TransformStamped()
		t.header = out.header
		t.child_frame_id = 'base_footprint'
		t.transform.translation.x, t.transform.translation.y = x, y
		t.transform.rotation = out.pose.pose.orientation
		tf.sendTransform(t)

	node.create_subscription(Odometry, topics.TOPIC_GROUND_TRUTH, on_truth, 50)
	rclpy.spin(node)


if __name__ == '__main__':
	main()
