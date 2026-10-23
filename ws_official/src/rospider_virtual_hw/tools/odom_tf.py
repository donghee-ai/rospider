#!/usr/bin/env python3
"""기록 재생용: ``/odom`` → TF(odom → base_footprint), 첫 참값 자세를 파일로.

    python3 odom_tf.py [첫 자세를 적을 파일]

기록(bag)에는 TF 대신 ``/odom``만 넣어 두므로 (판 중 AMCL·SLAM의 map→odom이 섞이지
않게), 재생할 때 이 노드가 EKF 자세를 TF로 되돌린다. 시뮬 시각(``/clock``)으로 돈다.
``/sim/ground_truth``의 첫 자세(x y yaw)는 map_check ``--start`` 값이다.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from rospider_virtual_hw import topics


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw [rad]."""
	return math.atan2(
		2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
	)


class OdomTf(Node):
	"""/odom을 TF로, 첫 참값을 파일로."""

	def __init__(self, start_file: str) -> None:
		super().__init__(
			'odom_tf', parameter_overrides=[
				rclpy.parameter.Parameter('use_sim_time', value=True)
			]
		)
		self._tf = TransformBroadcaster(self)
		self._start_file = start_file
		self.create_subscription(Odometry, '/odom', self._on_odom, 50)
		self.create_subscription(
			Odometry, topics.TOPIC_GROUND_TRUTH, self._on_truth, 10
		)

	def _on_odom(self, msg: Odometry) -> None:
		t = TransformStamped()
		t.header = msg.header
		t.child_frame_id = msg.child_frame_id or 'base_footprint'
		p = msg.pose.pose
		t.transform.translation.x = p.position.x
		t.transform.translation.y = p.position.y
		t.transform.translation.z = p.position.z
		t.transform.rotation = p.orientation
		self._tf.sendTransform(t)

	def _on_truth(self, msg: Odometry) -> None:
		if not self._start_file:
			return
		p = msg.pose.pose
		with open(self._start_file, 'w') as f:
			f.write(f'{p.position.x:.4f} {p.position.y:.4f} '
				f'{yaw_of(p.orientation):.4f}\n')
		self._start_file = ''


def main() -> None:
	"""노드를 띄운다."""
	rclpy.init()
	node = OdomTf(sys.argv[1] if len(sys.argv) > 1 else '')
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
