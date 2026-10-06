#!/usr/bin/env python3
"""Gazebo에 띄운 ROSpider가 제대로 도는지 한 번에 확인한다.

토픽 네 개를 한 노드에서 동시에 세어 초당 수신량을 낸다. 카메라는 영상이
**한 색이 아닌지**도 본다 — 렌더러(ogre)가 빈 장면을 그려 배경색만 나와도
토픽은 15 Hz로 잘 나와 한참 몰랐다.
`ros2 topic hz`를 여러 번 돌리면 매번 노드를 새로 띄우느라 디스커버리
시간이 섞여 숫자가 들쭉날쭉해진다. 그래서 세는 노드를 하나만 쓴다.

사용법:
    python3 gz_check.py [측정초]
"""
import functools
import sys
import time
from typing import Any, Final

import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, LaserScan

TOPIC_JOINT_STATES: Final[str] = '/joint_states'
TOPIC_IMU: Final[str] = '/imu_corrected'  # 실기체 이름 (gazebo.launch.py)
TOPIC_SCAN: Final[str] = '/scan_raw'
TOPIC_RGB_IMAGE: Final[str] = '/depth_cam/rgb/image_raw'

# (토픽, 타입, 최소 기대 Hz). 최소값은 실측을 보고 낮게 잡은 하한이다
TOPICS: Final[list[tuple[str, type, float]]] = [
	(TOPIC_JOINT_STATES, JointState, 20.0),
	(TOPIC_IMU, Imu, 3.0),
	(TOPIC_SCAN, LaserScan, 0.2),
	(TOPIC_RGB_IMAGE, Image, 3.0),
]
WARMUP_SEC: Final[float] = 2.0
# 영상 밝기 표준편차가 이보다 작으면 빈 화면으로 본다
BLANK_STD: Final[float] = 1.0
DEFAULT_SECONDS: Final[float] = 10.0


class TopicCounterNode(Node):
	"""TOPICS의 토픽마다 받은 메시지 수를 센다.

	Attributes:
	    counts: 토픽 이름 → 받은 메시지 수.
	"""

	def __init__(self) -> None:
		super().__init__('rospider_sim_check')
		self.counts: dict[str, int] = {}
		self.last_image: Image | None = None
		for topic, msg_type, _ in TOPICS:
			self.counts[topic] = 0
			self.create_subscription(
				msg_type, topic,
				functools.partial(self.topic_callback, topic=topic),
				qos_profile_sensor_data
			)

	def topic_callback(self, msg: Any, topic: str) -> None:
		"""메시지 하나를 받을 때마다 그 토픽의 수를 1 올린다.

		Args:
		    msg: 받은 메시지 (내용은 안 본다).
		    topic: 메시지가 온 토픽 이름.
		"""
		self.counts[topic] += 1
		if topic == TOPIC_RGB_IMAGE:
			self.last_image = msg


def main(seconds: float) -> int:
	"""토픽 수신량을 재서 기준과 비교한다.

	Args:
	    seconds: 측정 시간 [s] (워밍업 2초 제외).

	Returns:
	    모든 토픽이 기준을 넘으면 0, 아니면 1.
	"""
	rclpy.init()
	node = TopicCounterNode()
	try:
		# 디스커버리와 첫 연결에 시간이 걸린다. 2초는 버린다
		end_warmup = node.get_clock().now().nanoseconds * 1e-9 + WARMUP_SEC
		while node.get_clock().now().nanoseconds * 1e-9 < end_warmup:
			rclpy.spin_once(node, timeout_sec=0.1)
		for topic in node.counts:
			node.counts[topic] = 0

		started = time.time()
		while time.time() - started < seconds:
			rclpy.spin_once(node, timeout_sec=0.1)
		elapsed = time.time() - started

		failed = []
		print(f'{elapsed:.1f}초 측정')
		if node.last_image is not None:
			spread = float(np.frombuffer(node.last_image.data, np.uint8).std())
			is_blank = spread < BLANK_STD
			print(
				f'  {"빈화면" if is_blank else "OK "} 카메라 영상 밝기 편차 {spread:.1f}'
			)
			if is_blank:
				failed.append('카메라 영상 (한 색)')
		for topic, _, minimum in TOPICS:
			rate = node.counts[topic] / elapsed
			mark = 'OK ' if rate >= minimum else '낮음'
			print(f'  {mark} {topic:28} {rate:7.2f} Hz  (최소 {minimum} Hz)')
			if rate < minimum:
				failed.append(topic)
	finally:
		node.destroy_node()
		rclpy.shutdown()

	if failed:
		print(f'기준 미달: {", ".join(failed)}')
		return 1
	print('OK')
	return 0


if __name__ == '__main__':
	sys.exit(main(float(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_SECONDS))
