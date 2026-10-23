#!/usr/bin/env python3
"""영상 토픽 한 장을 JPEG로 저장한다 (선택: 정규화 상자 그린 사본도).

원본: Hiwonder/OpenClaw skills/ros2-cam-subscribe/scripts/subscribe_and_save.py
(기본 토픽만 ROSpider 공식 이름 /depth_cam/rgb/image_raw로).
"""
import argparse
import pathlib
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from rospider_virtual_hw import topics

DEFAULT_TOPIC = topics.TOPIC_RGB
DEFAULT_DIR = '~/.openclaw/workspace/images'


class OneFrame(Node):
	"""첫 프레임 하나만 받는다."""

	def __init__(self, topic: str) -> None:
		super().__init__('image_saver')
		self.frame = None
		self._bridge = CvBridge()
		self.create_subscription(Image, topic, self.image_callback, 1)

	def image_callback(self, msg: Image) -> None:
		"""첫 프레임을 BGR로 담는다."""
		if self.frame is None:
			self.frame = self._bridge.imgmsg_to_cv2(msg, 'bgr8')


def draw_box(image: np.ndarray, xyxy: list[float]) -> np.ndarray:
	"""정규화 상자를 초록으로 그린다."""
	height, width = image.shape[:2]
	x0, y0 = int(xyxy[0] * width), int(xyxy[1] * height)
	x1, y1 = int(xyxy[2] * width), int(xyxy[3] * height)
	cv2.rectangle(image, (x0, y0), (x1, y1), (0, 255, 0), 3)
	return image


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('--topic', default=DEFAULT_TOPIC)
	parser.add_argument('--output-dir', default=DEFAULT_DIR)
	parser.add_argument('--timeout', type=float, default=5.0)
	parser.add_argument('--xyxy', default='',
		help='정규화 상자 xmin,ymin,xmax,ymax')
	args = parser.parse_args()
	out = pathlib.Path(args.output_dir).expanduser()
	out.mkdir(parents=True, exist_ok=True)
	rclpy.init()
	node = OneFrame(args.topic)
	deadline = time.monotonic() + args.timeout
	try:
		while rclpy.ok() and node.frame is None:
			if time.monotonic() > deadline:
				print(f'{args.topic}에서 {args.timeout}s 동안 영상 없음',
					file=sys.stderr)
				return 1
			rclpy.spin_once(node, timeout_sec=0.1)
		stamp = time.strftime('%Y%m%d_%H%M%S')
		path = out / f'{stamp}.jpg'
		cv2.imwrite(str(path), node.frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
		print(f'SAVED:{path}')
		if args.xyxy:
			box = [float(v) for v in args.xyxy.split(',')]
			marked = out / f'{stamp}_marked.jpg'
			cv2.imwrite(str(marked), draw_box(node.frame.copy(), box))
			print(f'SAVED_MARKED:{marked}')
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
