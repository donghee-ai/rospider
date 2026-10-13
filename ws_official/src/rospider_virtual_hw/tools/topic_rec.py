#!/usr/bin/env python3
"""영상 토픽을 mp4로 녹화한다 (보고·강의 자료용).

공식 앱의 처리 결과(``/object_tracking/image_result`` 등)나
카메라(``/depth_cam/rgb/image_raw``)를
``--seconds`` 동안 받아, 받은 시각에 맞춰 ``--fps``로 채운다 (늦게 온 칸은 앞 장을 되풀이).

    python3 topic_rec.py /line_following/image_result /tmp/line_eye.mp4 \
        --seconds 25
"""
import argparse
import subprocess
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def to_bgr(msg: Image) -> np.ndarray:
	"""Image → BGR 배열 (rgb8·bgr8만)."""
	img = np.frombuffer(bytes(msg.data), np.uint8).reshape(
		msg.height, msg.width, -1
	)[..., :3]
	return img[..., ::-1] if msg.encoding == 'rgb8' else img


def main() -> None:
	"""받은 영상을 ffmpeg 파이프로 쓴다."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('topic')
	parser.add_argument('out')
	parser.add_argument('--seconds', type=float, default=20.0)
	parser.add_argument('--fps', type=int, default=10)
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('topic_rec')
	got: dict = {}
	node.create_subscription(
		Image, args.topic, lambda m: got.__setitem__('m', m),
		qos_profile_sensor_data,
	)
	while 'm' not in got:
		rclpy.spin_once(node, timeout_sec=0.1)
	first = to_bgr(got['m'])
	h, w = first.shape[:2]
	ff = subprocess.Popen(
		[
			'ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo',
			'-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', str(args.fps),
			'-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '25',
			'-pix_fmt', 'yuv420p', '-movflags', '+faststart', args.out,
		],
		stdin=subprocess.PIPE,
	)
	frame = first
	start = time.time()
	n = 0
	while time.time() - start < args.seconds:
		rclpy.spin_once(node, timeout_sec=0.01)
		if 'm' in got:
			img = to_bgr(got.pop('m'))
			if img.shape[:2] == (h, w):
				frame = img
		while n < (time.time() - start) * args.fps:
			ff.stdin.write(np.ascontiguousarray(frame).tobytes())
			n += 1
	ff.stdin.close()
	ff.wait()
	print(f'{args.out}: {n}장, {w}x{h}')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
