#!/usr/bin/env python3
"""시뮬판 LAB 색 값 재기 — 공식 lab_tool이 만드는 ``lab_config.yaml``의 시뮬 대역.

공식 색 앱(물체 추적·라인 추종·색 인식·집기)은 ``/home/ubuntu/software/lab_tool/lab_config.yaml``의
``lab.Stereo.<색>.min/max``([L, a, b], OpenCV 8비트 LAB)를 읽는다.
실물에서는 그 현장 조명에서 Hiwonder
lab_tool로 만든다 — 저장소에는 없다. 여기서는 시뮬 조명에서 공식 카메라 토픽으로 잰다.

    python3 lab_measure.py red --write <yaml>     # 화면에서 빨간 화소를 골라 잰다

색마다 RGB 비율로 화소를 고르고 (``pick``), 그 화소들의 LAB 2~98 % 구간에 ``--margin``을 더한다.
공식 코드처럼 ``cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB)``로 바꾼다.
"""
import argparse
import pathlib
from typing import Final

import cv2
import numpy as np
import rclpy
import yaml
from sensor_msgs.msg import Image
from rospider_virtual_hw import topics

CAMERA: Final[str] = 'Stereo'  # 공식 코드가 깊이 카메라(aurora)일 때 쓰는 키
MIN_PIXELS: Final[int] = 30


def pick(rgb: np.ndarray, color: str) -> np.ndarray:
	"""색 이름 → 그 색으로 보이는 화소 마스크 (RGB 비율)."""
	r, g, b = (rgb[..., i].astype(float) for i in range(3))
	rules = {
		'red': (r > 80) & (r > 2.0 * g) & (r > 2.0 * b),
		'green': (g > 60) & (g > 1.6 * r) & (g > 1.3 * b),
		'blue': (b > 60) & (b > 1.6 * r) & (b > 1.3 * g),
		'black': (np.maximum(np.maximum(r, g), b) < 60),
	}
	return rules[color]


def main() -> None:
	"""영상 한 장으로 한 색을 잰다."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('color', choices=('red', 'green', 'blue', 'black'))
	parser.add_argument('--margin', type=int, default=10)
	parser.add_argument('--write', help='합쳐 쓸 lab_config.yaml')
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('lab_measure')
	got: dict = {}
	node.create_subscription(
		Image, topics.TOPIC_RGB, lambda m: got.setdefault('m', m), 1)
	while 'm' not in got:
		rclpy.spin_once(node, timeout_sec=0.1)
	msg = got['m']
	rgb = np.frombuffer(bytes(msg.data), np.uint8).reshape(
		msg.height, msg.width, -1
	)[..., :3]
	mask = pick(rgb, args.color)
	count = int(mask.sum())
	if count < MIN_PIXELS:
		raise SystemExit(f'{args.color}: 화소 {count}개 — 카메라에 안 보인다')
	lab = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2LAB)[mask]
	low = np.percentile(lab, 2, axis=0) - args.margin
	high = np.percentile(lab, 98, axis=0) + args.margin
	entry = {
		'min': [int(max(0, v)) for v in low],
		'max': [int(min(255, v)) for v in high],
	}
	print(f'{args.color}: 화소 {count}개, min {entry["min"]}, max {entry["max"]}')
	if args.write:
		path = pathlib.Path(args.write)
		data = yaml.safe_load(path.read_text()) if path.exists() else None
		data = data or {}
		data.setdefault('lab', {}).setdefault(CAMERA, {})[args.color] = entry
		path.write_text(yaml.safe_dump(data, sort_keys=True))
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
