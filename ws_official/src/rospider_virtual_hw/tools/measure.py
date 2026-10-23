#!/usr/bin/env python3
"""공식 예제 하나를 돌리고 그동안 몸이 어떻게 움직였나를 시뮬 참값으로 잰다.

    python3 measure.py [--settle 3] -- ros2 run example tripod_gait

몸 자세(x, y, 높이, 롤·피치·요)를 처음·끝·가장 큰 값으로 낸다. 예제는 공식 그대로 돈다.
"""
import argparse
import math
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rospider_virtual_hw import topics


def euler(q: object) -> tuple[float, float, float]:
	"""쿼터니언 → (롤, 피치, 요) °."""
	roll = math.atan2(
		2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)
	)
	pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
	yaw = math.atan2(
		2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
	)
	return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def main() -> None:
	"""예제를 돌리며 참값을 모은다."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('--settle', type=float, default=3.0)
	parser.add_argument('--timeout', type=float, default=120.0)
	parser.add_argument('command', nargs=argparse.REMAINDER)
	args = parser.parse_args()
	command = args.command[1:] if args.command[:1] == ['--'] else args.command
	rclpy.init()
	node = rclpy.create_node('measure')
	samples: list = []

	def on_truth(msg: Odometry) -> None:
		p = msg.pose.pose.position
		samples.append((p.x, p.y, p.z, *euler(msg.pose.pose.orientation)))

	node.create_subscription(Odometry, topics.TOPIC_GROUND_TRUTH, on_truth, 50)
	while not samples:
		rclpy.spin_once(node, timeout_sec=0.1)
	process = subprocess.Popen(command)
	start = time.monotonic()
	while process.poll() is None and time.monotonic() - start < args.timeout:
		rclpy.spin_once(node, timeout_sec=0.05)
	if process.poll() is None:
		process.terminate()
	end = time.monotonic() + args.settle
	while time.monotonic() < end:
		rclpy.spin_once(node, timeout_sec=0.05)
	first, last = samples[0], samples[-1]
	print(f'명령: {" ".join(command)} ({time.monotonic() - start:.1f} s)')
	print(f'이동 {math.dist(first[:2], last[:2]) * 1000:.0f} mm '
		f'(x {1000 * (last[0] - first[0]):+.0f}, '
		f'y {1000 * (last[1] - first[1]):+.0f}), '
		f'요 {last[5] - first[5]:+.1f}°')
	print(f'높이 {first[2] * 1000:.0f} → {last[2] * 1000:.0f} mm '
		f'(범위 {min(s[2] for s in samples) * 1000:.0f}~'
		f'{max(s[2] for s in samples) * 1000:.0f})')
	print(f'롤 최대 {max(abs(s[3]) for s in samples):.1f}°, '
		f'피치 최대 {max(abs(s[4]) for s in samples):.1f}°')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
