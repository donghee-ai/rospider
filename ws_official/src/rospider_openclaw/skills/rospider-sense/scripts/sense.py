#!/usr/bin/env python3
"""라이다·IMU 한눈에 — 구역별 가장 가까운 거리와 몸 기울기를 JSON 한 줄로.

공식 토픽만 읽는다: /scan (앞 = 배열 0, 반시계, 뒤 120~240°는 NaN),
/imu (madgwick 자세, imu_link는 몸통에 yaw −90°로 달려 있어 roll·pitch를
몸 기준으로 되돌린다 — docs/2-우리가한것/TF점검.md).
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from rospider_virtual_hw import topics

SECTOR_HALF_DEG = 30.0


def sector_min(scan: LaserScan, center_deg: float) -> float | None:
	"""중심 각 ±30° 안의 가장 가까운 유효 거리 (m)."""
	best = None
	for index, value in enumerate(scan.ranges):
		angle = math.degrees(scan.angle_min + index * scan.angle_increment)
		delta = (angle - center_deg + 180.0) % 360.0 - 180.0
		if abs(delta) > SECTOR_HALF_DEG:
			continue
		if not math.isfinite(value) or value < scan.range_min:
			continue
		if best is None or value < best:
			best = value
	return best


def body_roll_pitch(imu: Imu) -> tuple[float, float]:
	"""IMU 자세 → 몸 기준 roll·pitch (도). imu_link yaw −90° 보정."""
	q = imu.orientation
	# 쿼터니언 → 중력 방향 (센서 틀)
	gx = 2.0 * (q.x * q.z - q.w * q.y)
	gy = 2.0 * (q.w * q.x + q.y * q.z)
	gz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z
	# 센서 x = 몸 −y, 센서 y = 몸 x (yaw −90°)
	bx, by = gy, -gx
	pitch = math.degrees(math.atan2(-bx, math.hypot(by, gz)))
	roll = math.degrees(math.atan2(by, gz))
	return roll, pitch


class Sense(Node):
	"""한 번씩만 받는다."""

	def __init__(self) -> None:
		super().__init__('rospider_sense')
		self.scan: LaserScan | None = None
		self.imu: Imu | None = None
		self.create_subscription(
			LaserScan, topics.TOPIC_SCAN, self.scan_callback, 1)
		self.create_subscription(Imu, topics.TOPIC_IMU, self.imu_callback, 1)

	def scan_callback(self, msg: LaserScan) -> None:
		"""최근 스캔."""
		self.scan = msg

	def imu_callback(self, msg: Imu) -> None:
		"""최근 IMU."""
		self.imu = msg


def main() -> int:
	"""명령행."""
	rclpy.init()
	node = Sense()
	deadline = time.monotonic() + 5.0
	try:
		while rclpy.ok() and (node.scan is None or node.imu is None):
			if time.monotonic() > deadline:
				print('/scan 또는 /imu 없음 — 로봇 스택이 떠 있나?', file=sys.stderr)
				return 1
			rclpy.spin_once(node, timeout_sec=0.1)
		roll, pitch = body_roll_pitch(node.imu)
		out = {
			'front_m': sector_min(node.scan, 0.0),
			'left_m': sector_min(node.scan, 90.0),
			'right_m': sector_min(node.scan, -90.0),
			'roll_deg': round(roll, 1),
			'pitch_deg': round(pitch, 1),
			'yaw_rate_dps': round(
				math.degrees(node.imu.angular_velocity.z), 1),
		}
		out = {k: (round(v, 2) if isinstance(v, float) else v)
			for k, v in out.items()}
		print(json.dumps(out))
		return 0
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	sys.exit(main())
