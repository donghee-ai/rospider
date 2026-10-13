"""LD19 라이다 드라이버 대역 — 시뮬 스캔을 공식 드라이버가 내는 모양 그대로
바꾼다.

공식은 ``ldlidar_stl_ros2_node``를 ``peripherals/launch/include/ld19.launch.py``
설정으로 띄운다 (``laser_scan_dir: True``, ``enable_angle_crop_func: True``,
120°~240°, ``frame_id: lidar_frame``, → ``/scan_raw``). 그 드라이버의
``ToLaserscanMessagePublish``(ldrobotSensorTeam/ldlidar_stl_ros2,
``src/demo.cpp``)를 그대로 따른다.

- ``angle_min`` 0, ``angle_max`` 2π, ``angle_increment`` 2π/(N−1),
  N = 한 바퀴 점 수
- 점의 각 ``dir_angle``(라이다 기준 시계 방향, 0~360°)
  → ``index = ceil(각/증분)``, 반시계로 내므로 ``N − index − 1``.
  같은 칸에 둘이면 가까운 쪽
- 잘라 내는 120°~240°(뒤쪽)와 거리·세기가 0인 점(되돌아오지 않음)은 NaN
- 거리는 mm 정수에서 온다 (m로 나눈 값), ``range_min`` 0.02, ``range_max`` 25

시뮬 라이다(gz)는 반시계 −π~π 각도로 낸다. 각 빔을 라이다 시계 방향 각으로 바꿔 위 과정을 밟는다.
시각은 받은 순간의 시스템 시각 (공식 스택은 use_sim_time 없이 돈다 — ws_official/README.md).
라이다 0°가 ``lidar_frame`` +x라는 것은 공식 URDF의 장착 방향을 따른 것이다 (실물 미확인).
"""
import math
from typing import Final

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

CROP_MIN_DEG: Final[float] = 120.0
CROP_MAX_DEG: Final[float] = 240.0
RANGE_MIN: Final[float] = 0.02
RANGE_MAX: Final[float] = 25.0
FRAME: Final[str] = 'lidar_frame'


def to_ld19(scan: LaserScan, stamp: object) -> LaserScan:
	"""시뮬 스캔 하나를 LD19 드라이버 출력으로 (stamp: 받은 시각, 실물 드라이버처럼)."""
	n = len(scan.ranges)
	out = LaserScan()
	out.header.stamp = stamp
	out.header.frame_id = FRAME
	out.angle_min = 0.0
	out.angle_max = 2.0 * math.pi
	out.angle_increment = (out.angle_max - out.angle_min) / float(n - 1)
	out.scan_time = scan.scan_time
	out.time_increment = (
		scan.scan_time / float(n - 1) if scan.scan_time else 0.0
	)
	out.range_min = RANGE_MIN
	out.range_max = RANGE_MAX
	ranges = [math.nan] * n
	intensities = [math.nan] * n
	has_intensity = len(scan.intensities) == n
	for i, distance in enumerate(scan.ranges):
		ccw = scan.angle_min + i * scan.angle_increment  # 반시계, rad
		dir_deg = (-math.degrees(ccw)) % 360.0  # 라이다 각: 시계 방향
		mm = int(round(distance * 1000.0)) if math.isfinite(distance) else 0
		intensity = float(scan.intensities[i]) if has_intensity else 0.0
		value = mm / 1000.0
		if CROP_MIN_DEG <= dir_deg <= CROP_MAX_DEG or mm == 0:
			value, intensity = math.nan, math.nan
		index = int(math.ceil(math.radians(dir_deg) / out.angle_increment))
		index = n - index - 1  # laser_scan_dir: 반시계로
		if not 0 <= index < n:
			continue
		if math.isnan(ranges[index]) or (
			not math.isnan(value) and value < ranges[index]
		):
			ranges[index] = value
			intensities[index] = intensity
	out.ranges = ranges
	out.intensities = intensities
	return out


class Ld19Sim(Node):
	"""``/sim/scan`` → ``/scan_raw`` (LD19 모양)."""

	def __init__(self) -> None:
		super().__init__('LD19')
		self._pub = self.create_publisher(LaserScan, 'scan_raw', 10)
		self.create_subscription(
			LaserScan, '/sim/scan', self._on_scan, qos_profile_sensor_data
		)

	def _on_scan(self, msg: LaserScan) -> None:
		# 실물 드라이버는 시스템 시각을 찍는다 — 공식 노드는 모두 use_sim_time 없이 돈다
		self._pub.publish(to_ld19(msg, self.get_clock().now().to_msg()))


def main() -> None:
	"""노드를 띄운다."""
	rclpy.init()
	node = Ld19Sim()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
