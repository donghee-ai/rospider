#!/usr/bin/env python3
"""몸이 기울어 바닥을 맞은 라이다 빔을 지운다: /scan + /imu_level → /scan_level.

**launch에서 뺐다 (실험-0022).** SLAM 입력으로 쓰면 제자리 회전에서 지도가 돌았다 —
같은 기록 재생, 참값 오도메트리로 시작 회전 뒤 map→odom −12°(`/scan`이면 +1.6°), 전체
지도도 `/scan`이 나았다. 바닥 빔 문제는 매칭 벌점(slam_legged.yaml)으로 덜 아프다. 따로
띄워 볼 때만 쓴다 (`/imu_level`은 gain 0.01 madgwick을 함께 띄워야 한다).

다리 로봇은 걸을 때 롤·피치가 1~1.6° 흔들린다. 라이다가 바닥 위 약 0.10 m라
아래로 1.6° 기운 빔은 3.6 m 앞 바닥을 맞는다. 그 점은 로봇을 따라다니는 가짜 벽이
되어 SLAM 스캔 매칭과 AMCL을 끌고 간다 (이슈-0006). 빔마다 지금 자세로 바닥에 닿는
거리를 셈해, 그 거리의 MARGIN배보다 멀리 잰 빔을 무한대(못 봄)로 바꾼다.

    /scan (laser_filters) ─┐
    /imu_level ────────────┴→ scan_level_node → /scan_level → slam_toolbox, AMCL

`/imu_level`은 두 번째 madgwick(gain 0.01)다. 공식 `/imu`(gain 0.1)는 걸음 가속도에
끌려 기울기가 ±0.8° 틀리고, 0.01은 자이로를 더 믿어 중앙 0.19°로 따라간다
(1.3 s 주기로 0.1°↔1.5°를 오가는 기울기, 기록 재생).

IMU 장착 회전은 TF(lidar_frame ← imu_link)에서 읽는다 — 공식 URDF는 imu_link를
요 −90°로 붙인다. 라이다 높이는 파라미터다 (시뮬 0.10 m, 실기체 실측 전 추정).

    ros2 run rospider_navigation scan_level_node --selftest
"""
import math
import sys
from typing import Final

import numpy as np

# 바닥까지 거리의 이 배보다 멀면 바닥으로 본다. madgwick(gain 0.01)가 기울기를 참값보다
# 약 20% 작게 잡아 0.8이면 거의 못 지운다(0.03%). 0.7 → 5.2%, 0.6 → 18.6%
# (참값 기울기·0.8은 7.8%, 기록 재생 90 s)
MARGIN: Final[float] = 0.7


def floor_ranges(
	up: np.ndarray, angles: np.ndarray, height: float
) -> np.ndarray:
	"""빔마다 바닥에 닿는 거리 [m] (위로 향하면 inf).

	up: 라이다 틀에서 본 월드 위쪽 단위 벡터. 빔 (cos a, sin a, 0)의 위쪽 성분이
	음수면 height / −성분 만큼 가서 바닥을 맞는다.
	"""
	rise = up[0] * np.cos(angles) + up[1] * np.sin(angles)
	with np.errstate(divide='ignore'):
		return np.where(rise < 0, height / -rise, np.inf)


def up_in_imu(q: tuple[float, float, float, float]) -> np.ndarray:
	"""IMU 자세 쿼터니언 (x, y, z, w) → IMU 틀에서 본 월드 위쪽 (회전행렬 3행)."""
	x, y, z, w = q
	return np.array([
		2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)
	])


def rotation(q: tuple[float, float, float, float]) -> np.ndarray:
	"""쿼터니언 (x, y, z, w) → 3×3 회전행렬."""
	x, y, z, w = q
	return np.array([
		[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
		[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
		[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
	])


def selftest() -> None:
	"""바닥 거리·장착 회전."""
	angles = np.array([0.0, math.pi / 2, math.pi])
	# 앞으로 1° 숙임: 위쪽이 라이다 틀에서 −x로 기운다
	tilt = math.radians(1.0)
	up = np.array([-math.sin(tilt), 0.0, math.cos(tilt)])
	ranges = floor_ranges(up, angles, 0.1)
	assert abs(ranges[0] - 0.1 / math.sin(tilt)) < 1e-6  # 앞 5.7 m
	assert ranges[1] > 1e3  # 옆은 아주 멀리
	assert ranges[2] == np.inf  # 뒤는 안 닿음
	# 수평이면 전부 inf
	assert np.all(floor_ranges(np.array([0, 0, 1.0]), angles, 0.1) == np.inf)
	# 요 −90°로 붙은 IMU: 몸이 앞으로 숙이면 IMU 틀에서는 +y로 기운다
	s = math.sin(-math.pi / 4)
	mount = rotation((0.0, 0.0, s, math.cos(-math.pi / 4)))  # 라이다 ← IMU
	up_imu = mount.T @ up
	assert np.allclose(mount @ up_imu, up)
	assert up_imu[1] < 0 and abs(up_imu[0]) < 1e-9
	print('selftest OK')


def main() -> int:
	"""노드 진입점."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	import rclpy
	import tf2_ros
	from rclpy.node import Node
	from rclpy.qos import qos_profile_sensor_data
	from sensor_msgs.msg import Imu, LaserScan

	rclpy.init()
	node = Node('scan_level_node')
	height = node.declare_parameter('lidar_height', 0.10).value
	margin = node.declare_parameter('margin', MARGIN).value
	pub = node.create_publisher(LaserScan, '/scan_level', 10)
	tf_buffer = tf2_ros.Buffer()
	tf2_ros.TransformListener(tf_buffer, node)
	state: dict = {'up_imu': None, 'imu_frame': None, 'mount': None}

	def on_imu(msg: Imu) -> None:
		"""최근 IMU 자세만 둔다."""
		o = msg.orientation
		state['up_imu'] = up_in_imu((o.x, o.y, o.z, o.w))
		state['imu_frame'] = msg.header.frame_id

	def on_scan(msg: LaserScan) -> None:
		"""바닥 빔을 지워 낸다. 자세를 모르면 그대로 넘긴다."""
		if state['up_imu'] is not None and state['mount'] is None:
			try:
				r = tf_buffer.lookup_transform(
					msg.header.frame_id, state['imu_frame'], rclpy.time.Time()
				).transform.rotation
				state['mount'] = rotation((r.x, r.y, r.z, r.w))
			except tf2_ros.TransformException as error:
				node.get_logger().warn(
					f'IMU 장착 TF를 아직 못 읽음 — 스캔을 그대로 넘긴다: {error}',
					throttle_duration_sec=5.0
				)
		if state['mount'] is not None:
			ranges = np.array(msg.ranges)
			index = np.arange(len(ranges))
			angles = msg.angle_min + index * msg.angle_increment
			up = state['mount'] @ state['up_imu']
			floor = floor_ranges(up, angles, height)
			ranges[np.isfinite(ranges) & (ranges > margin * floor)] = np.inf
			msg.ranges = ranges.tolist()
		pub.publish(msg)

	node.create_subscription(
		Imu, '/imu_level', on_imu, qos_profile_sensor_data
	)
	node.create_subscription(
		LaserScan, '/scan', on_scan, qos_profile_sensor_data
	)
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	return 0


if __name__ == '__main__':
	sys.exit(main())
