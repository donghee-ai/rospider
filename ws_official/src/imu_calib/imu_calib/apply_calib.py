"""``imu_calib apply_calib`` — 가속도 보정과 시작 때 자이로 편향 빼기.

공식 ``peripherals/launch/imu_filter.launch.py``가 이 이름으로 부른다
(``raw`` ← ``ros_robot_controller/imu_raw``, ``corrected`` → ``imu_corrected``,
``calib_file`` = ``peripherals/config/imu_calib.yaml``). 공식 이미지에 든
ROS 2 포트는 공개돼 있지 않고, 보정 파일 형식(``SM`` 9개·``bias`` 3개)이
원본 dpkoch/imu_calib(ROS 1)와 같아 그 계산을 따른다.

- 가속도: ``SM · raw − bias`` (SM은 행 우선)
- 자이로: 큰 요동을 뺀 처음 ``gyro_calib_samples``개(기본 500 = 10 s)를 평균 내
  편향으로 두고 뺀다. 그동안은 내지 않는다
  (로봇이 가만히 있어야 한다 — 실물과 같다)
"""
import math

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


GRAVITY = 9.80665


class ApplyCalib(Node):
	"""raw → corrected."""

	def __init__(self) -> None:
		super().__init__('apply_calib')
		path = self.declare_parameter('calib_file', 'imu_calib.yaml').value
		self._is_gyro_calib = self.declare_parameter(
			'calibrate_gyros', True
		).value
		self._samples = int(
			self.declare_parameter('gyro_calib_samples', 500).value
		)
		queue = int(self.declare_parameter('queue_size', 5).value)
		with open(path, encoding='utf-8') as file:
			data = yaml.safe_load(file)
		self._sm = np.array(data['SM'], dtype=float).reshape(3, 3)
		self._bias = np.array(data['bias'], dtype=float)
		# 시뮬 시작 때는 로봇이 순간이동·착지하며 크게 요동한다 — 그 샘플(자이로 0.3 rad/s 넘음,
		# 가속도가 g에서 3 m/s² 넘게 벗어남)만 버리고 나머지를 N개(기본 500 = 10 s) 평균한다.
		# 서 있어도 서보 떨림으로 0.02 rad/s쯤은 늘 흔들려, "연속으로 가만히" 조건은 영원히 못 채운다
		# (2026-10-13 묶음 7에서 IMU가 아예 안 나왔다). 실물 공식 포트는 처음 N개를 그냥 평균한다
		self._still_gyro = float(
			self.declare_parameter('still_gyro_rad_s', 0.3).value
		)
		self._still_accel = float(
			self.declare_parameter('still_accel_m_s2', 3.0).value
		)
		self._max_bias = float(
			self.declare_parameter('max_bias_rad_s', 0.004).value
		)
		self._gyro_sum = np.zeros(3)
		self._gyro_count = 0
		self._skipped = 0
		self._gyro_bias = np.zeros(3)
		self._pub = self.create_publisher(Imu, 'corrected', queue)
		self.create_subscription(
			Imu, 'raw', self._on_raw, qos_profile_sensor_data
		)
		if self._is_gyro_calib:
			self.get_logger().info(
				f'자이로 편향을 잡는다 — {self._samples}개 동안 가만히'
			)

	def _on_raw(self, msg: Imu) -> None:
		w = msg.angular_velocity
		if self._is_gyro_calib:
			a0 = msg.linear_acceleration
			is_still = (
				math.hypot(w.x, w.y, w.z) < self._still_gyro
				and abs(math.hypot(a0.x, a0.y, a0.z) - GRAVITY)
				< self._still_accel
			)
			if not is_still:
				self._skipped += 1   # 큰 요동은 버린다 (처음부터 다시 모으지는 않는다)
				return
			self._gyro_sum += (w.x, w.y, w.z)
			self._gyro_count += 1
			if self._gyro_count >= self._samples:
				mean = self._gyro_sum / self._gyro_count
				self._gyro_sum = np.zeros(3)
				self._gyro_count = 0
				if np.abs(mean).max() > self._max_bias:
					# 자세를 잡으며 천천히 기우는 중 — 편향(0.001 rad/s)보다 큰 평균은 버리고 다시 모은다
					self.get_logger().info(
						f'자이로 평균 {mean.round(5).tolist()} rad/s — '
						f'아직 움직여 다시 잰다'
					)
					return
				self._gyro_bias = mean
				self._is_gyro_calib = False
				self.get_logger().info(
					f'자이로 편향 {self._gyro_bias.round(5).tolist()} rad/s '
					f'(움직여서 버린 샘플 {self._skipped}개)'
				)
			return
		a = msg.linear_acceleration
		accel = self._sm @ np.array((a.x, a.y, a.z)) - self._bias
		a.x, a.y, a.z = (float(v) for v in accel)
		w.x -= float(self._gyro_bias[0])
		w.y -= float(self._gyro_bias[1])
		w.z -= float(self._gyro_bias[2])
		self._pub.publish(msg)


def main() -> None:
	"""노드를 띄운다."""
	rclpy.init()
	node = ApplyCalib()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
