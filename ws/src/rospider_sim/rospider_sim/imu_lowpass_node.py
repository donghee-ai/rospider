#!/usr/bin/env python3
"""시뮬 IMU를 실기체 IMU 칩처럼 낸다: 빠르게 받아 평균 내 50 Hz로.

    /imu_sim (gz IMU, 250 Hz) ─→ 이 노드 ─→ /imu_corrected (50 Hz)

왜 필요한가: gz IMU는 갱신마다 **순간값 하나**만 뽑는다 (저역 통과 없음,
gz-sensors #490). 50 Hz 보행 명령과 50 Hz IMU가 같은 위상에 묶여, 제자리
회전에서 자이로 적분이 참값의 141%가 됐다 (보행 47 Hz 또는 IMU 250 Hz면
99~100%). 실제 IMU 칩은 내부에서 kHz로 재고 저역 통과 필터를 거쳐 낸다.
그래서 gz IMU를 250 Hz로 받아 5개씩 평균 내 실기체와 같은 50 Hz로 낸다.

시작할 때 자이로 편향도 뺀다. 실기체 체인(`imu_calib` `apply_calib`)이 하는 일이다:
멈춰 있는 동안 100개를 평균 내 편향으로 잡는다 (원본 imu_calib `calibrate_gyros`
기본 true, `gyro_calib_samples` 100 — Hiwonder ROS 2 판이 같다는 건 추정).
실기체는 전원을 켤 때 가만히 있지만, 시뮬은 스폰 뒤 떨어지고 제어기가 다리를 잡으며
흔들린다. 그래서 **최근 100개가 0.004 rad/s 안에 모일 때** 잡는다 (시간으로 자르면
흔들림에 걸려 편향을 10배로 잡았다). 잡기 전에는 빼지 않고 낸다.
축마다 따로 잡는다: 선 채로 x축만 0.025 rad/s 폭으로 흔들리는 시뮬이 있어 "모든 축"
조건을 끝내 못 채웠고, 빠지지 않은 z 편향 −0.0016 rad/s가 27분에 yaw −144°를 쌓았다
(EKF가 rf2o 회전율을 섞을 땐 일부 가려졌다).
안 빼면 시뮬 자이로 편향(약 0.0006 rad/s)이 5분 걷기에 yaw 10°를 쌓았다
(실험-0011).

실기체에선 이 노드를 쓰지 않는다 (칩과 apply_calib가 이미 한다).
"""
import sys
from typing import Final

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

NODE_NAME: Final[str] = 'imu_lowpass_node'
TOPIC_IN: Final[str] = '/imu_sim'
TOPIC_OUT: Final[str] = '/imu_corrected'  # 실기체 드라이버 이름 그대로
# 5개 평균 뒤 자이로 잡음 σ ≈ 0.00045 rad/s. 100개 폭은 약 ±3σ → 0.004 안
STILL_SPREAD: Final[float] = 0.004  # rad/s


class ImuLowpassNode(Node):
	"""IMU 샘플 N개를 평균 내 한 번 내는 노드."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)
		self.declare_parameter('decimation', 5)  # 250 Hz → 50 Hz
		self._decimation = int(self.get_parameter('decimation').value)
		self.declare_parameter('gyro_calib_samples', 100)
		self._calib_size = int(self.get_parameter('gyro_calib_samples').value)
		self._calib: list[Imu] = []
		self._gyro_bias: list[float | None] = [None, None, None]  # x, y, z
		self._window: list[Imu] = []
		self._pub = self.create_publisher(Imu, TOPIC_OUT, 10)
		self._sub = self.create_subscription(
			Imu, TOPIC_IN, self.imu_callback, 50
		)

	def imu_callback(self, msg: Imu) -> None:
		"""샘플을 모으고, 다 차면 평균을 낸다."""
		self._window.append(msg)
		if len(self._window) < self._decimation:
			return
		out = average(self._window)
		self._window = []
		if None in self._gyro_bias:
			self._calib = (self._calib + [out])[-self._calib_size:]
			if len(self._calib) == self._calib_size:
				for index, axis in enumerate('xyz'):
					if self._gyro_bias[index] is None and is_still(
						self._calib, axis
					):
						self._gyro_bias[index] = gyro_mean(self._calib)[index]
						self.get_logger().info(
							f'자이로 {axis} 편향 {self._gyro_bias[index]} rad/s'
						)
		for axis, bias in zip('xyz', self._gyro_bias):
			value = getattr(out.angular_velocity, axis)
			setattr(out.angular_velocity, axis, value - (bias or 0.0))
		self._pub.publish(out)


def average(samples: list[Imu]) -> Imu:
	"""각속도·가속도는 평균, 자세·헤더는 마지막 샘플."""
	out = Imu()
	last = samples[-1]
	out.header = last.header
	out.orientation = last.orientation
	out.orientation_covariance = last.orientation_covariance
	out.angular_velocity_covariance = last.angular_velocity_covariance
	out.linear_acceleration_covariance = last.linear_acceleration_covariance
	count = len(samples)
	for field in ('angular_velocity', 'linear_acceleration'):
		target = getattr(out, field)
		for axis in 'xyz':
			value = sum(getattr(getattr(s, field), axis) for s in samples)
			setattr(target, axis, value / count)
	return out


def is_still(samples: list[Imu], axis: str) -> bool:
	"""그 축의 각속도 폭(최대-최소)이 STILL_SPREAD 안인가."""
	values = [getattr(s.angular_velocity, axis) for s in samples]
	return max(values) - min(values) <= STILL_SPREAD


def gyro_mean(samples: list[Imu]) -> tuple[float, float, float]:
	"""멈춰 있는 동안의 각속도 평균 = 자이로 편향."""
	count = len(samples)
	return tuple(
		sum(getattr(s.angular_velocity, axis) for s in samples) / count
		for axis in 'xyz'
	)


def selftest() -> None:
	"""평균이 맞는지 본다."""
	samples = []
	for i in range(5):
		msg = Imu()
		msg.angular_velocity.z = float(i)  # 0~4 → 평균 2
		msg.header.stamp.sec = i
		samples.append(msg)
	out = average(samples)
	assert abs(out.angular_velocity.z - 2.0) < 1e-12
	assert out.header.stamp.sec == 4
	assert abs(gyro_mean(samples)[2] - 2.0) < 1e-12
	assert not is_still(samples, 'z')  # 0~4 rad/s — 움직이는 중
	assert is_still(samples, 'x')  # x는 0 그대로 — 축마다 따로 본다
	for msg in samples:
		msg.angular_velocity.z = 0.001
	assert is_still(samples, 'z')
	print('selftest OK')


def main(args: list[str] | None = None) -> None:
	"""노드 진입점."""
	if '--selftest' in sys.argv:
		selftest()
		return
	rclpy.init(args=args)
	node = ImuLowpassNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
