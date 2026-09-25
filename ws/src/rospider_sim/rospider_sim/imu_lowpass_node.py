#!/usr/bin/env python3
"""시뮬 IMU를 실기체 IMU 칩처럼 낸다: 빠르게 받아 평균 내 50 Hz로.

    /imu_sim (gz IMU, 250 Hz) ─→ 이 노드 ─→ /imu_corrected (50 Hz)

왜 필요한가: gz IMU는 갱신마다 **순간값 하나**만 뽑는다 (저역 통과 없음,
gz-sensors #490). 50 Hz 보행 명령과 50 Hz IMU가 같은 위상에 묶여, 제자리
회전에서 자이로 적분이 참값의 141%가 됐다 (보행 47 Hz 또는 IMU 250 Hz면
99~100%). 실제 IMU 칩은 내부에서 kHz로 재고 저역 통과 필터를 거쳐 낸다.
그래서 gz IMU를 250 Hz로 받아 5개씩 평균 내 실기체와 같은 50 Hz로 낸다.

실기체에선 이 노드를 쓰지 않는다 (칩이 이미 한다).
"""
import sys
from typing import Final

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

NODE_NAME: Final[str] = 'imu_lowpass_node'
TOPIC_IN: Final[str] = '/imu_sim'
TOPIC_OUT: Final[str] = '/imu_corrected'  # 실기체 드라이버 이름 그대로


class ImuLowpassNode(Node):
	"""IMU 샘플 N개를 평균 내 한 번 내는 노드."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)
		self.declare_parameter('decimation', 5)  # 250 Hz → 50 Hz
		self._decimation = int(self.get_parameter('decimation').value)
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
		self._pub.publish(average(self._window))
		self._window = []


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
