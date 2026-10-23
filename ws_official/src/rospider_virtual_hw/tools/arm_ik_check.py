#!/usr/bin/env python3
"""공식 팔 IK 서비스 점검 — IK에 목표점을 주고 시뮬 팔 끝이 실제로 어디 가는지 잰다.

	python3 arm_ik_check.py   # 목표 8곳: IK 해 → 서보 펄스 → 2.5 s 뒤 TF

공식 IK(``/arm_kinematics/set_pose_target``, aarch64 .so)는 위치[m]·피치[°]를
받아 서보 펄스(ID 19~23)를 돌려준다. 그 모델(``transform.py``)은 도구 길이
0.115 m(손끝), 공식 URDF는 ``end_effector_link``가 joint5에서 0.08 m라 끝점
정의가 다르다(실험-0024: FK 변위 약 20% 차). 어느 틀·어느 점을 뜻하는지를
시뮬에서 직접 맞춰 보는 도구다. 표: 목표, 펄스, URDF 끝점(base_link), 차이.
"""
import math
import time

import rclpy
import tf2_ros
from arm_kinematics_msgs.srv import SetRobotPose
from rclpy.node import Node
from servo_controller_msgs.msg import ServoPosition, ServosPosition
from rospider_virtual_hw import topics

# 목표 (x 앞, y 왼쪽, z 위; m) — 공식 예제(kinematics_control.py)의
# 0.15 앞, 0.18 높이 근처
TARGETS = (
	(0.15, 0.00, 0.18), (0.15, 0.00, 0.12), (0.18, 0.00, 0.10),
	(0.12, 0.00, 0.22), (0.15, 0.05, 0.15), (0.15, -0.05, 0.15),
	(0.20, 0.00, 0.15), (0.10, 0.00, 0.08),
)
PITCH_DEG = 0.0


class ArmIkCheck(Node):
	"""IK 호출 + 서보 명령 + TF 읽기."""

	def __init__(self) -> None:
		super().__init__('arm_ik_check')
		self._ik = self.create_client(
			SetRobotPose, '/arm_kinematics/set_pose_target')
		self._servo_pub = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 1)
		self._tf_buffer = tf2_ros.Buffer()
		self._tf = tf2_ros.TransformListener(self._tf_buffer, self)

	def solve(self, xyz: tuple[float, float, float]) -> list[int] | None:
		"""IK 해(펄스 19~23) 또는 None."""
		if not self._ik.wait_for_service(timeout_sec=5.0):
			self.get_logger().error('/arm_kinematics/set_pose_target 없음')
			return None
		req = SetRobotPose.Request()
		req.position = [float(v) for v in xyz]
		req.pitch = PITCH_DEG
		req.pitch_range = [-90.0, 90.0]
		req.resolution = 1.0
		req.duration = 1.0
		future = self._ik.call_async(req)
		rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
		res = future.result()
		if res is None or not res.pulse:
			return None
		return [int(p) for p in res.pulse]

	def move(self, pulses: list[int], seconds: float = 1.0) -> None:
		"""펄스 명령 (ID 19~23 순서)."""
		msg = ServosPosition()
		msg.duration = seconds
		msg.position_unit = 'pulse'
		for servo_id, pulse in zip((19, 20, 21, 22, 23), pulses):
			msg.position.append(
				ServoPosition(id=servo_id, position=float(pulse)))
		self._servo_pub.publish(msg)

	def tip(self, frame: str) -> tuple[float, float, float] | None:
		"""base_link → frame 위치."""
		deadline = time.monotonic() + 3.0
		while time.monotonic() < deadline:
			rclpy.spin_once(self, timeout_sec=0.1)
			try:
				t = self._tf_buffer.lookup_transform(
					'base_link', frame, rclpy.time.Time())
				v = t.transform.translation
				return (v.x, v.y, v.z)
			except Exception:  # noqa: BLE001
				continue
		return None


def main() -> None:
	"""격자 전부."""
	rclpy.init()
	node = ArmIkCheck()
	time.sleep(1.0)
	print('목표(m)  IK  펄스 19~23  end_effector_link(m)  차이(mm)')
	for xyz in TARGETS:
		pulses = node.solve(xyz)
		if pulses is None:
			print(f'{xyz}  해 없음')
			continue
		node.move(pulses, 1.0)
		time.sleep(2.5)
		ee = node.tip('end_effector_link')
		if ee is None:
			print(f'{xyz}  TF 없음')
			continue
		d = [1000 * (a - b) for a, b in zip(ee, xyz)]
		print(f'{xyz}  OK  {pulses}  '
			f'({ee[0]:.3f}, {ee[1]:.3f}, {ee[2]:.3f})  '
			f'dx {d[0]:+.0f} dy {d[1]:+.0f} dz {d[2]:+.0f}  '
			f'|{math.hypot(*d):.0f}|')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
