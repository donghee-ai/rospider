#!/usr/bin/env python3
"""공식 팔 점검 — 펄스 명령 → 시뮬 팔이 공식 FK가 말하는 자리로 가는가.

공식 FK(``/arm_kinematics/get_current_pose``, aarch64 .so)는 서보 펄스로 손끝 자리를 낸다.
같은 명령에서 시뮬 팔의 **실측 관절각**(``/sim_joint_state_broadcaster``)으로 **우리 생성
URDF**(``/sim/robot_description``, 손끝을 공식 IK 값으로 옮긴 것 — ADR-0013)를 펴 손끝
자리를 구한다. 공식 ``/tf``는 공식 URDF(손끝 0.080)라 쓰지 않는다. 자세 사이 **변위**를
비교하고(원점이 달라도 기하가 맞으면 같다), 원점 차의 평균으로 **공식 IK 틀의 원점**
(base_link 기준)도 추정한다 — 10-24: x +0.067, y +0.004, z −0.066 (joint2 아래 0.192 m).

    python3 arm_check.py
"""
import math
import time

import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from arm_kinematics_msgs.srv import GetRobotPose
from rclpy.qos import DurabilityPolicy, QoSProfile
from rospider_virtual_hw import topics
from sensor_msgs.msg import JointState
from servo_controller_msgs.msg import ServoPosition, ServosPosition
from std_msgs.msg import String

POSES = (  # 펄스 (ID 19~23) — 공식 init_pose.yaml 팔 자세에서 조금씩
	{19: 500, 20: 650, 21: 40, 22: 215, 23: 500},
	{19: 500, 20: 600, 21: 150, 22: 300, 23: 500},
	{19: 600, 20: 600, 21: 150, 22: 300, 23: 500},
	{19: 450, 20: 700, 21: 100, 22: 250, 23: 500},
)


def rpy_matrix(rpy: list[float]) -> np.ndarray:
	"""URDF rpy → 회전 행렬."""
	r, p, y = rpy
	cr, sr, cp, sp, cy, sy = (
		math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y),
		math.sin(y))
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr]])


def axis_matrix(axis: list[float], angle: float) -> np.ndarray:
	"""축 둘레 회전 (로드리게스)."""
	a = np.array(axis) / np.linalg.norm(axis)
	k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
	return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def urdf_tip(xml: str, joints: list[float]) -> np.ndarray:
	"""URDF 문자열 + 관절각(joint1~5) → base_link 기준 end_effector_link 위치."""
	root = ET.fromstring(xml)
	by_child: dict = {}
	for j in root.findall('joint'):
		o = j.find('origin')
		xyz = [float(v) for v in (
			o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
		rpy = [float(v) for v in (
			o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
		ax = j.find('axis')
		axis = [float(v) for v in (
			ax.get('xyz') if ax is not None else '0 0 1').split()]
		by_child[j.find('child').get('link')] = (
			j.find('parent').get('link'), np.array(xyz), rpy_matrix(rpy),
			axis, j.get('type'), j.get('name'))
	angle = {f'joint{i + 1}': a for i, a in enumerate(joints)}
	chain = []
	link = 'end_effector_link'
	while link != 'base_link':
		parent, xyz, rot, axis, kind, name = by_child[link]
		chain.append((name, xyz, rot, axis, kind))
		link = parent
	pose = np.eye(4)
	for name, xyz, rot, axis, kind in reversed(chain):
		turn = axis_matrix(axis, angle.get(name, 0.0)) if kind == 'revolute' \
			else np.eye(3)
		step = np.eye(4)
		step[:3, :3] = rot @ turn
		step[:3, 3] = xyz
		pose = pose @ step
	return pose[:3, 3]


def main() -> None:
	"""자세마다 공식 FK와 시뮬 TF를 모은 뒤 변위를 비교한다."""
	rclpy.init()
	node = rclpy.create_node('arm_check')
	pub = node.create_publisher(ServosPosition, topics.TOPIC_SERVO, 10)
	fk = node.create_client(GetRobotPose, '/arm_kinematics/get_current_pose')
	urdf: dict = {}
	node.create_subscription(
		String, '/sim/robot_description', lambda m: urdf.update(xml=m.data),
		QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
	)
	measured: dict = {}
	node.create_subscription(
		JointState, '/sim_joint_state_broadcaster/joint_states',
		lambda m: measured.update(zip(m.name, m.position)), 10
	)
	fk.wait_for_service(timeout_sec=10)
	rows = []
	for pose in POSES:
		msg = ServosPosition()
		msg.duration = 1.0
		msg.position_unit = 'pulse'
		msg.position = [
			ServoPosition(id=i, position=float(p)) for i, p in pose.items()
		]
		pub.publish(msg)
		end = time.monotonic() + 2.5
		while time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.05)
		future = fk.call_async(GetRobotPose.Request())
		rclpy.spin_until_future_complete(node, future, timeout_sec=5)
		p = future.result().pose.position
		joints = [measured.get(f'joint{i}', math.nan) for i in range(1, 6)]
		tip = urdf_tip(urdf['xml'], joints)
		rows.append(((p.x, p.y, p.z), tuple(tip), joints))
		print(f'{pose}: 공식 FK {tuple(round(v, 4) for v in (p.x, p.y, p.z))}  '
			f'URDF {tuple(round(float(v), 4) for v in tip)}  '
			f'시뮬 관절 {[round(j, 3) for j in joints]}')
	print('변위 비교 (자세 1 기준, mm):')
	for i in range(1, len(rows)):
		d_fk = [(rows[i][0][k] - rows[0][0][k]) * 1000 for k in range(3)]
		d_tf = [(rows[i][1][k] - rows[0][1][k]) * 1000 for k in range(3)]
		err = math.dist(d_fk, d_tf)
		print(f'  자세 {i + 1}: 공식 FK {[round(v, 1) for v in d_fk]}  '
			f'URDF {[round(v, 1) for v in d_tf]}  차 {err:.1f}')
	origin = np.mean([np.array(r[1]) - np.array(r[0]) for r in rows], axis=0)
	print('공식 IK 틀 원점 (base_link 기준, m):', np.round(origin, 3))
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
