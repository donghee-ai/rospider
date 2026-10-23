#!/usr/bin/env python3
"""공식 팔 점검 — 펄스 명령 → 시뮬 팔이 공식 FK가 말하는 자리로 가는가.

공식 FK(``/arm_kinematics/get_current_pose``, aarch64 .so)는 서보 펄스로 손끝 자리를 낸다.
같은 명령에서 시뮬 팔의 **실측 관절각**(``/sim_joint_state_broadcaster``)과 그 각으로 URDF를 편
손끝 자리(TF, ``base_link → end_effector_link``)를 본다. 자세 둘 사이의 **변위**를 비교한다 —
두 좌표의 원점이 달라도 서보 부호·링크 길이가 맞으면 변위가 같다.

    python3 arm_check.py
"""
import math
import time

import rclpy
import tf2_ros
from arm_kinematics_msgs.srv import GetRobotPose
from sensor_msgs.msg import JointState
from servo_controller_msgs.msg import ServoPosition, ServosPosition
from rospider_virtual_hw import topics

POSES = (  # 펄스 (ID 19~23) — 공식 init_pose.yaml 팔 자세에서 조금씩
	{19: 500, 20: 650, 21: 40, 22: 215, 23: 500},
	{19: 500, 20: 600, 21: 150, 22: 300, 23: 500},
	{19: 600, 20: 600, 21: 150, 22: 300, 23: 500},
	{19: 450, 20: 700, 21: 100, 22: 250, 23: 500},
)


def main() -> None:
	"""자세마다 공식 FK와 시뮬 TF를 모은 뒤 변위를 비교한다."""
	rclpy.init()
	node = rclpy.create_node('arm_check')
	pub = node.create_publisher(ServosPosition, topics.TOPIC_SERVO, 10)
	fk = node.create_client(GetRobotPose, '/arm_kinematics/get_current_pose')
	buffer = tf2_ros.Buffer()
	tf2_ros.TransformListener(buffer, node)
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
		t = buffer.lookup_transform(
			'base_link', 'end_effector_link', rclpy.time.Time()
		)
		q = t.transform.translation
		joints = [measured.get(f'joint{i}', math.nan) for i in range(1, 6)]
		rows.append(((p.x, p.y, p.z), (q.x, q.y, q.z), joints))
		print(f'{pose}: 공식 FK {tuple(round(v, 4) for v in (p.x, p.y, p.z))}  '
			f'TF {tuple(round(v, 4) for v in (q.x, q.y, q.z))}  '
			f'시뮬 관절 {[round(j, 3) for j in joints]}')
	print('변위 비교 (자세 1 기준, mm):')
	for i in range(1, len(rows)):
		d_fk = [(rows[i][0][k] - rows[0][0][k]) * 1000 for k in range(3)]
		d_tf = [(rows[i][1][k] - rows[0][1][k]) * 1000 for k in range(3)]
		err = math.dist(d_fk, d_tf)
		print(f'  자세 {i + 1}: 공식 FK {[round(v, 1) for v in d_fk]}  '
			f'TF {[round(v, 1) for v in d_tf]}  차 {err:.1f}')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
