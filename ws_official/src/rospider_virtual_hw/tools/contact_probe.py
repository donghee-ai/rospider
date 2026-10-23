#!/usr/bin/env python3
"""바닥 접점 측정 — 여섯 발끝의 월드 높이, 몸 롤·피치, 다리 관절 명령−실제.

	python3 contact_probe.py [초=8]

발끝은 시뮬 URDF의 발끝 구 ``tibla_*_tip``(make_sim_urdf가 넣는다)의 가장
낮은 점이다. 구가 없으면 공식 ``end_*`` 원점. 높이는 참값(``/sim/ground_truth``,
base_footprint)에 TF(base_footprint → 정강이)를 얹어 센다. 바닥이 0이라
음수는 파고든 것, 양수는 뜬 것이다. 공식 보행은 걷고 난 뒤에도 제자리
걸음을 이어 가므로(실험-0026) **최소값**이 디딤 때 깊이다.
"""
import math
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import tf2_ros
import yaml
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from rospider_virtual_hw import topics

LEGS = ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
CONTROLLERS = (
	'/home/dev/ws_official/src/rospider_virtual_hw/config/sim_controllers.yaml'
)


def robot_description(node: Node) -> str:
	"""시뮬 robot_state_publisher의 URDF."""
	client = node.create_client(
		GetParameters, '/sim_robot_state_publisher/get_parameters'
	)
	client.wait_for_service(5.0)
	future = client.call_async(
		GetParameters.Request(names=['robot_description'])
	)
	rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
	return future.result().values[0].string_value


def foot_tips(urdf: str) -> dict[str, tuple[str, np.ndarray, float]]:
	"""다리 → (TF 틀, 틀 안 구 중심, 반지름). 구가 없으면 end_* 원점."""
	root = ET.fromstring(urdf[urdf.index('<robot'):])
	tips = {}
	for leg in LEGS:
		tip = root.find(
			f"link[@name='tibla_{leg}']/collision[@name='tibla_{leg}_tip']"
		)
		if tip is None:
			tips[leg] = (f'end_{leg}', np.zeros(3), 0.0)
			continue
		center = np.array(
			[float(v) for v in tip.find('origin').get('xyz').split()]
		)
		tips[leg] = (
			f'tibla_{leg}', center,
			float(tip.find('geometry/sphere').get('radius'))
		)
	return tips


def leg_joint_names() -> list[str]:
	"""시뮬 다리 위치 제어기의 관절 순서."""
	config = yaml.safe_load(open(CONTROLLERS))
	for name, item in config.items():
		params = item.get('ros__parameters', {}) if isinstance(item, dict) \
			else {}
		if 'leg' in name and 'joints' in params:
			return list(params['joints'])
	raise RuntimeError('다리 제어기 관절 목록이 없다')


def main() -> None:
	"""정해진 시간 동안 표본을 모아 요약을 찍는다."""
	seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 8.0
	rclpy.init()
	node = Node('contact_probe')
	buffer = tf2_ros.Buffer()
	tf2_ros.TransformListener(buffer, node)
	tips = foot_tips(robot_description(node))
	joints = leg_joint_names()
	latest: dict[str, object] = {}
	node.create_subscription(
		Odometry, topics.TOPIC_GROUND_TRUTH,
		lambda m: latest.__setitem__('truth', m), 10
	)
	node.create_subscription(
		JointState, '/sim_joint_state_broadcaster/joint_states',
		lambda m: latest.__setitem__('joints', m), 10
	)
	node.create_subscription(
		Float64MultiArray, '/sim_leg_position/commands',
		lambda m: latest.__setitem__('command', m), 10
	)
	heights = {leg: [] for leg in LEGS}
	rolls, pitches, body = [], [], []
	errors = {name: [] for name in joints}
	frame, _, radius = tips['LF']
	print(f'발끝 기준: {frame} 구 반지름 {radius * 1000:.0f} mm')
	start = time.monotonic()
	while time.monotonic() - start < seconds:
		rclpy.spin_once(node, timeout_sec=0.05)
		if 'truth' not in latest or 'joints' not in latest:
			continue
		pose = latest['truth'].pose.pose
		q = pose.orientation
		rotation = Rotation.from_quat([q.x, q.y, q.z, q.w])
		try:
			for leg in LEGS:
				frame, center, radius = tips[leg]
				tf = buffer.lookup_transform(
					'base_footprint', frame, rclpy.time.Time()
				)
				r, t = tf.transform.rotation, tf.transform.translation
				point = np.array([t.x, t.y, t.z]) + Rotation.from_quat(
					[r.x, r.y, r.z, r.w]
				).apply(center)
				heights[leg].append(
					pose.position.z + rotation.apply(point)[2] - radius
				)
		except Exception:  # noqa: BLE001 — TF가 아직 없으면 그 표본은 건너뛴다
			continue
		roll, pitch, _ = rotation.as_euler('xyz', degrees=True)
		rolls.append(roll)
		pitches.append(pitch)
		body.append(pose.position.z)
		command = latest.get('command')
		if command is not None and len(command.data) == len(joints):
			actual = dict(
				zip(latest['joints'].name, latest['joints'].position)
			)
			for name, value in zip(joints, command.data):
				if name in actual:
					errors[name].append(math.degrees(value - actual[name]))
	print(
		f'표본 {len(rolls)}  몸 z {np.mean(body) * 1000:.1f} mm  '
		f'롤 {np.mean(rolls):+.2f}° (σ {np.std(rolls):.2f})  '
		f'피치 {np.mean(pitches):+.2f}° (σ {np.std(pitches):.2f})'
	)
	for leg in LEGS:
		z = np.array(heights[leg]) * 1000
		if len(z):
			print(
				f'  {leg}: 발끝 최저점 z 평균 {z.mean():+.1f} mm  '
				f'최소 {z.min():+.1f}  최대 {z.max():+.1f}'
			)
	worst = sorted(
		(
			(np.mean(np.abs(v)), np.max(np.abs(v)), name)
			for name, v in errors.items() if v
		), reverse=True
	)[:4]
	for mean, peak, name in worst:
		print(f'  관절 {name}: |명령−실제| 평균 {mean:.2f}° 최대 {peak:.2f}°')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
