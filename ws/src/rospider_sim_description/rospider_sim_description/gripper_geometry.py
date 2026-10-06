#!/usr/bin/env python3
"""그리퍼 명령값별 손가락 **표면** 간격과 손끝 깊이를 URDF로 계산한다.

왜 필요한가: 링크 원점 사이 거리(TF)로 잰 "패드 간격"은 실제 손가락
표면과 달랐다. 0.0을 41 mm로 알았는데 표면 사이는 34 mm, 놓는 값 −0.28은
30 mm로 알았는데 20 mm라 블록(25 mm)을 놓지 못하고 쥐고 있었다. 충돌 메시
꼭짓점을 순기구학으로 옮겨 잰다.

좌표는 gripper_link 기준 mm. 손가락은 +z로 뻗고 y 방향으로 닫힌다.

    # 기본 명령값들 / 원하는 값만
    ros2 run rospider_sim_description gripper_geometry /tmp/sim.urdf
    ros2 run rospider_sim_description gripper_geometry /tmp/sim.urdf -0.19 -0.13
"""
import math
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np

# arm_pick_node.GRIPPER_SIGNS와 같다 (URDF mimic 배율)
SIGNS = {
	'r_joint': 1.0,
	'l_joint': -1.0,
	'l_in_joint': -1.0,
	'l_out_joint': -1.0,
	'r_in_joint': -1.0,
	'r_out_joint': 1.0,
}
DEFAULT_COMMANDS = (-0.62, -0.25, -0.19, -0.13, -0.10, 0.0, 0.2, 0.75)
TIP_BAND_MM = 10.0  # 손끝에서 이만큼 안쪽까지를 패드로 본다


def rotation_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""URDF rpy → 회전 행렬."""
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def rotation_axis(axis: np.ndarray, angle: float) -> np.ndarray:
	"""축-각 → 회전 행렬 (로드리게스)."""
	x, y, z = axis / np.linalg.norm(axis)
	k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
	return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def read_stl(path: str) -> np.ndarray:
	"""바이너리 STL 꼭짓점 (N, 3)."""
	data = open(path, 'rb').read()
	count = struct.unpack_from('<I', data, 80)[0]
	rows = np.frombuffer(
		data[84:84 + count * 50],
		dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', 9), ('a', '<u2')])
	)
	return rows['v'].reshape(-1, 3).astype(float)


SAMPLE_STEP = 0.0005  # m, 상자·원기둥 표면 점 간격


def collision_points(collision: ET.Element) -> np.ndarray:
	"""충돌 요소 하나의 표면 점 (링크 좌표 m)."""
	geometry = collision.find('geometry')
	mesh = geometry.find('mesh')
	if mesh is not None:
		points = read_stl(mesh.get('filename')[len('file://'):])
	elif geometry.find('box') is not None:
		size = np.array(geometry.find('box').get('size').split(), float)
		axes = [np.arange(-s / 2, s / 2 + 1e-9, SAMPLE_STEP) for s in size]
		grid = np.stack(np.meshgrid(*axes, indexing='ij'), -1).reshape(-1, 3)
		edge = np.isclose(np.abs(grid), size / 2, atol=SAMPLE_STEP / 2)
		on_face = np.any(edge, axis=1)
		points = grid[on_face]
	else:
		cylinder = geometry.find('cylinder')
		radius = float(cylinder.get('radius'))
		length = float(cylinder.get('length'))
		angles = np.arange(0, 2 * math.pi, SAMPLE_STEP / radius)
		heights = np.arange(-length / 2, length / 2 + 1e-9, SAMPLE_STEP)
		a, h = np.meshgrid(angles, heights)
		x, y = radius * np.cos(a).ravel(), radius * np.sin(a).ravel()
		points = np.stack([x, y, h.ravel()], 1)
	origin = collision.find('origin')
	if origin is None:
		return points
	rotation = rotation_rpy(*map(float, origin.get('rpy', '0 0 0').split()))
	offset = np.array(origin.get('xyz', '0 0 0').split(), float)
	return points @ rotation.T + offset


class Gripper:
	"""URDF에서 그리퍼 가지만 읽어 순기구학을 한다."""

	def __init__(self, urdf_path: str) -> None:
		root = ET.parse(urdf_path).getroot()
		# ros2_control 안의 <joint>는 child가 없다
		self._joints = {
			j.find('child').get('link'): j
			for j in root.iter('joint')
			if j.find('child') is not None
		}
		# 링크별 충돌 표면 점 (링크 좌표 m). 메시는 꼭짓점, 상자·원기둥은 표면을
		# 0.5 mm 간격으로 뽑는다 (바깥 손가락은 상자·원기둥으로 바뀌었다)
		self._collisions = {
			link.get('name'): link.findall('collision')
			for link in root.iter('link')
		}

	def transform(self, link: str, command: float) -> np.ndarray:
		"""gripper_link → link 4×4 변환."""
		if link == 'gripper_link':
			return np.eye(4)
		joint = self._joints[link]
		origin = joint.find('origin')
		matrix = np.eye(4)
		matrix[:3, :3] = rotation_rpy(*map(float, origin.get('rpy').split()))
		matrix[:3, 3] = [float(v) for v in origin.get('xyz').split()]
		if joint.get('name') in SIGNS:
			turn = np.eye(4)
			axis = joint.find('axis').get('xyz').split()
			angle = command * SIGNS[joint.get('name')]
			turn[:3, :3] = rotation_axis(np.array(axis, dtype=float), angle)
			matrix = matrix @ turn
		parent = joint.find('parent').get('link')
		return self.transform(parent, command) @ matrix

	def surface(self, link: str, command: float) -> np.ndarray:
		"""link 충돌 메시 꼭짓점 (gripper_link 기준 mm)."""
		matrix = self.transform(link, command)
		points = np.concatenate(
			[collision_points(c) for c in self._collisions[link]]
		)
		return ((matrix[:3, :3] @ points.T).T + matrix[:3, 3]) * 1000

	def measure(self, command: float) -> dict[str, float]:
		"""손끝 깊이, 안쪽 간격, 바깥 폭, 간격 중심 (mm)."""
		left = self.surface('l_out_link', command)
		right = self.surface('r_out_link', command)
		tip = max(left[:, 2].max(), right[:, 2].max())
		left = left[left[:, 2] > tip - TIP_BAND_MM]
		right = right[right[:, 2] > tip - TIP_BAND_MM]
		inner_left, inner_right = left[:, 1].min(), right[:, 1].max()
		both = np.concatenate([left, right])
		return {
			'tip': tip,
			'inner': inner_left - inner_right,
			'outer': left[:, 1].max() - right[:, 1].min(),
			'center': (inner_left + inner_right) / 2,
			'front': both[:, 0].max(),  # 손가락 x 앞면 (민다)
			'back': both[:, 0].min(),
		}


def main() -> int:
	"""명령값마다 한 줄씩 찍는다."""
	if len(sys.argv) < 2:
		print(__doc__)
		return 1
	gripper = Gripper(sys.argv[1])
	commands = [float(v) for v in sys.argv[2:]] or DEFAULT_COMMANDS
	for command in commands:
		m = gripper.measure(command)
		print(
			f'{command:+.2f}: 손끝 {m["tip"]:5.1f} mm  안쪽 간격 '
			f'{m["inner"]:5.1f} mm  바깥 폭 {m["outer"]:5.1f} mm  '
			f'간격 중심 y {m["center"]:+.1f} mm  x {m["back"]:+.1f}~'
			f'{m["front"]:+.1f} mm'
		)
	# 자체 점검: 열수록 간격이 넓어진다
	inner = [gripper.measure(c)['inner'] for c in sorted(commands)]
	assert inner == sorted(inner), inner
	return 0


if __name__ == '__main__':
	sys.exit(main())
