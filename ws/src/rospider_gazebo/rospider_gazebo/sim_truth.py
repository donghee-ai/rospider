"""시뮬 참값 읽기 (Gazebo `/world/<WORLD>/pose/info`). 채점·비교·참값 판에만 쓴다.

실기체에는 없다 — 작업 코드는 `--pose truth`일 때만 여기에 기댄다.
"""
import math
import re
import subprocess
from typing import Final

WORLD: Final[str] = 'rospider'  # worlds/*.sdf의 world 이름


def robot_state() -> tuple[float, float, float, float, float, float]:
	"""로봇 참값 (x, y, z, roll, pitch, yaw) [m, rad]."""
	out = subprocess.run(
		['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
		capture_output=True,
		text=True,
		timeout=20
	).stdout
	for block in out.split('pose {')[1:]:
		if '"rospider"' not in block.split('\n')[1]:
			continue

		def value(section: str, key: str, default: float = 0.0) -> float:
			part = re.search(section + r' \{([^}]*)\}', block)
			found = re.search(
				key + r': ([-\d.e]+)', part.group(1)
			) if part else None
			return float(found.group(1)) if found else default

		x, y, z = (value('position', axis) for axis in 'xyz')
		w = value('orientation', 'w', 1.0)
		qx, qy, qz = (value('orientation', axis) for axis in 'xyz')
		roll = math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
		pitch = math.asin(max(-1.0, min(1.0, 2 * (w * qy - qz * qx))))
		yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
		return x, y, z, roll, pitch, yaw
	raise RuntimeError('로봇 자세를 못 읽었다')


def model_poses() -> dict[str, tuple[float, float, float, float]]:
	"""Gazebo 참값: 모델 이름 → (x, y, z, yaw)."""
	out = subprocess.run(
		['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{WORLD}/pose/info'],
		capture_output=True,
		text=True,
		timeout=20
	).stdout
	poses = {}
	for block in out.split('pose {')[1:]:
		name = re.search(r'name: "([^"]+)"', block)
		if not name or name.group(1) in poses:
			continue

		def value(section: str, key: str, default: float = 0.0) -> float:
			part = re.search(section + r' \{([^}]*)\}', block)
			found = re.search(
				key + r': ([-\d.e]+)', part.group(1)
			) if part else None
			return float(found.group(1)) if found else default

		x, y, z = (value('position', axis) for axis in 'xyz')
		qw = value('orientation', 'w', 1.0)
		qx, qy, qz = (value('orientation', axis) for axis in 'xyz')
		yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
		poses[name.group(1)] = (x, y, z, yaw)
	return poses
