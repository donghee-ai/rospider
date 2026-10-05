#!/usr/bin/env python3
"""ROSpider 팔(5축) 역기구학. **URDF 치수로 직접 푼다.**

왜 공식 `inverse_kinematics.so`를 안 쓰나: 공식 모델과 URDF는 **영점
자세부터 다르다.** 관절을 전부 0으로 두면 URDF는 팔이 위를 보고(팔 기준
z +0.256), 공식 모델은 앞을 본다 (x +0.16, z +0.028). 부호 8조합을 실측으로
돌려 봐도 평균 오차가 134 mm 밑으로 안 내려갔다 (`tools/calibrate_arm.py`).
링크 길이는 맞으므로 기준각·부호 규칙이 다른 것이다.

URDF 기하는 단순하다 — 회전축이 전부 축 정렬이고 링크가 z축을 따라 이어진다.

    joint1  yaw   (z축)      어깨 회전
    joint2  pitch (-y축)     ┐
    joint3  pitch (-y축)     ├ 평면 3링크
    joint4  pitch (-y축)     ┘
    joint5  yaw   (z축)      손목 회전 (파지 방향)

그래서 평면 2링크 해석해 + 손목 보정으로 닫힌 해가 나온다. 다만 실제 URDF에는
작은 어긋남이 있다 — joint5 원점이 옆으로 2.8 mm, joint4가 0.83° 기울어 있다.
해석해만 쓰면 공구점이 최대 5.2 mm 틀려 젠가 블록이 6~10 mm 어긋났다. 그래서
해석해를 시작점으로 **URDF 그대로의 순기구학(`forward_exact`)에 뉴턴 보정**을
몇 번 한다.

좌표는 **어깨(joint2) 기준 m**이다. 어깨는 base_footprint 기준
(0.065, 0, 0.2416)에 있다.
"""
import math
from collections.abc import Sequence
from typing import Final

import numpy as np

Point = tuple[float, float, float]
REFINE_STEPS: Final[int] = 8
REFINE_TOLERANCE: Final[float] = 1e-5  # m (피치는 0.05 m/rad로 환산)

# URDF에서 읽은 값 (xacro 전개 결과)
SHOULDER_IN_BASE: Final[Point] = (0.065, 0.0, 0.2416)  # base_footprint 기준
L1: Final[float] = 0.08000  # joint2 → joint3
L2: Final[float] = 0.08056  # joint3 → joint4
L3: Final[float] = 0.05305  # joint4 → gripper_link (0.04955 + 0.0035)
LIMIT: Final[float] = 2.09  # joint2~4 가동 범위 (rad)
# URDF 관절 원점 그대로 (xyz, rpy, 회전축). base_link 기준, joint1부터
# gripper_joint(고정)까지. base_link는 base_footprint 위 BASE_LINK_Z
BASE_LINK_Z: Final[float] = 0.11609108215767461
ARM_CHAIN: Final = (
	((0.065006, 0.0, 0.082583), (0.0, 0.0, 0.0), (0.00040398, 0.0, 1.0)),
	((-2.7885e-05, 0.00045188, 0.043027), (0.0, 0.0, 0.0), (0.0, -1.0, 0.0)),
	((0.0, -0.00015386, 0.08), (0.0, 0.0, 1.2291e-05), (0.0, -1.0, 0.0)),
	(
		(0.00035733, 0.0010042, 0.080556), (0.0, -0.014429, 0.0),
		(0.0, -1.0, 0.0)
	),
	((-0.0010511, 0.0027762, 0.049547), (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)),
	((-5.1766e-05, 0.0, 0.0034996), (0.0, 0.0, 0.0), None),
)


def forward(joints: Sequence[float], tool: float = 0.0) -> tuple[Point, float]:
	"""관절 5개로 어깨 기준 손끝 위치와 손끝 피치를 구한다.

	피치는 +z에서 +x 쪽으로 잰 각이다. 아래를 향하면 π.

	Args:
	    joints: joint1~5 [rad]. 앞의 넷만 쓴다.
	    tool: 손바닥(gripper_link)에서 손가락 패드까지 거리 [m].
	        0이면 손바닥 위치를 돌려준다.

	Returns:
	    (어깨 기준 위치 [m], 손끝 피치 [rad]).
	"""
	j1, j2, j3, j4 = joints[0], joints[1], joints[2], joints[3]
	last = L3 + tool
	# 회전축이 -y다. +x 쪽으로 도는 방향을 양으로 보려면 부호를 뒤집는다
	a1, a2, a3 = -j2, -j2 - j3, -j2 - j3 - j4
	r = L1 * math.sin(a1) + L2 * math.sin(a2) + last * math.sin(a3)
	z = L1 * math.cos(a1) + L2 * math.cos(a2) + last * math.cos(a3)
	return (r * math.cos(j1), r * math.sin(j1), z), a3


def inverse(
	target: Point,
	tip_pitch: float = math.pi,
	wrist: float = 0.0,
	tool: float = 0.0,
) -> list[float] | None:
	"""어깨 기준 목표로 관절 5개를 구한다.

	Args:
	    target: 어깨 기준 목표 [m].
	    tip_pitch: 손끝이 향하는 각 [rad]. π면 똑바로 아래(집는 자세),
	        π/2면 정면.
	    wrist: joint5 (손목 회전) [rad].
	    tool: 손바닥에서 손가락 패드까지 거리 [m]. 주면 **패드가** 목표에
	        간다. 손끝이 기울어진 자세에서도 맞는다 — 수직 오프셋으로 따로
	        더하면 기울기만큼 옆으로 밀린다 (55 mm 실측).

	Returns:
	    joint1~5 [rad]. 닿지 않거나 가동 범위 밖이면 None.
	"""
	x, y, z = target
	j1 = math.atan2(y, x)
	r = math.hypot(x, y)
	last = L3 + tool

	# 손목 중심 = 손끝에서 마지막 링크(+공구)만큼 뒤로
	wr = r - last * math.sin(tip_pitch)
	wz = z - last * math.cos(tip_pitch)

	d2 = wr * wr + wz * wz
	d = math.sqrt(d2)
	if d > L1 + L2 or d < abs(L1 - L2) or d < 1e-9:
		return None  # 닿지 않는다

	# 평면 2링크 해석해 (팔꿈치는 위로 굽히는 해를 쓴다)
	cos_elbow = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
	cos_elbow = max(-1.0, min(1.0, cos_elbow))
	elbow = math.acos(cos_elbow)  # a2 - a1
	base = math.atan2(wr, wz) - math.atan2(
		L2 * math.sin(elbow), L1 + L2 * math.cos(elbow)
	)

	a1 = base
	a2 = base + elbow
	a3 = tip_pitch

	j2, j3, j4 = -a1, -(a2 - a1), -(a3 - a2)
	if any(abs(v) > LIMIT for v in (j2, j3, j4)):
		return None  # 가동 범위 밖
	return [j1, j2, j3, j4, wrist]


def _rotation(rpy: Sequence[float]) -> np.ndarray:
	roll, pitch, yaw = rpy
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def _about(axis: Sequence[float], angle: float) -> np.ndarray:
	x, y, z = np.asarray(axis) / np.linalg.norm(axis)
	k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
	return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def forward_exact(joints: Sequence[float],
					tool: float = 0.0) -> tuple[Point, float]:
	"""URDF 관절 원점 그대로 순기구학. 반환 형식은 forward와 같다.

	피치는 공구 축이 +z에서 (어깨에서 본) 수평 방향으로 기운 각이다.
	"""
	rotation = np.eye(3)
	position = np.array([0.0, 0.0, BASE_LINK_Z])
	for (xyz, rpy, axis), angle in zip(ARM_CHAIN, [*joints[:5], 0.0]):
		position = position + rotation @ np.asarray(xyz)
		rotation = rotation @ _rotation(rpy)
		if axis is not None:
			rotation = rotation @ _about(axis, angle)
	tip = position + rotation @ np.array([0.0, 0.0, tool])
	local = tip - np.asarray(SHOULDER_IN_BASE)
	direction = rotation[:, 2]
	heading = math.atan2(local[1], local[0])
	radial = direction[0] * math.cos(heading) + direction[1] * math.sin(heading)
	return tuple(local), math.atan2(radial, direction[2])


def refine(
	joints: list[float],
	target: Point,
	tip_pitch: float,
	tool: float,
) -> list[float] | None:
	"""해석해를 forward_exact 기준으로 뉴턴 보정한다 (위치 3 + 피치 1).

	Returns:
	    보정한 관절 5개. 수렴하지 않거나 가동 범위를 넘으면 None.
	"""
	q = np.array(joints[:4], dtype=float)

	def residual(values: np.ndarray) -> np.ndarray:
		point, pitch = forward_exact([*values, joints[4]], tool)
		turn = (pitch - tip_pitch + math.pi) % (2 * math.pi) - math.pi
		return np.array([*(np.asarray(point) - target), turn * 0.05])

	for _ in range(REFINE_STEPS):
		error = residual(q)
		if np.abs(error).max() < REFINE_TOLERANCE:
			break
		jacobian = np.empty((4, 4))
		for i in range(4):
			step = np.zeros(4)
			step[i] = 1e-6
			jacobian[:, i] = (residual(q + step) - error) / 1e-6
		q = q - np.linalg.lstsq(jacobian, error, rcond=None)[0]
	if np.abs(residual(q)).max() >= REFINE_TOLERANCE * 10:
		return None
	if any(abs(v) > LIMIT for v in q[1:4]):
		return None
	return [*map(float, q), joints[4]]


def solve(
	target: Point,
	preferred_pitch: float = math.pi,
	wrist: float = 0.0,
	span: float = 1.2,
	step: float = 0.05,
	tool: float = 0.0,
) -> tuple[list[float] | None, float | None]:
	"""닿는 자세를 찾는다. 원하는 손끝 각도부터 조금씩 눕혀 가며 본다.

	똑바로 아래로 집으려면 손목이 많이 꺾여야 하는데, joint4 가동범위가
	±2.09라 팔을 뻗은 자세에서는 π(수직)를 못 맞추는 경우가 있다. 그럴 때
	조금 눕히면 잡힌다. 평행 그리퍼라 30° 정도 기울어도 블록은 잡힌다.

	Args:
	    target: 어깨 기준 목표 [m].
	    preferred_pitch: 먼저 시도할 손끝 각 [rad].
	    wrist: joint5 [rad].
	    span: 원하는 각에서 최대 이만큼까지 벗어나 본다 [rad].
	    step: 탐색 간격 [rad].
	    tool: 손바닥에서 손가락 패드까지 거리 [m].

	Returns:
	    (관절 5개, 실제로 쓴 손끝 각도). 못 닿으면 (None, None).
	"""
	tried = [preferred_pitch]
	offset = step
	while offset <= span:
		tried += [preferred_pitch - offset, preferred_pitch + offset]
		offset += step
	for pitch in tried:
		joints = inverse(target, pitch, wrist, tool)
		if joints is not None:
			joints = refine(joints, target, pitch, tool)
		if joints is not None:
			return joints, pitch
	return None, None


def to_shoulder(point_in_base: Point) -> Point:
	"""base_footprint 기준 좌표를 어깨 기준으로 바꾼다."""
	return tuple(p - s for p, s in zip(point_in_base, SHOULDER_IN_BASE))


def demo() -> None:
	"""IK → FK 왕복이 맞는지 본다. 수치가 틀리면 여기서 걸린다."""
	checked = 0
	for x in (0.08, 0.12, 0.15):
		for z in (-0.05, 0.0, 0.05):
			for pitch in (math.pi, math.pi * 0.75):
				joints = inverse((x, 0.0, z), pitch)
				if joints is None:
					continue
				got, got_pitch = forward(joints)
				error = math.dist(got, (x, 0.0, z))
				assert error < 1e-6, f'{(x, z, pitch)} → 오차 {error:.6f} m'
				assert abs(got_pitch - pitch) < 1e-6
				checked += 1
	assert checked >= 8, f'검사한 자세가 {checked}개뿐이다'
	# 닿지 않는 곳은 None
	assert inverse((0.5, 0.0, 0.0)) is None

	# 손끝 각도를 눕혀서라도 찾아내는지
	joints, pitch = solve((0.105, 0.0, 0.061))
	assert joints is not None, '탐색해도 해를 못 찾았다'
	assert abs(pitch - math.pi) < 1.2
	got, _ = forward_exact(joints)
	assert math.dist(got, (0.105, 0.0, 0.061)) < 1e-4
	# 공구 길이를 넣어도 왕복이 맞는지 (손끝을 기울인 자세 포함)
	for pitch in (math.pi, math.pi * 0.8):
		joints = inverse((0.10, 0.03, -0.01), pitch, tool=0.082)
		if joints:
			got, _ = forward(joints, tool=0.082)
			assert math.dist(got, (0.10, 0.03, -0.01)) < 1e-6
	# solve는 URDF 그대로(forward_exact)에서 맞는다. 해석해만 쓰면 수 mm 틀린다
	for target in (
		(0.12, 0.0, -0.16), (0.10, 0.095, -0.13), (0.15, -0.05, -0.1)
	):
		joints, pitch = solve(target, tool=0.082)
		got, got_pitch = forward_exact(joints, tool=0.082)
		assert math.dist(got, target) < 1e-4, (target, got)
		assert abs(got_pitch - pitch) < 2e-3, (got_pitch, pitch)
		plain = inverse(target, pitch, tool=0.082)
		assert math.dist(forward_exact(plain, tool=0.082)[0], target) > 5e-4
	print(
		f'IK↔FK 왕복 {checked}개 자세 통과, '
		f'탐색 해 손끝각 {math.degrees(pitch):.0f}°'
	)


if __name__ == '__main__':
	demo()
