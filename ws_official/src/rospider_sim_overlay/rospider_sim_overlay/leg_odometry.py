"""다리 오도메트리 — 디딤 다리의 발끝이 몸 아래에서 어떻게 움직였나로 몸의 이동을 센다.

공식 스택에는 걷는 몸의 이동을 제대로 세는 것이 없다. 공식 EKF는 rf2o(라이다)를 쓰는데 걷는 몸에서
거리를 덜 센다 (실험-0024). 공식 ``odom_publisher``는 명령 속도를 적분해 공식 보행이 걸음을 가속하고
멈출 때 마저 걷는 것을 모른다.

여기서는 **공식이 실제로 낸 다리 자세**에서 센다. 공식 servo_controller가 기억하는 서보 펄스
(``/controller_manager/servo_states``, 50 Hz — 실물도 명령 되울림)를 공식 보행과 같은 부호
(``kinematics/config.py``)로 각도로 바꾸고, 공식 URDF(``end_RM`` 원점만 고친 사본,
이슈-0008)로 발끝(``end_{LF…RR}``)을 편다.

공식 ``/joint_states``·TF를 쓰지 않는 까닭: 그쪽은 ``servo_controller.yaml`` 부호를
쓰는데 우가운데 coxa
(ID 12) 부호가 ``config.py``와 반대라 RM 다리가 거울처럼 뒤집혀 보인다 (실험-0024 — 디딤 발끝이 홀로
앞으로 갔다).

- 디딤 다리: 발끝이 가장 낮은 것에서 ``stance_band`` 안이고 직전과 높이 차가 ``stance_dz`` 안
  (삼각 보행이면 셋, 둘 다 디딜 때 여섯)
- 직전·지금 모두 디딤인 다리들의 발끝 배치를 2D 강체 맞춤(Kabsch) → 몸의 이동·회전은 그 역
- ``scale``: 미끄러짐 배율 (시뮬에서 참값으로 잰 값을 설정 파일로, 기본 1)

발 ``odom_leg``(nav_msgs/Odometry, ``odom`` → ``base_footprint``, TF는 내지
않는다). EKF가 속도를 쓴다.
"""
import math
import os
import subprocess
from typing import Final

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time

LEGS: Final[tuple[str, ...]] = ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
RAD_PER_TICK: Final[float] = math.radians(240.0) / 1000.0
# 공분산 대각 (x, y, z, 롤, 피치, 요) — 평면만 믿는다
COVARIANCE: Final = (
	(0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-2)
)
CONFIG_PART: Final[dict[str, str]] = {
	'coxa': 'coxa', 'femur': 'femur', 'tibia': 'tibla'
}


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""URDF rpy → 3×3 회전 (R = Rz·Ry·Rx)."""
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def axis_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
	"""축 둘레 회전 (로드리게스)."""
	x, y, z = axis / np.linalg.norm(axis)
	c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
	return np.array([
		[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
		[t * x * y + s * z, t * y * y + c, t * y * z - s * x],
		[t * x * z - s * y, t * y * z + s * x, t * z * z + c],
	])


class LegChains:
	"""공식 URDF의 ``base_footprint`` → ``end_{다리}`` 순기구학."""

	def __init__(self, urdf_xml: str, base: str) -> None:
		from urdf_parser_py.urdf import URDF
		robot = URDF.from_xml_string(urdf_xml)
		self._chains: dict[str, list] = {}
		for leg in LEGS:
			names = robot.get_chain(base, f'end_{leg}', links=False)
			chain = []
			for name in names:
				joint = robot.joint_map[name]
				origin = joint.origin
				xyz = np.array(origin.xyz if origin else (0, 0, 0), dtype=float)
				rpy = origin.rpy if origin else (0, 0, 0)
				axis = np.array(joint.axis or (1, 0, 0), dtype=float)
				chain.append((name, joint.type, xyz, rpy_matrix(*rpy), axis))
			self._chains[leg] = chain

	def foot(self, leg: str, angles: dict[str, float]) -> np.ndarray:
		"""다리 하나의 발끝 (몸 틀, m)."""
		rotation, position = np.eye(3), np.zeros(3)
		for name, kind, xyz, fixed, axis in self._chains[leg]:
			position = position + rotation @ xyz
			rotation = rotation @ fixed
			if kind in ('revolute', 'continuous'):
				rotation = rotation @ axis_matrix(axis, angles.get(name, 0.0))
		return position


def official_urdf() -> str:
	"""공식 URDF를 편 것 — `end_RM` 원점만 고친 사본(이슈-0008).

	공식 `rospider_description/urdf/rospider.xacro`의 `end_RM_joint` 원점이 다른
	다리와 15.7 mm 어긋나 RM 발끝 순기구학이 틀린다. 사본은
	`rospider_sim_description/urdf/official_fixed/`(README에 바꾼 한 줄).
	"""
	from ament_index_python.packages import get_package_share_directory
	path = os.path.join(
		get_package_share_directory('rospider_sim_description'), 'urdf',
		'official_fixed', 'rospider.xacro'
	)
	return subprocess.run(
		['xacro', path], check=True, capture_output=True, text=True
	).stdout


def leg_servo_map() -> dict[int, tuple[str, int, int]]:
	"""서보 ID → (URDF 관절, 방향, 중앙) — 공식 보행과 같은 ``kinematics/config.py``."""
	from kinematics import config
	table = {}
	for entry in config.SERVOS.values():
		part, _, leg = (entry['name'].split('_') + ['', '', ''])[:3]
		if part not in CONFIG_PART:
			continue  # 머리 PWM 서보 항목 (ROSpider에는 없다)
		table[entry['id']] = (
			f'{CONFIG_PART[part]}_{leg}_joint', int(entry['direction']),
			int(entry['center'])
		)
	return table


def fit_rigid_2d(
	before: list[tuple[float, float]], after: list[tuple[float, float]]
) -> tuple[float, float, float]:
	"""``after ≈ Rot(phi)·before + d`` 인 (phi, dx, dy) — 최소제곱 2D 강체 맞춤.

	Args:
	    before: 점들 (x, y).
	    after: 같은 순서의 점들.

	Returns:
	    (phi [rad], dx, dy).
	"""
	n = len(before)
	bx = sum(p[0] for p in before) / n
	by = sum(p[1] for p in before) / n
	ax = sum(p[0] for p in after) / n
	ay = sum(p[1] for p in after) / n
	s_cos = s_sin = 0.0
	for (x0, y0), (x1, y1) in zip(before, after):
		u0, v0, u1, v1 = x0 - bx, y0 - by, x1 - ax, y1 - ay
		s_cos += u0 * u1 + v0 * v1
		s_sin += u0 * v1 - v0 * u1
	phi = math.atan2(s_sin, s_cos)
	c, s = math.cos(phi), math.sin(phi)
	return phi, ax - (c * bx - s * by), ay - (s * bx + c * by)


def body_motion(
	before: list[tuple[float, float]], after: list[tuple[float, float]]
) -> tuple[float, float, float]:
	"""디딤 발끝(몸 틀)의 변화 → 몸의 이동 (직전 몸 틀 기준 dx, dy, dyaw).

	발끝은 땅에 붙어 있다. 몸이 (Δ, δθ) 움직이면 몸 틀의 발끝은
	``Rot(−δθ)·(p − Δ)``로 보인다 → 맞춘 (φ, d)에서 δθ = −φ, Δ = −Rot(−φ)·d.
	"""
	phi, dx, dy = fit_rigid_2d(before, after)
	c, s = math.cos(-phi), math.sin(-phi)
	return -(c * dx - s * dy), -(s * dx + c * dy), -phi


class LegOdometry(Node):
	"""TF 발끝 → ``odom_leg``."""

	def __init__(self) -> None:
		super().__init__('leg_odometry')
		self._base = self.declare_parameter(
			'base_frame', 'base_footprint'
		).value
		self._odom = self.declare_parameter('odom_frame', 'odom').value
		self._band = float(self.declare_parameter('stance_band', 0.006).value)
		self._scale = float(self.declare_parameter('scale', 1.0).value)
		self._chains = LegChains(official_urdf(), self._base)
		self._servos = leg_servo_map()
		self._pub = self.create_publisher(Odometry, 'odom_leg', 10)
		self._last: dict[str, tuple[float, float]] | None = None
		self._last_stance: set[str] = set()
		self._last_z: dict[str, float] | None = None
		self._dz = float(self.declare_parameter('stance_dz', 0.0015).value)
		self._last_stamp: Time | None = None
		self._x = self._y = self._yaw = 0.0
		from servo_controller_msgs.msg import ServoStateList
		self.create_subscription(
			ServoStateList, '/controller_manager/servo_states', self._on_servos,
			10
		)

	def _on_servos(self, msg: object) -> None:
		angles = {}
		for state in msg.servo_state:
			entry = self._servos.get(state.id)
			if entry is not None:
				joint, direction, center = entry
				angles[joint] = (
					direction * (state.position - center) * RAD_PER_TICK
				)
		if len(angles) < 18:
			return
		feet = {
			leg: tuple(self._chains.foot(leg, angles)) for leg in LEGS
		}
		self._tick(feet, Time.from_msg(msg.header.stamp))

	def _tick(self, feet: dict[str, tuple[float, float, float]],
		stamp: Time) -> None:
		if self._last_stamp is not None and stamp == self._last_stamp:
			return
		low = min(f[2] for f in feet.values())
		# 낮고, 직전과 높이가 거의 같은 발 (들리기 시작·내려앉는 중인 발은 뺀다)
		stance = {
			leg for leg, f in feet.items()
			if f[2] <= low + self._band and (
				self._last_z is None or abs(f[2] - self._last_z[leg]) < self._dz
			)
		}
		now_xy = {leg: (f[0], f[1]) for leg, f in feet.items()}
		dx = dy = dyaw = 0.0
		if self._last is not None:
			common = sorted(stance & self._last_stance)
			if len(common) >= 2:
				dx, dy, dyaw = body_motion(
					[self._last[leg] for leg in common],
					[now_xy[leg] for leg in common]
				)
				dx, dy = dx * self._scale, dy * self._scale
		dt = (
			(stamp - self._last_stamp).nanoseconds * 1e-9
			if self._last_stamp is not None else 0.0
		)
		c, s = math.cos(self._yaw), math.sin(self._yaw)
		self._x += c * dx - s * dy
		self._y += s * dx + c * dy
		self._yaw += dyaw
		self._last, self._last_stance, self._last_stamp = now_xy, stance, stamp
		self._last_z = {leg: f[2] for leg, f in feet.items()}
		self._publish(stamp, dx, dy, dyaw, dt)

	def _publish(self, stamp: Time, dx: float, dy: float, dyaw: float,
		dt: float) -> None:
		msg = Odometry()
		msg.header.stamp = stamp.to_msg()
		msg.header.frame_id = self._odom
		msg.child_frame_id = self._base
		msg.pose.pose.position.x, msg.pose.pose.position.y = self._x, self._y
		msg.pose.pose.orientation.z = math.sin(self._yaw / 2)
		msg.pose.pose.orientation.w = math.cos(self._yaw / 2)
		if dt > 0:
			msg.twist.twist.linear.x = dx / dt
			msg.twist.twist.linear.y = dy / dt
			msg.twist.twist.angular.z = dyaw / dt
		for i, v in COVARIANCE:
			msg.pose.covariance[i] = v
			msg.twist.covariance[i] = v
		self._pub.publish(msg)


def main() -> None:
	"""노드를 띄운다."""
	rclpy.init()
	node = LegOdometry()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
