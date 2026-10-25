"""학습된 보행 정책(ONNX)을 공식 서보 토픽으로 돌리는 노드.

관측 → ONNX 정책 → 관절 목표 = 선 자세 + 삼각보행 사전 + scale × 출력 → 저역 필터 →
``/servo_controller``(공식 ServosPosition, 펄스). 관측 순서는 학습 환경
(rl/rospider_rl/env_cfg.py ``PolicyCfg``)과 같아야 한다 — 내보낼 때 쓴 ``policy_meta.json``
(관절 순서·선 자세·배율)을 함께 읽는다.

실물이 재는 것만 관측한다 (ADR-0014): IMU 각속도·중력 방향(``/imu`` — imu_link 틀이라
TF로 base_link 틀로 돌린다, ADR-0009: 공식 IMU는 몸통에 요 −90°로 붙어 있다), 명령(``/cmd_vel``),
관절 위치(되읽기 또는 마지막 명령 — 버스 서보 되읽기 주기는 미확인), 관절 속도(차분),
직전 행동, 보행 위상. 50 Hz. 실기체 전 시뮬(공식 스택 가상 보드)에서 같은 노드로 검증한다.
"""
import json
import math
import pathlib
import time
from typing import Final

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from servo_controller_msgs.msg import ServoPosition, ServosPosition

from rospider_virtual_hw import servo_map, topics

GRAVITY: Final[np.ndarray] = np.array([0.0, 0.0, -1.0])


class TripodPrior:
	"""rl/rospider_rl/gait.py ``TripodGait``의 numpy 판 — 상수는 gait_params에서."""

	def __init__(self, joint_order: list[str], params: dict) -> None:
		self.p = params
		self.phase = 0.0
		n = len(joint_order)
		self.leg_phase = np.zeros(n)
		self.side = np.zeros(n)
		self.is_coxa = np.zeros(n)
		self.is_femur = np.zeros(n)
		self.is_tibia = np.zeros(n)
		for i, name in enumerate(joint_order):
			part, leg, _ = name.split('_')
			self.leg_phase[i] = params['tripod_phase'][leg]
			self.side[i] = params['left'][leg]
			self.is_coxa[i] = part == 'coxa'
			self.is_femur[i] = part == 'femur'
			self.is_tibia[i] = part == 'tibla'

	def step(
		self, dt: float, vx: float, wz: float, vy: float = 0.0,
	) -> np.ndarray:
		"""위상을 돌리고 관절 오프셋을 낸다 (gait.py와 같은 식)."""
		p = self.p
		moving = math.hypot(vx, vy) > p['move_threshold'] \
			or abs(wz) > p['move_threshold']
		if moving:
			self.phase = (self.phase + 2 * math.pi * p['freq_hz'] * dt) \
				% (2 * math.pi)
		theta = self.phase + self.leg_phase
		lift = np.clip(np.sin(theta), 0.0, None) * float(moving)
		left_speed = vx - wz * p['turn_half_width']
		right_speed = vx + wz * p['turn_half_width']
		speed = np.where(self.side > 0, left_speed, right_speed)
		amplitude = np.clip(
			speed * p['swing_per_mps'], -p['swing_max'], p['swing_max']) \
			* float(moving)
		swing = -np.cos(theta) * amplitude * p['swing_sign'] * self.side
		return (
			self.is_coxa * swing
			+ self.is_femur * p['lift_sign'] * p['lift_femur'] * lift
			+ self.is_tibia * p['lift_sign'] * p['lift_tibia'] * lift)

	def phase_obs(self) -> np.ndarray:
		"""(sin, cos)."""
		return np.array([math.sin(self.phase), math.cos(self.phase)])


class PolicyRunner(Node):
	"""ONNX 보행 정책을 50 Hz로 돌린다."""

	def __init__(self) -> None:
		super().__init__('policy_runner')
		self.declare_parameter('onnx_path', '')
		self.declare_parameter('meta_path', '')
		self.declare_parameter('rate_hz', 50.0)
		self.declare_parameter('joint_source', 'command')  # command | readback
		self.declare_parameter('action_lowpass_hz', 8.0)
		self.declare_parameter('enabled', True)
		onnx_path = self.get_parameter('onnx_path').value
		meta_path = self.get_parameter('meta_path').value
		if not onnx_path or not meta_path:
			raise RuntimeError('onnx_path·meta_path 파라미터가 필요하다')
		import onnxruntime as ort

		self.session = ort.InferenceSession(
			onnx_path, providers=['CPUExecutionProvider'])
		self.input_name = self.session.get_inputs()[0].name
		meta = json.loads(pathlib.Path(meta_path).read_text(encoding='utf-8'))
		self.joint_order: list[str] = meta['joint_order']
		self.default_pos = np.array(meta['default_joint_pos'])
		self.scale = float(meta['action_scale'])
		# 서보 속도 한계 (rad/s): export.py가 meta에 적는다 (robot.py LEG_SERVO)
		self.joint_vel_limit = float(meta.get('joint_vel_limit', 5.82))
		self.prior = TripodPrior(self.joint_order, meta['gait'])
		self.prior_weight = float(meta.get('prior_weight', 1.0))
		self.dt = 1.0 / float(self.get_parameter('rate_hz').value)
		self.servos = {
			s.joint: s for s in servo_map.load_official().values()}
		self.last_action = np.zeros(len(self.joint_order))
		self.joint_pos = self.default_pos.copy()
		self.prev_joint_pos = self.default_pos.copy()
		self.filtered = self.default_pos.copy()
		self.prev_target = self.default_pos.copy()
		self.ang_vel = np.zeros(3)
		self.gravity_b = GRAVITY.copy()
		self.cmd = np.zeros(3)
		# IMU 틀: 'base'면 /imu 값을 몸통 틀로 보고 그대로 쓴다(가상 보드 시뮬에서 평지 정책이
		# 그렇게 걸었다 — 실험-0028), 'imu'면 TF(base_link←imu_link)로 돌린다. 실기체 /imu 축은
		# 돌아 보면서 확인할 것 (ADR-0009: 드라이버는 안 돌리고 imu_link로 낸다)
		self.declare_parameter('imu_frame', 'base')
		# 진단: 관측 65 + 행동 18을 줄마다 CSV로 남긴다 ('' 이면 안 남김) — sim2sim 분포 비교용
		self.declare_parameter('obs_log', '')
		# 진단: 0이면 정책 출력을 끄고 사전 보행만 (sim2sim 분리 시험)
		self.declare_parameter('policy_weight', 1.0)
		log_path = str(self.get_parameter('obs_log').value)
		self._obs_log = open(log_path, 'w') if log_path else None
		self.imu_in_base = np.eye(3) \
			if self.get_parameter('imu_frame').value == 'base' \
			else self._imu_mount_rotation()
		self.create_subscription(Imu, topics.TOPIC_IMU, self._on_imu, 10)
		self.create_subscription(
			Twist, topics.TOPIC_CMD_VEL_STD, self._on_cmd, 10)
		self.create_subscription(
			JointState, '/joint_states', self._on_joints, 10)
		self._servo_pub = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 10)
		self.create_timer(self.dt, self._tick)
		self.get_logger().info(
			f'정책 {onnx_path}, 관절 {len(self.joint_order)}개, '
			f'{1 / self.dt:.0f} Hz, 관절 공급원 '
			f'{self.get_parameter("joint_source").value}')

	def _imu_mount_rotation(self) -> np.ndarray:
		"""imu_link 벡터를 base_link로 돌리는 행렬 — TF(base_link ← imu_link)에서.

		TF가 없으면 파라미터 ``imu_yaw_rad``(기본 −90°, 공식 URDF imu_joint)로.
		"""
		import tf2_ros

		self.declare_parameter('imu_yaw_rad', -math.pi / 2)
		buffer = tf2_ros.Buffer()
		tf2_ros.TransformListener(buffer, self)
		deadline = time.monotonic() + 2.0
		while time.monotonic() < deadline:
			rclpy.spin_once(self, timeout_sec=0.1)
			try:
				t = buffer.lookup_transform(
					'base_link', 'imu_link', rclpy.time.Time())
			except Exception:  # noqa: BLE001 — 아직 없음
				continue
			q = t.transform.rotation
			self.get_logger().info('IMU 틀 회전: TF base_link←imu_link')
			return quaternion_matrix((q.x, q.y, q.z, q.w))
		yaw = float(self.get_parameter('imu_yaw_rad').value)
		self.get_logger().warning(
			f'TF base_link←imu_link 없음 — 파라미터 imu_yaw_rad {yaw:.3f}')
		return quaternion_matrix(
			(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))

	def _on_imu(self, msg: Imu) -> None:
		omega_imu = np.array([
			msg.angular_velocity.x, msg.angular_velocity.y,
			msg.angular_velocity.z])
		self.ang_vel = self.imu_in_base @ omega_imu
		q = msg.orientation
		gravity_imu = rotate_inverse((q.x, q.y, q.z, q.w), GRAVITY)
		self.gravity_b = self.imu_in_base @ gravity_imu

	def _on_cmd(self, msg: Twist) -> None:
		self.cmd = np.array([msg.linear.x, msg.linear.y, msg.angular.z])

	def _on_joints(self, msg: JointState) -> None:
		if self.get_parameter('joint_source').value != 'readback':
			return
		index = {n: i for i, n in enumerate(msg.name)}
		for k, name in enumerate(self.joint_order):
			if name in index:
				self.joint_pos[k] = msg.position[index[name]]

	def observation(self) -> np.ndarray:
		"""env_cfg.PolicyCfg 순서: 각속도 3, 중력 3, 명령 3, 관절 위치 18, 관절 속도 18,
		직전 행동 18, 위상 2."""
		# 서보는 물리적으로 velocity_limit을 못 넘는다. 명령 차분은 넘을 수 있어 그대로 주면 학습
		# 분포(표준편차 6 rad/s)의 3배가 들어가 정책이 포화·되먹임한다 (실험-0028 sim2sim 진단)
		joint_vel = np.clip(
			(self.joint_pos - self.prev_joint_pos) / self.dt,
			-self.joint_vel_limit, self.joint_vel_limit)
		self.prev_joint_pos = self.joint_pos.copy()
		return np.concatenate([
			self.ang_vel, self.gravity_b, self.cmd,
			self.joint_pos - self.default_pos, joint_vel,
			self.last_action, self.prior.phase_obs()]).astype(np.float32)

	def _tick(self) -> None:
		if not self.get_parameter('enabled').value:
			return
		obs = self.observation()[None, :]
		action = self.session.run(
			None, {self.input_name: obs})[0][0].astype(np.float64)
		if self._obs_log is not None:  # 진단: 관측·행동을 CSV로 (obs_log 파라미터)
			self._obs_log.write(','.join(
				f'{v:.4f}' for v in np.concatenate([obs[0], action])) + '\n')
		prior = self.prior.step(
			self.dt, float(self.cmd[0]), float(self.cmd[2]), float(self.cmd[1]))
		policy_weight = float(self.get_parameter('policy_weight').value)
		target = self.default_pos + self.prior_weight * prior \
			+ self.scale * action * policy_weight
		# 서보 대역폭 보호: 1차 저역 (Weddington 2026, 8 Hz)
		cutoff = float(self.get_parameter('action_lowpass_hz').value)
		alpha = 1.0 if cutoff <= 0 else \
			self.dt / (self.dt + 1.0 / (2 * math.pi * cutoff))
		self.filtered += alpha * (target - self.filtered)
		# 서보 속도 한계만큼만 움직인다 — Isaac 구동기(velocity_limit)와 같게. Gazebo 가상 보드 서보는
		# 한 샘플 안에 목표에 닿아(계단 응답 <50 ms) 먼 목표가 그대로 급격한 움직임이 됐다 (실험-0028)
		step = self.joint_vel_limit * self.dt
		self.filtered = self.prev_target + np.clip(
			self.filtered - self.prev_target, -step, step)
		self.prev_target = self.filtered.copy()
		self.last_action = action
		if self.get_parameter('joint_source').value == 'command':
			self.joint_pos = self.filtered.copy()
		self._publish(self.filtered)

	def _publish(self, targets: np.ndarray) -> None:
		msg = ServosPosition()
		msg.duration, msg.position_unit = float(self.dt), 'pulse'
		for name, angle in zip(self.joint_order, targets):
			servo = self.servos[name]
			msg.position.append(ServoPosition(
				id=servo.id,
				position=float(servo_map.rad_to_pulse(servo, float(angle)))))
		self._servo_pub.publish(msg)


def quaternion_matrix(q: tuple) -> np.ndarray:
	"""쿼터니언 (x, y, z, w) → 3×3 회전 행렬."""
	x, y, z, w = q
	return np.array([
		[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
		[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
		[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
	])


def rotate_inverse(q: tuple, v: np.ndarray) -> np.ndarray:
	"""월드 벡터 v를 쿼터니언 q(x, y, z, w)의 역으로 돌린다 (몸 틀로)."""
	x, y, z, w = q
	# q⁻¹ v q
	qv = np.array([x, y, z])
	t = 2.0 * np.cross(qv, v)
	return v - w * t + np.cross(qv, t)


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = PolicyRunner()
	try:
		rclpy.spin(node)
	except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
