#!/usr/bin/env python3
"""삼각보행으로 다리 18축을 움직이는 노드.

역기구학은 **공식 `kinematics.so`를 그대로 쓴다.** 그 바이너리가 aarch64
전용이라 ARM64 컨테이너에서 `ik_server.py`를 띄워 두고 TCP로 물어본다
(tools/ik_server.py 참고). 보행 궤적(어느 발을 언제 들고 어디로 옮길지)만
여기서 만든다.

    /cmd_vel (Twist) ─→ 이 노드 ─→ /leg_controller/joint_trajectory

값은 전부 config/gait.yaml에 있다. 코드에 좌표나 임계값을 박지 않는다.
"""
import json
import math
import socket
import sys
from typing import Final

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

NODE_NAME: Final[str] = 'gait_node'
# ROS 표준·ros2_control 이름 그대로 (규칙.md 3부 예외)
TOPIC_CMD_VEL: Final[str] = 'cmd_vel'
TOPIC_LEG_TRAJECTORY: Final[str] = '/leg_controller/joint_trajectory'
# 다리 오도메트리: 보행이 내는 보폭으로 잰 몸 속도 (EKF가 받는다)
TOPIC_GAIT_ODOM: Final[str] = '/odom_gait'
# 이보다 작은 속도 명령은 멈춤으로 본다 (m/s, rad/s)
MOVING_THRESHOLD: Final[float] = 1e-3

# 공식 build_in_pose.py의 DEFAULT_POSE (mm). 다리마다 x, y, z 한 줄
# yapf: disable
DEFAULT_STANCE_FEET_MM: Final[list[float]] = [
	163.6, 140.805, -70.0,      # 1 LF
	0.0, 183.535, -70.0,        # 2 LM
	-163.6, 140.805, -70.0,     # 3 LR
	-163.6, -140.805, -70.0,    # 4 RR
	0.0, -183.535, -70.0,       # 5 RM
	163.6, -140.805, -70.0,     # 6 RF
]
# yapf: enable


def stance_from(flat: list[float], crouch: float) -> list[list[float]]:
	"""18개 평평한 목록 → 다리별 발끝 [x, y, z + crouch] (mm)."""
	return [
		[flat[i], flat[i + 1], flat[i + 2] + crouch] for i in range(0, 18, 3)
	]


def is_rest_phase(phase: float, count: int) -> bool:
	"""공식 궤적에서 멈춰도 디딘 발이 안 끌리는 칸인가 (1/4·3/4 주기)."""
	index = round(phase * count) % count
	return index in (round(count * 0.25), round(count * 0.75))


class IkClient:
	"""ARM64 컨테이너에서 도는 공식 IK 서버와 이야기한다.

	Attributes:
	    _address: 서버 (호스트, 포트).
	    _timeout: 연결·응답 제한 시간 [s].
	"""

	def __init__(self, host: str, port: int, timeout: float = 1.0) -> None:
		self._address = (host, port)
		self._timeout = timeout
		self._stream = None

	def _connect(self) -> None:
		sock = socket.create_connection(self._address, timeout=self._timeout)
		sock.settimeout(self._timeout)
		self._stream = sock.makefile('rw')

	def request(self, payload: dict) -> dict | None:
		"""JSON 한 줄 요청 → 한 줄 응답. 서버에 닿지 못하면 None."""
		for attempt in (1, 2):  # 끊겼으면 한 번 다시 잇는다
			try:
				if self._stream is None:
					self._connect()
				self._stream.write(json.dumps(payload) + '\n')
				self._stream.flush()
				return json.loads(self._stream.readline())
			except Exception:
				self._stream = None
				if attempt == 2:
					return None
		return None

	def solve(self,
				feet_mm: list[list[float]]) -> list[list[float] | None] | None:
		"""발끝 좌표 6개로 관절 각도 6묶음을 구한다.

		Returns:
		    다리별 (coxa, femur, tibia) [rad]. 도달 불가인 다리는 None,
		    서버에 닿지 못하면 전체가 None.
		"""
		reply = self.request({'legs': feet_mm})
		return None if reply is None else reply.get('angles')

	def cycle(
		self,
		velocity: tuple[float, float, float],
		stance: list[list[float]],
		period: float,
		height: float,
		gait: int,
	) -> list[list[list[float]]] | None:
		"""공식 보행 궤적 한 주기 ([칸][다리][x, y, z] mm). 속도는 mm/s·rad/s."""
		reply = self.request({
			'cmd_vel': list(velocity), 'pose': stance, 'period': period,
			'height': height, 'gait': gait
		})
		return None if reply is None else reply.get('steps')


def stance_speed(
	steps: list[list[list[float]]], period: float
) -> tuple[float, float]:
	"""공식 궤적에서 디딘 발이 몸을 미는 이론 속도 (m/s, 몸 기준).

	바닥에 붙은 칸(z가 가장 낮은 칸)끼리 발끝이 뒤로 가는 만큼 몸이 앞으로 간다.
	삼각보행은 두 조가 반 주기씩 디디므로, 명령 속도의 두 배가 나올 수 있다.
	"""
	dt = period / len(steps)
	ground = min(point[2] for step in steps for point in step)
	vx = vy = 0.0
	count = 0
	for now, after in zip(steps, steps[1:]):
		for a, b in zip(now, after):
			if abs(a[2] - ground) < 0.5 and abs(b[2] - ground) < 0.5:
				vx -= (b[0] - a[0]) / dt
				vy -= (b[1] - a[1]) / dt
				count += 1
	if count == 0:
		return 0.0, 0.0
	return vx / count / 1000.0, vy / count / 1000.0


class GaitNode(Node):
	"""`/cmd_vel`을 받아 삼각보행 관절 궤적을 내는 노드."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)

		# ── 1) 파라미터 ──
		self.declare_parameters(
			'',
			[
				('ik_host', '127.0.0.1'),
				('ik_port', 5599),
				('rate_hz', 50.0),
				# 'official' = 공식 CmdVelGenerator 궤적 (IK 서버가 kinematics.so로 낸다),
				# 'ours' = 예전 자체 공식 (비교용)
				('trajectory', 'official'),
				('gait_type', 2),  # 공식 step_controller 기본 cmd_gait
				# 공식 move_controller.py가 명령을 자르는 값 (m/s, rad/s)
				('max_linear_x', 0.12),
				('max_linear_y', 0.10),
				('max_angular_z', 0.6),
				('cycle_seconds', 1.0),
				('step_length_mm_per_mps', 700.0),
				('step_height_mm', 25.0),
				('max_step_mm', 45.0),
				('turn_gain', 1.0),
				('joint_signs', [1.0, 1.0, 1.0]),
				('stance_feet_mm', DEFAULT_STANCE_FEET_MM),
				# 몸통을 이만큼 낮춘다 (mm). 발끝 z를 그만큼 올린다
				('crouch_mm', 0.0),
				# 서 있을 때 자세(stance_feet_mm·crouch_mm)를 바꾸면 다리를 하나씩
				# 들어 옮긴다. 다리 하나에 걸리는 시간 (s)
				('stance_step_seconds', 1.0),
				('leg_names', ['LF', 'LM', 'LR', 'RR', 'RM', 'RF']),
				('tripod_a', [0, 2, 4]),  # 공식 번호 1,3,5 → LF, LR, RM
				# 다리 오도메트리 배율 = 실제 속도 / 보폭 이론 속도 (미끄러짐).
				# 공식 궤적, Gazebo 평지 참값 / 이론(명령의 2배, 삼각보행), 제어기
				# 열린 루프, 작업 걷기 속도 0.027 m/s에서: 앞뒤 0.80~0.87, 옆 0.62~0.67.
				# 0.04에서는 0.93·0.80 — 느릴수록 더 미끄러진다 (실험-0016).
				# 실기체는 다시 잰다
				('odom_scale_x', 0.83),
				('odom_scale_y', 0.65),
				('odom_velocity_stddev', 0.02),  # m/s
			]
		)
		param = self.get_parameter
		self._rate = param('rate_hz').value
		self._trajectory = param('trajectory').value
		self._gait_type = int(param('gait_type').value)
		self._limits = (
			param('max_linear_x').value, param('max_linear_y').value,
			param('max_angular_z').value
		)
		self._cycle = param('cycle_seconds').value
		self._step_scale = param('step_length_mm_per_mps').value
		self._lift = param('step_height_mm').value
		self._max_step = param('max_step_mm').value
		self._turn_gain = param('turn_gain').value
		self._signs = list(param('joint_signs').value)
		self._flat = list(param('stance_feet_mm').value)
		self._crouch = param('crouch_mm').value
		self._stance = stance_from(self._flat, self._crouch)
		self._stance_step = param('stance_step_seconds').value
		self._leg_names = list(param('leg_names').value)
		self._tripod_a = set(param('tripod_a').value)
		self._odom_scale = (
			param('odom_scale_x').value, param('odom_scale_y').value
		)
		self._odom_variance = param('odom_velocity_stddev').value**2

		# ── 2) 상태 ──
		self._ik = IkClient(param('ik_host').value, int(param('ik_port').value))
		self._cmd = Twist()
		# 이번 주기에 걷는 속도 (vx, vy, wz). 멈추라는 명령이 와도 공식 궤적이면 쉬는 위상까지
		# 마저 걷는다 (_update_walk)
		self._walk = (0.0, 0.0, 0.0)
		self._phase = 0.0
		self._cycle_key = None  # 공식 궤적을 받은 (명령, 자세)
		self._steps: list[list[list[float]]] = []
		self._step_speed = (0.0, 0.0)  # 그 궤적의 이론 몸 속도 (m/s)
		# 발끝이 지금 있는 자세. 목표(_stance)와 다르면 다리 하나씩 옮긴다
		self._current = [list(foot) for foot in self._stance]
		self._shift_progress = 0.0
		self._is_warned = False
		self._joint_names = []
		for leg in self._leg_names:
			self._joint_names += [
				f'coxa_{leg}_joint', f'femur_{leg}_joint', f'tibla_{leg}_joint'
			]

		# ── 3) Sub / Pub ──
		self._cmd_sub = self.create_subscription(
			Twist, TOPIC_CMD_VEL, self.cmd_vel_callback, 10
		)
		self._gait_odom_pub = self.create_publisher(
			Odometry, TOPIC_GAIT_ODOM, 10
		)
		self._trajectory_pub = self.create_publisher(
			JointTrajectory, TOPIC_LEG_TRAJECTORY, 10
		)

		self.add_on_set_parameters_callback(self.parameters_callback)

		# ── 4) Timer ──
		self._timer = self.create_timer(1.0 / self._rate, self.timer_callback)
		self.get_logger().info('보행 노드 시작. /cmd_vel 대기')

	def parameters_callback(
		self, parameters: list[Parameter]
	) -> SetParametersResult:
		"""자세 파라미터가 바뀌면 목표 자세를 새로 정한다 (옮기기는 타이머가)."""
		for parameter in parameters:
			if parameter.name == 'stance_feet_mm':
				if len(parameter.value) != 18:
					return SetParametersResult(
						successful=False, reason='발 6개 × (x, y, z) = 18개'
					)
				self._flat = list(parameter.value)
			elif parameter.name == 'crouch_mm':
				self._crouch = float(parameter.value)
			# 미끄러짐 배율은 자세마다 다르다 — 자세를 바꿀 때 함께 바꾼다
			elif parameter.name == 'odom_scale_x':
				self._odom_scale = (float(parameter.value), self._odom_scale[1])
			elif parameter.name == 'odom_scale_y':
				self._odom_scale = (self._odom_scale[0], float(parameter.value))
		self._stance = stance_from(self._flat, self._crouch)
		return SetParametersResult(successful=True)

	def cmd_vel_callback(self, msg: Twist) -> None:
		"""속도 명령을 공식 한계로 잘라 저장한다. 다음 주기에 반영된다."""
		limit_x, limit_y, limit_z = self._limits
		msg.linear.x = max(-limit_x, min(limit_x, msg.linear.x))
		msg.linear.y = max(-limit_y, min(limit_y, msg.linear.y))
		msg.angular.z = max(-limit_z, min(limit_z, msg.angular.z))
		self._cmd = msg

	def _update_walk(self) -> None:
		"""이번 주기에 걸을 속도를 정한다.

		공식 궤적에서 아무 위상에나 멈추면 디딘 발이 기본 자세로 한 번에 끌려(0.027 m/s에서
		최대 13.5 mm) 몸이 미끄러지고, 다리 오도메트리는 그것을 못 센다 — 짧게 걷고 서기를
		되풀이하는 작업에서 쌓였다 (실험-0016). 공식 컨트롤러(move.py)도 멈출 때 걸음을 마친다.
		그래서 명령이 0이 되면 쉬는 위상(1/4·3/4 주기: 디딘 발이 기본 자세 0.5 mm 안, 든 발만
		위에 있다)까지 직전 속도로 마저 걷는다.
		"""
		command = (self._cmd.linear.x, self._cmd.linear.y, self._cmd.angular.z)
		if max(map(abs, command)) > MOVING_THRESHOLD:
			self._walk = command
			return
		if self._trajectory != 'official' or not self._steps:
			self._walk = (0.0, 0.0, 0.0)
			return
		if is_rest_phase(self._phase, len(self._steps)):
			self._walk = (0.0, 0.0, 0.0)

	def _official_feet(self) -> list[list[float]] | None:
		"""공식 궤적에서 지금 위상의 발끝. 명령·자세가 바뀌면 궤적을 다시 받는다."""
		# 1 mm/s·0.01 rad/s로 묶는다 — 비례 제어는 매 주기 명령이 조금씩 바뀐다
		velocity = (
			round(self._walk[0] * 1000.0), round(self._walk[1] * 1000.0),
			round(self._walk[2], 2)
		)
		stance = tuple(map(tuple, self._stance))
		key = (velocity, stance, self._lift, self._cycle)
		if key != self._cycle_key:
			steps = self._ik.cycle(
				velocity, self._stance, self._cycle, self._lift, self._gait_type
			)
			if not steps:
				return None
			self._steps, self._cycle_key = steps, key
			self._step_speed = stance_speed(steps, self._cycle)
		count = len(self._steps)
		return self._steps[int(self._phase * count) % count]

	def _foot_targets(self) -> tuple[list[list[float]], bool]:
		"""지금 위상에서 각 다리의 발끝 목표를 만든다.

		멈춰 있으면 기본 자세 그대로다. 명령이 있으면 삼각보행으로 절반씩
		번갈아 든다.

		Returns:
		    (다리별 발끝 [mm], 움직이는 중인가).
		"""
		vx, vy, wz = self._walk
		is_moving = max(abs(vx), abs(vy), abs(wz)) > MOVING_THRESHOLD
		if not is_moving and self._current != self._stance:
			return self._shift_feet(), False  # 걷기 위상은 그대로
		self._current = [list(foot) for foot in self._stance]
		if is_moving and self._trajectory == 'official':
			official = self._official_feet()
			if official is not None:
				return [list(foot) for foot in official], True
		feet = []
		for index, (x0, y0, z0) in enumerate(self._stance):
			if not is_moving:
				feet.append([x0, y0, z0])
				continue

			# A조와 B조는 위상이 반 바퀴 어긋난다
			phase = self._phase
			if index not in self._tripod_a:
				phase = (self._phase + 0.5) % 1.0
			is_swing = phase < 0.5
			# 스윙이면 뒤→앞, 스탠스면 앞→뒤로 천천히 민다
			if is_swing:
				travel = (phase / 0.5) - 0.5
			else:
				travel = 0.5 - ((phase - 0.5) / 0.5)

			# 보폭을 다리가 닿는 범위로 자른다. 안 자르면 큰 명령에서 IK가
			# 도달 불가를 내고 그 주기를 통째로 건너뛰어, 빠르게 걷기는커녕
			# 제자리에 선다.
			limit = self._max_step
			step_x = max(-limit, min(limit, vx * self._step_scale))
			step_y = max(-limit, min(limit, vy * self._step_scale))
			dx = step_x * travel
			dy = step_y * travel
			# 제자리 회전은 발끝을 몸체 중심 둘레로 접선 방향으로 민다.
			# 한 주기에 몸이 wz × 주기만큼 돌려면 발끝은 **자기 반경 × 그
			# 각도**만큼 움직여야 한다. 예전엔 반경을 안 곱하고 고정
			# 배율(60 mm/rad/s)을 썼다 — 필요한 양의 1/5이라 회전이 명령의
			# 5%밖에 안 됐다 (Nav2가 목표에 못 간 원인). turn_gain은 미세 조정용
			radius = math.hypot(x0, y0)
			if radius > 1e-6:
				tangent = (-y0 / radius, x0 / radius)
				arc = wz * self._cycle * radius * self._turn_gain  # mm
				# 호도 보폭 상한(공식 범위 65 mm)으로 자른다. 회전은 약 0.25 rad/s
				# 에서 포화된다 (0.4 명령 → 0.25 실측)
				arc = max(-limit, min(limit, arc))
				dx += tangent[0] * arc * travel
				dy += tangent[1] * arc * travel

			dz = 0.0
			if is_swing:
				dz = self._lift * math.sin(math.pi * phase / 0.5)
			feet.append([x0 + dx, y0 + dy, z0 + dz])
		return feet, is_moving

	def _shift_feet(self) -> list[list[float]]:
		"""자세 바꾸기 한 주기: 목표와 다른 첫 다리를 들어 옮긴다.

		나머지 다섯 다리는 그대로 짚고 있다. 한꺼번에 옮기면 몸이 미끄러진다.
		"""
		leg = next(
			i for i, (now, goal) in enumerate(zip(self._current, self._stance))
			if now != goal
		)
		self._shift_progress += 1.0 / (self._rate * self._stance_step)
		progress = min(1.0, self._shift_progress)
		start, goal = self._current[leg], self._stance[leg]
		foot = [a + (b - a) * progress for a, b in zip(start, goal)]
		foot[2] += self._lift * math.sin(math.pi * progress)
		feet = [list(f) for f in self._current]
		feet[leg] = foot
		if progress >= 1.0:
			self._current[leg] = list(goal)
			self._shift_progress = 0.0
			self.get_logger().info(f'자세 바꾸기: {self._leg_names[leg]} 옮김')
		return feet

	def gait_velocity(self) -> tuple[float, float]:
		"""지금 명령으로 내는 보폭에서 몸 속도를 추정한다 (m/s, 몸 기준).

		보폭(발이 딛고 미는 거리)은 스탠스 반 주기 동안 몸을 그만큼 민다.
		미끄러짐 배율을 곱한다. 제자리 회전은 0 — 라이다 오도메트리(rf2o)는
		회전 중 전진 20 cm/s(±48)를 냈다 (라이다가 회전 중심에서 10 cm 앞).
		"""
		vx, vy, wz = self._walk
		if max(abs(vx), abs(vy), abs(wz)) <= MOVING_THRESHOLD:
			return 0.0, 0.0
		if self._trajectory == 'official' and self._steps:
			return (
				self._step_speed[0] * self._odom_scale[0],
				self._step_speed[1] * self._odom_scale[1],
			)
		limit = self._max_step
		half = self._cycle / 2.0
		step_x = max(-limit, min(limit, vx * self._step_scale))
		step_y = max(-limit, min(limit, vy * self._step_scale))
		return (
			step_x / half / 1000.0 * self._odom_scale[0],
			step_y / half / 1000.0 * self._odom_scale[1],
		)

	def publish_gait_odom(self) -> None:
		"""다리 오도메트리를 낸다 (속도만, 공분산 포함)."""
		vx, vy = self.gait_velocity()
		message = Odometry()
		message.header.stamp = self.get_clock().now().to_msg()
		message.header.frame_id = 'odom'
		message.child_frame_id = 'base_footprint'
		message.twist.twist.linear.x = vx
		message.twist.twist.linear.y = vy
		covariance = [0.0] * 36
		covariance[0] = covariance[7] = self._odom_variance
		for i in (14, 21, 28, 35):  # z·롤·피치·yaw 속도는 모른다
			covariance[i] = 1e3
		message.twist.covariance = covariance
		self._gait_odom_pub.publish(message)

	def timer_callback(self) -> None:
		"""한 주기: 발끝 목표 → IK → 관절 궤적 발행."""
		self._update_walk()
		feet, is_moving = self._foot_targets()
		angles = self._ik.solve(feet)
		if angles is None:
			if not self._is_warned:
				self.get_logger(
				).warn('IK 서버에 연결할 수 없다. tools/ik_server.py가 떠 있는지 볼 것')
				self._is_warned = True
			return
		self._is_warned = False

		positions = []
		for leg_angles in angles:
			if leg_angles is None:  # 도달 불가. 이번 주기는 건너뛴다
				return
			positions += [
				sign * angle for sign, angle in zip(self._signs, leg_angles)
			]

		message = JointTrajectory()
		message.joint_names = self._joint_names
		point = JointTrajectoryPoint()
		point.positions = positions
		step = 1.0 / self._rate
		# 여유 2배
		point.time_from_start = Duration(sec=0, nanosec=int(step * 2e9))
		message.points = [point]
		self._trajectory_pub.publish(message)

		self.publish_gait_odom()
		if is_moving:
			self._phase = (self._phase + step / self._cycle) % 1.0


def selftest() -> None:
	"""디딘 발이 20 ms에 2 mm 뒤로 가면 몸은 0.1 m/s 앞으로."""
	steps = [
		[[0.0, 0.0, -70.0], [0.0, 0.0, -50.0]],
		[[-2.0, 0.0, -70.0], [9.0, 0.0, -50.0]],  # 든 발은 세지 않는다
	]
	vx, vy = stance_speed(steps, 0.04)
	assert abs(vx - 0.1) < 1e-9 and vy == 0.0, (vx, vy)
	# 50칸이면 12·38칸 (위상 0.24·0.76). 0.02씩 더해 온 부동소수 위상도 맞힌다
	phase = sum([0.02] * 12)
	assert is_rest_phase(phase, 50) and is_rest_phase(0.76, 50)
	assert not is_rest_phase(0.5, 50) and not is_rest_phase(0.0, 50)
	print('selftest OK')


def main(args: list[str] | None = None) -> None:
	"""노드 진입점. `--selftest`면 궤적 속도 계산만 본다."""
	if '--selftest' in sys.argv:
		selftest()
		return
	rclpy.init(args=args)
	node = GaitNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info('종료')
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
