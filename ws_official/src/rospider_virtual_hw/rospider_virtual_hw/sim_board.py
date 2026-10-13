"""시뮬 보드 — 공식 ``ros_robot_controller_sdk.Board``와 같은 모양,
시리얼 대신 시뮬레이터.

공식 ``ros_robot_controller_node``는 고치지 않는다. 그 노드가 ``Board()``를
만들 때 이 클래스가 대신 들어간다 (``so_hook``). 메서드 이름·인자·돌려주는
모양은 공식 SDK와 같다 — 공식 노드의 버그(SDK에 없는
``bus_servo_read_voltage``·``bus_servo_read_torque``를 부름)도 실물처럼 그대로
AttributeError가 난다.

실물과 맞춘 것
- 버스 서보: ``(시간, [[ID, 펄스]…])``를 받으면 **서보마다 따로** 지금
  자리에서 목표까지 그 시간 동안 고르게 간다 (버스 서보 펌웨어 동작).
  시간·펄스는 SDK처럼 ms·정수로 자른다. 시간이 서보 최고 속도보다 짧으면
  시뮬 관절 속도 한계가 막는다 (rospider_sim_description hardware)
- 위치 되읽기: 시뮬 관절각 → 펄스 정수 (실물 서보는 포텐셔미터 값을 돌려준다)
- IMU: 칩 축 그대로 (``imu_link``, 공식 URDF가 몸통에 yaw −90°로 단 축),
  가속도 g·자이로 °/s.
  가속도는 **공식 보정 파일로 보정되는 칩**처럼 낸다:
  ``raw = SM⁻¹·(참값 + bias)`` (``peripherals/config/imu_calib.yaml``,
  공식 ``imu_calib apply_calib``가 ``SM·raw − bias``로 되돌린다).
  그 파일은 실물 한 대를 잰 값이라 칩 오차를 지어내지 않고 공식 체인을
  그대로 쓰는 길이다
  공식 노드가 20 ms마다 꺼내 간다. 사이에 들어온 시뮬 샘플(250 Hz)을 평균
  낸다 — 칩 안 저역 통과 필터 대신 (실물 칩 이름·필터 설정은 미확인).
  새 값이 없으면 None (큐가 빈 실물과 같다)
- 자이로 시간 기준: Gazebo는 시뮬 시간으로, 공식 노드는 실물처럼 벽시계로 돈다.
  시뮬이 느려지면(실시간 비율 r < 1) 시뮬 각속도를 벽시계로 적분한 회전이
  1/r배로 커진다 (실험-0024, ``tools/timebase_test.sh``: r 0.75에서 EKF 회전
  162° 대 참값 122°). 실물 자이로는 실제 1초당 각속도라, **최근 0.5 s의
  시뮬 시간 증가 / 벽시계 증가로 자이로를 곱해** 벽시계 1초당 값으로 낸다.
  가속도는 방향(기울기)만 쓰여 그대로 둔다

실물과 다른 것 (없어서 비움)
- 배터리·버튼·게임패드·SBUS: None (발행 안 함). 배터리 단위·값은 미확인이라 지어내지 않는다
- 부저·LED·OLED·모터·PWM 서보: 로그만 남긴다

시뮬 쪽 연결 (ROS, ``/sim/*`` — 실물에는 없는 이름)
- 구독 ``/sim/imu`` (gz IMU 250 Hz), ``/sim_joint_state_broadcaster/joint_states``
- 발행 ``/sim_{leg,arm,gripper}_position/commands``
  (ForwardCommandController, 200 Hz)
"""
import math
import os
import collections
import threading
import time
from typing import Any, Final

import yaml

from rospider_virtual_hw import servo_map

COMMAND_HZ: Final[float] = 200.0
TOPIC_IMU: Final[str] = '/sim/imu'
# 기동 직후(r ≈ 0.04)만 거른다 — 화면 녹화 중엔 r 0.3대라 0.95는 영영 안 열린다
IMU_READY_RTF: Final[float] = 0.3
TOPIC_JOINTS: Final[str] = '/sim_joint_state_broadcaster/joint_states'
TOPIC_COMMAND: Final[str] = '/sim_{group}_position/commands'
GRAVITY: Final[float] = 9.80665  # 공식 노드가 곱하는 값과 같게 나눈다
WAIT_JOINTS_S: Final[float] = 30.0
RTF_WINDOW_S: Final[float] = 0.5  # 자이로 시간 기준을 맞출 때 실시간 비율을 재는 창
# 실험용: 칩이 URDF(imu_link)보다 z축으로 더 돌아 붙어 있다고 치고 그만큼
# 돌려 낸다 (기본 0 = URDF대로).
# 실물 장착각은 미확인이다 (ADR-0009) — 공식 self_balancing이 어느 각에서
# 안정한지 볼 때만 쓴다
ENV_IMU_YAW: Final[str] = 'ROSPIDER_SIM_IMU_EXTRA_YAW_DEG'


class _Motion:
	"""서보 하나의 지금 움직임 (시작 자리·목표·시작 시각·걸리는 시간)."""

	__slots__ = ('start', 'goal', 't0', 'duration')

	def __init__(self, position: float) -> None:
		self.start = self.goal = position
		self.t0 = 0.0
		self.duration = 0.0

	def at(self, now: float) -> float:
		"""지금 명령 자리 (rad)."""
		if self.duration <= 0.0 or now >= self.t0 + self.duration:
			return self.goal
		frac = max(0.0, (now - self.t0) / self.duration)
		return self.start + (self.goal - self.start) * frac


class Board:
	"""공식 SDK ``Board``의 시뮬판."""

	def __init__(self, device: str = '/dev/rrc', baudrate: int = 1000000,
		timeout: int = 5) -> None:
		import rclpy
		from rclpy.executors import SingleThreadedExecutor
		from rclpy.node import Node
		from rclpy.parameter import Parameter
		from sensor_msgs.msg import Imu, JointState
		from std_msgs.msg import Float64MultiArray

		self.enable_recv = False
		self._lock = threading.Lock()
		self._imu_sum = [0.0] * 6
		self._imu_count = 0
		# 기동 직후에는 시뮬이 거의 멈춰(r ≈ 0.04) 자이로가 r배로 줄어 편향(0.001 rad/s)까지
		# 0처럼 보인다 —
		# 공식 imu_calib가 그때 보정하면 판 중(r ≈ 1)에 편향이 그대로 남아 방향이
		# 분당 3~4° 흐른다 (실험-0025).
		# r이 한 번 0.95를 넘을 때까지는 IMU를 내지 않는다 (그 뒤엔 r이 잠깐 떨어져도 계속 낸다)
		self._imu_ready = False
		self._clock_pairs: collections.deque = collections.deque()
		self._measured: dict[str, float] = {}
		self._motions: dict[int, _Motion] = {}
		self._servos = _load_servos()
		self._unsm, self._calib_bias = _load_imu_calib()
		extra = math.radians(float(os.environ.get(ENV_IMU_YAW, '0') or 0))
		self._extra_cos, self._extra_sin = math.cos(extra), math.sin(extra)
		self._Float64MultiArray = Float64MultiArray
		if not rclpy.ok():
			rclpy.init()
		self._node = Node(
			'sim_board',
			parameter_overrides=[Parameter('use_sim_time', value=True)]
		)
		self._log = self._node.get_logger()
		self._node.create_subscription(Imu, TOPIC_IMU, self._on_imu, 50)
		self._node.create_subscription(
			JointState, TOPIC_JOINTS, self._on_joints, 10
		)
		self._pubs = {
			group: self._node.create_publisher(
				Float64MultiArray, TOPIC_COMMAND.format(group=group), 10
			) for group in ('leg', 'arm', 'gripper')
		}
		executor = SingleThreadedExecutor()
		executor.add_node(self._node)
		threading.Thread(target=executor.spin, daemon=True).start()
		self._wait_for_joints()
		threading.Thread(target=self._command_loop, daemon=True).start()
		self._log.info(
			f'시뮬 보드: 서보 {len(self._servos)}개 ({device} 대신 {TOPIC_JOINTS})'
		)

	# ── 시뮬 연결 ──────────────────────────────────────────────

	def _now(self) -> float:
		return self._node.get_clock().now().nanoseconds * 1e-9

	def _real_time_factor(self, sim_t: float) -> float:
		"""최근 창의 시뮬 시간 증가 / 벽시계 증가 (자료가 모자라면 1)."""
		wall = time.monotonic()
		pairs = self._clock_pairs
		pairs.append((wall, sim_t))
		while pairs and wall - pairs[0][0] > RTF_WINDOW_S:
			pairs.popleft()
		d_wall = wall - pairs[0][0]
		d_sim = sim_t - pairs[0][1]
		if d_wall < 0.5 * RTF_WINDOW_S or d_sim <= 0.0:
			# 창이 차기 전엔 "아직 모름" — 기동 문은 안 연다
			return 1.0 if self._imu_ready else 0.0
		return min(1.5, d_sim / d_wall)

	def _on_imu(self, msg: Any) -> None:
		a, w = msg.linear_acceleration, msg.angular_velocity
		c, s_ = self._extra_cos, self._extra_sin
		stamp = msg.header.stamp
		r = self._real_time_factor(stamp.sec + stamp.nanosec * 1e-9)
		if not self._imu_ready:
			# 창(0.5 s)이 찬 실측 r이 0.95를 넘어야 연다. 처음엔 창이 비어
			# 기본값 1.0으로 바로 열렸다 (15:28 탐침)
			if r < IMU_READY_RTF:
				return
			self._imu_ready = True
			self._log.info(f'시뮬 보드: 실시간 비율 {r:.2f} — IMU를 내기 시작')
		# imu_link → 칩 (실험용 추가 회전). 자이로는 벽시계 1초당으로
		ax, ay = c * a.x + s_ * a.y, -s_ * a.x + c * a.y
		wx, wy = r * (c * w.x + s_ * w.y), r * (-s_ * w.x + c * w.y)
		wz = r * w.z
		true = (ax + self._calib_bias[0], ay + self._calib_bias[1],
			a.z + self._calib_bias[2])
		raw = [
			sum(self._unsm[r][c] * true[c] for c in range(3)) for r in range(3)
		]
		sample = (
			raw[0] / GRAVITY, raw[1] / GRAVITY, raw[2] / GRAVITY,
			math.degrees(wx), math.degrees(wy), math.degrees(wz)
		)
		with self._lock:
			for i, value in enumerate(sample):
				self._imu_sum[i] += value
			self._imu_count += 1

	def _on_joints(self, msg: Any) -> None:
		with self._lock:
			self._measured.update(zip(msg.name, msg.position))

	def _wait_for_joints(self) -> None:
		"""처음 관절각을 받아 서보 자리를 거기서 시작한다.

		전원을 켠 실물 서보처럼.
		"""
		deadline = time.monotonic() + WAIT_JOINTS_S
		while time.monotonic() < deadline:
			with self._lock:
				servos = self._servos.values()
				if all(s.joint in self._measured for s in servos):
					for servo_id, servo in self._servos.items():
						self._motions[servo_id] = _Motion(
							self._measured[servo.joint]
						)
					return
			time.sleep(0.05)
		raise RuntimeError(
			f'시뮬 보드: {WAIT_JOINTS_S:.0f} s 안에 {TOPIC_JOINTS}가 안 왔다'
		)

	def _command_loop(self) -> None:
		period = 1.0 / COMMAND_HZ
		leg_ids = [self._id_of(j) for j in servo_map.LEG_JOINTS]
		arm_ids = [self._id_of(j) for j in servo_map.ARM_JOINTS]
		grip_id = self._id_of('r_joint')
		while True:
			now = self._now()
			with self._lock:
				legs = [self._motions[i].at(now) for i in leg_ids]
				arm = [self._motions[i].at(now) for i in arm_ids]
				grip = self._motions[grip_id].at(now)
			self._publish('leg', legs)
			self._publish('arm', arm)
			self._publish(
				'gripper', [grip * s for s in servo_map.GRIPPER_SIGNS]
			)
			time.sleep(period)

	def _publish(self, group: str, values: list[float]) -> None:
		msg = self._Float64MultiArray()
		msg.data = [float(v) for v in values]
		self._pubs[group].publish(msg)

	def _id_of(self, joint: str) -> int:
		return next(i for i, s in self._servos.items() if s.joint == joint)

	# ── 공식 SDK와 같은 메서드 ─────────────────────────────────

	def enable_reception(self, is_enabled: bool = True) -> None:
		"""공식 SDK와 같다 (수신 켜기·끄기 표시만 바꾼다).

		공식 노드는 위치 인자로만 부른다 (SDK의 인자 이름은 ``enable``).
		"""
		self.enable_recv = is_enabled

	def get_battery(self) -> None:
		"""공식 SDK와 같다 (배터리 값은 미확인이라 늘 None)."""
		return None

	def get_button(self) -> None:
		"""공식 SDK와 같다 (버튼 없음 — 늘 None)."""
		return None

	def get_gamepad(self) -> None:
		"""공식 SDK와 같다 (게임패드 없음 — 늘 None)."""
		return None

	def get_sbus(self) -> None:
		"""공식 SDK와 같다 (SBUS 없음 — 늘 None)."""
		return None

	def get_imu(self) -> tuple[float, ...] | None:
		"""(ax, ay, az [g], gx, gy, gz [°/s]) — 지난번 뒤로 들어온 샘플 평균."""
		with self._lock:
			if self._imu_count == 0:
				return None
			mean = tuple(v / self._imu_count for v in self._imu_sum)
			self._imu_sum = [0.0] * 6
			self._imu_count = 0
		return mean

	def set_led(self, on_time: float, off_time: float, repeat: int = 1,
		led_id: int = 1) -> None:
		"""공식 SDK와 같다 (로그만 남긴다)."""
		self._log.info(
			f'[LED {led_id}] 켬 {on_time} s / 끔 {off_time} s × {repeat}'
		)

	def set_buzzer(self, freq: int, on_time: float, off_time: float,
		repeat: int = 1) -> None:
		"""공식 SDK와 같다 (로그만 남긴다)."""
		self._log.info(f'[부저] {freq} Hz {on_time} s × {repeat}')

	def set_motor_speed(self, speeds: list) -> None:
		"""공식 SDK와 같다 (아무것도 안 한다)."""
		pass  # ROSpider에는 바퀴 모터가 없다

	def set_oled_text(self, line: int, text: str) -> None:
		"""공식 SDK와 같다 (로그만 남긴다)."""
		self._log.info(f'[OLED {line}] {text}')

	def pwm_servo_set_position(self, duration: float, positions: list) -> None:
		"""공식 SDK와 같다 (로그만 남긴다)."""
		self._log.info(
			f'[PWM 서보] {positions} ({duration} s) — ROSpider에는 없다'
		)

	def pwm_servo_set_offset(self, servo_id: int, offset: int) -> None:
		"""공식 SDK와 같다 (PWM 서보 없음 — 아무것도 안 한다)."""
		pass

	def pwm_servo_read_offset(self, servo_id: int) -> int:
		"""공식 SDK와 같다 (PWM 서보 없음 — 늘 0)."""
		return 0

	def pwm_servo_read_position(self, servo_id: int) -> int:
		"""공식 SDK와 같다 (PWM 서보 없음 — 늘 가운데 1500)."""
		return 1500

	def bus_servo_set_position(self, duration: float, positions: list) -> None:
		"""서보들을 목표 펄스로 duration 동안 (SDK처럼 ms·정수로 자른다)."""
		duration = int(duration * 1000) / 1000.0
		now = self._now()
		with self._lock:
			for servo_id, pulse in positions:
				servo = self._servos.get(int(servo_id))
				if servo is None:
					continue  # 없는 ID는 버스에서 답이 없다
				motion = self._motions[servo.id]
				motion.start = motion.at(now)
				motion.goal = servo_map.pulse_to_rad(servo, int(pulse) & 0xFFFF)
				motion.t0 = now
				motion.duration = duration

	def bus_servo_stop(self, servo_id: list) -> None:
		"""공식 SDK와 같다 (서보들을 지금 명령 자리에 세운다)."""
		now = self._now()
		with self._lock:
			for i in servo_id:
				if i in self._motions:
					motion = self._motions[i]
					motion.goal = motion.start = motion.at(now)
					motion.duration = 0.0

	def bus_servo_enable_torque(self, servo_id: int, enable: int) -> None:
		"""공식 SDK와 같다 (로그만 남긴다 — 시뮬 토크는 늘 켜짐)."""
		self._log.info(
			f'[서보 {servo_id}] 토크 {"켬" if enable else "끔"}'
			' — 시뮬은 늘 켜져 있다'
		)
		time.sleep(0.02)

	def bus_servo_set_id(self, servo_id_now: int, servo_id_new: int) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_set_offset(self, servo_id: int, offset: int) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_save_offset(self, servo_id: int) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_set_angle_limit(self, servo_id: int, limit: list) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_set_vin_limit(self, servo_id: int, limit: list) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_set_temp_limit(self, servo_id: int, limit: int) -> None:
		"""공식 SDK와 같다 (기다리기만 한다)."""
		time.sleep(0.02)

	def bus_servo_read_id(self, servo_id: int = 254) -> list | None:
		"""공식 SDK와 같다 (있는 ID면 그 ID, 없으면 None)."""
		return [servo_id] if servo_id in self._servos else None

	def bus_servo_read_offset(self, servo_id: int) -> list | None:
		"""공식 SDK와 같다 (오프셋은 늘 0)."""
		return [0] if servo_id in self._servos else None

	def bus_servo_read_position(self, servo_id: int) -> list | None:
		"""공식 SDK와 같다 (시뮬 관절각 → 펄스 정수)."""
		servo = self._servos.get(servo_id)
		if servo is None:
			return None
		with self._lock:
			angle = self._measured.get(servo.joint, 0.0)
		return [servo_map.rad_to_pulse(servo, angle)]

	def bus_servo_read_vin(self, servo_id: int) -> None:
		"""공식 SDK와 같다 (서보 전압은 미확인 — 늘 None)."""
		return None  # 서보 전압은 미확인 — 지어내지 않는다

	def bus_servo_read_temp(self, servo_id: int) -> None:
		"""공식 SDK와 같다 (온도 없음 — 늘 None)."""
		return None

	def bus_servo_read_temp_limit(self, servo_id: int) -> None:
		"""공식 SDK와 같다 (온도 한계 없음 — 늘 None)."""
		return None

	def bus_servo_read_angle_limit(self, servo_id: int) -> list | None:
		"""공식 SDK와 같다 (있는 ID면 펄스 범위 [0, 1000])."""
		return [0, 1000] if servo_id in self._servos else None

	def bus_servo_read_vin_limit(self, servo_id: int) -> None:
		"""공식 SDK와 같다 (전압 한계 없음 — 늘 None)."""
		return None

	def bus_servo_read_torque_state(self, servo_id: int) -> list | None:
		"""공식 SDK와 같다 (있는 ID면 토크 켜짐 [1])."""
		return [1] if servo_id in self._servos else None


def _load_imu_calib() -> tuple[list[list[float]], list[float]]:
	"""공식 IMU 보정 파일 → (SM의 역행렬, bias)."""
	import numpy as np
	from ament_index_python.packages import get_package_share_directory

	path = f'{get_package_share_directory("peripherals")}/config/imu_calib.yaml'
	with open(path, encoding='utf-8') as file:
		data = yaml.safe_load(file)
	sm = np.array(data['SM'], dtype=float).reshape(3, 3)
	return np.linalg.inv(sm).tolist(), [float(b) for b in data['bias']]


def _load_servos() -> dict[int, servo_map.Servo]:
	"""공식 설정 두 개를 읽는다 (설치 공간의 공식 패키지)."""
	from ament_index_python.packages import get_package_share_directory
	from kinematics import config

	path = (
		f'{get_package_share_directory("servo_controller")}/config/'
		'servo_controller.yaml'
	)
	with open(path, encoding='utf-8') as file:
		params = yaml.safe_load(file)['/**']['ros__parameters']
	return servo_map.load(config.SERVOS, params)
