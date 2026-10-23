"""버스 서보 ID·펄스 ↔ 시뮬 URDF 관절·라디안.

실물에서 이 관계는 **서보 혼이 링크에 어떻게 붙었나**로 정해진다. 공식 자료 두 곳에 적혀 있다.

- 다리 18개: ``kinematics/config.py``의 ``SERVOS`` (direction). 공식 보행이
  IK 각도를 펄스로 바꿀 때 쓰는 값이라 실제로 로봇을 걷게 한 값이다.
  우리 시뮬 보행도 이 부호로 맞게 걸었다 (실험-0016)
- 팔 5개·그리퍼: ``servo_controller/config/servo_controller.yaml`` (min > max면 뒤집힘)

두 파일은 우가운데 coxa(ID 12) 하나만 부호가 다르다 (config.py −1, yaml +1). 다리는 config.py를 따른다
(ws_official/README.md "공식 자료끼리 다른 곳").

펄스: 0~1000, 500 = 0 rad, 1000 펄스 = 240°.

팔 자세(``ARM_POSES``)도 여기 한 곳이다 — 콘솔·claw_move_control·claw_navigation_manager가
걷기 시작 때 ``arm_pose_msg()``로 같은 값을 보내고, make_sim_urdf ``--arm-fixed``가 같은
자세에서 팔을 고정 관절로 바꾼다 (ADR-0012).
"""
import math
from typing import Any, Final, NamedTuple

TICKS: Final[int] = 1000
RANGE_RAD: Final[float] = math.radians(240.0)
RAD_PER_TICK: Final[float] = RANGE_RAD / TICKS
CENTER: Final[int] = 500

# 그리퍼: 실물은 서보 하나(r_joint, ID 24)가 평행사변형으로 손가락 둘을 움직인다. 시뮬은 mimic이
# 안 걸려 여섯 관절을 직접 민다 — URDF mimic 배율 (rospider_sim_description 주석과 같다)
GRIPPER_JOINTS: Final[tuple[str, ...]] = (
	'r_joint', 'l_joint', 'l_in_joint', 'l_out_joint', 'r_in_joint',
	'r_out_joint'
)
GRIPPER_SIGNS: Final[tuple[float, ...]] = (1.0, -1.0, -1.0, -1.0, -1.0, 1.0)
ARM_JOINTS: Final[tuple[str, ...]] = (
	'joint1', 'joint2', 'joint3', 'joint4', 'joint5'
)
LEG_ORDER: Final[tuple[str, ...]] = ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
LEG_JOINTS: Final[tuple[str, ...]] = tuple(
	f'{part}_{leg}_joint' for leg in LEG_ORDER
	for part in ('coxa', 'femur', 'tibla')
)
# config.py의 이름(coxa_joint_LF, tibia_…) → URDF 이름(coxa_LF_joint, tibla_…)
CONFIG_PART: Final[dict[str, str]] = {
	'coxa': 'coxa', 'femur': 'femur', 'tibia': 'tibla'
}


class Servo(NamedTuple):
	"""서보 하나."""

	id: int
	joint: str  # URDF 관절 (그리퍼는 r_joint)
	sign: int  # +1: 펄스가 늘면 관절각이 는다
	center: int


def load(leg_servos: dict, servo_yaml: dict) -> dict[int, Servo]:
	"""공식 설정 두 개로 ID → Servo 표를 만든다.

	Args:
	    leg_servos: ``kinematics.config.SERVOS``.
	    servo_yaml: ``servo_controller.yaml``의 ``ros__parameters`` 아래.

	Returns:
	    ID → Servo (24개).
	"""
	table: dict[int, Servo] = {}
	for entry in leg_servos.values():
		part, _, leg = (entry['name'].split('_') + ['', '', ''])[:3]
		if part not in CONFIG_PART:
			continue  # head_pan·head_tilt: 다른 제품용 PWM 서보 항목 (ROSpider에는 없다)
		joint = f'{CONFIG_PART[part]}_{leg}_joint'
		table[entry['id']] = Servo(
			entry['id'], joint, int(entry['direction']), int(entry['center'])
		)
	for joint, entry in servo_yaml.items():
		if not isinstance(entry, dict) or 'id' not in entry:
			continue
		if entry['id'] in table:
			continue  # 다리는 config.py 쪽
		sign = -1 if entry['min'] > entry['max'] else 1
		table[entry['id']] = Servo(entry['id'], joint, sign, int(entry['init']))
	return table


def pulse_to_rad(servo: Servo, pulse: float) -> float:
	"""펄스 → 관절각 (rad)."""
	return servo.sign * (pulse - servo.center) * RAD_PER_TICK


def rad_to_pulse(servo: Servo, angle: float) -> int:
	"""관절각 → 펄스 (서보가 되읽을 때처럼 정수, 0~1000)."""
	pulse = servo.center + servo.sign * angle / RAD_PER_TICK
	return int(round(min(max(pulse, 0), TICKS)))


TOPIC_SERVO: Final[str] = '/servo_controller'  # 공식 서보 위치 명령 (ServosPosition)

# 공식 팔 자세 (서보 ID → 펄스). 출처: peripherals/joystick_control.py start_callback.
# 카메라는 link4(손목)에 있어 팔 자세가 곧 시선 — 피치는 시뮬 TF base_footprint→depth_cam_link
# 실측 (2026-10-23, 메모 19 5절)
ARM_POSES: Final[dict[str, dict[int, int]]] = {
	# rtabmap 지도 자세: 카메라가 거의 수평(−4°)으로 앞을 본다 → 보행 자세 (ADR-0012)
	'forward': {19: 500, 20: 810, 21: 180, 22: 150, 23: 500, 24: 500},
	# 조이스틱 지도 자세·공식 11장 초기 자세: 팔을 접고 카메라가 29° 아래(바닥)를 본다
	'look_down': {19: 500, 20: 720, 21: 130, 22: 150, 23: 500, 24: 500},
}
WALK_ARM_POSE: Final[str] = 'forward'


def arm_pose_msg(name: str = WALK_ARM_POSE, duration: float = 1.0) -> Any:
	"""팔 자세 이름 → 공식 ``ServosPosition``(펄스). 노드들이 이걸로 같은 값을 보낸다."""
	from servo_controller_msgs.msg import ServoPosition, ServosPosition
	msg = ServosPosition()
	msg.duration, msg.position_unit = float(duration), 'pulse'
	for servo_id, pulse in ARM_POSES[name].items():
		msg.position.append(ServoPosition(id=servo_id, position=float(pulse)))
	return msg


def load_official() -> dict[int, Servo]:
	"""공식 설정 두 개(설치 공간)에서 ID → Servo 표를 읽는다."""
	import yaml
	from ament_index_python.packages import get_package_share_directory
	from kinematics import config

	path = (
		f'{get_package_share_directory("servo_controller")}/config/'
		'servo_controller.yaml'
	)
	with open(path, encoding='utf-8') as file:
		params = yaml.safe_load(file)['/**']['ros__parameters']
	return load(config.SERVOS, params)


def arm_pose_angles(name: str = WALK_ARM_POSE) -> dict[str, float]:
	"""팔 자세 → URDF 관절각 (rad). 집게는 r_joint 각도에 mimic 배율을 곱해 여섯 관절."""
	servos = load_official()
	angles = {
		servos[servo_id].joint: pulse_to_rad(servos[servo_id], pulse)
		for servo_id, pulse in ARM_POSES[name].items()
	}
	grip = angles.pop('r_joint', 0.0)
	for joint, sign in zip(GRIPPER_JOINTS, GRIPPER_SIGNS):
		angles[joint] = grip * sign
	return angles

