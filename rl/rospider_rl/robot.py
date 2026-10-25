"""ROSpider 관절 모델 — URDF, 서보 구동기, 선 자세.

사실은 한 곳에서 읽는다:
- 서보 사양(토크·속도): ``rospider_sim_description.hardware.SERVOS`` (HX-35H, 다리 18개)
- URDF: ``make_sim_urdf --arm-fixed`` 결과 (팔·집게 고정, 질량 3.2 kg, 발끝 구)
- 선 자세: 공식 70 mm 자세에서 잰 관절각 (아래 ``OFFICIAL_STANCE``, 2026-10-24 시뮬
  /joint_states)

구동기는 ``DelayedPDActuatorCfg``: 버스 서보의 위치 제어를 PD + 명령 지연으로 근사한다
(docs/3-사실과출처/리서치-simtoreal실무와상수.md — kp·지연은 실측 전 임시값).
"""
import os
import pathlib
import sys
import xml.etree.ElementTree as ET
from typing import Final

import isaaclab.sim as sim_utils
from isaaclab.actuators import DelayedPDActuatorCfg, ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg

# 시뮬 설명 패키지(순수 파이썬)를 Isaac venv에서도 읽는다 — 서보 사양을 다시 적지 않기 위해
WS: Final[str] = os.environ.get('ROSPIDER_WS', '/home/dev/ws')
sys.path.insert(0, f'{WS}/src/rospider_sim_description')
from rospider_sim_description.hardware import SERVOS  # noqa: E402

from .gait_params import LEGS, PARTS  # noqa: E402

LEG_SERVO: Final = SERVOS['HX-35H']
# 공식 70 mm 자세의 관절각 (rad). 좌우 대칭이라 왼쪽 값을 거울로 쓴다
OFFICIAL_STANCE: Final[dict[str, float]] = {
	'coxa_LF_joint': 0.121, 'coxa_LM_joint': 0.0, 'coxa_LR_joint': -0.117,
	'coxa_RF_joint': -0.117, 'coxa_RM_joint': 0.0, 'coxa_RR_joint': 0.121,
	'femur_LF_joint': 0.758, 'femur_LM_joint': 0.762, 'femur_LR_joint': 0.758,
	'femur_RF_joint': 0.754, 'femur_RM_joint': 0.758, 'femur_RR_joint': 0.754,
	'tibla_LF_joint': -0.649, 'tibla_LM_joint': -0.687,
	'tibla_LR_joint': -0.649, 'tibla_RF_joint': -0.653,
	'tibla_RM_joint': -0.691, 'tibla_RR_joint': -0.653,
}
STAND_HEIGHT: Final[float] = 0.0774  # base_link 바닥 높이 (발끝 TF, 실험-0027 ⑩)
# 선 높이 바로 위. 0.10에서도 떨어지며 3 cm 튀어 사전 보행만으론 1 s 안에 60 %가 뒤집혔다
SPAWN_HEIGHT: Final[float] = 0.085
# 다리 길이 — 지형 높이를 이 비율로 잡는다 (TF 실측: coxa 0.045 + femur 0.077 + tibia 0.115)
LEG_LENGTH: Final[float] = 0.237
# 서보 PD 근사 — 실측 전 임시값. kp 15(STS3215 식별값)로는 서 있는 하중에 토크 포화 13~45 %,
# 걷기 시작 0.3 s 안에 몸이 닿았다(rough_r3). 위치 제어 서보는 작은 오차엔 뻣뻣하다
# (Mini Pupper 2: 5 N·m 서보에 kp 70) — 40으로. 포화 오차 3.43/40 = 0.086 rad
SERVO_KP: Final[float] = 40.0
SERVO_KD: Final[float] = 1.0
# 명령 지연 (물리 스텝 수, 200 Hz): 5~20 ms. 실측(상호상관) 뒤 바꾼다
SERVO_DELAY_STEPS: Final[tuple[int, int]] = (1, 4)
URDF_SRC: Final[str] = os.environ.get(
	'ROSPIDER_URDF', f'{WS}/build/sim51/rospider_armfixed.urdf')
DROP_TAGS: Final[tuple[str, ...]] = ('ros2_control', 'gazebo', 'transmission')
# USD는 프로젝트의 변환기(ws/src/rospider_isaac/tools/make_usd.py, Isaac Sim 6.1 임포터)로
# 미리 만든다 — Isaac Lab 3.0의 URDF 변환기는 6.2 확장(isaacsim.asset)을 요구한다.
#   ./rl/train.sh usd   (rospider_rl.urdf → rospider_rl.usd)
# 6.1 임포터는 폴더를 만든다: <out>/rospider_rl.clean/rospider_rl.clean.usda
# (물리 variantSet: physx·mujoco·physics·none)
USD_DIR: Final[str] = os.environ.get(
	'ROSPIDER_USD', f'{WS}/build/sim51/rospider_rl.usd')
USD_PATH: Final[str] = f'{USD_DIR}/rospider_rl.clean/rospider_rl.clean.usda'
USD_VARIANTS: Final[dict[str, str]] = {'Physics': 'physx'}  # UsdPhysics 표준 스키마


def prepare_urdf(src: str = URDF_SRC) -> str:
	"""RL용 URDF를 만든다: base_link를 루트로, 시뮬 전용 태그 제거.

	시뮬 URDF의 루트 base_footprint는 질량 없는 틀(바닥점)이라 그대로 두면 루트가
	질량 없는 몸이 되고, 고정 관절을 합치면 base_link 원점이 바닥점으로 바뀐다.
	그래서 base_footprint와 base_joint를 떼고 base_link를 루트로 한다.
	"""
	dst = str(pathlib.Path(src).with_name('rospider_rl.urdf'))
	root = ET.parse(src).getroot()
	for tag in DROP_TAGS:
		for node in root.findall(tag):
			root.remove(node)
	for joint in root.findall('joint'):
		if joint.get('name') == 'base_joint':
			root.remove(joint)
	for link in root.findall('link'):
		if link.get('name') == 'base_footprint':
			root.remove(link)
	ET.ElementTree(root).write(dst, encoding='unicode')
	return dst


def joint_names() -> list[str]:
	"""다리 관절 이름 18개 (다리 순 × 부위 순)."""
	return [f'{part}_{leg}_joint' for leg in LEGS for part in PARTS]


def usd_path() -> str:
	"""USD 경로. 없으면 만드는 법을 알려 주고 멈춘다."""
	if not os.path.exists(USD_PATH):
		raise FileNotFoundError(
			f'{USD_PATH} 없음 — 먼저 ./rl/train.sh usd (make_usd.py로 '
			f'{prepare_urdf()} → USD)')
	return USD_PATH


# PhysX 암시적 드라이브 (ADR-0018): 명시적 지연 PD는 kp 40·200 모두 사전 보행만으로 3 s 안에
# 77~96 % 넘어졌고(떨리는 구동기), 암시적은 0 %. 강성·감쇠는 공식 스택 서보(즉시 닿음) 쪽.
# 회전 토크(데이터시트 25 kg·cm, docs/3-사실과출처/확인한사실.md). 정지 최대 3.43은 멈춘 채 버틸 때만 —
# 실물은 그 토크를 계속 못 낸다(과열). 2026-10-25 사용자: 관절 토크를 실물에 맞출 것
SERVO_EFFORT_RATED: Final[float] = 2.45

LEG_ACTUATOR_IMPLICIT = ImplicitActuatorCfg(
	joint_names_expr=['(coxa|femur|tibla)_.._joint'],
	effort_limit_sim=LEG_SERVO.effort,
	velocity_limit_sim=LEG_SERVO.velocity,
	stiffness=200.0,
	damping=4.0,
)

ROSPIDER_CFG = ArticulationCfg(
	spawn=sim_utils.UsdFileCfg(
		usd_path=usd_path(),
		variants=USD_VARIANTS,
		activate_contact_sensors=True,
		rigid_props=sim_utils.RigidBodyPropertiesCfg(
			disable_gravity=False,
			retain_accelerations=False,
			linear_damping=0.0,
			angular_damping=0.0,
			max_linear_velocity=1000.0,
			max_angular_velocity=1000.0,
			max_depenetration_velocity=1.0,
		),
		articulation_props=sim_utils.ArticulationRootPropertiesCfg(
			# 자기 충돌 켬: 꺼 두면 다리끼리 뚫고 지나가는 걸음을 배운다 (r34 영상에서 확인,
			# 2026-10-25 사용자 지적). 이웃 링크(부모-자식)는 PhysX가 기본으로 거른다
			enabled_self_collisions=True,
			solver_position_iteration_count=4,
			solver_velocity_iteration_count=0,
		),
	),
	init_state=ArticulationCfg.InitialStateCfg(
		pos=(0.0, 0.0, SPAWN_HEIGHT),
		joint_pos=dict(OFFICIAL_STANCE),
		joint_vel={'.*': 0.0},
	),
	soft_joint_pos_limit_factor=0.9,
	actuators={
		'legs': DelayedPDActuatorCfg(
			joint_names_expr=['(coxa|femur|tibla)_.._joint'],
			effort_limit=LEG_SERVO.effort,  # 정지 최대 3.43 N·m — 상한으로만
			velocity_limit=LEG_SERVO.velocity,  # 5.82 rad/s 무부하
			stiffness=SERVO_KP,
			damping=SERVO_KD,
			min_delay=SERVO_DELAY_STEPS[0],
			max_delay=SERVO_DELAY_STEPS[1],
		),
	},
)
"""ROSpider 18자유도 (팔 고정) — 공식 선 자세, HX-35H 한계, 지연 PD."""
