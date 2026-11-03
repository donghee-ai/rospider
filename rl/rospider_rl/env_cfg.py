"""ROSpider 속도 추종 보행 환경 — 평지 / 험지 / 계단.

Isaac Lab 속도 태스크(``LocomotionVelocityRoughEnvCfg``) 위에 ROSpider용 차이만 얹는다:

- 로봇: ``robot.ROSPIDER_CFG`` (18자유도, 지연 PD 서보)
- 행동: 삼각보행 사전 + 잔차 (``mdp.ResidualGaitActionCfg``)
- 관측(actor): IMU로 되는 것만 — 각속도·중력 방향·명령·관절 위치·관절 속도(큰 노이즈)·
  직전 행동·보행 위상. 몸 선속도·높이 스캔은 실물이 못 재므로 critic에만 (비대칭 actor-critic,
  Chamorro 2024 — 리서치-RL보행문헌 2절)
- 보상: legged_gym/Go2 기본 + 삼각 접지·서보 속도 한계 (리서치-RL보행문헌 7절)
- 지형: 다리 길이 비율로 줄인 교육과정 (``terrain.py``)
- 무작위화: 마찰·질량·무게중심·밀기 (실측값이 없으므로 문헌 범위)
"""
import math

from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils import configclass, replace
from isaaclab.utils.noise import UniformNoiseCfg as Unoise
from isaaclab_tasks.contrib.velocity.config.spot import mdp as spot_mdp
from isaaclab_tasks.core.velocity import mdp as vmdp
from isaaclab_tasks.core.velocity.velocity_env_cfg import (
	LocomotionVelocityRoughEnvCfg, RewardsCfg)

from . import mdp
from .robot import (
	LEG_ACTUATOR_IMPLICIT, LEG_SERVO, ROSPIDER_CFG, SERVO_EFFORT_RATED,
	STAND_HEIGHT)
from .scan_params import (
	FRONT_SCAN_CLIP, FRONT_SCAN_OFFSET_X, FRONT_SCAN_RESOLUTION,
	FRONT_SCAN_SIZE)
from .terrain import (
	PLATFORM, ROSPIDER_COURSE_CFG, ROSPIDER_ROUGH_CFG, ROSPIDER_STAIRS10_CFG,
	ROSPIDER_STAIRS16_CFG, ROSPIDER_STAIRS_CFG, ROSPIDER_STEP_CFG,
	ROSPIDER_STAIRS10_ROBUST_CFG, ROSPIDER_STAIRS16_ROBUST_CFG,
	ROSPIDER_STAIRS19_MIXED_CFG, ROSPIDER_STAIRS19_TRACK_CFG,
	ROSPIDER_STEP_ROBUST_CFG, ROSPIDER_STEP_TRANSFER_CFG)

BASE = 'base_link'
# 6.1 임포터 USD는 링크를 Geometry 아래에 사슬로 중첩한다 (make_usd.py 머리글):
#   Robot/Geometry/base_link/coxa_LF/femur_LF/tibla_LF (시각 Xform도 같은 이름으로 그 밑에)
# 경로 정규식은 '/'로 나눈 마디마다 맞춰지므로 깊이별로 접촉 센서를 따로 둔다
BASE_PRIM = '{ENV_REGEX_NS}/Robot/Geometry/base_link'
COXA_PRIM = BASE_PRIM + '/coxa_..'
FEMUR_PRIM = COXA_PRIM + '/femur_..'
FEET_PRIM = FEMUR_PRIM + '/tibla_..'


@configclass
class RospiderActionsCfg:
	"""행동: 잔차 보행 하나."""

	legs = mdp.ResidualGaitActionCfg(asset_name='robot')


@configclass
class RospiderObservationsCfg:
	"""관측: actor는 실물에서 재는 것만, critic은 특권 정보까지."""

	@configclass
	class PolicyCfg(ObsGroup):
		base_ang_vel = ObsTerm(
			func=vmdp.base_ang_vel, noise=Unoise(n_min=-0.2, n_max=0.2))
		projected_gravity = ObsTerm(
			func=vmdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
		velocity_commands = ObsTerm(
			func=vmdp.generated_commands,
			params={'command_name': 'base_velocity'})
		joint_pos = ObsTerm(
			func=vmdp.joint_pos_rel, noise=Unoise(n_min=-0.02, n_max=0.02))
		# 버스 서보 되읽기 차분 속도는 노이즈가 크다 (Mini Pupper 2: σ 3.2 rad/s)
		joint_vel = ObsTerm(
			func=vmdp.joint_vel_rel, noise=Unoise(n_min=-2.0, n_max=2.0))
		actions = ObsTerm(func=vmdp.last_action)
		gait_phase = ObsTerm(func=mdp.gait_phase)

		def __post_init__(self) -> None:
			self.enable_corruption = True
			self.concatenate_terms = True

	@configclass
	class CriticCfg(ObsGroup):
		base_lin_vel = ObsTerm(func=vmdp.base_lin_vel)
		height_scan = ObsTerm(
			func=vmdp.height_scan,
			params={'sensor_cfg': SceneEntityCfg('height_scanner')},
			clip=(-1.0, 1.0))

		def __post_init__(self) -> None:
			self.enable_corruption = False
			self.concatenate_terms = True

	policy: PolicyCfg = PolicyCfg()
	critic: CriticCfg = CriticCfg()


@configclass
class RospiderVisionObservationsCfg(RospiderObservationsCfg):
	"""actor에 앞 높이 지도를 더한 관측 (실물: 깊이 카메라 → 높이 지도)."""

	@configclass
	class PolicyCfg(RospiderObservationsCfg.PolicyCfg):
		"""실물이 재는 것 + 앞 높이 지도 (맨 뒤에 붙는다 — 체크포인트 변환기가 그 자리를 안다)."""

		height_scan_front = ObsTerm(
			func=vmdp.height_scan,
			params={'sensor_cfg': SceneEntityCfg('height_scanner_front')},
			noise=Unoise(n_min=-0.02, n_max=0.02),
			clip=FRONT_SCAN_CLIP,
		)

	policy: PolicyCfg = PolicyCfg()


def add_front_scanner(cfg: 'RospiderRoughEnvCfg') -> None:
	"""앞 높이 지도 센서를 장면에 더한다 (critic 스캐너를 복사해 격자만 앞으로)."""
	scanner = cfg.scene.height_scanner
	front = replace(scanner)
	front.offset = replace(
		scanner.offset,
		pos=(FRONT_SCAN_OFFSET_X, 0.0, scanner.offset.pos[2]))
	front.pattern_cfg = replace(
		scanner.pattern_cfg,
		size=list(FRONT_SCAN_SIZE), resolution=FRONT_SCAN_RESOLUTION)
	cfg.scene.height_scanner_front = front


@configclass
class RospiderRewardsCfg(RewardsCfg):
	"""Go2 설정에 육족 항을 더한 것."""

	base_height_l2 = RewTerm(
		func=vmdp.base_height_l2, weight=-2.0,  # 스캔 평균 기준이라 단 앞에선 틀린다 — 약하게
		params={'target_height': STAND_HEIGHT,
			'sensor_cfg': SceneEntityCfg('height_scanner')})
	# 보행 꼴: |접지 발 − 3| 벌점 대신 사전 위상의 접지 일정 보상 (약하게)
	gait_phase = RewTerm(
		func=mdp.gait_phase_reward, weight=0.5,
		params={'sensor_cfg': SceneEntityCfg(
			'contact_forces', body_names='.*')})
	# 전진(선형): 정지에서도 기울기가 있어 '서 있기'를 벗어나게 한다
	progress = RewTerm(func=mdp.progress, weight=1.0)
	# 발 들기: 스윙 발이 디딤 발보다 5 cm — 단을 넘으려면 발을 들어야 한다
	foot_clearance = RewTerm(
		func=mdp.foot_clearance, weight=0.5,
		params={'sensor_cfg': SceneEntityCfg('contact_forces', body_names='.*'),
			'target_height': 0.05})
	feet_stumble = RewTerm(
		func=mdp.feet_stumble, weight=-0.1,
		params={'sensor_cfg': SceneEntityCfg(
			'contact_forces', body_names='.*')})
	air_time_variance = RewTerm(
		func=spot_mdp.air_time_variance_penalty, weight=-0.1,
		params={'sensor_cfg': SceneEntityCfg(
			'contact_forces', body_names='.*')})
	# 끝남 벌점: 살아 있음 보상 대신 (Isaac Lab H1 −200, Hwangbo 종료 비용). ×dt라 −2/번
	# r16: 걸음·전진 보상을 키우자 움직이되 19 s 안에 88~98 % 넘어짐
	# → 끝남 벌점 −20(×dt −0.4)을 −100(−2)으로 (r18)
	termination = RewTerm(
		func=vmdp.is_terminated_term, weight=-100.0,
		params={'term_keys': ['bad_orientation', 'base_low']})
	femur_contacts = RewTerm(
		func=vmdp.undesired_contacts, weight=-0.5,
		params={'sensor_cfg': SceneEntityCfg('contact_femur', body_names='.*'),
			'threshold': 1.0})
	joint_vel_over_servo = RewTerm(
		func=mdp.joint_vel_over_servo, weight=-0.005,
		params={'limit': LEG_SERVO.velocity})
	# r12·r13(alive 0, 벌점 큼)은 서서 버텼다(전진 0~6 %) — 벌점이 과제 보상을 눌러 양수를 못 받음.
	# r9(걸은 판)의 균형으로 돌아가되 절반만: alive 0.5, 벌점은 작게, 합은 0 아래로 자른다
	alive = RewTerm(func=vmdp.is_alive, weight=0.25)
	# 몸통 접촉은 벌점으로 둔다 — base_link에 팔·집게가 합쳐져 바닥을 스치는 일이 잦다
	base_contacts = RewTerm(
		func=vmdp.undesired_contacts, weight=-0.5,
		params={'sensor_cfg': SceneEntityCfg('contact_base', body_names='.*'),
			'threshold': 1.0})


@configclass
class RospiderTerminationsCfg:
	"""끝: 시간, 몸통 접촉, 뒤집힘."""

	time_out = DoneTerm(func=vmdp.time_out, time_out=True)
	# 몸통 접촉으로 끝내면 팔·집게(base_link에 합쳐짐)가 바닥을 스치는 것도 끝이 된다
	# (flat_r4: 92 %가 1 s 안에 끝남) → 몸이 바닥에 깔린 것(높이)과 뒤집힘으로만 끝내고,
	# 몸통 접촉은 벌점으로 (RospiderRewardsCfg.base_contacts)
	base_low = DoneTerm(
		func=mdp.base_too_low, params={'minimum_height': 0.03})
	bad_orientation = DoneTerm(
		func=vmdp.bad_orientation, params={'limit_angle': math.radians(70)})


@configclass
class RospiderRoughEnvCfg(LocomotionVelocityRoughEnvCfg):
	"""험지 교육과정 — 본 학습."""

	actions: RospiderActionsCfg = RospiderActionsCfg()
	observations: RospiderObservationsCfg = RospiderObservationsCfg()
	rewards: RospiderRewardsCfg = RospiderRewardsCfg()
	terminations: RospiderTerminationsCfg = RospiderTerminationsCfg()

	def __post_init__(self) -> None:
		super().__post_init__()
		# PhysX로 돌리므로 구동기(지연 PD)는 torch 쪽에서 (Newton 전용 경로 아님)
		self.sim.use_newton_actuators = False
		# 로봇·센서
		self.scene.robot = replace(
			ROSPIDER_CFG, prim_path='{ENV_REGEX_NS}/Robot')
		self.scene.height_scanner.prim_path = BASE_PRIM
		# 접촉 센서: contact_forces = 발(정강이), 나머지는 깊이별로
		self.scene.contact_forces.prim_path = FEET_PRIM
		self.scene.contact_base = ContactSensorCfg(
			prim_path=BASE_PRIM, history_length=3, update_period=self.sim.dt)
		self.scene.contact_coxa = ContactSensorCfg(
			prim_path=COXA_PRIM, history_length=3, update_period=self.sim.dt)
		self.scene.contact_femur = ContactSensorCfg(
			prim_path=FEMUR_PRIM, history_length=3, update_period=self.sim.dt)
		self.scene.height_scanner.pattern_cfg.size = [0.8, 0.6]
		self.scene.height_scanner.pattern_cfg.resolution = 0.05
		self.scene.terrain.terrain_generator = ROSPIDER_ROUGH_CFG
		# 기본값 5는 10단계 중 절반에서 시작한다 — 사전 보행이 평지에서도 3 s를 못 버티는 초기엔
		# 몸 접촉으로 11스텝 만에 끝났다 (rough_r1). 낮은 단계에서 시작해 교육과정이 올리게 한다
		self.scene.terrain.max_init_terrain_level = 1
		self.curriculum.terrain_levels = CurrTerm(func=mdp.terrain_levels_small)
		self.scene.env_spacing = 2.0
		# 명령: 공식 보행(0.05 m/s)보다 빠르게, 실물 서보 대역폭 안에서
		ranges = self.commands.base_velocity.ranges
		ranges.lin_vel_x = (-0.2, 0.4)
		ranges.lin_vel_y = (-0.15, 0.15)
		ranges.ang_vel_z = (-0.8, 0.8)
		self.commands.base_velocity.rel_standing_envs = 0.05
		# 보상
		rewards = self.rewards
		rewards.feet_air_time.params['sensor_cfg'].body_names = '.*'
		rewards.feet_air_time.params['threshold'] = 0.2
		rewards.feet_air_time.weight = 1.0  # 걸음을 강제 (legged_gym 1.0)
		rewards.undesired_contacts.params['sensor_cfg'] = SceneEntityCfg(
			'contact_coxa', body_names='.*')
		rewards.undesired_contacts.weight = -0.5
		rewards.track_lin_vel_xy_exp.weight = 1.5
		# std² 0.05: r9가 걸은 커널. std 0.1(정지 보상 0.02)은 r12·r13에서 전진을 못 배웠다
		rewards.track_lin_vel_xy_exp.params['std'] = math.sqrt(0.05)
		rewards.track_ang_vel_z_exp.weight = 0.75
		rewards.track_ang_vel_z_exp.params['std'] = math.sqrt(0.1)
		rewards.dof_torques_l2.weight = -2.0e-4
		# 작은 로봇은 관절 가속이 크다 (관성이 작아 같은 kp로 수백 rad/s²) — Go2 값의 1/10
		# flat_r5: 1/10로도 −1.8/에피소드로 으뜸 벌점이라 정책이 일찍 끝내는 쪽을 골랐다
		rewards.dof_acc_l2.weight = -1.0e-9
		rewards.action_rate_l2.weight = -0.005  # r13에서 으뜸 벌점(−1.3/에피소드)
		# 험지에선 기울어도 된다 (legged_gym rough 0)
		rewards.flat_orientation_l2.weight = -0.2
		rewards.dof_pos_limits.weight = -1.0  # −5는 r13에서 −0.3/에피소드
		# 무작위화: 실측 전이라 문헌 범위 (리서치-simtoreal실무와상수)
		events = self.events
		events.physics_material.params['static_friction_range'] = (0.5, 1.1)
		events.physics_material.params['dynamic_friction_range'] = (0.4, 0.9)
		events.add_base_mass.params['asset_cfg'].body_names = BASE
		events.base_com.params['asset_cfg'].body_names = BASE
		events.base_com.params['com_range'] = {
			'x': (-0.02, 0.02), 'y': (-0.02, 0.02), 'z': (-0.01, 0.01)}
		events.base_external_force_torque.params['asset_cfg'].body_names = BASE
		events.push_robot.params['velocity_range'] = {
			'x': (-0.3, 0.3), 'y': (-0.3, 0.3)}
		events.reset_robot_joints.params['position_range'] = (0.9, 1.1)
		# 기본 reset은 ±0.5 m/s·rad/s로 던진다 — 3 kg 육족에는 너무 커서 사전 보행만으로도
		# 61 %가 넘어졌다 (calib_gait). 작게 두고 외란은 push 이벤트로
		events.reset_base.params['velocity_range'] = {
			'x': (-0.1, 0.1), 'y': (-0.1, 0.1), 'z': (-0.1, 0.1),
			'roll': (-0.2, 0.2), 'pitch': (-0.2, 0.2), 'yaw': (-0.3, 0.3)}
		# 기본 ±0.5 m는 받침(0.7 m)을 벗어나 단 위에 걸쳐 태어난다 (r11: 1.6 s 만에 76 % 뒤집힘)
		events.reset_base.params['pose_range'] = {
			'x': (-0.1, 0.1), 'y': (-0.1, 0.1), 'yaw': (-3.14, 3.14)}


@configclass
class RospiderRoughBaseEnvCfg(RospiderRoughEnvCfg):
	"""r9(걸은 판)의 보상 그대로 + 이후 고친 것(끝냄 최저 광선·받침 0.7·스폰 ±0.1)만 — 대조군.

	r12~r14(새 보상)는 전부 서서 버텼다. 새 항 없이 고친 것만으로 r9보다 단을 더 오르는지 본다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		rewards = self.rewards
		rewards.alive.weight = 1.0
		rewards.progress = None
		rewards.foot_clearance = None
		rewards.gait_phase = None
		rewards.feet_stumble = None
		rewards.air_time_variance = None
		rewards.termination = None
		rewards.tripod_contacts = RewTerm(
			func=mdp.tripod_contacts, weight=-0.05,
			params={'sensor_cfg': SceneEntityCfg(
				'contact_forces', body_names='.*'), 'threshold': 0.5})
		rewards.action_rate_l2.weight = -0.01
		rewards.dof_pos_limits.weight = -1.0
		rewards.flat_orientation_l2.weight = -1.0
		rewards.base_height_l2.weight = -10.0


@configclass
class RospiderStairsEnvCfg(RospiderRoughEnvCfg):
	"""단·계단 비중을 키운 교육과정."""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS_CFG


@configclass
class RospiderStepEnvCfg(RospiderRoughEnvCfg):
	"""1차 목표(5~6 cm 단): 단 상한 terrain.STEP_CAP, 단 비중 확대.

	보통 Rough 체크포인트에서 이어 학습한다 (train --checkpoint).
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STEP_CFG
		# 발 들기: 목표 단(5~6 cm)보다 높은 8 cm, 그 위는 안 깎음, 가중치 2배 — 정책이 들게 (r22)
		clearance = self.rewards.foot_clearance
		clearance.weight = 1.0
		clearance.params['target_height'] = 0.08
		clearance.params['is_one_sided'] = True


@configclass
class RospiderStepBaseEnvCfg(RospiderRoughBaseEnvCfg):
	"""r9 보상(Base) 그대로 Step 지형 — r12~r21의 보상 재설계가 r9의 전진을 못 넘어서(실험-0028).

	행동 폭은 r9 값(잔차 0.25·들기 0.25)으로 두어 r9에서 이어 배운다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STEP_CFG
		legs = self.actions.legs
		legs.scale = 0.25
		legs.lift_femur = 0.25
		legs.lift_tibia = 0.25


@configclass
class RospiderStepNarrowEnvCfg(RospiderStepEnvCfg):
	"""Step 지형 + r9~r16 행동 폭(잔차 0.25·들기 0.25 rad, r17 전 gait_params 값).

	그 체크포인트에서 이어 학습·채점할 때 쓴다 — 폭이 다르면 같은 정책 출력이 다른 관절 목표가 된다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		legs = self.actions.legs
		legs.scale = 0.25
		legs.lift_femur = 0.25
		legs.lift_tibia = 0.25


@configclass
class RospiderStepEdgeEnvCfg(RospiderStepNarrowEnvCfg):
	"""Step-Narrow + 리셋 자리 ±0.4 m — 단 가장자리 정지 출발도 학습에 넣는다 (r24, 실험-0028).

	받침 0.7 m 가운데 ±0.1 m로만 놓으면 정책이 "단 앞에서 서 있다 출발"을 한 번도 못 본다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.events.reset_base.params['pose_range'].update(
			{'x': (-0.4, 0.4), 'y': (-0.4, 0.4)})


@configclass
class RospiderStepCleanEnvCfg(RospiderStepEdgeEnvCfg):
	"""Step-Edge + 벽에 비비지 않기 (r26, 실험-0028).

	r21은 단 옆면에 발·정강이를 비비며 오른다(걸림 벌점 −0.1이 전진 +1.0에 묻힘). 걸림 벌점을 −1.0으로,
	발 들기 목표를 단보다 높은 6.5 cm(위로 열림)로 — 디딤판을 밟고 오르게.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.rewards.feet_stumble.weight = -1.0
		clearance = self.rewards.foot_clearance
		clearance.weight = 1.0
		clearance.params['target_height'] = 0.065
		clearance.params['is_one_sided'] = True


@configclass
class RospiderStepStartEnvCfg(RospiderStepCleanEnvCfg):
	"""Step-Clean + 단 코앞 정지 출발 학습 (r31, 실험-0028).

	리셋의 30 %를 단 코앞 정지 상태(+x)로, 몸통이 단에 닿는 벌점을 10배(−0.5 → −5) — 정지 출발 때
	몸통을 단에 얹고 다리를 젓던 것(몸통 접촉 11 s/20 s)을 막는다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		reset = self.events.reset_base
		reset.func = mdp.reset_root_state_edge_mix
		reset.params['edge_fraction'] = 0.3
		reset.params['edge_x'] = PLATFORM / 2 - 0.12
		self.rewards.base_contacts.weight = -5.0


@configclass
class RospiderStepTransferEnvCfg(RospiderStepStartEnvCfg):
	"""Step-Start + sim2sim 보강 (r32, 실험-0028): 평지 15 %, 서보 강성·감쇠 무작위화.

	r21은 Gazebo 평지에서 명령 0에도 움직이고 돈다 — 교육과정에 평지가 없고 서보 동역학이 하나뿐이어서.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STEP_TRANSFER_CFG
		self.events.actuator_gains = EventTerm(
			func=vmdp.randomize_actuator_gains, mode='reset',
			params={
				'asset_cfg': SceneEntityCfg('robot', joint_names='.*'),
				'stiffness_distribution_params': (0.6, 1.4),
				'damping_distribution_params': (0.5, 2.0),
				'operation': 'scale'})


@configclass
class RospiderStepSmoothEnvCfg(RospiderStepTransferEnvCfg):
	"""Step-Transfer + 행동 매끄럽게 (r33, 실험-0028 sim2sim 진단).

	r32는 Isaac에서도 관절 목표를 한 스텝에 2.6 rad 폭으로 흔들며(추종 오차 RMS 0.51 rad) 구동기의
	저역 특성을 이용해 걷는다 — 그 걸음은 구동기 모델에 묶여 Gazebo로 못 옮겨진다. 행동 변화율·크기
	벌점을 키우고 서보 속도 초과 벌점을 올려 "서보가 따라갈 수 있는 목표"만 내게 한다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		rewards = self.rewards
		rewards.action_rate_l2.weight = -0.05
		rewards.action_l2 = RewTerm(func=vmdp.action_l2, weight=-0.01)
		rewards.joint_vel_over_servo.weight *= 5.0


@configclass
class RospiderStepStiffEnvCfg(RospiderStepTransferEnvCfg):
	"""Step-Transfer + 딱딱한 서보 (r34, 실험-0028 sim2sim).

	공식 스택(Gazebo 가상 보드) 서보는 0.3 rad 계단에 <50 ms로 닿는 빠른 위치 서보다. Isaac의 kp 40 지연
	PD는 그보다 훨씬 물러 정책이 큰 목표를 흔들어 걷는 법을 배웠고 그 걸음은 옮겨지지 않았다. 강성을
	서보답게 올리고(토크 3.43 N·m·속도 5.82 rad/s 한계는 그대로) 그 위에서 이어 배운다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		legs = self.scene.robot.actuators['legs']
		legs.stiffness = 200.0
		legs.damping = 4.0


@configclass
class RospiderStepRobustEnvCfg(RospiderStepStiffEnvCfg):
	"""Step-Stiff + 사용자 요구 셋 (r35, 2026-10-25): 몸통 충돌 큰 벌점, 떨림 억제, 계단 모양 다양화.

	- 몸통이 바닥·단에 닿으면 −20 (1 s 닿으면 넘어짐 벌점 10회분).
	- 행동 변화율 −0.02(r33의 −0.05는 걷기를 멈췄다), 관절 가속 −2.5e−7, 서보 속도 초과 ×5.
	- 지형: 단 너비 세 가지 계단·한 개짜리 단·울퉁불퉁·경사·평지 (terrain.robust_terrains).
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STEP_ROBUST_CFG
		rewards = self.rewards
		rewards.base_contacts.weight = -20.0
		rewards.action_rate_l2.weight = -0.02
		# 관절 가속: 이 로봇은 수백 rad/s²라 −2.5e−7이면 −9.5/에피소드로 으뜸 벌점이 되어
		# 전진이 반으로 줄었다(r35 첫 판) → 기본 −1e−9의 10배만
		rewards.dof_acc_l2.weight = -1.0e-8
		rewards.joint_vel_over_servo.weight *= 5.0


@configclass
class RospiderStepDREnvCfg(RospiderStepRobustEnvCfg):
	"""Step-Robust + 넓은 무작위화 (sim2sim, r38): 서보 강성 ×0.2~2·감쇠 ×0.3~3, 마찰 0.3~1.2.

	사전 보행만은 Gazebo에서 정상인데 정책 잔차가 어긋난다(실험-0028 r34) — 잔차가 Isaac의 접촉·구동기
	세부에 맞춰져 있다. 그 세부를 넓게 흔들어 어느 시뮬에서도 통하는 잔차만 남긴다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		gains = self.events.actuator_gains.params
		gains['stiffness_distribution_params'] = (0.2, 2.0)
		gains['damping_distribution_params'] = (0.3, 3.0)
		material = self.events.physics_material.params
		material['static_friction_range'] = (0.3, 1.2)
		material['dynamic_friction_range'] = (0.25, 1.0)


@configclass
class RospiderStepImplicitEnvCfg(RospiderStepRobustEnvCfg):
	"""Step-Robust + PhysX 암시적 드라이브 구동기 (ADR-0018, r40·r41).

	서보 강성·감쇠 무작위화(actuator_gains)는 드라이브 값에 그대로 적용된다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.robot.actuators['legs'] = LEG_ACTUATOR_IMPLICIT


@configclass
class RospiderStepSoftEnvCfg(RospiderStepImplicitEnvCfg):
	"""Step-Implicit + 드라이브 강성 60·감쇠 1.2 (r42).

	서 있을 때 내부 긴장 토크(kp 200에서 평균 1.65 N·m, 포화 35 %)를 줄여 제어 여유를
	돌려준다 (실험-0028 토크 진단). 토크 벌점도 10배.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		legs = self.scene.robot.actuators['legs']
		legs.stiffness = 60.0
		legs.damping = 1.2
		self.rewards.dof_torques_l2.weight *= 10.0


@configclass
class RospiderStepRealEnvCfg(RospiderStepImplicitEnvCfg):
	"""실물 서보에 맞춘 토크 (r43, 10-25): 한계 2.45 N·m(회전 토크), 토크 벌점 10배.

	구동기는 암시적 드라이브(ADR-0018) 강성 100·감쇠 2, 충돌 껍질 붙인 모델(fix_colliders). 서 있을 때
	드라이브끼리 당기던 1.7 N·m 내부 긴장이 한계에 걸리므로 정책이 힘을 빼는 자세를 배워야 한다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		legs = self.scene.robot.actuators['legs']
		legs.stiffness = 100.0
		legs.damping = 2.0
		legs.effort_limit_sim = SERVO_EFFORT_RATED
		self.rewards.dof_torques_l2.weight *= 10.0


@configclass
class RospiderStairs10RealEnvCfg(RospiderStepRealEnvCfg):
	"""2차 목표 1단계, 고친 모델 위에서 (r44): 단 10.7 cm·잔차 0.5·몸 높이 한쪽 벌점."""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS10_ROBUST_CFG
		self.actions.legs.scale = 0.5
		rewards = self.rewards
		rewards.base_height_l2 = None
		rewards.base_height_min = RewTerm(
			func=mdp.base_height_below, weight=-10.0,
			params={'minimum_height': 0.05,
				'sensor_cfg': SceneEntityCfg('height_scanner')})
		rewards.foot_clearance.params['target_height'] = 0.115


@configclass
class RospiderStairs16RealEnvCfg(RospiderStairs10RealEnvCfg):
	"""2차 목표 2단계, 고친 모델 위에서 (r45): 단 16.6 cm + 앞 높이 지도."""

	observations: RospiderVisionObservationsCfg = \
		RospiderVisionObservationsCfg()

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS16_ROBUST_CFG
		self.rewards.foot_clearance.params['target_height'] = 0.17
		add_front_scanner(self)


@configclass
class RospiderStairs19RealEnvCfg(RospiderStairs16RealEnvCfg):
	"""3단계 (r46): 단 19 cm 상한 + 단마다 높이가 다른 계단(참 포함).

	사람 계단 15~18 cm를 상한 안에 넣고, 균일한 피라미드 계단에 과적합하지 않도록
	고리마다 높이가 다른 계단을 섞는다 (``terrain_mixed``).
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS19_MIXED_CFG
		self.rewards.foot_clearance.params['target_height'] = 0.19


@configclass
class RospiderStairs19TrackEnvCfg(RospiderStairs19RealEnvCfg):
	"""4단계 (r48, 사용자 2026-10-27): 직선 계단 트랙(양옆 뚫림, 평지 → 계단 → 평지 → 계단)과
	참 있는 피라미드를 섞고, 발 들기 목표를 앞 지형 기준으로(평지 5 cm, 단 앞 단 높이 + 3 cm),
	평지에서 높이 드는 것과 왼·오른 다리 접지 불균형(한쪽 주축)을 깎는다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS19_TRACK_CFG
		rewards = self.rewards
		rewards.foot_clearance = RewTerm(
			func=mdp.foot_clearance_terrain, weight=0.5,
			params={'sensor_cfg': SceneEntityCfg(
				'contact_forces', body_names='.*'),
				'base_height': 0.05, 'max_add': 0.16, 'margin': 0.03})
		rewards.foot_overlift = RewTerm(
			func=mdp.foot_overlift, weight=-2.0,
			params={'sensor_cfg': SceneEntityCfg(
				'contact_forces', body_names='.*'),
				'base_height': 0.05, 'max_add': 0.16, 'margin': 0.03})
		rewards.gait_symmetry = RewTerm(
			func=mdp.gait_symmetry, weight=-0.5,
			params={'sensor_cfg': SceneEntityCfg(
				'contact_forces', body_names='.*')})


@configclass
class RospiderCourseEnvCfg(RospiderStairs19TrackEnvCfg):
	"""5단계 (r49, 사용자 2026-11-03): 평지 → 험지 → 평지 → 계단 → 평지 코스.

	코스 위에선 명령이 가닥을 따라간다 (r48까지 헤딩 ±180° 무작위라 직선 트랙을 비스듬히
	가로질렀다). 앞이 평지일 때만 몸 흔들림·발 미끄러짐을 깎는다 — SLAM을 읽는 구간.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_COURSE_CFG
		self.commands.base_velocity.class_type = \
			'rospider_rl.course_command:CourseVelocityCommand'
		rewards = self.rewards
		rewards.flat_base_motion = RewTerm(
			func=mdp.flat_base_motion, weight=-0.3)
		rewards.flat_foot_slip = RewTerm(
			func=mdp.flat_foot_slip, weight=-0.5,
			params={'sensor_cfg': SceneEntityCfg(
				'contact_forces', body_names='.*')})


@configclass
class RospiderStairs10REnvCfg(RospiderStepRobustEnvCfg):
	"""2차 목표 다시 (r36, 10-25 저녁): Robust + 단 10.7 cm·잔차 0.5·몸 높이 한쪽 벌점.

	r27~r30은 무른 서보·몸 높이 벌점 제거(낮게 기기)에서 실패했다. 딱딱한 서보·다양한 지형·
	몸통 충돌 −20 위에서, 몸 높이는 지형 위 5 cm 아래로만 벌한다(위로 드는 건 자유).
	Narrow(0.25) 체크포인트는
	``widen_checkpoint.py --action_scale_ratio 0.5``로 이어 배운다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS10_ROBUST_CFG
		self.actions.legs.scale = 0.5
		rewards = self.rewards
		rewards.base_height_l2 = None
		rewards.base_height_min = RewTerm(
			func=mdp.base_height_below, weight=-10.0,
			params={'minimum_height': 0.05,
				'sensor_cfg': SceneEntityCfg('height_scanner')})
		rewards.foot_clearance.params['target_height'] = 0.115


@configclass
class RospiderStairs16REnvCfg(RospiderStairs10REnvCfg):
	"""2차 목표 2단계 다시 (r37): 단 16.6 cm + 앞 높이 지도 (Stairs10R + 117열)."""

	observations: RospiderVisionObservationsCfg = \
		RospiderVisionObservationsCfg()

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS16_ROBUST_CFG
		self.rewards.foot_clearance.params['target_height'] = 0.17
		add_front_scanner(self)


@configclass
class RospiderStairs10EnvCfg(RospiderStepCleanEnvCfg):
	"""2차 목표 1단계: 단 상한 10.7 cm (terrain.STEP_CAP_10), 눈 없음 (ADR-0016, r27).

	몸 높이 벌점을 없앤다(10 cm 단은 몸 7.7 cm보다 높아 몸을 들어야 한다 — 최저 높이 끝냄만 남김).
	잔차 폭 0.5 rad(발끝 +9 cm), 발 들기 목표 11.5 cm. Narrow 계열(r21~r26) 체크포인트는
	``scripts/widen_checkpoint.py --action_scale_ratio 0.5``로 바꿔 이어 배운다.
	"""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS10_CFG
		self.actions.legs.scale = 0.5
		self.rewards.base_height_l2 = None
		self.rewards.foot_clearance.params['target_height'] = 0.115


@configclass
class RospiderStairs10VisionEnvCfg(RospiderStairs10EnvCfg):
	"""Stairs10 + 앞 높이 지도 — 블라인드가 단 앞에서 멈추는 8~10 cm를 눈이 푸는지 (r29)."""

	observations: RospiderVisionObservationsCfg = \
		RospiderVisionObservationsCfg()

	def __post_init__(self) -> None:
		super().__post_init__()
		add_front_scanner(self)


@configclass
class RospiderStairs16EnvCfg(RospiderStairs10EnvCfg):
	"""2차 목표 2단계: 단 상한 16.6 cm (terrain.STEP_CAP_16) + 앞 높이 지도 (ADR-0016, r28).

	Stairs10 체크포인트는 ``widen_checkpoint.py --insert_at 65 --insert_n <점 수>``로
	이어 배운다.
	"""

	observations: RospiderVisionObservationsCfg = \
		RospiderVisionObservationsCfg()

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_generator = ROSPIDER_STAIRS16_CFG
		self.rewards.foot_clearance.params['target_height'] = 0.17
		add_front_scanner(self)


@configclass
class RospiderFlatEnvCfg(RospiderRoughEnvCfg):
	"""평지 — 사전·잔차·보상이 맞는지 보는 단계. 교육과정·높이 스캔 없음."""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.scene.terrain.terrain_type = 'plane'
		self.scene.terrain.terrain_generator = None
		self.scene.height_scanner = None
		self.observations.critic.height_scan = None
		self.terminations.base_low = DoneTerm(  # 평지는 월드 z로
			func=vmdp.root_height_below_minimum,
			params={'minimum_height': 0.03})
		self.rewards.base_height_l2.params.pop('sensor_cfg', None)
		self.curriculum.terrain_levels = None
