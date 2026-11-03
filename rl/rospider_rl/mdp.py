"""ROSpider용 MDP 항 — 잔차 보행 행동, 위상 관측, 삼각 접지 보상.

Isaac Lab의 공용 항(``isaaclab.envs.mdp``, 속도 태스크 ``mdp``)은 그대로 쓰고,
여기엔 육족·사전 보행에만 필요한 것을 둔다.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

import torch
from isaaclab.managers import ActionTerm, ActionTermCfg, SceneEntityCfg
from isaaclab.utils import configclass

from .gait import TripodGait
from .gait_params import ACTION_SCALE, LIFT_FEMUR, LIFT_TIBIA

if TYPE_CHECKING:
	from isaaclab.envs import ManagerBasedEnv, ManagerBasedRLEnv


class ResidualGaitAction(ActionTerm):
	"""관절 목표 = 선 자세 + 삼각보행 사전 + scale × 정책 출력.

	정책 출력이 0이면 사전 보행 그대로 걷는다. ``prior_weight``를 0으로 두면
	사전 없이 ``JointPositionAction``과 같아진다 (비교 실험용).
	"""

	cfg: 'ResidualGaitActionCfg'

	def __init__(
		self, cfg: 'ResidualGaitActionCfg', env: 'ManagerBasedEnv',
	) -> None:
		super().__init__(cfg, env)
		joint_ids, self._joint_names = self._asset.find_joints(
			cfg.joint_names, preserve_order=True, as_proxy=True)
		self._joint_ids = joint_ids.torch
		self._num_joints = len(self._joint_names)
		self._raw_actions = torch.zeros(
			self.num_envs, self._num_joints, device=self.device)
		self._processed_actions = torch.zeros_like(self._raw_actions)
		self._offset = self._asset.data.default_joint_pos.torch[
			:, self._joint_ids].clone()
		self.gait = TripodGait(
			self.num_envs, self.device, self._joint_names,
			lift_femur=cfg.lift_femur, lift_tibia=cfg.lift_tibia)
		self._prior = torch.zeros_like(self._raw_actions)

	@property
	def action_dim(self) -> int:
		"""관절 수 (18)."""
		return self._num_joints

	@property
	def raw_actions(self) -> torch.Tensor:
		"""정책 출력 그대로."""
		return self._raw_actions

	@property
	def processed_actions(self) -> torch.Tensor:
		"""관절 목표 (rad)."""
		return self._processed_actions

	@property
	def prior(self) -> torch.Tensor:
		"""이번 스텝의 사전 보행 오프셋 (num_envs, 18)."""
		return self._prior

	def process_actions(self, actions: torch.Tensor) -> None:
		"""정책 출력 → 관절 목표 (사전 보행 위상도 한 스텝 돌린다)."""
		self._raw_actions[:] = actions
		command = self._env.command_manager.get_command(self.cfg.command_name)
		self._prior = self.gait.step(self._env.step_dt, command[:, :3]) \
			* self.cfg.prior_weight
		self._processed_actions = (
			self._offset + self._prior + self._raw_actions * self.cfg.scale)

	def apply_actions(self) -> None:
		"""관절 목표를 구동기에 보낸다."""
		self._asset.set_joint_position_target_index(
			target=self._processed_actions, joint_ids=self._joint_ids)

	def reset(self, env_ids: torch.Tensor | slice | None = None) -> None:
		"""행동과 위상을 초기화한다."""
		ids = self.gait.as_index(env_ids)
		self._raw_actions[ids] = 0.0
		self.gait.reset(ids)


@configclass
class ResidualGaitActionCfg(ActionTermCfg):
	"""잔차 보행 행동 설정."""

	class_type: type[ActionTerm] = ResidualGaitAction
	joint_names: list[str] = ['(coxa|femur|tibla)_.._joint']
	scale: float = ACTION_SCALE
	"""정책 출력 1.0이 몇 rad인지 (gait_params.ACTION_SCALE)."""
	lift_femur: float = LIFT_FEMUR
	lift_tibia: float = LIFT_TIBIA
	"""사전 보행 발 들기 (rad). 기본은 gait_params — 예전 체크포인트 이어 학습용 덮어쓰기."""
	prior_weight: float = 1.0
	"""사전 보행 가중치 — 0이면 사전 없음."""
	command_name: str = 'base_velocity'


def gait_phase(
	env: 'ManagerBasedEnv', action_name: str = 'legs',
) -> torch.Tensor:
	"""사전 보행 위상 (sin, cos) — 정책이 어느 다리가 들릴 차례인지 안다."""
	term: ResidualGaitAction = env.action_manager.get_term(action_name)
	return term.gait.phase_obs()


def tripod_contacts(
	env: 'ManagerBasedRLEnv', sensor_cfg: SceneEntityCfg,
	threshold: float = 1.0,
) -> torch.Tensor:
	"""접지한 발이 3개에서 벗어난 수 — 삼각보행 꼴을 지키게 하는 벌점 (Z.O.E. 식).

	섰을 때(명령 0)는 6개가 맞으므로 명령이 있을 때만 센다.
	"""
	sensor = env.scene.sensors[sensor_cfg.name]
	forces = sensor.data.net_forces_w_history.torch[
		:, :, sensor_cfg.body_ids, :]
	in_contact = forces.norm(dim=-1).max(dim=1)[0] > threshold
	count = in_contact.float().sum(dim=1)
	command = env.command_manager.get_command('base_velocity')
	moving = (command[:, :2].norm(dim=1) > 0.03) \
		| (command[:, 2].abs() > 0.03)
	return (count - 3.0).abs() * moving.float()


def base_too_low(
	env: 'ManagerBasedRLEnv', minimum_height: float,
	sensor_cfg: SceneEntityCfg = SceneEntityCfg('height_scanner'),
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""몸이 지형 위 minimum_height보다 낮으면 끝 — 높이 스캔으로 지형 높이를 뺀다.

	Isaac Lab의 ``root_height_below_minimum``은 월드 z라 험지(아래로 파인 지형)에서
	첫 스텝에 끝났다 (rough_r6). 지형 높이는 스캔 광선 중 **가장 낮은 곳**으로 잡는다:
	평균으로 잡으면 단 앞에 섰을 때 앞쪽 광선이 윗단을 찍어 몸이 낮다고 잘못 끝났다
	(eval_step: 단 앞 2 s 안에 100 % 끝남 — 학습 중 단에 다가갈 때마다 끝났을 것).
	"""
	return terrain_height(env, sensor_cfg, asset_cfg) < minimum_height


def terrain_height(
	env: 'ManagerBasedRLEnv',
	sensor_cfg: SceneEntityCfg = SceneEntityCfg('height_scanner'),
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""몸 높이 — 높이 스캔 광선 중 가장 낮은 곳 기준 (num_envs,)."""
	asset = env.scene[asset_cfg.name]
	sensor = env.scene.sensors[sensor_cfg.name]
	ground = sensor.data.ray_hits_w.torch[..., 2]
	ground = torch.nan_to_num(ground, nan=1e3)  # 안 맞은 광선은 무시
	ground = torch.where(ground > 1e2, torch.nan, ground)
	median = ground.nanmedian(dim=1).values[:, None]
	ground = torch.where(ground.isnan(), median, ground)
	lowest = ground.min(dim=1).values
	return asset.data.root_pos_w.torch[:, 2] - lowest


def base_height_below(
	env: 'ManagerBasedRLEnv', minimum_height: float,
	sensor_cfg: SceneEntityCfg = SceneEntityCfg('height_scanner'),
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""한쪽 몸 높이 벌점: 지형 위 minimum_height보다 낮은 만큼(m). 위로 드는 건 자유.

	높은 단(ADR-0016)은 몸을 들어야 오르는데 양쪽 벌점(base_height_l2)은 그걸 막고, 없애면
	"낮게 기기"로 간다(r28~r30 몸통 끌기) — 그 사이.
	"""
	height = terrain_height(env, sensor_cfg, asset_cfg)
	return (minimum_height - height).clamp(min=0.0)


def terrain_levels_small(
	env: 'ManagerBasedRLEnv', env_ids: torch.Tensor,
	up_fraction: float = 0.5, up_min: float = 1.0,
	down_fraction: float = 0.25,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""작은 로봇용 지형 교육과정 — Isaac Lab ``terrain_levels_vel``의 승급 거리(지형 변
	8 m의 절반 = 4 m)를 명령 속도(≤0.4 m/s × 20 s)로는 못 채워 1500회 동안 0단계에 머물렀다
	(rough_r8, 평균 0.036). 승급은 명령 거리(|명령| × 에피소드 길이)의 ``up_fraction``
	이상(최소 ``up_min`` m), 강등은 ``down_fraction`` 미만 (Chamorro 2024 식).
	거리는 명령 방향(목표 헤딩 기준)으로 간 변위 — 아무 방향 변위(Isaac Lab의 norm)는
	제자리 회전·미끄러짐으로도 채워졌다(step_r20)."""
	asset = env.scene[asset_cfg.name]
	terrain = env.scene.terrain
	speed, direction_w = _command_direction_w(env, 'base_velocity', asset)
	origins = env.scene.env_origins[env_ids, :2]
	displacement = asset.data.root_pos_w.torch[env_ids, :2] - origins
	distance = (displacement * direction_w[env_ids]).sum(dim=1)
	required = speed[env_ids] * env.max_episode_length_s
	move_up = distance > torch.clamp(required * up_fraction, min=up_min)
	move_down = (distance < required * down_fraction) & ~move_up
	terrain.update_env_origins(env_ids, move_up, move_down)
	levels = terrain.terrain_levels
	levels = levels.torch if hasattr(levels, 'torch') else levels
	return torch.mean(levels.float())


# 발끝은 정강이(tibla) 몸에 합쳐져 있다 — 정강이 원점에서 발끝까지
# (TF 실측 0.115, ∓0.010, 0.001; 옆 10 mm는 무시)
FOOT_TIP_OFFSET: tuple[float, float, float] = (0.115, 0.0, 0.001)


def _foot_tips(asset: object, body_ids: object) -> torch.Tensor:
	"""발끝 월드 좌표 (num_envs, 6, 3) — 정강이 자세에 발끝 오프셋을 더한다."""
	from isaaclab.utils.math import quat_apply

	pos = asset.data.body_pos_w.torch[:, body_ids, :]
	quat = asset.data.body_quat_w.torch[:, body_ids, :]
	offset = torch.tensor(FOOT_TIP_OFFSET, device=pos.device).expand(
		pos.shape[0], pos.shape[1], 3)
	return pos + quat_apply(quat.reshape(-1, 4), offset.reshape(-1, 3)) \
		.reshape(pos.shape)


def _feet_in_asset(
	env: 'ManagerBasedRLEnv', asset: object, sensor_cfg: SceneEntityCfg,
) -> list[int]:
	"""접촉 센서의 발 번호 → 로봇 몸 번호. 센서 몸은 정강이 6개라 0~5지만 로봇에선 13~18이다.

	센서 번호를 로봇 배열에 그대로 쓰면 base_link·coxa를 읽는다 (2026-11-03 발견, 10-24부터
	발 들기·보행 위상 보상이 그랬다 — 실험-0028).
	"""
	cache = env.__dict__.setdefault('_rospider_feet_ids', {})
	if sensor_cfg.name not in cache:
		sensor = env.scene.sensors[sensor_cfg.name]
		ids = sensor_cfg.body_ids
		ids = range(sensor.num_bodies) if isinstance(ids, slice) else ids
		cache[sensor_cfg.name] = [
			asset.body_names.index(sensor.body_names[int(i)]) for i in ids]
	return cache[sensor_cfg.name]


def _command_direction_w(
	env: 'ManagerBasedRLEnv', command_name: str, asset: object,
) -> tuple[torch.Tensor, torch.Tensor]:
	"""명령 속력과 월드 기준 명령 방향 (num_envs,), (num_envs, 2).

	헤딩 명령 환경이면 명령의 몸 기준 방향을 목표 헤딩으로 돌린다 — 몸이 돌아가도 방향은
	고정이라 제자리 회전으로는 전진을 못 번다. (step_r20: 몸 기준 0.25 m/s로 걸으며
	−0.6 rad/s로 돌아 순변위 0 — 몸 기준 추종만 있으면 생기는 구멍.)
	"""
	term = env.command_manager.get_term(command_name)
	command = env.command_manager.get_command(command_name)[:, :2]
	speed = command.norm(dim=1)
	direction = command / speed.clamp(min=1e-6)[:, None]
	heading = asset.data.heading_w.torch
	if getattr(term.cfg, 'heading_command', False):
		target = term.heading_target
		target = target.torch if hasattr(target, 'torch') else target
		heading = torch.where(term.is_heading_env, target, heading)
	cos, sin = torch.cos(heading), torch.sin(heading)
	direction_w = torch.stack(
		[direction[:, 0] * cos - direction[:, 1] * sin,
			direction[:, 0] * sin + direction[:, 1] * cos], dim=1)
	return speed, direction_w


def progress(
	env: 'ManagerBasedRLEnv', command_name: str = 'base_velocity',
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""명령 방향 전진 속도 (선형 커널): clip(v·ĉ, ±|c|) / max(|c|, 0.05).

	지수 추종 커널은 정지에서 기울기가 거의 0이라 '서 있기'를 못 벗어난다 — 선형 항이
	기울기를 준다 (Cheng 2023 식 2, Qu 2024, Zhuang 2023; 리서치-RL보상설계 §6).
	속도는 월드 기준, 방향은 목표 헤딩 기준 (``_command_direction_w``).
	"""
	asset = env.scene[asset_cfg.name]
	speed, direction_w = _command_direction_w(env, command_name, asset)
	along = (asset.data.root_lin_vel_w.torch[:, :2] * direction_w).sum(dim=1)
	along = torch.minimum(torch.maximum(along, -speed), speed)
	return torch.where(
		speed > 0.03, along / speed.clamp(min=0.05), torch.zeros_like(along))


def gait_phase_reward(
	env: 'ManagerBasedRLEnv', sensor_cfg: SceneEntityCfg,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
	action_name: str = 'legs', kappa: float = 0.1,
	sigma_force: float = 5.0, sigma_vel: float = 0.05,
) -> torch.Tensor:
	"""사전 보행 위상이 정한 접지 일정을 따르면 보상 (walk-these-ways 식, 약하게).

	스윙이어야 할 발은 힘이 0에 가깝고, 디딤이어야 할 발은 수평 속도가 0에 가까우면 1.
	|접지 발 수 − 3| 벌점은 전환 순간(여섯 발 접지)도 벌해 뺐다. 세게 주면 계단에서
	보행을 옥죈다(two-step 6족 Table V) — 가중치 작게, 나중에 줄인다.
	"""
	sensor = env.scene.sensors[sensor_cfg.name]
	asset = env.scene[asset_cfg.name]
	term = env.action_manager.get_term(action_name)
	theta = term.gait.phase[:, None] + term.gait.leg_phases[None, :]
	desired_contact = torch.sigmoid(-torch.sin(theta) / kappa)  # 1 = 디딤
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	foot_vel = asset.data.body_lin_vel_w.torch[
		:, _feet_in_asset(env, asset, sensor_cfg), :2].norm(dim=-1)
	swing_ok = (1 - desired_contact) * torch.exp(-forces ** 2 / sigma_force)
	stance_ok = desired_contact * torch.exp(-foot_vel ** 2 / sigma_vel)
	reward = (swing_ok + stance_ok).mean(dim=1)
	command = env.command_manager.get_command('base_velocity')
	moving = (command[:, :2].norm(dim=1) > 0.03) \
		| (command[:, 2].abs() > 0.03)
	return reward * moving.float()


def foot_clearance(
	env: 'ManagerBasedRLEnv', sensor_cfg: SceneEntityCfg,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
	target_height: float = 0.05, std: float = 0.01, tanh_mult: float = 2.0,
	is_one_sided: bool = False,
	threshold: float = 1.0,
) -> torch.Tensor:
	"""스윙 발(접지 안 된 발)이 디딤 발보다 target_height만큼 들리면 보상.

	발 높이는 지형이 아니라 **디디고 있는 발 중 가장 낮은 발끝** 기준이라 계단에서도 맞다.
	Spot 꼴(오차×수평속도 tanh의 지수)은 발이 안 움직이면 오차 0이라 **서 있어도 만점**이었다
	(r14) → 접지 안 된 발만 세고 평균한다: 서 있으면 0, 삼각보행 중 세 발이 제 높이면 0.5.
	Hwangbo 0.07, Spot 0.1, Solo12 0.06 m → 다리 0.24 m 비율로 0.05 m.
	"""
	sensor = env.scene.sensors[sensor_cfg.name]
	asset = env.scene[asset_cfg.name]
	tips = _foot_tips(asset, _feet_in_asset(env, asset, sensor_cfg))
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	in_contact = forces > threshold
	tip_z = tips[..., 2]
	stance_z = torch.where(in_contact, tip_z, torch.full_like(tip_z, 1e3))
	floor = stance_z.min(dim=1).values
	floor = torch.where(floor > 1e2, tip_z.min(dim=1).values, floor)
	height = tip_z - floor[:, None]
	foot_vel = asset.data.body_lin_vel_w.torch[
		:, _feet_in_asset(env, asset, sensor_cfg), :2].norm(dim=-1)
	swing = (~in_contact).float() * torch.tanh(tanh_mult * foot_vel)
	error = height - target_height
	if is_one_sided:  # 목표보다 높이 드는 건 깎지 않는다 (단 높이는 모르니 위로 열어 둔다)
		error = error.clamp(max=0.0)
	good = torch.exp(-error ** 2 / std)
	return (swing * good).mean(dim=1)


def _front_rise(env: 'ManagerBasedRLEnv', sensor_name: str) -> torch.Tensor:
	"""앞 높이 지도에서 본 '앞에 있는 턱 높이' = 광선 맞은 점 최고 − 최저 (num_envs,)."""
	sensor = env.scene.sensors[sensor_name]
	ground = sensor.data.ray_hits_w.torch[..., 2]
	ground = torch.nan_to_num(ground, nan=1e3)
	ground = torch.where(ground > 1e2, torch.nan, ground)
	median = ground.nanmedian(dim=1).values[:, None]
	ground = torch.where(ground.isnan(), median, ground)
	return ground.max(dim=1).values - ground.min(dim=1).values


def foot_clearance_terrain(
	env: 'ManagerBasedRLEnv',
	sensor_cfg: SceneEntityCfg,
	base_height: float = 0.05, max_add: float = 0.15, margin: float = 0.03,
	std: float = 0.01, tanh_mult: float = 2.0, threshold: float = 1.0,
	scan: str = 'height_scanner_front',
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""지형을 보는 발 들기: 목표 = base_height + 앞에 보이는 턱 높이(+margin, max_add까지).

	평지(턱 0)에선 5 cm, 단 앞에선 단 높이 + 3 cm. 양쪽 오차라 평지에서 높이 드는 건 보상을
	못 받는다 (``foot_clearance``는 위로 열려 있어 평지에서도 17 cm를 들었다 — 사용자 2026-10-27).
	"""
	sensor = env.scene.sensors[sensor_cfg.name]
	asset = env.scene[asset_cfg.name]
	tips = _foot_tips(asset, _feet_in_asset(env, asset, sensor_cfg))
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	in_contact = forces > threshold
	tip_z = tips[..., 2]
	stance_z = torch.where(in_contact, tip_z, torch.full_like(tip_z, 1e3))
	floor = stance_z.min(dim=1).values
	floor = torch.where(floor > 1e2, tip_z.min(dim=1).values, floor)
	height = tip_z - floor[:, None]
	foot_vel = asset.data.body_lin_vel_w.torch[
		:, _feet_in_asset(env, asset, sensor_cfg), :2].norm(dim=-1)
	swing = (~in_contact).float() * torch.tanh(tanh_mult * foot_vel)
	rise = _front_rise(env, scan).clamp(0.0, max_add)
	target = base_height + torch.where(rise > 0.02, rise + margin,
		torch.zeros_like(rise))
	good = torch.exp(-(height - target[:, None]) ** 2 / std)
	return (swing * good).mean(dim=1)


def foot_overlift(
	env: 'ManagerBasedRLEnv',
	sensor_cfg: SceneEntityCfg,
	base_height: float = 0.05, max_add: float = 0.15, margin: float = 0.03,
	slack: float = 0.03, threshold: float = 1.0,
	scan: str = 'height_scanner_front',
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""스윙 발을 목표(지형 기준)보다 slack 넘게 더 드는 양 (m, 발 평균) — 벌점용.
	평지에서 계단 걸음을 하면 여기서 깎인다."""
	sensor = env.scene.sensors[sensor_cfg.name]
	asset = env.scene[asset_cfg.name]
	tips = _foot_tips(asset, _feet_in_asset(env, asset, sensor_cfg))
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	in_contact = forces > threshold
	tip_z = tips[..., 2]
	stance_z = torch.where(in_contact, tip_z, torch.full_like(tip_z, 1e3))
	floor = stance_z.min(dim=1).values
	floor = torch.where(floor > 1e2, tip_z.min(dim=1).values, floor)
	height = tip_z - floor[:, None]
	rise = _front_rise(env, scan).clamp(0.0, max_add)
	target = base_height + torch.where(rise > 0.02, rise + margin,
		torch.zeros_like(rise))
	excess = (height - target[:, None] - slack).clamp(min=0.0)
	return (excess * (~in_contact).float()).mean(dim=1)


def gait_symmetry(
	env: 'ManagerBasedRLEnv',
	sensor_cfg: SceneEntityCfg,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""왼쪽·오른쪽 다리 접지력 합의 불균형 ((L − R)/(L + R))² — 한쪽 다리를 주축으로
	쓰는 버릇을 깎는다 (사용자 2026-10-27: 오른발만 주축처럼 쓴다). 링크 이름의 '_L'/'_R'로 가른다."""
	sensor = env.scene.sensors[sensor_cfg.name]
	names = [sensor.body_names[i] for i in sensor_cfg.body_ids]
	left = torch.tensor(['_L' in n for n in names], device=env.device)
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	f_l = (forces * left.float()).sum(dim=1)
	f_r = (forces * (~left).float()).sum(dim=1)
	return ((f_l - f_r) / (f_l + f_r + 1.0)) ** 2


def flat_base_motion(
	env: 'ManagerBasedRLEnv', flat_rise: float = 0.02, vz_scale: float = 5.0,
	scan: str = 'height_scanner_front',
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""앞이 평지일 때 몸 흔들림 (롤·피치 각속도² + (위 속도 × vz_scale)²) — 벌점용.

	2D 라이다 지도를 망치는 것은 스캔 중 몸 움직임이다. SLAM은 평지 구간에서 읽으므로
	(사용자 2026-11-03) 계단·험지에선 안 깎는다. TensorBoard에 그대로 곡선으로 남는다.
	"""
	asset = env.scene[asset_cfg.name]
	rates = asset.data.root_ang_vel_b.torch[:, :2]
	vz = asset.data.root_lin_vel_w.torch[:, 2]
	motion = (rates ** 2).sum(dim=1) + (vz * vz_scale) ** 2
	return motion * (_front_rise(env, scan) < flat_rise).float()


def _foot_tip_speed(asset: object, body_ids: object) -> torch.Tensor:
	"""발끝의 수평 속력 (num_envs, feet). 정강이 원점이 아니라 발끝 — 디딘 발도 무릎은
	돌기 때문에 원점 속도로는 미끄러짐을 못 잰다."""
	tips = _foot_tips(asset, body_ids)
	origin = asset.data.body_pos_w.torch[:, body_ids, :3]
	linear = asset.data.body_lin_vel_w.torch[:, body_ids, :3]
	angular = asset.data.body_ang_vel_w.torch[:, body_ids, :3]
	velocity = linear + torch.cross(angular, tips - origin, dim=-1)
	return velocity[..., :2].norm(dim=-1)


def flat_foot_slip(
	env: 'ManagerBasedRLEnv', sensor_cfg: SceneEntityCfg,
	flat_rise: float = 0.02, threshold: float = 1.0,
	scan: str = 'height_scanner_front',
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""앞이 평지일 때 디딘 발끝의 미끄러짐 (m/s, 발 평균) — 다리 오도메트리 오차의 원인."""
	sensor = env.scene.sensors[sensor_cfg.name]
	asset = env.scene[asset_cfg.name]
	forces = sensor.data.net_forces_w.torch[
		:, sensor_cfg.body_ids, :].norm(dim=-1)
	speed = _foot_tip_speed(
		asset, _feet_in_asset(env, asset, sensor_cfg))
	slip = (speed * (forces > threshold).float()).mean(dim=1)
	return slip * (_front_rise(env, scan) < flat_rise).float()


def feet_stumble(
	env: 'ManagerBasedRLEnv', sensor_cfg: SceneEntityCfg, ratio: float = 5.0,
) -> torch.Tensor:
	"""발이 모서리에 걸림: 수평 접촉력이 수직의 ratio배를 넘는 발 수.

	legged_gym ``feet_stumble``.
	"""
	sensor = env.scene.sensors[sensor_cfg.name]
	forces = sensor.data.net_forces_w.torch[:, sensor_cfg.body_ids, :]
	horizontal = forces[..., :2].norm(dim=-1)
	return (horizontal > ratio * forces[..., 2].abs()).float().sum(dim=1)


def reset_root_state_edge_mix(
	env: 'ManagerBasedEnv', env_ids: torch.Tensor,
	pose_range: dict, velocity_range: dict,
	edge_fraction: float = 0.0, edge_x: float = 0.08, edge_yaw: float = 0.2,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> None:
	"""리셋: 대부분은 Isaac Lab의 균일 리셋, ``edge_fraction``만큼은 단 코앞 정지 출발.

	단 코앞 = 지형 원점에서 +x로 ``edge_x``. 0.23(받침 반폭 − 0.12, 몸 앞이 단 옆면 바로 앞)으로
	두면 앞발이 단 위에 겹쳐 리셋 첫 스텝에 몸통 접촉 1000~1700 N·위 속도 1.9 m/s로 튕겨 올랐다
	(jump_check, 2026-10-27 — 관통 해소, 엔진 버그 아님). 0.08이면 앞발이 단 옆면 5 cm 앞.
	+x를 보되 요 ±``edge_yaw`` rad, 속도 0. 받침 가운데 ±0.1 m로만 놓으면 정책이 "단 앞에서 서
	있다 출발"을 한 번도 못 본다(실험-0028, r24·r25). 채점 스크립트는 edge_fraction 0으로 끈다.
	"""
	from isaaclab.utils import math as math_utils

	asset = env.scene[asset_cfg.name]
	if isinstance(env_ids, slice):  # 전체 리셋은 slice로 온다
		env_ids = torch.arange(env.num_envs, device=asset.device)[env_ids]
	n = len(env_ids)
	default_pose = asset.data.default_root_pose.torch[env_ids]
	default_vel = asset.data.default_root_vel.torch[env_ids]
	pose = math_utils.sample_uniform_from_ranges(
		pose_range, ('x', 'y', 'z', 'roll', 'pitch', 'yaw'), n,
		device=asset.device)
	vel = math_utils.sample_uniform_from_ranges(
		velocity_range, ('x', 'y', 'z', 'roll', 'pitch', 'yaw'), n,
		device=asset.device)
	if edge_fraction > 0.0:
		edge = torch.rand(n, device=asset.device) < edge_fraction
		pose[edge, 0] = edge_x
		pose[edge, 1] = 0.0
		pose[edge, 3:5] = 0.0
		pose[edge, 5] = (torch.rand(int(edge.sum()), device=asset.device)
			* 2.0 - 1.0) * edge_yaw
		vel[edge] = 0.0
	positions = default_pose[:, 0:3] + env.scene.env_origins[env_ids] \
		+ pose[:, 0:3]
	delta = math_utils.quat_from_euler_xyz(pose[:, 3], pose[:, 4], pose[:, 5])
	orientations = math_utils.quat_mul(default_pose[:, 3:7], delta)
	asset.write_root_pose_to_sim_index(
		root_pose=torch.cat([positions, orientations], dim=-1), env_ids=env_ids)
	asset.write_root_velocity_to_sim_index(
		root_velocity=default_vel + vel, env_ids=env_ids)


def joint_vel_over_servo(
	env: 'ManagerBasedRLEnv', limit: float,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""서보 무부하 속도(5.82 rad/s)를 넘는 관절 속도 — 실물이 못 따라오는 명령 벌점."""
	asset = env.scene[asset_cfg.name]
	vel = asset.data.joint_vel.torch[:, asset_cfg.joint_ids].abs()
	return torch.clamp(vel - limit, min=0.0).sum(dim=1)
