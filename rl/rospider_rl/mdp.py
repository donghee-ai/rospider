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
from .gait_params import ACTION_SCALE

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
		self.gait = TripodGait(self.num_envs, self.device, self._joint_names)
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
	첫 스텝에 끝났다 (rough_r6).
	"""
	asset = env.scene[asset_cfg.name]
	sensor = env.scene.sensors[sensor_cfg.name]
	ground = sensor.data.ray_hits_w.torch[..., 2]
	ground = torch.nan_to_num(ground, nan=-1e3).clamp(min=-1e3)
	ground = torch.where(ground < -1e2, torch.nan, ground).nanmean(dim=1)
	height = asset.data.root_pos_w.torch[:, 2] - ground
	return height < minimum_height


def terrain_levels_small(
	env: 'ManagerBasedRLEnv', env_ids: torch.Tensor,
	up_distance: float = 1.5, down_fraction: float = 0.25,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""작은 로봇용 지형 교육과정 — Isaac Lab ``terrain_levels_vel``의 승급 거리(지형 변
	8 m의 절반 = 4 m)를 명령 속도(≤0.4 m/s × 20 s)로는 못 채워 1500회 동안 0단계에 머물렀다
	(rough_r8, 평균 0.036). 승급은 ``up_distance``(1.5 m) 이상, 강등은 명령 거리의
	``down_fraction`` 미만."""
	asset = env.scene[asset_cfg.name]
	terrain = env.scene.terrain
	command = env.command_manager.get_command('base_velocity')
	origins = env.scene.env_origins[env_ids, :2]
	distance = torch.linalg.norm(
		asset.data.root_pos_w.torch[env_ids, :2] - origins, dim=1)
	move_up = distance > up_distance
	required = torch.linalg.norm(command[env_ids, :2], dim=1) \
		* env.max_episode_length_s
	move_down = (distance < required * down_fraction) & ~move_up
	terrain.update_env_origins(env_ids, move_up, move_down)
	levels = terrain.terrain_levels
	levels = levels.torch if hasattr(levels, 'torch') else levels
	return torch.mean(levels.float())


def joint_vel_over_servo(
	env: 'ManagerBasedRLEnv', limit: float,
	asset_cfg: SceneEntityCfg = SceneEntityCfg('robot'),
) -> torch.Tensor:
	"""서보 무부하 속도(5.82 rad/s)를 넘는 관절 속도 — 실물이 못 따라오는 명령 벌점."""
	asset = env.scene[asset_cfg.name]
	vel = asset.data.joint_vel.torch[:, asset_cfg.joint_ids].abs()
	return torch.clamp(vel - limit, min=0.0).sum(dim=1)
