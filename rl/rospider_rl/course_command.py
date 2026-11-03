"""코스 지형용 속도 명령 — 가닥을 따라 걷고 끝에서 멈춘다.

Isaac Lab 기본 명령은 헤딩이 ±180° 무작위라 폭 1 m 직선 코스를 비스듬히 벗어난다. 코스
열의 환경만 가닥 방향 헤딩(옆으로 밀리면 가운데로 되돌림)·앞 속도로 바꾸고, 가닥 끝에 다다르면
0을 준다. 다른 지형은 기본 그대로. 지형 생성기가 없는 시험(집 USD)도 그대로다.
"""
from __future__ import annotations

import math

import torch
from isaaclab.envs.mdp.commands.velocity_command import UniformVelocityCommand

from .terrain_mixed import (
	MeshCourseTerrainCfg, column_sub_terrains, course_layout)

MIN_SPEED: float = 0.1  # m/s
LANE_GAIN: float = 1.0  # rad/m, 옆 오차 → 헤딩 보정
LANE_MAX: float = 0.5  # rad
TURN_SLOWDOWN: float = 1.2  # rad, 헤딩 오차가 이만큼이면 속도 0


class CourseVelocityCommand(UniformVelocityCommand):
	"""코스 열이면 가닥을 따라가는 명령, 아니면 기본 명령."""

	def __init__(self, cfg: object, env: object) -> None:
		super().__init__(cfg, env)
		self._speed = torch.zeros(self.num_envs, device=self.device)
		terrain = env.scene.terrain
		generator = terrain.cfg.terrain_generator
		self._course = None
		if terrain.cfg.terrain_type != 'generator' or generator is None:
			return
		kinds = list(generator.sub_terrains.values())
		columns = [kinds[i] for i in column_sub_terrains(generator)]
		self._course = torch.tensor(
			[isinstance(c, MeshCourseTerrainCfg) for c in columns],
			device=self.device)
		self._arm_stop = torch.tensor(
			[course_layout(c)[-1][2] - c.stop_margin
				if isinstance(c, MeshCourseTerrainCfg) else 0.0
				for c in columns],
			device=self.device)
		self._platform = next(
			c.platform_width for c in columns
			if isinstance(c, MeshCourseTerrainCfg)) \
			if self._course.any() else 0.0

	def _resample_command(self, env_ids: object) -> None:
		super()._resample_command(env_ids)
		self._speed[env_ids] = self.vel_command_b[env_ids, 0].abs().clamp(
			min=MIN_SPEED)

	def _update_command(self) -> None:
		if self._course is not None and self._course.any():
			self._follow_arm()
		super()._update_command()

	def _follow_arm(self) -> None:
		"""코스 환경의 헤딩·앞 속도를 지금 자리의 가닥에 맞춘다."""
		types = self._env.scene.terrain.terrain_types
		types = types.torch if hasattr(types, 'torch') else types
		on = self._course[types]
		pos = self.robot.data.root_pos_w.torch[:, :2] \
			- self._env.scene.env_origins[:, :2]
		quarter = math.pi / 2
		# 받침 위에선 목표 헤딩에 가까운 가닥, 떠난 뒤엔 서 있는 가닥
		arm = torch.round(self.heading_target / quarter)
		left = pos.norm(dim=1) > self._platform / 2
		from_pos = torch.round(torch.atan2(pos[:, 1], pos[:, 0]) / quarter)
		arm = torch.where(left, from_pos, arm) * quarter
		along = pos[:, 0] * torch.cos(arm) + pos[:, 1] * torch.sin(arm)
		side = -pos[:, 0] * torch.sin(arm) + pos[:, 1] * torch.cos(arm)
		target = arm - (LANE_GAIN * side).clamp(-LANE_MAX, LANE_MAX)
		error = torch.atan2(
			torch.sin(target - self.robot.data.heading_w.torch),
			torch.cos(target - self.robot.data.heading_w.torch))
		gain = (1.0 - error.abs() / TURN_SLOWDOWN).clamp(0.0, 1.0)
		speed = self._speed * gain * (along < self._arm_stop[types]).float()
		self.heading_target[on] = target[on]
		self.is_heading_env[on] = True
		self.vel_command_b[on, 0] = speed[on]
		self.vel_command_b[on, 1] = 0.0
