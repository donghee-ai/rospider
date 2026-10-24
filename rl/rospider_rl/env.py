"""ROSpider 환경 — Isaac Lab ManagerBasedRLEnv에 legged_gym식 보상 합 처리를 더한 것.

legged_gym(Rudin 2022)의 ``only_positive_rewards``: 한 스텝의 보상 합(끝남 벌점 제외)을 0 아래로
자른 뒤 끝남 벌점을 더한다. 벌점이 과제 보상을 넘어 합이 음수가 되면 정책이 "빨리 끝내기"를
배우고(r4·flat_r5), 살아 있음 보상으로 메우면 "서서 버티기"를 배운다(r10). 자르면 살아 있는
동안의 합은 0 이상이라 끝내기가 이득이 될 수 없고, 끝남 벌점은 그대로 남는다
([리서치-RL보상설계](../../docs/3-사실과출처/리서치-RL보상설계.md) §1-1·§4).
"""
from __future__ import annotations

import torch
from isaaclab.envs import ManagerBasedRLEnv

TERMINATION_TERM = 'termination'


class RospiderRLEnv(ManagerBasedRLEnv):
	"""보상 합을 0 아래로 자르는 환경 (끝남 벌점은 자른 뒤 더한다)."""

	def step(self, action: torch.Tensor) -> tuple:
		"""한 스텝 — 부모가 계산한 reward_buf를 제자리에서 고친다."""
		result = super().step(action)
		manager = self.reward_manager
		names = list(getattr(manager, '_term_names', manager.active_terms))
		if TERMINATION_TERM in names:
			index = names.index(TERMINATION_TERM)
			penalty = manager._step_reward[:, index] * self.step_dt
			others = self.reward_buf - penalty
			self.reward_buf.copy_(others.clamp(min=0.0) + penalty)
		else:
			self.reward_buf.clamp_(min=0.0)
		return result
