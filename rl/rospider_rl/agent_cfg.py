"""rsl_rl PPO 설정 — Go2 험지 설정(Isaac Lab 3.0)을 기준으로.

비대칭 actor-critic: actor는 ``policy`` 그룹(실물에서 재는 것), critic은 ``policy`` +
``critic``(선속도·높이 스캔). 4096 환경 × 24 스텝 × 1500 반복 = 1.5억 스텝 —
Go2 험지와 같은 규모 (3090 Ti 24 GB에서 VRAM 6 GB대, 리서치-RL보행저장소 3절).
"""
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (
	RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg)


@configclass
class RospiderRoughPPORunnerCfg(RslRlOnPolicyRunnerCfg):
	"""험지·계단 학습."""

	num_steps_per_env = 24
	max_iterations = 1500
	save_interval = 50
	experiment_name = 'rospider_rough'
	obs_groups = {'actor': ['policy'], 'critic': ['policy', 'critic']}
	actor = RslRlMLPModelCfg(
		hidden_dims=[512, 256, 128],
		activation='elu',
		obs_normalization=True,
		# 처음 잡음 0.5 × 0.25 rad = 0.125 rad를 50 Hz로 흔들면 낮은 몸(7.7 cm)이 0.3 s 안에
		# 닿는다 — 작게 시작한다
		distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(
			init_std=0.25),
	)
	critic = RslRlMLPModelCfg(
		hidden_dims=[512, 256, 128],
		activation='elu',
		obs_normalization=True,
	)
	algorithm = RslRlPpoAlgorithmCfg(
		value_loss_coef=1.0,
		use_clipped_value_loss=True,
		clip_param=0.2,
		entropy_coef=0.005,
		num_learning_epochs=5,
		num_mini_batches=4,
		learning_rate=1.0e-3,
		schedule='adaptive',
		gamma=0.99,
		lam=0.95,
		desired_kl=0.01,
		max_grad_norm=1.0,
	)


@configclass
class RospiderFlatPPORunnerCfg(RospiderRoughPPORunnerCfg):
	"""평지 — 짧게."""

	def __post_init__(self) -> None:
		super().__post_init__()
		self.max_iterations = 300
		self.experiment_name = 'rospider_flat'
		self.actor.hidden_dims = [256, 128, 128]
		self.critic.hidden_dims = [256, 128, 128]
