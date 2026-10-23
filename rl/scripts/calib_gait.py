#!/usr/bin/env python3
"""사전 보행 부호 보정 + 환경 연기(smoke) 시험.

정책 출력 0(사전 보행만)으로 평지 환경을 돌려, (LIFT_SIGN, SWING_SIGN) 네 조합마다
앞 명령(0.2 m/s) 3 s 동안 몸이 얼마나 앞으로 갔는지 잰다. 가장 멀리 간 조합이
답이다 — ``gait.py``의 상수를 그 값으로 둔다 (실험-0028).

    python scripts/calib_gait.py --num_envs 64   (창 없이; --viz kit로 창)
"""
import argparse
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

SECONDS: float = 3.0
COMMAND = (0.2, 0.0, 0.0)


def rollout(
	env: object, gait_mod: object, lift_sign: float, swing_sign: float,
) -> tuple:
	"""한 조합으로 SECONDS 동안 걷고 (앞 변위 평균, 넘어진 비율)을 낸다."""
	import torch

	gait_mod.LIFT_SIGN = lift_sign
	gait_mod.SWING_SIGN = swing_sign
	obs, _ = env.reset()
	robot = env.unwrapped.scene['robot']
	start = robot.data.root_pos_w.torch[:, :2].clone()
	cmd = env.unwrapped.command_manager.get_command('base_velocity')
	zero = torch.zeros(
		env.unwrapped.num_envs, env.unwrapped.action_manager.total_action_dim,
		device=env.unwrapped.device)
	steps = int(SECONDS / env.unwrapped.step_dt)
	fallen = torch.zeros(env.unwrapped.num_envs, device=env.unwrapped.device)
	for _ in range(steps):
		cmd[:, 0], cmd[:, 1], cmd[:, 2] = COMMAND
		_, _, terminated, _, _ = env.step(zero)
		fallen = torch.maximum(fallen, terminated.float())
	end = robot.data.root_pos_w.torch[:, :2]
	yaw = robot.data.heading_w.torch
	forward = (end - start)[:, 0] * torch.cos(yaw) \
		+ (end - start)[:, 1] * torch.sin(yaw)
	return float(forward.mean()), float(fallen.mean())


def main() -> None:
	"""네 조합을 돌려 결과를 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--num_envs', type=int, default=64)
	parser.add_argument(
		'--physics', default='newton_mjwarp',
		help='물리 백엔드: newton_mjwarp(기본) | physx | isaacsim_physx')
	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli = parser.parse_args()
	import gymnasium as gym

	import rospider_rl
	from rospider_rl import gait_params as gait_mod
	from rospider_rl.env_cfg import RospiderFlatEnvCfg

	rospider_rl.register()
	env_cfg = RospiderFlatEnvCfg()
	env_cfg.scene.num_envs = args_cli.num_envs
	env_cfg.events.push_robot = None
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		# 속도 태스크의 물리는 백엔드 묶음(PresetCfg)이라 하나로 골라 줘야 한다
		if physics_cfg is not None:
			env_cfg.sim.physics = physics_cfg
		else:
			env_cfg.sim.physics = getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make('Rospider-Flat-v0', cfg=env_cfg)
		print('관측 actor', env.unwrapped.observation_manager.group_obs_dim)
		print('행동', env.unwrapped.action_manager.total_action_dim)
		results = []
		for lift in (-1.0, 1.0):
			for swing in (-1.0, 1.0):
				forward, fallen = rollout(env, gait_mod, lift, swing)
				results.append((forward, fallen, lift, swing))
				print(f'LIFT {lift:+.0f} SWING {swing:+.0f}: '
					f'앞 {forward:+.3f} m / {SECONDS:.0f} s, '
					f'넘어짐 {fallen * 100:.0f} %')
		best = max(results)
		print(f'→ LIFT_SIGN = {best[2]:+.0f}, SWING_SIGN = {best[3]:+.0f}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
