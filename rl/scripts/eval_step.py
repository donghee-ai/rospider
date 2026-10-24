#!/usr/bin/env python3
"""높이별 단 오르기 성공률 — 로봇을 단 바로 앞에 세우고 올라가는지 센다 (실험-0010 방식).

지형은 바깥으로 올라가는 계단(``pyramid_stairs_inv``)만 10행: 행 r의 단 높이는
``STEP_MIN + r/10 × (STEP_MAX − STEP_MIN)`` (2.4 → 13 cm, terrain.py). 로봇을 받침
가장자리
(첫 단 앞 약 5 cm)에 +x를 보게 놓고 앞 명령을 ``--seconds`` 동안 준다. 몸 높이가
출발보다
단 높이의 80 % 이상 올라가면 "한 단 오름", 1.8배면 "두 단". 넘어짐(높이·뒤집힘 끝남)도 센다.
정책 없이(``--no_policy``) 돌리면 사전 보행만의 기준선.

    python scripts/eval_step.py --checkpoint <model.pt> --num_envs 400 \\
        physics=isaacsim_physx
"""
import argparse
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

COMMAND_VX: float = 0.2
START_AHEAD: float = 0.75  # m, 받침(너비 2 m) 중심에서 첫 단 쪽으로 — 몸 앞이 단에서 ~5 cm


def as_torch(value: object) -> object:
	"""warp 배열이면 .torch, 이미 텐서면 그대로."""
	return value.torch if hasattr(value, 'torch') else value


def main() -> None:
	"""높이별로 올라간 비율을 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Rough-v0')
	parser.add_argument('--checkpoint', default='')
	parser.add_argument('--no_policy', action='store_true')
	parser.add_argument('--num_envs', type=int, default=400)
	parser.add_argument('--seconds', type=float, default=15.0)
	parser.add_argument('--physics', default='isaacsim_physx')
	from importlib.metadata import version as pkg_version

	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli, _ = parser.parse_known_args()
	import gymnasium as gym
	import torch

	import rospider_rl
	from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
	from isaaclab_rl.rsl_rl.utils import (
		create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg)
	from isaaclab_tasks.utils import load_cfg_from_registry
	from rospider_rl.terrain import STEP_MAX, STEP_MIN, rough_terrains

	rospider_rl.register()
	env_cfg = load_cfg_from_registry(args_cli.task, 'env_cfg_entry_point')
	agent_cfg = load_cfg_from_registry(args_cli.task, 'rsl_rl_cfg_entry_point')
	agent_cfg = handle_deprecated_rsl_rl_cfg(
		agent_cfg, pkg_version('rsl-rl-lib'))
	env_cfg.play_mode()
	env_cfg.scene.num_envs = args_cli.num_envs
	# 바깥으로 올라가는 계단만 — 행 = 높이, 열은 같은 높이 반복
	generator = rough_terrains()
	stairs = generator.sub_terrains['pyramid_stairs_inv']
	stairs.proportion = 1.0
	generator.sub_terrains = {'pyramid_stairs_inv': stairs}
	generator.num_rows, generator.num_cols = 10, 8
	env_cfg.scene.terrain.terrain_generator = generator
	env_cfg.scene.terrain.max_init_terrain_level = None
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	env_cfg.commands.base_velocity.heading_command = False
	env_cfg.events.push_robot = None
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make(args_cli.task, cfg=env_cfg)
		u = env.unwrapped
		wrapped = RslRlVecEnvWrapper(env)
		policy = None
		if not args_cli.no_policy:
			agent_cfg.device = str(u.device)
			runner = create_rsl_rl_runner(wrapped, agent_cfg)
			runner.load(args_cli.checkpoint)
			policy = runner.get_inference_policy(device=u.device)
		obs, _ = wrapped.reset()
		robot = u.scene['robot']
		terrain = u.scene.terrain
		# 받침 가장자리로 옮겨 +x를 보게 (단 높이는 행마다)
		origins = u.scene.env_origins
		pose = torch.zeros(u.num_envs, 7, device=u.device)
		pose[:, 0] = origins[:, 0] + START_AHEAD
		pose[:, 1] = origins[:, 1]
		pose[:, 2] = origins[:, 2] + robot.cfg.init_state.pos[2]
		pose[:, 6] = 1.0  # yaw 0 → +x
		robot.write_root_pose_to_sim_index(root_pose=pose)
		robot.write_root_velocity_to_sim_index(
			root_velocity=torch.zeros(u.num_envs, 6, device=u.device))
		u.sim.step()
		obs = wrapped.get_observations()
		z0 = as_torch(robot.data.root_pos_w)[:, 2].clone()
		x0 = as_torch(robot.data.root_pos_w)[:, 0].clone()
		cmd = u.command_manager.get_command('base_velocity')
		rise = torch.zeros(u.num_envs, device=u.device)
		fallen = torch.zeros(u.num_envs, device=u.device)
		zero = torch.zeros(
			u.num_envs, u.action_manager.total_action_dim, device=u.device)
		for _ in range(int(args_cli.seconds / u.step_dt)):
			cmd[:, 0], cmd[:, 1], cmd[:, 2] = COMMAND_VX, 0.0, 0.0
			if policy is None:
				action = zero
			else:
				with torch.no_grad():
					action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell = (dones > 0) & ~(timed_out > 0)
			alive = fallen == 0
			z = as_torch(robot.data.root_pos_w)[:, 2]
			rise = torch.where(alive & ~fell, torch.maximum(rise, z - z0), rise)
			fallen = torch.maximum(fallen, fell.float())
		levels = as_torch(terrain.terrain_levels)
		who = '없음(사전만)' if policy is None else '있음'
		print(f'앞 {COMMAND_VX} m/s × {args_cli.seconds:.0f} s, '
			f'환경 {u.num_envs}, 정책 {who}')
		print('단 높이 | 로봇 수 | 한 단 이상 오름 | 두 단 이상 | 넘어짐')
		for lv in sorted(levels.unique().tolist()):
			mask = levels == lv
			h = STEP_MIN + lv / 10 * (STEP_MAX - STEP_MIN)
			one = (rise[mask] >= 0.8 * h).float().mean() * 100
			two = (rise[mask] >= 1.8 * h).float().mean() * 100
			print(f'{h * 100:4.1f} cm | {int(mask.sum()):3d} | {one:3.0f} % | '
				f'{two:3.0f} % | {fallen[mask].mean() * 100:3.0f} %')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
