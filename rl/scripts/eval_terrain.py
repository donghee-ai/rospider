#!/usr/bin/env python3
"""지형별 채점 — 학습된 정책이 어느 지형·난이도까지 가는지 (실험-0010과 같은 질문).

험지 태스크를 play 모드(교육과정 없이 모든 단계에 고르게 배치)로 만들고, 앞 0.2 m/s 명령을
``--seconds`` 동안 준 뒤 지형 종류 × 난이도(행)마다 평균 전진 거리·넘어진 비율을 찍는다.
정책 없이(``--no_policy``) 돌리면 사전 보행만의 기준선이 된다.

    python scripts/eval_terrain.py --checkpoint <model.pt> --num_envs 1024 \\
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


def as_torch(value: object) -> object:
	"""warp 배열이면 .torch, 이미 텐서면 그대로 (백엔드마다 다르다)."""
	return value.torch if hasattr(value, 'torch') else value


def main() -> None:
	"""정책을 싣고 지형별로 돌려 표를 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Rough-v0')
	parser.add_argument('--checkpoint', default='')
	parser.add_argument('--no_policy', action='store_true')
	parser.add_argument('--num_envs', type=int, default=1024)
	parser.add_argument('--seconds', type=float, default=10.0)
	parser.add_argument('--physics', default='isaacsim_physx')
	parser.add_argument(
		'--heading', action='store_true',
		help='헤딩 명령(출발 방향 유지)으로 wz를 준다 — 기본은 wz 0')
	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli, _ = parser.parse_known_args()
	import gymnasium as gym
	import torch

	import rospider_rl
	from rospider_rl.terrain_mixed import column_sub_terrains
	from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
	from isaaclab_tasks.utils import load_cfg_from_registry
	from importlib.metadata import version as pkg_version

	from isaaclab_rl.rsl_rl.utils import (
		create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg)

	rospider_rl.register()
	env_cfg = load_cfg_from_registry(args_cli.task, 'env_cfg_entry_point')
	agent_cfg = load_cfg_from_registry(args_cli.task, 'rsl_rl_cfg_entry_point')
	agent_cfg = handle_deprecated_rsl_rl_cfg(
		agent_cfg, pkg_version('rsl-rl-lib'))
	env_cfg.play_mode()  # 교육과정 없이 전 단계에 배치 (환경 수를 50으로 줄이므로 뒤에 덮는다)
	env_cfg.scene.num_envs = args_cli.num_envs
	generator = env_cfg.scene.terrain.terrain_generator
	if generator is not None:  # 평지 태스크는 지형 생성기가 없다
		generator.num_rows = 10
		generator.num_cols = 12
		# play_mode가 지형을 무작위로 바꾼다 — 그대로면 행·열과 난이도·지형이 무관하다
		generator.curriculum = True
		env_cfg.curriculum.terrain_levels = None
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	env_cfg.commands.base_velocity.heading_command = args_cli.heading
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
		cmd = u.command_manager.get_command('base_velocity')
		start = robot.data.root_pos_w.torch[:, :2].clone()
		yaw0 = robot.data.heading_w.torch.clone()
		heading_term = u.command_manager.get_term('base_velocity')
		fallen = torch.zeros(u.num_envs, device=u.device)
		end = start.clone()  # 처음 넘어진(리셋된) 순간의 자리 — 리셋 뒤 자리는 안 센다
		steps = int(args_cli.seconds / u.step_dt)
		zero = torch.zeros(
			u.num_envs, u.action_manager.total_action_dim, device=u.device)
		for _ in range(steps):
			cmd[:, 0], cmd[:, 1] = COMMAND_VX, 0.0
			if args_cli.heading:  # 학습처럼 출발 방향을 지키는 wz 명령
				as_torch(heading_term.heading_target)[:] = yaw0
			else:
				cmd[:, 2] = 0.0
			if policy is None:
				action = zero
			else:
				with torch.no_grad():  # 기울기가 달린 텐서는 warp 쪽에서 못 받는다
					action = policy(obs).detach()
			before = robot.data.root_pos_w.torch[:, :2].clone()
			obs, _, dones, extras = wrapped.step(action)
			# 시간 끝(20 s)은 넘어진 게 아니다 — 끝남 중 time_outs를 뺀다
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell = (dones > 0) & ~(timed_out > 0)
			first = fell & (fallen == 0)
			end[first] = before[first]
			fallen = torch.maximum(fallen, fell.float())
		alive = fallen == 0
		end[alive] = robot.data.root_pos_w.torch[:, :2][alive]
		forward = (end - start)[:, 0] * torch.cos(yaw0) \
			+ (end - start)[:, 1] * torch.sin(yaw0)
		if generator is None:
			levels = torch.zeros(u.num_envs, dtype=torch.long, device=u.device)
			types = torch.zeros_like(levels)
			names = ['plane']
		else:
			levels = as_torch(terrain.terrain_levels)
			types = as_torch(terrain.terrain_types)
			# terrain_types는 열 번호다 — 열마다 실제 하위 지형 이름을 붙인다
			kinds = list(generator.sub_terrains)
			names = [kinds[i] for i in column_sub_terrains(generator)]
		goal = COMMAND_VX * args_cli.seconds
		print(f'명령 {COMMAND_VX} m/s × {args_cli.seconds:.0f} s = {goal:.1f} m, '
			f'환경 {u.num_envs}, 정책 {"없음(사전만)" if policy is None else "있음"}')
		print('지형 | 난이도(행) | 환경 수 | 전진 m (명령 대비 %) | 넘어짐 %')
		for t in range(len(names)):
			for lv in sorted(levels.unique().tolist()):
				mask = (types == t) & (levels == lv)
				if mask.sum() == 0:
					continue
				f = forward[mask]
				print(f'{names[t]} | {lv} | {int(mask.sum())} | '
					f'{f.mean():.2f} ({f.mean() / goal * 100:.0f} %) | '
					f'{fallen[mask].mean() * 100:.0f} %')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
