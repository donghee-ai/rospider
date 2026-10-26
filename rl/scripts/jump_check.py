#!/usr/bin/env python3
"""튀어 오름 진단 — 리셋 직후와 오르는 동안 몸이 갑자기 솟는지, 물리 쪽 원인인지 가른다.

사용자(2026-10-26): "맨 처음이나 일부 튀어 올라가는 거 물리 엔진 버그인지 확인". 보는 것:

- 리셋 자리: 몸 높이(지형 위)와 발끝 접촉력 첫 스텝 — 땅에 박혀 밀려 나오면(관통 해소) 첫 1~2
  스텝에 큰 접촉력·위 속도가 찍힌다.
- 매 스텝 몸 z·위 속도·발 접촉력 합·관절 토크 — "튐" = 위 속도 > ``--vz`` 또는 접촉력 합이
  무게의 ``--force_ratio``배 넘는 스텝. 정책 행동(관절 목표 점프)과 같은 시각이면 정책, 행동이
  잔잔한데 힘만 튀면 물리(관통·충돌 껍질)다.

    python scripts/jump_check.py --task Rospider-Stairs16Real-v0 \\
        --checkpoint <model.pt> --step 0.15 --num_envs 64 physics=isaacsim_physx
"""
import argparse
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
WEIGHT_N = 3.2 * 9.81


def as_torch(value: object) -> object:
	"""warp 배열이면 .torch, 이미 텐서면 그대로."""
	return value.torch if hasattr(value, 'torch') else value


def main() -> None:
	"""정책을 돌리며 튐을 센다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Stairs16Real-v0')
	parser.add_argument('--checkpoint', required=True)
	parser.add_argument('--step', type=float, default=0.15, help='단 높이 m')
	parser.add_argument('--num_envs', type=int, default=64)
	parser.add_argument('--seconds', type=float, default=15.0)
	parser.add_argument('--cmd_vx', type=float, default=0.2)
	parser.add_argument('--start_ahead', type=float, default=0.3)
	parser.add_argument('--vz', type=float, default=0.4, help='튐 기준 위 속도 m/s')
	parser.add_argument('--force_ratio', type=float, default=4.0)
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

	rospider_rl.register()
	env_cfg = load_cfg_from_registry(args_cli.task, 'env_cfg_entry_point')
	agent_cfg = load_cfg_from_registry(args_cli.task, 'rsl_rl_cfg_entry_point')
	agent_cfg = handle_deprecated_rsl_rl_cfg(
		agent_cfg, pkg_version('rsl-rl-lib'))
	env_cfg.play_mode()
	env_cfg.scene.num_envs = args_cli.num_envs
	generator = env_cfg.scene.terrain.terrain_generator
	stairs = generator.sub_terrains['pyramid_stairs_inv']
	stairs.proportion = 1.0
	stairs.platform_width = 2.0
	stairs.step_height_range = (args_cli.step, args_cli.step)
	generator.sub_terrains = {'pyramid_stairs_inv': stairs}
	generator.num_rows, generator.num_cols = 1, args_cli.num_envs
	env_cfg.scene.terrain.max_init_terrain_level = None
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	env_cfg.commands.base_velocity.heading_command = True
	env_cfg.events.push_robot = None
	env_cfg.events.reset_base.params['pose_range'] = {
		'x': (args_cli.start_ahead, args_cli.start_ahead), 'y': (0.0, 0.0),
		'yaw': (0.0, 0.0)}
	env_cfg.events.reset_base.params['velocity_range'] = {
		k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
	env_cfg.events.reset_robot_joints.params['position_range'] = (1.0, 1.0)
	env_cfg.events.reset_base.params.pop('edge_fraction', None)
	steps = int(args_cli.seconds / env_cfg.sim.dt / env_cfg.decimation)
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make(args_cli.task, cfg=env_cfg)
		u = env.unwrapped
		wrapped = RslRlVecEnvWrapper(env)
		agent_cfg.device = str(u.device)
		runner = create_rsl_rl_runner(wrapped, agent_cfg)
		runner.load(args_cli.checkpoint)
		policy = runner.get_inference_policy(device=u.device)
		obs, _ = wrapped.reset()
		cmd = u.command_manager.get_command('base_velocity')
		heading = u.command_manager.get_term('base_velocity')
		robot = u.scene['robot']
		contact = u.scene.sensors['contact_forces']
		# 몸통·코사·대퇴 접촉은 따로 센서 셋(contact_base/coxa/femur, env_cfg)
		body_sensors = [u.scene.sensors[k] for k in (
			'contact_base', 'contact_coxa', 'contact_femur')
			if k in u.scene.sensors]
		print('센서:', {k: getattr(v, 'body_names', None)
			for k, v in u.scene.sensors.items()})
		names = contact.body_names  # 접촉 센서가 보는 링크 순서 (로봇 순서와 다르다)
		feet = [i for i, n in enumerate(names) if 'tibla' in n or 'foot' in n]
		body = [i for i, n in enumerate(names) if i not in feet]
		n = args_cli.num_envs
		dt = u.step_dt
		z0 = as_torch(robot.data.root_pos_w)[:, 2].clone()
		rel = float((z0 - as_torch(u.scene.env_origins)[:, 2]).mean())
		print(f'리셋 몸 z(환경 원점 기준) 평균 {rel:.3f} m, '
			f'발 링크 {len(feet)}개, 다른 링크 {len(body)}개')
		jump_t: list[list[float]] = [[] for _ in range(n)]
		first = []
		prev_act = None
		for i in range(steps):
			cmd[:, 0], cmd[:, 1] = args_cli.cmd_vx, 0.0
			as_torch(heading.heading_target)[:] = 0.0
			with torch.no_grad():
				action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			vz = as_torch(robot.data.root_lin_vel_w)[:, 2]
			f = as_torch(contact.data.net_forces_w)
			f_feet = f[:, feet, :].norm(dim=-1).sum(dim=1)
			f_body = torch.zeros(n, device=u.device)
			for sensor in body_sensors:
				fb = as_torch(sensor.data.net_forces_w).norm(dim=-1)
				f_body = torch.maximum(f_body, fb.max(dim=1).values)
			act_jump = (action - prev_act).abs().max(dim=1).values \
				if prev_act is not None else torch.zeros(n, device=u.device)
			prev_act = action
			hit = (vz > args_cli.vz) \
				| (f_feet > args_cli.force_ratio * WEIGHT_N)
			if i < 10:
				first.append((i * dt, float(vz.max()), float(f_feet.mean()),
					float(f_feet.max()), float(f_body.max())))
			for e in torch.nonzero(hit).flatten().tolist():
				jump_t[e].append(round(i * dt, 2))
			if hit.any() and len(torch.nonzero(hit)) <= 3:
				e = int(torch.nonzero(hit)[0])
				h = float(as_torch(robot.data.root_pos_w)[e, 2] - z0[e])
				print(f'[튐] {i * dt:5.2f} s env {e}: '
					f'위 속도 {float(vz[e]):+.2f} m/s, '
					f'발 힘 합 {float(f_feet[e]):5.0f} N(무게 {WEIGHT_N:.0f}), '
					f'몸 접촉 {float(f_body[e]):4.0f} N, '
					f'행동 점프 {float(act_jump[e]):.2f}, 높이 {h:+.3f}')
		print('리셋 뒤 10스텝 (t, 위 속도 최대, 발 힘 평균, 발 힘 최대, 몸 접촉 최대):')
		for row in first:
			print('  ' + ', '.join(f'{v:.2f}' for v in row))
		counts = [len(j) for j in jump_t]
		early = sum(any(t < 0.5 for t in j) for j in jump_t)
		print(f'튐 스텝 수: 환경당 평균 {sum(counts) / n:.2f}, '
			f'환경 {sum(c > 0 for c in counts)}/{n}에서 한 번 이상; '
			f'처음 0.5 s 안 튐 {early}/{n}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
