#!/usr/bin/env python3
"""높이별 단 오르기 성공률 — 로봇을 단 바로 앞에 세우고 올라가는지 센다 (실험-0010 방식).

지형은 바깥으로 올라가는 계단(``pyramid_stairs_inv``)만 10행: 행 r의 단 높이는
``min + r/10 × (max − min)``부터 한 행 폭 안에서 무작위. 범위는 태스크 지형의
``step_height_range``를 따른다
(Rough 2.4→13 cm, Step 2.4→6.6 cm — terrain.py). 로봇을 받침 가장자리(첫 단 앞 약
5 cm)에 +x를 보게 놓고 앞 명령을 ``--seconds`` 동안 준다. 몸 높이가 출발보다 단 높이의
80 % 이상 올라가면 "한 단 오름", 1.8배면 "두 단", 3.8배면 "네 단". 넘어짐(높이·뒤집힘
끝남)과 벽에 비비는 정도(발 걸림·다리 접촉·몸통 접촉이 있던 시간, 로봇당 평균 s)도 센다.
받침 가장자리 정지 출발(``--start_ahead 0.75``, 기본)이 어렵고 도움닫기 0.7 m
(``--start_ahead 0.3``)가 쉽다 — 실험-0028.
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


def peak_force(sensor: object) -> object:
	"""접촉 센서의 몸들 중 가장 큰 접촉력 크기 (num_envs,)."""
	return as_torch(sensor.data.net_forces_w).norm(dim=-1).max(dim=1).values


def main() -> None:
	"""높이별로 올라간 비율을 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Rough-v0')
	parser.add_argument('--checkpoint', default='')
	parser.add_argument('--no_policy', action='store_true')
	parser.add_argument('--num_envs', type=int, default=400)
	parser.add_argument('--seconds', type=float, default=15.0)
	parser.add_argument('--physics', default='isaacsim_physx')
	parser.add_argument('--cmd_vx', type=float, default=COMMAND_VX)
	parser.add_argument('--start_ahead', type=float, default=START_AHEAD)
	parser.add_argument(
		'--heading', action='store_true',
		help='학습처럼 헤딩 명령(출발 방향 유지)으로 wz를 주게 한다 — 기본은 wz 0')
	parser.add_argument(
		'--settle', type=float, default=2.0,
		help='걷기 전 명령 0으로 서는 시간 (s) — 떨어뜨린 뒤 튀는 것을 뺀다')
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
	# 바깥으로 올라가는 계단만 — 행 = 높이, 열은 같은 높이 반복
	generator = env_cfg.scene.terrain.terrain_generator
	stairs = generator.sub_terrains['pyramid_stairs_inv']
	step_min, step_max = stairs.step_height_range
	stairs.proportion = 1.0
	stairs.platform_width = 2.0  # 학습 지형(0.7)과 무관하게 받침 1 m 지점에서 출발 — 판끼리 비교
	generator.sub_terrains = {'pyramid_stairs_inv': stairs}
	generator.num_rows, generator.num_cols = 10, 8
	# play_mode가 지형을 무작위로 바꾼다 — 그대로면 행과 난이도·단 높이가 무관하다 (2026-11-03)
	generator.curriculum = True
	env_cfg.curriculum.terrain_levels = None
	env_cfg.scene.terrain.terrain_generator = generator
	env_cfg.scene.terrain.max_init_terrain_level = None
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	env_cfg.commands.base_velocity.heading_command = args_cli.heading
	env_cfg.events.push_robot = None
	# 리셋 이벤트로 받침 가장자리에 +x를 보게 놓는다 (직접 자세를 써 넣으면 1 s 안에 뒤집혔다)
	env_cfg.events.reset_base.params['pose_range'] = {
		'x': (args_cli.start_ahead, args_cli.start_ahead), 'y': (0.0, 0.0),
		'yaw': (0.0, 0.0)}
	env_cfg.events.reset_base.params['velocity_range'] = {
		k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
	env_cfg.events.reset_robot_joints.params['position_range'] = (1.0, 1.0)
	env_cfg.events.reset_base.params.pop('edge_fraction', None)  # 시험은 자리 고정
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
		origins = u.scene.env_origins
		cmd = u.command_manager.get_command('base_velocity')
		heading_term = u.command_manager.get_term('base_velocity')
		zero = torch.zeros(
			u.num_envs, u.action_manager.total_action_dim, device=u.device)
		# 서서 안정: 옮겨 놓은 뒤 떨어지며 튀는 동안(0.5~1 s)은 채점하지 않는다
		settle_fell = torch.zeros(u.num_envs, device=u.device)
		for _ in range(int(args_cli.settle / u.step_dt)):
			cmd[:] = 0.0
			if policy is None:
				action = zero
			else:
				with torch.no_grad():
					action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			settle_fell = torch.maximum(
				settle_fell, ((dones > 0) & ~(timed_out > 0)).float())
		print(f'[진단] 서서 {args_cli.settle:.0f} s: 넘어진 비율 '
			f'{settle_fell.mean() * 100:.0f} % (채점에서 뺀다)')
		z0 = as_torch(robot.data.root_pos_w)[:, 2].clone()
		scanner = u.scene.sensors['height_scanner']
		ground = as_torch(scanner.data.ray_hits_w)[..., 2]
		ground = torch.where(ground < -1e2, torch.nan, ground).nanmean(dim=1)
		above = z0 - ground
		print(f'[진단] 출발 때 몸 높이(발밑 지형 기준) 평균 {above.nanmean():.3f} m, '
			f'최소 {above[~above.isnan()].min():.3f}, '
			f'최대 {above[~above.isnan()].max():.3f}, '
			f'원점 대비 {(ground - origins[:, 2]).nanmean():+.3f} m')
		print(f'출발 높이(원점 대비) 평균 {(z0 - origins[:, 2]).mean():.3f} m, '
			f'원점에서 앞 {args_cli.start_ahead} m')
		x0 = as_torch(robot.data.root_pos_w)[:, 0].clone()
		rise = torch.zeros(u.num_envs, device=u.device)
		fallen = torch.zeros(u.num_envs, device=u.device)
		# 벽에 비비는 정도: 발 걸림(수평력 > 5×수직력) 스텝 수, 다리·몸통 접촉 스텝 수
		feet = u.scene.sensors['contact_forces']
		legs = [u.scene.sensors[n] for n in ('contact_coxa', 'contact_femur')]
		body = u.scene.sensors['contact_base']
		stumble_steps = torch.zeros(u.num_envs, device=u.device)
		leg_steps = torch.zeros(u.num_envs, device=u.device)
		body_steps = torch.zeros(u.num_envs, device=u.device)
		term_sum: dict = {}
		for step_i in range(int(args_cli.seconds / u.step_dt)):
			cmd[:, 0], cmd[:, 1] = args_cli.cmd_vx, 0.0
			if args_cli.heading:
				as_torch(heading_term.heading_target)[:] = 0.0  # +x
			else:
				cmd[:, 2] = 0.0
			if policy is None:
				action = zero
			else:
				with torch.no_grad():
					action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell = (dones > 0) & ~(timed_out > 0)
			term = u.termination_manager
			for n in term.active_terms:
				term_sum[n] = term_sum.get(n, 0.0) \
					+ float(term.get_term(n).float().sum())
			if step_i in (0, 4, 24, 49, 99, 249):
				z = as_torch(robot.data.root_pos_w)[:, 2]
				g = as_torch(robot.data.projected_gravity_b)
				tilt = torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1)))
				print(f'[진단] {(step_i + 1) * u.step_dt:.2f} s 끝남 누계 '
					f'{ {k: int(v) for k, v in term_sum.items()} } '
					f'높이 변화 {(z - z0).mean():+.3f} m 기울기 평균 {tilt.mean():.1f}° '
					f'최대 {tilt.max():.1f}°')
			alive = fallen == 0
			forces = as_torch(feet.data.net_forces_w)
			stumble = forces[..., :2].norm(dim=-1) > 5.0 * forces[..., 2].abs()
			stumble_steps += alive * stumble.any(dim=1).float()
			leg_hit = torch.stack([
				peak_force(sensor) for sensor in legs]).max(dim=0).values > 1.0
			leg_steps += alive * leg_hit.float()
			body_hit = peak_force(body)
			body_steps += alive * (body_hit > 1.0).float()
			z = as_torch(robot.data.root_pos_w)[:, 2]
			rise = torch.where(alive & ~fell, torch.maximum(rise, z - z0), rise)
			fallen = torch.maximum(fallen, fell.float())
		levels = as_torch(terrain.terrain_levels)
		who = '없음(사전만)' if policy is None else '있음'
		print(f'앞 {args_cli.cmd_vx} m/s × {args_cli.seconds:.0f} s, '
			f'환경 {u.num_envs}, 정책 {who}')
		print('단 높이 | 로봇 수 | 한 단 이상 오름 | 두 단 이상 | 네 단 이상 | 넘어짐 '
			'| 발 걸림 s | 다리 접촉 s | 몸통 접촉 s')
		for lv in sorted(levels.unique().tolist()):
			mask = (levels == lv) & (settle_fell == 0)
			if mask.sum() == 0:
				continue
			h = step_min + lv / 10 * (step_max - step_min)
			one = (rise[mask] >= 0.8 * h).float().mean() * 100
			two = (rise[mask] >= 1.8 * h).float().mean() * 100
			four = (rise[mask] >= 3.8 * h).float().mean() * 100
			fall = fallen[mask].mean() * 100
			dt = u.step_dt
			print(f'{h * 100:4.1f} cm | {int(mask.sum()):3d} | {one:3.0f} % | '
				f'{two:3.0f} % | {four:3.0f} % | {fall:3.0f} % | '
				f'{stumble_steps[mask].mean() * dt:4.1f} | '
				f'{leg_steps[mask].mean() * dt:4.1f} | '
				f'{body_steps[mask].mean() * dt:4.1f}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
