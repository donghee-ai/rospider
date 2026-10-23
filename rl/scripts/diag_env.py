#!/usr/bin/env python3
"""환경 진단 — 정책 없이(사전 보행만, 명령 0 = 서기) 1초 동안 무엇이 끝내는지 본다.

평지·험지 태스크를 작은 환경 수로 만들고 리셋 뒤 50스텝(1 s) 동안 몸 높이(환경 원점
기준)·몸통 접촉 비율·끝남 사유·관절 토크 포화를 찍는다. 학습이 몇 스텝 만에 끝날 때 원인을
가르는 데 쓴다 (실험-0028).

    python scripts/diag_env.py --num_envs 64 --task Rospider-Rough-v0 \\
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


def main() -> None:
	"""리셋 뒤 1 s를 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--num_envs', type=int, default=64)
	parser.add_argument('--task', default='Rospider-Rough-v0')
	parser.add_argument('--physics', default='isaacsim_physx')
	parser.add_argument('--steps', type=int, default=50)
	parser.add_argument('--cmd_vx', type=float, default=0.0)
	parser.add_argument('--noise', type=float, default=0.0)
	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli, _ = parser.parse_known_args()
	import gymnasium as gym
	import torch

	import rospider_rl
	from isaaclab_tasks.utils import load_cfg_from_registry

	rospider_rl.register()
	env_cfg = load_cfg_from_registry(args_cli.task, 'env_cfg_entry_point')
	env_cfg.scene.num_envs = args_cli.num_envs
	env_cfg.events.push_robot = None
	env_cfg.commands.base_velocity.rel_standing_envs = 1.0
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make(args_cli.task, cfg=env_cfg)
		u = env.unwrapped
		robot = u.scene['robot']
		base = u.scene.sensors['contact_base']
		env.reset()
		cmd = u.command_manager.get_command('base_velocity')
		cmd[:] = 0.0
		cmd[:, 0] = args_cli.cmd_vx
		zero = torch.zeros(
			u.num_envs, u.action_manager.total_action_dim, device=u.device)
		origin_z = u.scene.env_origins[:, 2]
		from rospider_rl.robot import LEG_SERVO

		effort_limit = LEG_SERVO.effort
		print(f'토크 한계 {effort_limit:.2f} N·m, 스텝 {u.step_dt * 1000:.0f} ms')
		for i in range(args_cli.steps):
			cmd[:, 0] = args_cli.cmd_vx
			action = zero + args_cli.noise * torch.randn_like(zero)
			_, _, terminated, truncated, _ = env.step(action)
			height = robot.data.root_pos_w.torch[:, 2] - origin_z
			force = base.data.net_forces_w.torch[:, 0, :].norm(dim=-1)
			torque = getattr(
				robot.data, 'applied_torque', robot.data.joint_effort_target,
			).torch.abs()
			saturated = (torque > effort_limit * 0.98).float().mean()
			if i in (0, 2, 5, 10, 20, 35, args_cli.steps - 1):
				term = u.termination_manager
				names = term.active_terms
				counts = {n: float(term.get_term(n).float().mean())
					for n in names}
				print(f'{(i + 1) * u.step_dt:4.2f} s  몸 높이 '
					f'{height.mean():.3f}±{height.std():.3f} m  몸통 접촉 '
					f'{(force > 1.0).float().mean() * 100:3.0f} %  '
					f'토크 포화 {saturated * 100:3.0f} %  끝남 {counts}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
