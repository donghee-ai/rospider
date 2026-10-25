#!/usr/bin/env python3
"""단 오르기 영상 — 고정 높이 단 앞에서 정책을 돌리며 옆에서 찍는다 (실험-0028).

헤드리스 Kit 뷰포트는 검은 화면이라(미해결) 장면에 카메라 센서를 두고 그 RGB를
``VideoRecorderCfg(source='sensor:video_cam')``로 기록한다. 지형은 바깥으로 올라가는
계단 한 높이(``--step``), 받침 2.0 m, 로봇은 받침 중심에서 ``--start_ahead`` 앞에서 출발해
+x로 걷는다(헤딩 명령). ``--enable_cameras``가 필요하다.

    python scripts/record_step.py --checkpoint <model.pt> --step 0.052 \\
        --enable_cameras physics=isaacsim_physx
"""
import argparse
import math
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT_DIR = ROOT / 'runs' / 'videos'


def as_torch(value: object) -> object:
	"""warp 배열이면 .torch, 이미 텐서면 그대로."""
	return value.torch if hasattr(value, 'torch') else value


def main() -> None:
	"""정책을 돌리며 영상을 쓴다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Step-Narrow-v0')
	parser.add_argument('--checkpoint', required=True)
	parser.add_argument('--step', type=float, default=0.052, help='단 높이 m')
	parser.add_argument('--num_envs', type=int, default=4)
	parser.add_argument('--seconds', type=float, default=20.0)
	parser.add_argument('--cmd_vx', type=float, default=0.2)
	parser.add_argument('--start_ahead', type=float, default=0.3)
	parser.add_argument('--settle', type=float, default=1.0)
	parser.add_argument('--name', default='step')
	parser.add_argument('--physics', default='isaacsim_physx')
	from importlib.metadata import version as pkg_version

	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli, _ = parser.parse_known_args()
	import gymnasium as gym
	import torch

	import isaaclab.sim as sim_utils
	import rospider_rl
	from isaaclab.envs.utils.video_recorder_cfg import VideoRecorderCfg
	from isaaclab.sensors import CameraCfg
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
	env_cfg.commands.base_velocity.debug_vis = False  # 파란 화살표 끄기
	env_cfg.events.reset_base.params['pose_range'] = {
		'x': (args_cli.start_ahead, args_cli.start_ahead), 'y': (0.0, 0.0),
		'yaw': (0.0, 0.0)}
	env_cfg.events.reset_base.params['velocity_range'] = {
		k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
	env_cfg.events.reset_robot_joints.params['position_range'] = (1.0, 1.0)
	env_cfg.events.reset_base.params.pop('edge_fraction', None)  # 시험은 자리 고정
	# 따라가는 옆 카메라: 매 스텝 로봇 위치 + 오프셋에서 로봇을 본다 (set_world_poses_from_view;
	# env Xform은 격자 자리라 지형 원점과 달라 CameraCfg offset으로는 못 맞춘다)
	eye, target = (-0.5, -1.4, 0.55), (0.25, 0.0, 0.0)
	env_cfg.scene.video_cam = CameraCfg(
		prim_path='{ENV_REGEX_NS}/video_cam',
		update_period=0.0, height=720, width=1280, data_types=['rgb'],
		spawn=sim_utils.PinholeCameraCfg(
			focal_length=18.0, horizontal_aperture=20.955,
			clipping_range=(0.05, 50.0)),
	)
	steps = int(args_cli.seconds / env_cfg.sim.dt / env_cfg.decimation)
	settle = int(args_cli.settle / env_cfg.sim.dt / env_cfg.decimation)
	OUT_DIR.mkdir(parents=True, exist_ok=True)
	env_cfg.video_recorders = [VideoRecorderCfg(
		source='sensor:video_cam', output_dir=str(OUT_DIR),
		output_filename_prefix=f'{args_cli.name}_{args_cli.step * 100:.1f}cm',
		video_length=steps + settle, video_interval=0, fps=50)]
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make(args_cli.task, cfg=env_cfg)
		u = env.unwrapped
		camera = u.scene.sensors['video_cam']
		eye_t = torch.tensor(eye, device=u.device)
		target_t = torch.tensor(target, device=u.device)

		def follow() -> None:
			base = as_torch(robot.data.root_pos_w)[:, :3]
			camera.set_world_poses_from_view(base + eye_t, base + target_t)
		wrapped = RslRlVecEnvWrapper(env)
		agent_cfg.device = str(u.device)
		runner = create_rsl_rl_runner(wrapped, agent_cfg)
		runner.load(args_cli.checkpoint)
		policy = runner.get_inference_policy(device=u.device)
		obs, _ = wrapped.reset()
		cmd = u.command_manager.get_command('base_velocity')
		heading = u.command_manager.get_term('base_velocity')
		robot = u.scene['robot']
		z0 = as_torch(robot.data.root_pos_w)[:, 2].clone()
		x0 = as_torch(robot.data.root_pos_w)[:, 0].clone()
		follow()
		fell = torch.zeros(args_cli.num_envs, device=u.device)
		for i in range(settle + steps):
			cmd[:, 0], cmd[:, 1] = (0.0 if i < settle else args_cli.cmd_vx), 0.0
			as_torch(heading.heading_target)[:] = 0.0
			with torch.no_grad():
				action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			follow()
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell = torch.maximum(fell, ((dones > 0) & ~(timed_out > 0)).float())
			if (i + 1) % 100 == 0:
				pos = as_torch(robot.data.root_pos_w)
				print(f'[진단] {(i + 1) * u.step_dt:4.1f} s 앞 '
					f'{[round(float(r), 2) for r in pos[:, 0] - x0]} 높이 '
					f'{[round(float(r), 3) for r in pos[:, 2] - z0]} 명령 '
					f'{[round(float(c), 2) for c in cmd[0]]}')
		pos = as_torch(robot.data.root_pos_w)
		rise = [round(float(r), 3) for r in pos[:, 2] - z0]
		print(f'단 {args_cli.step * 100:.1f} cm, {args_cli.seconds:.0f} s 뒤 '
			f'높이 변화 {rise} m, 앞 '
			f'{[round(float(r), 2) for r in pos[:, 0] - x0]} m, 넘어짐 '
			f'{fell.tolist()} → 영상 {OUT_DIR}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
