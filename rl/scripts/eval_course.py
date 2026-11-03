#!/usr/bin/env python3
"""코스 채점 — 평지·험지·계단을 잇는 코스를 구간별로 재고, 평지에서 SLAM에 해로운 움직임을 잰다.

지형은 태스크의 ``course_*`` 하위 지형만, 행 = 난이도(10). 로봇을 가운데에 +x를 보게 놓고 앞
0.2 m/s를 준다(가닥 따라가기는 ``CourseVelocityCommand``). 넘어지거나 트랙 밖(옆 0.5 m)으로
나가면 그 자리에서 기록을 멈춘다. 80 % 기준은 "끝" 열로 본다.

평지 열: 회전 = 롤·피치 각속도 RMS, 스캔당 = 라이다 한 바퀴(0.1 s) 동안의 회전,
위 속도·미끄러짐(디딘 발끝)·발 높이(떠 있는 발 중 최고, 평균).

    python scripts/eval_course.py --task Rospider-Course-v0 \\
        --checkpoint <model.pt> --num_envs 800 physics=isaacsim_physx
"""
import argparse
import math
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

COMMAND_VX: float = 0.2
SCAN_S: float = 0.1  # 라이다 한 바퀴 (6~13 Hz, 하드웨어.md)
TRACK_HALF: float = 0.5
CONTACT_N: float = 1.0


def main() -> None:
	"""정책을 돌려 난이도별 구간 통과율과 평지 흔들림을 찍는다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Course-v0')
	parser.add_argument('--checkpoint', required=True)
	parser.add_argument('--num_envs', type=int, default=800)
	parser.add_argument('--seconds', type=float, default=30.0)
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
	from rospider_rl.mdp import _foot_tip_speed, _foot_tips
	from rospider_rl.terrain_mixed import (
		column_sub_terrains, course_layout)

	rospider_rl.register()
	env_cfg = load_cfg_from_registry(args_cli.task, 'env_cfg_entry_point')
	agent_cfg = load_cfg_from_registry(args_cli.task, 'rsl_rl_cfg_entry_point')
	agent_cfg = handle_deprecated_rsl_rl_cfg(
		agent_cfg, pkg_version('rsl-rl-lib'))
	env_cfg.play_mode()
	env_cfg.scene.num_envs = args_cli.num_envs
	env_cfg.episode_length_s = args_cli.seconds + 1.0
	generator = env_cfg.scene.terrain.terrain_generator
	generator.sub_terrains = {
		k: v for k, v in generator.sub_terrains.items()
		if k.startswith('course_')}
	generator.num_rows, generator.num_cols = 10, len(generator.sub_terrains)
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	ranges = env_cfg.commands.base_velocity.ranges
	ranges.lin_vel_x = (COMMAND_VX, COMMAND_VX)
	ranges.lin_vel_y = (0.0, 0.0)
	ranges.heading = (0.0, 0.0)
	reset = env_cfg.events.reset_base
	reset.params['edge_fraction'] = 0.0
	reset.params['pose_range'].update(
		{'x': (-0.05, 0.05), 'y': (-0.05, 0.05), 'yaw': (-0.2, 0.2)})
	env_cfg.events.push_robot = None
	# play_mode가 지형을 무작위로 바꾼다 — 그대로면 행·열과 난이도·코스가 무관하다.
	# 행도 고정한다 (교육과정이 켜져 있으면 첫 리셋에 맨 윗줄이 다른 줄로 옮겨진다)
	generator.curriculum = True
	env_cfg.curriculum.terrain_levels = None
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
		robot = u.scene['robot']
		terrain = u.scene.terrain
		contact = u.scene.sensors['contact_forces']
		body_ids = [robot.body_names.index(n) for n in contact.body_names]
		levels = terrain.terrain_levels
		types = terrain.terrain_types
		kinds = list(generator.sub_terrains.items())
		columns = [kinds[i] for i in column_sub_terrains(generator)]
		layouts = [course_layout(c) for _, c in columns]
		n = u.num_envs
		fell = torch.zeros(n, dtype=torch.bool, device=u.device)
		off = torch.zeros(n, dtype=torch.bool, device=u.device)
		far = torch.zeros(n, device=u.device)
		top = torch.zeros(n, device=u.device)
		z0 = robot.data.root_pos_w.torch[:, 2].clone()
		sums = {k: torch.zeros(n, device=u.device)
			for k in ('rate2', 'vz2', 'slip', 'lift', 'lift_count', 'count')}
		is_flat = torch.zeros(n, dtype=torch.bool, device=u.device)
		for _ in range(int(args_cli.seconds / u.step_dt)):
			with torch.no_grad():
				action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell |= (dones > 0) & ~(timed_out > 0) & ~off
			pos = robot.data.root_pos_w.torch[:, :2] \
				- u.scene.env_origins[:, :2]
			off |= (pos[:, 1].abs() > TRACK_HALF) & ~fell
			live = ~fell & ~off
			far[live] = torch.maximum(far, pos[:, 0])[live]
			rise = robot.data.root_pos_w.torch[:, 2] - z0
			top[live] = torch.maximum(top, rise)[live]
			is_flat[:] = False
			for col, layout in enumerate(layouts):
				for name, start, stop in layout:
					if name == 'flat':
						is_flat |= (types == col) & (pos[:, 0] >= start) \
							& (pos[:, 0] < stop)
			use = live & is_flat
			rates = robot.data.root_ang_vel_b.torch[:, :2]
			sums['rate2'][use] += (rates ** 2).sum(dim=1)[use]
			sums['vz2'][use] += (robot.data.root_lin_vel_w.torch[:, 2] ** 2)[use]
			forces = contact.data.net_forces_w.torch.norm(dim=-1)
			down = forces > CONTACT_N
			speed = _foot_tip_speed(robot, body_ids)
			sums['slip'][use] += (speed * down.float()).sum(dim=1)[use] \
				/ down.float().sum(dim=1).clamp(min=1.0)[use]
			tip_z = _foot_tips(robot, body_ids)[..., 2]
			# 디딘 발이 없는 순간(전부 떴을 때)은 기준이 없어 발 높이 합에서 뺀다
			ground = torch.where(down, tip_z, torch.full_like(tip_z, 1e3)) \
				.min(dim=1).values
			lift = ((tip_z - ground[:, None]) * (~down).float()) \
				.max(dim=1).values
			has_ground = down.any(dim=1)
			sums['lift'][use & has_ground] += lift[use & has_ground]
			sums['lift_count'][use & has_ground] += 1.0
			sums['count'][use] += 1.0
		print(f'명령 {COMMAND_VX} m/s × {args_cli.seconds:.0f} s, 환경 {n}')
		print('코스 | 난이도 | 수 | 험지 % | 계단 % | 끝 % | 넘어짐 % | 이탈 % '
			'| 오른 높이 cm | 회전 °/s | 스캔당 ° | 위 속도 cm/s | 미끄러짐 cm/s | 발 높이 cm')
		for key in sorted({name for name, _ in columns}):
			for lv in range(generator.num_rows):
				col_ids = [i for i, (name, _) in enumerate(columns) if name == key]
				mask = (levels == lv) & torch.isin(
					types, torch.tensor(col_ids, device=u.device))
				if mask.sum() == 0:
					continue
				cfg = dict(kinds)[key]
				layout = course_layout(cfg)
				rough_end = next(s for name, _, s in layout if name == 'rough')
				stairs_end = next(s for name, _, s in layout if name == 'stairs')
				goal = layout[-1][2] - cfg.stop_margin - 0.1
				pct = lambda v: 100.0 * float(v[mask].float().mean())  # noqa: E731
				count = sums['count'][mask].sum().clamp(min=1.0)
				lift_count = sums['lift_count'][mask].sum().clamp(min=1.0)
				rate = math.degrees(math.sqrt(float(sums['rate2'][mask].sum() / count)))
				print(f'{key} | {lv} | {int(mask.sum())} | '
					f'{pct(far > rough_end):.0f} | {pct(far > stairs_end):.0f} | '
					f'{pct(far > goal):.0f} | {pct(fell):.0f} | {pct(off):.0f} | '
					f'{100 * float(top[mask].mean()):.0f} | '
					f'{rate:.1f} | {rate * SCAN_S:.2f} | '
					f'{100 * math.sqrt(float(sums["vz2"][mask].sum() / count)):.1f} | '
					f'{100 * float(sums["slip"][mask].sum() / count):.1f} | '
					f'{100 * float(sums["lift"][mask].sum() / lift_count):.1f}')
		env.close()


if __name__ == '__main__':
	main()
