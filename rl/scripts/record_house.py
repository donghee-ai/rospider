#!/usr/bin/env python3
"""집 안 걷기 영상 — 거실에서 출발해 문·복도를 지나 계단을 오르는 끝에서 끝 시험.

지형은 ``tools/make_house.py --usd``가 만든 집 메시 하나(Isaac Lab ``terrain_type='usd'``).
로봇은 웨이포인트를 차례로 보며 걷는다: 헤딩 명령은 다음 점 방향, 속도는 ``--cmd_vx``
(헤딩 오차가 크면 느리게). 카메라는 로봇을 따라간다(record_step.py와 같다).

    python scripts/record_house.py --task Rospider-Stairs16Real-v0 \\
        --checkpoint <model.pt> --house /home/dev/rl/runs/house/house.usd \\
        --enable_cameras physics=isaacsim_physx
"""
import argparse
import json
import math
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
OUT_DIR = ROOT / 'runs' / 'videos'
# 거실(출발 2.0, 3.5) → 문(x 5, y 2~3) → 복도 → 계단 앞 y 1.0 → +x로 계단(x 6.4~10) → 2층
# 문 바로 안쪽에서 꺾으면 문틀(y 2.0)에 몸이 끼었다(3판, (5.16, 2.11)에서 70 s 정지) → 문을 0.5 m 지나 꺾는다
WAYPOINTS = [(3.5, 3.0), (4.3, 2.5), (5.6, 2.5), (6.0, 2.3), (5.9, 1.0),
	(11.0, 1.0)]


def as_torch(value: object) -> object:
	"""warp 배열이면 .torch, 이미 텐서면 그대로."""
	return value.torch if hasattr(value, 'torch') else value


def main() -> None:
	"""정책을 돌리며 영상을 쓴다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Stairs16Real-v0')
	parser.add_argument('--checkpoint', required=True)
	parser.add_argument('--house', required=True, help='집 USD (메시 하나)')
	parser.add_argument('--seconds', type=float, default=90.0)
	parser.add_argument('--cmd_vx', type=float, default=0.2)
	parser.add_argument('--reach', type=float, default=0.25, help='도달 반경 m')
	parser.add_argument('--settle', type=float, default=1.0)
	# 1280×720은 프레임을 메모리에 쌓아 65 s쯤(약 9 GB)에서 earlyoom이 죽였다 — 기본을 낮춘다
	parser.add_argument('--width', type=int, default=960)
	parser.add_argument('--height', type=int, default=540)
	parser.add_argument('--name', default='house')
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
	env_cfg.scene.num_envs = 1
	# 기본 20 s 에피소드가 끝나면 출발점으로 되돌아간다 — 집 한 바퀴는 90 s
	env_cfg.episode_length_s = args_cli.seconds + args_cli.settle + 10.0
	terrain = env_cfg.scene.terrain
	terrain.terrain_type = 'usd'
	terrain.usd_path = args_cli.house
	terrain.terrain_generator = None
	terrain.max_init_terrain_level = None
	env_cfg.curriculum = None
	# 높이 지도 광선은 센서 위 20 m에서 아래로 쏜다 — 집에서는 2층 바닥판(1.5 m)을 먼저 맞아 복도가
	# 통째로 1.4 m 단으로 보였다(4판: 문 지나자 멈춤). 광선 시작을 몸 위 0.5 m로 내린다(관측값은
	# 몸 높이 기준이라 그대로). 실물 깊이 카메라는 앞을 보므로 천장을 못 본다
	from isaaclab.utils import replace  # noqa: PLC0415
	for name in ('height_scanner', 'height_scanner_front'):
		scanner = getattr(env_cfg.scene, name, None)
		if scanner is not None:
			scanner.offset = replace(scanner.offset,
				pos=(scanner.offset.pos[0], scanner.offset.pos[1], 0.5))
	env_cfg.commands.base_velocity.rel_standing_envs = 0.0
	env_cfg.commands.base_velocity.heading_command = True
	env_cfg.commands.base_velocity.debug_vis = False
	env_cfg.events.push_robot = None
	env_cfg.events.reset_base.params['velocity_range'] = {
		k: (0.0, 0.0) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw')}
	env_cfg.events.reset_robot_joints.params['position_range'] = (1.0, 1.0)
	env_cfg.events.reset_base.params.pop('edge_fraction', None)
	# 월드 z 끝냄은 지형 생성 기준이라 집에서는 끈다 (2층은 +1.5 m)
	for name in ('base_z', 'world_z', 'z_out'):
		if hasattr(env_cfg.terminations, name):
			setattr(env_cfg.terminations, name, None)
	# 따라가는 카메라는 로봇 요 기준 뒤·왼쪽·위 — 월드 고정 오프셋(-0.6, -1.6)은 복도에서 벽 뒤로
	# 들어가 화면이 회색이 됐다(영상20, 22 s~). 요는 지수 평균으로 부드럽게
	# 위 0.8 m면 계단 중간부터 카메라가 2층 바닥판(1.4~1.5 m) 안·위로 들어가 검거나 흰 화면이
	# 됐다(12:27 판 45·65 s) → 위 0.5 m, 뒤 1.0 m
	eye, target = (-1.0, 0.45, 0.5), (0.4, 0.0, 0.0)
	env_cfg.scene.video_cam = CameraCfg(
		prim_path='{ENV_REGEX_NS}/video_cam',
		update_period=0.0, height=args_cli.height, width=args_cli.width,
		data_types=['rgb'],
		spawn=sim_utils.PinholeCameraCfg(
			focal_length=18.0, horizontal_aperture=20.955,
			clipping_range=(0.05, 50.0)),
	)
	steps = int(args_cli.seconds / env_cfg.sim.dt / env_cfg.decimation)
	settle = int(args_cli.settle / env_cfg.sim.dt / env_cfg.decimation)
	OUT_DIR.mkdir(parents=True, exist_ok=True)
	env_cfg.video_recorders = [VideoRecorderCfg(
		source='sensor:video_cam', output_dir=str(OUT_DIR),
		output_filename_prefix=args_cli.name,
		video_length=steps + settle, video_interval=0, fps=50)]
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		# 집 치수는 같은 이름의 .json에서(make_house.py --json) — pxr로 USD를 따로 열면
		# Kit 쪽 레이어와 엉켜 지형 메시 prim이 무효가 됐다 (2026-10-26)
		house = json.loads(pathlib.Path(args_cli.house).with_suffix('.json')
			.read_text(encoding='utf-8'))['house']
		sx, sy, _ = house['start']
		env_cfg.events.reset_base.params['pose_range'] = {
			'x': (sx, sx), 'y': (sy, sy), 'yaw': (0.0, 0.0)}
		env = gym.make(args_cli.task, cfg=env_cfg)
		u = env.unwrapped
		camera = u.scene.sensors['video_cam']
		eye_t = torch.tensor(eye, device=u.device)
		target_t = torch.tensor(target, device=u.device)
		robot = u.scene['robot']

		cam_yaw = [0.0]

		def follow() -> None:
			base = as_torch(robot.data.root_pos_w)[:, :3]
			y = float(as_torch(robot.data.heading_w)[0])
			d = (y - cam_yaw[0] + math.pi) % (2 * math.pi) - math.pi
			cam_yaw[0] += 0.08 * d
			c, s_ = math.cos(cam_yaw[0]), math.sin(cam_yaw[0])
			rot = torch.tensor([[c, -s_, 0.0], [s_, c, 0.0], [0.0, 0.0, 1.0]],
				device=u.device)
			camera.set_world_poses_from_view(
				base + rot @ eye_t, base + rot @ target_t)
		wrapped = RslRlVecEnvWrapper(env)
		agent_cfg.device = str(u.device)
		runner = create_rsl_rl_runner(wrapped, agent_cfg)
		runner.load(args_cli.checkpoint)
		policy = runner.get_inference_policy(device=u.device)
		obs, _ = wrapped.reset()
		cmd = u.command_manager.get_command('base_velocity')
		heading = u.command_manager.get_term('base_velocity')
		follow()
		origin = as_torch(u.scene.env_origins)[0, :2]
		z0 = float(as_torch(robot.data.root_pos_w)[0, 2])
		fell = False
		wp_i = 0
		reached = []
		for i in range(settle + steps):
			pos = as_torch(robot.data.root_pos_w)[0]
			xy = pos[:2] - origin
			if wp_i < len(WAYPOINTS):
				tx, ty = WAYPOINTS[wp_i]
				dx, dy = tx - float(xy[0]), ty - float(xy[1])
				if math.hypot(dx, dy) < args_cli.reach:
					reached.append(round(i * u.step_dt, 1))
					wp_i += 1
				yaw_t = math.atan2(dy, dx)
			else:
				yaw_t = 0.0
			# 쿼터니언 순서를 직접 풀지 않는다 — 이 빌드의 root_quat_w는 (x, y, z, w)라
			# (w, x, y, z)로 풀면 요가 180° 틀렸다 (집 영상 2판, 헤딩 오차 160°)
			yaw = float(as_torch(robot.data.heading_w)[0])
			err = abs((yaw_t - yaw + math.pi) % (2 * math.pi) - math.pi)
			# 속도는 헤딩 오차에 비례해 줄인다(문턱식은 28° 근처에서 0.2↔0.05로
			# 흔들려 계단에서 정체했다, 150 s 판). 계단에서 헤딩을 +x로 고정하면 옆으로 흘러
			# 계단 밖으로 떨어졌다(12:22 판) — 멀리 있는 점을 계속 보게 둔다
			gain = max(0.3, 1.0 - err / 1.2)
			vx = 0.0 if i < settle or wp_i >= len(WAYPOINTS) \
				else args_cli.cmd_vx * gain
			cmd[0, 0], cmd[0, 1] = vx, 0.0
			as_torch(heading.heading_target)[:] = yaw_t
			with torch.no_grad():
				action = policy(obs).detach()
			obs, _, dones, extras = wrapped.step(action)
			follow()
			timed_out = extras.get('time_outs', torch.zeros_like(dones))
			fell = fell or bool(((dones > 0) & ~(timed_out > 0)).any())
			if (i + 1) % 250 == 0:
				print(f'[진단] {(i + 1) * u.step_dt:5.1f} s 자리 '
					f'({float(xy[0]):.2f}, {float(xy[1]):.2f}) 높이 '
					f'{float(pos[2]) - z0:+.3f} 점 {wp_i}/{len(WAYPOINTS)} '
					f'헤딩 오차 {math.degrees(err):4.0f}°')
		pos = as_torch(robot.data.root_pos_w)[0]
		print(f'끝: 자리 ({float(pos[0] - origin[0]):.2f}, '
			f'{float(pos[1] - origin[1]):.2f}) 높이 {float(pos[2]) - z0:+.3f} m, '
			f'점 {wp_i}/{len(WAYPOINTS)} 도달 시각 {reached} s, '
			f'넘어짐 {fell} → 영상 {OUT_DIR}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
