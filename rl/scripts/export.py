#!/usr/bin/env python3
"""학습된 정책을 ONNX로 — 배포 노드(ws_official/src/rospider_policy)가 읽는다.

    python scripts/export.py --task Rospider-Rough-v0 \\
        --checkpoint <model_1500.pt> --out runs/export/rough \\
        physics=isaacsim_physx

Isaac Lab 3.0의 통합 내보내기(leapp)는 검증 단계에서 실패하고, Isaac Lab의
``export_policy_as_onnx``는 rsl_rl 4 모양(``policy.actor``)을 기대한다(실험-0028) →
rsl_rl 5의 ``MLPModel.as_onnx()``(정규화 + MLP + 결정적 출력)를 torch.onnx로 직접
쓴다. 결과 폴더에 ``policy.onnx``와 배포 노드용
``policy_meta.json``(관절 순서·선 자세·행동 배율·사전 보행 상수)을 쓰고, 무작위 관측으로
torch와 ONNX 출력이 같은지 확인한다. 관측 순서는 env_cfg의 ``PolicyCfg``.
"""
import argparse
import json
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def write_meta(save_path: str, legs: object) -> None:
	"""배포 노드가 읽는 policy_meta.json. ``legs``는 태스크의 ResidualGaitActionCfg
	(행동 폭·발 들기는 태스크마다 다를 수 있다 — Step-Narrow)."""
	from rospider_rl import gait_params as gp
	from rospider_rl.robot import LEG_SERVO, OFFICIAL_STANCE, joint_names

	order = joint_names()
	meta = {
		'joint_order': order,
		'default_joint_pos': [OFFICIAL_STANCE[n] for n in order],
		'action_scale': legs.scale,
		'joint_vel_limit': LEG_SERVO.velocity,
		'prior_weight': legs.prior_weight,
		'observation': ['base_ang_vel', 'projected_gravity',
			'velocity_commands', 'joint_pos_rel', 'joint_vel_rel', 'actions',
			'gait_phase'],
		'gait': {
			'tripod_phase': gp.TRIPOD_PHASE, 'left': gp.LEFT,
			'freq_hz': gp.FREQ_HZ, 'lift_femur': legs.lift_femur,
			'lift_tibia': legs.lift_tibia, 'swing_max': gp.SWING_MAX,
			'swing_per_mps': gp.SWING_PER_MPS,
			'turn_half_width': gp.TURN_HALF_WIDTH,
			'move_threshold': gp.MOVE_THRESHOLD,
			'lift_sign': gp.LIFT_SIGN, 'swing_sign': gp.SWING_SIGN,
		},
	}
	pathlib.Path(save_path, 'policy_meta.json').write_text(
		json.dumps(meta, indent=1, ensure_ascii=False), encoding='utf-8')


def main() -> None:
	"""환경을 하나 만들어 정책을 싣고 ONNX로 쓴 뒤 검증한다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('--task', default='Rospider-Rough-v0')
	parser.add_argument('--checkpoint', required=True)
	parser.add_argument('--out', required=True)
	parser.add_argument('--physics', default='isaacsim_physx')
	from isaaclab.app import add_launcher_args, launch_simulation

	add_launcher_args(parser)
	args_cli, _ = parser.parse_known_args()
	import gymnasium as gym
	import numpy as np
	import onnxruntime as ort
	import torch

	import rospider_rl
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
	env_cfg.scene.num_envs = 4
	env_cfg.play_mode()
	out = pathlib.Path(args_cli.out)
	out.mkdir(parents=True, exist_ok=True)
	with launch_simulation(env_cfg, args_cli) as physics_cfg:
		env_cfg.sim.physics = physics_cfg if physics_cfg is not None \
			else getattr(env_cfg.sim.physics, args_cli.physics)
		env = gym.make(args_cli.task, cfg=env_cfg)
		wrapped = RslRlVecEnvWrapper(env)
		agent_cfg.device = str(env.unwrapped.device)
		runner = create_rsl_rl_runner(wrapped, agent_cfg)
		runner.load(args_cli.checkpoint)
		policy = runner.get_inference_policy(device='cpu')
		module = policy.as_onnx(verbose=False).cpu().eval()
		torch.onnx.export(
			module, module.get_dummy_inputs(), str(out / 'policy.onnx'),
			export_params=True, opset_version=18,
			input_names=module.input_names,
			output_names=module.output_names,
			dynamo=False)
		write_meta(str(out), env_cfg.actions.legs)
		# 검증: 같은 관측에 torch와 ONNX 출력이 같은가
		obs, _ = wrapped.reset()
		sample = obs['policy'][:1].cpu()
		with torch.no_grad():
			ref = module(sample).numpy()
		session = ort.InferenceSession(
			str(out / 'policy.onnx'), providers=['CPUExecutionProvider'])
		name = session.get_inputs()[0].name
		got = session.run(None, {name: sample.numpy().astype(np.float32)})[0]
		err = float(np.abs(got - ref).max())
		print(f'ONNX 저장: {out / "policy.onnx"} 입력 {name} '
			f'{session.get_inputs()[0].shape} → 출력 {got.shape}, '
			f'torch와 최대 차 {err:.2e}')
		env.close()


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
