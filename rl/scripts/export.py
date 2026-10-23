#!/usr/bin/env python3
"""학습된 정책을 ONNX로 — 배포 노드(ws_official/src/rospider_policy)가 읽는다.

    python scripts/export.py --task Rospider-Rough-v0 \\
        --checkpoint <model_1500.pt> --export_save_path runs/export/rough

Isaac Lab 3.0의 rsl_rl 내보내기(``export_rsl_rl``)를 그대로 쓴다: policy.onnx(+ 관측
정규화가 모델 안에 든다). 관측 순서는 env_cfg.RospiderObservationsCfg.PolicyCfg 순서다.
"""
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def write_meta(save_path: str) -> None:
	"""배포 노드가 읽는 policy_meta.json — 관절 순서·선 자세·배율·사전 보행 상수."""
	import json

	from rospider_rl import gait_params as gp
	from rospider_rl.robot import OFFICIAL_STANCE, joint_names

	order = joint_names()
	meta = {
		'joint_order': order,
		'default_joint_pos': [OFFICIAL_STANCE[n] for n in order],
		'action_scale': gp.ACTION_SCALE,
		'prior_weight': 1.0,
		'observation': ['base_ang_vel', 'projected_gravity',
			'velocity_commands', 'joint_pos_rel', 'joint_vel_rel', 'actions',
			'gait_phase'],
		'gait': {
			'tripod_phase': gp.TRIPOD_PHASE, 'left': gp.LEFT,
			'freq_hz': gp.FREQ_HZ, 'lift_femur': gp.LIFT_FEMUR,
			'lift_tibia': gp.LIFT_TIBIA, 'swing_max': gp.SWING_MAX,
			'swing_per_mps': gp.SWING_PER_MPS,
			'turn_half_width': gp.TURN_HALF_WIDTH,
			'move_threshold': gp.MOVE_THRESHOLD,
			'lift_sign': gp.LIFT_SIGN, 'swing_sign': gp.SWING_SIGN,
		},
	}
	pathlib.Path(save_path).mkdir(parents=True, exist_ok=True)
	pathlib.Path(save_path, 'policy_meta.json').write_text(
		json.dumps(meta, indent=1, ensure_ascii=False), encoding='utf-8')


def main() -> int:
	"""태스크를 등록하고 Isaac Lab 내보내기를 부른 뒤 메타를 옆에 쓴다."""
	import rospider_rl
	from isaaclab_rl.entrypoints.backends import export_rsl_rl

	rospider_rl.register()
	argv = sys.argv[1:]
	code = export_rsl_rl.run(argv)
	if '--export_save_path' in argv:
		write_meta(argv[argv.index('--export_save_path') + 1])
	return code


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	raise SystemExit(main())
