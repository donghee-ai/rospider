#!/usr/bin/env python3
"""재생 — 학습된 정책을 돌려 본다 (영상은 --video).

    python scripts/play.py --task Rospider-Rough-v0 --num_envs 32 --video
    python scripts/play.py --task Rospider-Rough-v0 --checkpoint <model_1500.pt>

인자는 Isaac Lab play와 같다. rl/runs에서 돌린다.
"""
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main() -> None:
	"""인자에 콜백을 더해 Isaac Lab play를 부른다."""
	from isaaclab.cli import play

	argv = sys.argv[1:]
	if '--external_callback' not in argv:
		argv += ['--external_callback', 'rospider_rl.register']
	if '--rl_library' not in argv:
		argv += ['--rl_library', 'rsl_rl']
	play(argv)


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
