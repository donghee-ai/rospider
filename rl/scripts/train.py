#!/usr/bin/env python3
"""학습 — Isaac Lab 3.0 통합 CLI를 우리 태스크 등록 콜백과 함께 부른다.

    python scripts/train.py --task Rospider-Rough-v0 --num_envs 4096
    python scripts/train.py --task Rospider-Flat-v0 --max_iterations 300

나머지 인자는 Isaac Lab 그대로 (--physics newton_mjwarp, --video, --seed, --resume …).
결과는 ``logs/rsl_rl/<experiment_name>/<시각>_<run_name>/`` (rl/runs 아래에서 돌린다).
"""
import os
import pathlib
import sys

import warp as wp

wp.config.enable_backward = False  # Isaac Lab train.py와 같다 (커널 빌드 시간 절반)

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main() -> None:
	"""인자에 콜백을 더해 Isaac Lab train을 부른다."""
	from isaaclab.cli import train

	argv = sys.argv[1:]
	if '--external_callback' not in argv:
		argv += ['--external_callback', 'rospider_rl.register']
	if '--rl_library' not in argv:
		argv += ['--rl_library', 'rsl_rl']
	train(argv)


if __name__ == '__main__':
	(ROOT / 'runs').mkdir(exist_ok=True)
	os.chdir(ROOT / 'runs')
	main()
