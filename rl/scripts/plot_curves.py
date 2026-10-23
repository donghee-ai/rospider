#!/usr/bin/env python3
"""학습 곡선 그림 — TensorBoard 이벤트에서 보상·에피소드 길이·지형 단계를 뽑아 PNG로.

    python scripts/plot_curves.py --out <png> <run_dir> [<run_dir> …]
"""
import argparse
import pathlib

import matplotlib
from tensorboard.backend.event_processing import event_accumulator

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

TAGS = {
	'Train/mean_reward': 'mean reward',
	'Train/mean_episode_length': 'episode length (steps)',
	'Curriculum/terrain_levels': 'terrain level (mean)',
}


def load(run_dir: pathlib.Path) -> dict:
	"""이벤트 파일 하나 → tag별 (step, value) 목록."""
	files = sorted(run_dir.glob('events.out.tfevents.*'))
	acc = event_accumulator.EventAccumulator(
		str(files[-1]), size_guidance={'scalars': 0})
	acc.Reload()
	out = {}
	for tag in TAGS:
		if tag in acc.Tags()['scalars']:
			points = acc.Scalars(tag)
			out[tag] = ([p.step for p in points], [p.value for p in points])
	return out


def main() -> None:
	"""그림을 그린다."""
	parser = argparse.ArgumentParser()
	parser.add_argument('runs', nargs='+')
	parser.add_argument('--out', required=True)
	args = parser.parse_args()
	fig, axes = plt.subplots(1, len(TAGS), figsize=(13, 3.6))
	colors = plt.rcParams['axes.prop_cycle'].by_key()['color']
	for i, run in enumerate(args.runs):
		run_dir = pathlib.Path(run)
		data = load(run_dir)
		label = run_dir.name.split('_', 2)[-1]
		for ax, (tag, title) in zip(axes, TAGS.items()):
			if tag in data:  # 판마다 색을 고정 (그림마다 순서가 달라지지 않게)
				ax.plot(*data[tag], label=label, linewidth=1.2,
					color=colors[i % len(colors)])
			ax.set_title(title)
			ax.set_xlabel('iteration')
			ax.grid(alpha=0.3)
	axes[0].legend(fontsize=8)
	fig.tight_layout()
	fig.savefig(args.out, dpi=130)
	print('saved', args.out)


if __name__ == '__main__':
	main()
