#!/usr/bin/env python3
"""data/*.npz 를 읽어 LiDAR만 vs LiDAR+IMU 판단을 비교한다.

조건마다 그림 한 장(results/<조건>.png)과 전체 표(results/results.md).
    python3 report.py               # 센서 상자판 (sim.py)
    python3 report.py data_robot    # 로봇판 (robot_sim.py) → results_robot/
"""
import math
import pathlib
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from fusion import (  # noqa: E402
	FLOOR_Z, FRONT_DEG, SENSOR_HEIGHT, decide, fuse, imu_to_lidar, lidar_only,
	scan_to_points
)

HERE = pathlib.Path(__file__).resolve().parent
DATA = HERE / (sys.argv[1] if len(sys.argv) > 1 else 'data')
OUT = HERE / DATA.name.replace('data', 'results')
# 한글 글꼴. 다른 PC에서는 경로를 바꾸거나 이 두 줄을 지운다
matplotlib.font_manager.fontManager.addfont(
	'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
)
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
plt.rcParams['axes.unicode_minus'] = False


def fmt(dist):
	return '없음' if math.isinf(dist) else f'{dist:.2f} m'


def draw_front(ax):
	"""정면 ±FRONT_DEG 판단 영역을 옅게 칠한다."""
	t = np.radians(np.linspace(-FRONT_DEG, FRONT_DEG, 30))
	ax.fill(
		np.r_[0, 3 * np.cos(t)], np.r_[0, 3 * np.sin(t)], color='y', alpha=0.15
	)


def figure(name, d, alone, fused):
	fig, axes = plt.subplots(2, 2, figsize=(12, 10))
	ax = axes[0, 0]
	ax.imshow(plt.imread(DATA / f'{name}.png'))
	ax.set_title(f'Isaac Sim 장면 — pitch {int(d["pitch_cmd"])}°')
	ax.axis('off')

	ok = np.isfinite(d['ranges'])
	raw = scan_to_points(d['ranges'][ok], d['azimuth'][ok])
	ax = axes[0, 1]
	draw_front(ax)
	ax.scatter(raw[:, 0], raw[:, 1], s=4, c='tab:red')
	ax.set_title(
		f'① LiDAR만: {alone["decision"]} (가장 가까운 점 {fmt(alone["dist"])})'
	)

	p, floor = fused['points'], fused['is_floor']
	ax = axes[1, 0]
	draw_front(ax)
	ax.scatter(p[floor, 0], p[floor, 1], s=4, c='tab:gray', label='바닥')
	ax.scatter(p[~floor, 0], p[~floor, 1], s=4, c='tab:red', label='장애물')
	ax.set_title(
		f'② LiDAR+IMU: {fused["decision"]} (장애물 {fmt(fused["dist"])}, '
		f'바닥이 {fmt(fused["see"])}부터 보임)'
	)
	ax.legend(loc='lower left')
	for ax in (axes[0, 1], axes[1, 0]):
		ax.plot(0, 0, 'b^', ms=10)
		ax.set_xlim(-2, 2)
		ax.set_ylim(-2, 2)
		ax.set_aspect('equal')
		ax.set_xlabel('x 앞 (m)')
		ax.set_ylabel('y 왼쪽 (m)')
		ax.grid(alpha=0.3)

	ax = axes[1, 1]  # 옆에서 본 높이: 바닥 점이 z≈0에 깔리는지
	# 위 그림과 같은 범위만 (옆벽 y=±3 m 점은 뺀다)
	near = np.abs(p[:, 1]) < 2
	p, floor = p[near], floor[near]
	ax.axhline(FLOOR_Z, color='k', ls='--', lw=1, label=f'바닥 기준 {FLOOR_Z} m')
	ax.scatter(p[floor, 0], p[floor, 2], s=4, c='tab:gray', label='바닥')
	ax.scatter(p[~floor, 0], p[~floor, 2], s=4, c='tab:red', label='장애물')
	ax.set_xlim(-2, 2)
	ax.set_ylim(-0.03, 0.45)
	ax.set_xlabel('x 앞 (m)')
	ax.set_ylabel('z 높이 (m)')
	ax.set_title(
		f'③ IMU로 보정한 점의 높이 (IMU pitch '
		f'{math.degrees(fused["pitch"]):.1f}°)'
	)
	ax.legend(loc='upper right')
	ax.grid(alpha=0.3)

	fig.tight_layout()
	fig.savefig(OUT / f'{name}.png', dpi=100)
	plt.close(fig)


def main():
	OUT.mkdir(exist_ok=True)
	rows = [
		'| 조건 | pitch 설정 / IMU | 장애물 실제 | 정답 | LiDAR만 | '
		'LiDAR+IMU | 바닥 보이는 거리 | 측정 시각 IMU / LiDAR |',
		'| --- | --- | --- | --- | --- | --- | --- | --- |',
	]
	for path in sorted(DATA.glob('*.npz')):
		d = np.load(path)
		alone = lidar_only(d['ranges'], d['azimuth'])
		quat, height = d['quat'], SENSOR_HEIGHT
		if 'mount_yaw' in d.files:  # 로봇판: IMU가 돌아 달림, 높이는 시뮬 값
			quat = imu_to_lidar(quat, float(d['mount_yaw']))
			height = float(d['height'])
		fused = fuse(d['ranges'], d['azimuth'], quat, height)
		truth = decide(math.inf if np.isnan(d['box_x']) else float(d['box_x']))
		mark = lambda r: '✓' if r['decision'] == truth else '✗'  # noqa: E731
		figure(path.stem, d, alone, fused)
		rows.append(
			f'| {path.stem} | {int(d["pitch_cmd"])}° / '
			f'{math.degrees(fused["pitch"]):.1f}° | '
			f'{fmt(math.inf if np.isnan(d["box_x"]) else d["box_x"])} | '
			f'{truth} | '
			f'{alone["decision"]} {fmt(alone["dist"])} {mark(alone)} | '
			f'{fused["decision"]} {fmt(fused["dist"])} {mark(fused)} | '
			f'{fmt(fused["see"])} | '
			f'{float(d["imu_time"]):.3f} / {float(d["lidar_time"]):.3f} s |'
		)
	table = '\n'.join(rows) + '\n'
	(OUT / 'results.md').write_text(table, encoding='utf-8')
	print(table)


if __name__ == '__main__':
	main()
