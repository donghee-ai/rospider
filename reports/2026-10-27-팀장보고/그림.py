#!/usr/bin/env python3
"""팀장 보고 그림 — 단 높이별 성공률(r45·r47), 집 지도 두 장, 집 영상 스냅샷.

	python3 reports/2026-10-27-팀장보고/그림.py

숫자는 rl/runs/eval_step_step_r4*_heading_sa*.log(단 앞 시험)에서 읽고, 지도는
ws/src/rospider_navigation/maps/stairs_house{,_isaac}.pgm, 스냅샷은 영상20에서 뽑은 PNG를
그대로 둔다(사진1·2). 호스트 matplotlib 3.6, 한글 글꼴 Noto Sans CJK.
"""
import pathlib
import re

import matplotlib
import numpy as np
from matplotlib import font_manager

matplotlib.use('Agg')
font_manager.fontManager.addfont(
	'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
matplotlib.rcParams['font.family'] = 'Noto Sans CJK JP'
matplotlib.rcParams['axes.unicode_minus'] = False
import matplotlib.pyplot as plt  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
HERE = pathlib.Path(__file__).resolve().parent
RUNS = ROOT / 'rl' / 'runs'
MAPS = ROOT / 'ws' / 'src' / 'rospider_navigation' / 'maps'
ROW = re.compile(
	r'\s*([\d.]+) cm \|\s*(\d+) \|\s*(\d+) % \|\s*(\d+) % \|\s*(\d+) % \|'
	r'\s*(\d+) %')


def read_eval(run: str, start_ahead: str) -> list[tuple[float, ...]]:
	"""단 앞 시험 로그 → (높이 cm, n, 한 단 %, 두 단 %, 네 단 %, 넘어짐 %)."""
	path = RUNS / f'eval_step_step_{run}_heading_sa{start_ahead}.log'
	rows = []
	for line in path.read_text(encoding='utf-8', errors='ignore').splitlines():
		m = ROW.match(line)
		if m:
			rows.append(tuple(float(v) for v in m.groups()))
	return [r for r in rows if r[1] >= 15]  # 표본 15대 미만 행은 뺀다


def fig_success() -> None:
	"""그림1: 높이별 한 단·네 단 성공률과 넘어짐 — r45(15 cm 과정) vs r47(19 cm 과정)."""
	fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
	for ax, (run, sa, title) in zip(axes, (
			('r47', '0.3', '걸어오며 오르기 (도움닫기)'),
			('r47', '0.65', '단 앞에 서 있다 출발'))):
		rows = read_eval(run, sa)
		h = [r[0] for r in rows]
		ax.plot(h, [r[2] for r in rows], 'o-', color='#1f77b4', label='한 단 이상')
		ax.plot(h, [r[4] for r in rows], 's--', color='#2ca02c', label='네 단 연속')
		ax.plot(h, [r[5] for r in rows], 'x:', color='#d62728', label='넘어짐')
		ax.axhline(80, color='gray', lw=0.8, ls='--')
		ax.text(h[0], 81, '기준 80 %', color='gray', fontsize=9)
		ax.set_title(f'{title} — r47')
		ax.set_xlabel('단 높이 (cm)')
		ax.set_ylim(0, 105)
		ax.grid(alpha=0.3)
	axes[0].set_ylabel('성공률 (%)')
	axes[0].legend(loc='lower left')
	fig.suptitle('단 높이별 오르기 성공률 (Isaac Lab, 한 높이당 20~70대, 20초)')
	fig.tight_layout()
	fig.savefig(HERE / '그림1_성공률.png', dpi=150)


def crop_map(path: pathlib.Path) -> np.ndarray:
	"""pgm을 읽어 모름(205) 아닌 칸의 상자로 자른다."""
	raw = path.read_bytes()
	parts = raw.split(b'\n', 3)
	width, height = (int(v) for v in parts[1].split())
	img = np.frombuffer(parts[3][-width * height:], np.uint8)
	img = img.reshape(height, width)
	ys, xs = np.where(img != 205)
	pad = 10
	return img[max(ys.min() - pad, 0):ys.max() + pad,
		max(xs.min() - pad, 0):xs.max() + pad]


def fig_maps() -> None:
	"""그림2: 같은 집·같은 길을 Gazebo와 Isaac에서 딴 지도."""
	fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
	for ax, (name, title) in zip(axes, (
			('stairs_house.pgm', 'Gazebo (멈춰서 찍기) — 정밀도 82.8 %'),
			('stairs_house_isaac.pgm', 'Isaac Sim — 정밀도 84.2 %'))):
		ax.imshow(crop_map(MAPS / name), cmap='gray', vmin=0, vmax=255)
		ax.set_title(title)
		ax.axis('off')
	fig.suptitle('계단 있는 집(직접 만듦) 지도 — 거실·복도·방·계단실, 5 cm 격자')
	fig.tight_layout()
	fig.savefig(HERE / '그림2_지도.png', dpi=150)


if __name__ == '__main__':
	fig_success()
	fig_maps()
	print('그림1_성공률.png, 그림2_지도.png')
