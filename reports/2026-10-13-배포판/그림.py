#!/usr/bin/env python3
"""공유판 발표 그림: 그림1 구조(공식 스택 기준), 그림2 결과(공식 대 보완),
그림3 지도, 그림4 걷는 동안 IMU 기울기.

    python3 reports/2026-10-13-배포판/그림.py
"""
import pathlib
import re
from typing import Any

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402 — 백엔드를 먼저 고른다
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402
from PIL import Image  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = pathlib.Path(__file__).resolve().parent
font_manager.fontManager.addfont(
	'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
plt.rcParams['axes.unicode_minus'] = False
BG = '#fafaf8'
C = {'official': '#1f77d4', 'overlay': '#e8632a'}
LABEL = {'official': '기존 그대로', 'overlay': '기존 + 우리 보완'}
NOTE = '#444'


def box(
	ax: Any, x: float, y: float, w: float, h: float, text: str, fc: str,
	ec: str, fs: int = 13, weight: str = 'normal'
) -> None:
	"""둥근 상자 + 가운데 글."""
	ax.add_patch(FancyBboxPatch(
		(x, y), w, h, boxstyle='round,pad=0.02,rounding_size=0.15', fc=fc,
		ec=ec, lw=1.6
	))
	ax.text(
		x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs,
		weight=weight, linespacing=1.5
	)


def arrow(ax: Any, x0: float, y0: float, x1: float, y1: float) -> None:
	"""(x0, y0) → (x1, y1) 화살표."""
	ax.annotate(
		'', xy=(x1, y1), xytext=(x0, y0),
		arrowprops=dict(arrowstyle='-|>', lw=1.6, color='#555')
	)


def figure1() -> None:
	"""구조: Gazebo → 가상 하드웨어 → 공식 노드 → 덧씌우기 → 지도·길찾기."""
	fig, ax = plt.subplots(figsize=(18, 7.4), facecolor=BG)
	ax.set_xlim(0, 18)
	ax.set_ylim(0, 7.4)
	ax.axis('off')
	ax.set_facecolor(BG)
	box(ax, 0.3, 1.2, 3.2, 4.8,
		'가상 세계\nGazebo Fortress\n\n집·방·험지 월드\n시뮬 URDF(공식 URDF\n'
		'+ 센서·제어기)\n/sim/* 토픽', '#f1efe9', '#999', 12)
	box(ax, 4.2, 4.3, 3.6, 1.7, '시뮬 보드 (sim_board)\n서보 24개 · IMU',
		'#fde8dc', '#e8632a', 12)
	box(ax, 4.2, 2.55, 3.6, 1.5, 'LD19 라이다 대역', '#fde8dc', '#e8632a', 12)
	box(ax, 4.2, 0.8, 3.6, 1.5, 'Aurora 카메라 대역', '#fde8dc', '#e8632a', 12)
	ax.text(6.0, 6.5, '가상 하드웨어 3개\n(실물 드라이버와 같은 토픽·형식·시계)',
		ha='center', fontsize=12, color='#b3461a')
	box(ax, 8.6, 0.8, 4.6, 5.2,
		'기존 ROS 2 노드 25개\n(Hiwonder, 한 줄도 안 고침)\n\n보드 노드 · 서보 제어 · 보행\n'
		' imu_calib → madgwick /imu\n laser_filters /scan → rf2o\n'
		' EKF /odom · TF\n slam_toolbox · Nav2(DWB)\n 키보드 조종 · 앱',
		'#e4eefc', '#1f77d4', 12)
	box(ax, 14.0, 3.5, 3.7, 2.5,
		'우리 덧씌우기\n(launch 인자로 켜고 끔)\n다리 오도메트리\nCartographer\n'
		'다리 로봇 Nav2 설정', '#fde8dc', '#e8632a', 12)
	box(ax, 14.0, 0.8, 3.7, 2.2, '결과\n지도 · 길찾기 · RViz', '#e6f5ee',
		'#1aa876', 13)
	for y in (5.1, 3.3, 1.55):
		arrow(ax, 3.5, y, 4.2, y)
		arrow(ax, 7.8, y, 8.6, y)
	arrow(ax, 13.2, 4.7, 14.0, 4.7)
	arrow(ax, 13.2, 1.9, 14.0, 1.9)
	arrow(ax, 15.85, 3.5, 15.85, 3.0)
	ax.text(0.3, 0.35,
		'실물이 오면 주황 세 상자(가상 하드웨어)만 진짜 드라이버로 바꾼다. '
		'파란 상자는 그대로.', fontsize=12, color=NOTE)
	fig.savefig(OUT / '그림1_구조.png', dpi=100, bbox_inches='tight',
		facecolor=BG)


def load_rows() -> list[dict[str, str]]:
	"""results.tsv의 유효 판(0분 행 제외)."""
	rows = []
	path = ROOT / 'ws_official/compare/results.tsv'
	for line in path.read_text().splitlines():
		f = line.split('\t')
		if len(f) >= 7 and not f[6].startswith('0분'):
			rows.append(dict(
				kind=f[1], stack=f[2], world=f[3], tag=f[4], result=f[5]))
	return rows


def slam_scores(rows: list[dict[str, str]], stack: str) -> list[tuple]:
	"""집 월드 r1~r3의 (정밀도, 재현율)."""
	out = []
	for r in rows:
		if (r['kind'], r['stack'], r['world']) != ('slam', stack, 'tb3_house'):
			continue
		if r['tag'] not in ('r1', 'r2', 'r3'):
			continue
		m = re.search(r'정밀도 ([\d.]+)%, 재현율 ([\d.]+)%', r['result'])
		if m:
			out.append((float(m[1]), float(m[2])))
	return out


def nav_scores(rows: list[dict[str, str]], stack: str) -> list[tuple]:
	"""길찾기 판마다 (50 cm 안 도착 수, 10 cm 안 도착 수)."""
	out = []
	for r in rows:
		if r['kind'] != 'nav' or r['stack'] != stack:
			continue
		errs = [float(x) for x in re.findall(
			r'([\d.]+) ', r['result'].split('오차')[1])]
		out.append((sum(e < 50 for e in errs), sum(e < 10 for e in errs)))
	return out


def figure2() -> None:
	"""공식 대 보완: 지도 3판, 길찾기."""
	rows = load_rows()
	slam = {s: slam_scores(rows, s) for s in C}
	nav = {s: nav_scores(rows, s) for s in C}
	fig, axes = plt.subplots(1, 2, figsize=(16, 6.4), facecolor=BG,
		gridspec_kw=dict(wspace=0.3))
	for ax in axes:
		ax.set_facecolor(BG)
		for sp in ('top', 'right'):
			ax.spines[sp].set_visible(False)
		ax.grid(axis='y', color='#ddd')
		ax.set_axisbelow(True)
		ax.tick_params(labelsize=14)
	ax = axes[0]
	x = np.arange(2)
	w = 0.34
	for i, s in enumerate(C):
		p = [v[0] for v in slam[s]]
		rc = [v[1] for v in slam[s]]
		bars = ax.bar(x + (i - 0.5) * w, [np.mean(p), np.mean(rc)], w,
			color=C[s], label=f'{LABEL[s]} ({len(p)}판)')
		for b, vals in zip(bars, (p, rc)):
			cx = b.get_x() + b.get_width() / 2
			ax.vlines(cx, min(vals), max(vals), color='#222', lw=1.4)
			ax.text(cx, max(vals) + 2, f'{b.get_height():.0f}', ha='center',
				fontsize=14)
	ax.set_xticks(x)
	ax.set_xticklabels(['정밀도', '재현율'])
	ax.set_ylim(0, 80)
	ax.set_ylabel('맞은 비율 (%)', fontsize=13)
	ax.legend(frameon=False, fontsize=12, loc='upper left')
	ax.set_title('① 집 지도 그리기 (TB3 House, 3판 평균 · 선은 판 범위)',
		loc='left', fontsize=16, pad=12)
	ax = axes[1]
	for i, s in enumerate(C):
		v = [np.mean([n[0] for n in nav[s]]), np.mean([n[1] for n in nav[s]])]
		bars = ax.bar(x + (i - 0.5) * w, v, w, color=C[s],
			label=f'{LABEL[s]} ({len(nav[s])}판)')
		for b in bars:
			text = f'{b.get_height():.1f}'.rstrip('0').rstrip('.')
			ax.text(b.get_x() + b.get_width() / 2, b.get_height() + 0.08,
				text, ha='center', fontsize=14)
	ax.set_xticks(x)
	ax.set_xticklabels(['50 cm 안 도착', '10 cm 안 도착'])
	ax.set_ylim(0, 6)
	ax.set_ylabel('목표 수 (5곳 중, 판 평균)', fontsize=13)
	ax.legend(frameon=False, fontsize=12, loc='upper right')
	ax.set_title('② 지도 보고 목표 5곳 찾아가기', loc='left', fontsize=16,
		pad=12)
	fig.text(0.01, -0.03,
		'모두 가상 로봇(Gazebo) 결과. 실물은 미확인. 같은 집·같은 길·같은 채점. '
		'판 = 처음부터 끝까지 한 번 돌린 것.', fontsize=12, color=NOTE)
	fig.savefig(OUT / '그림2_결과.png', dpi=100, bbox_inches='tight',
		facecolor=BG)


def figure3() -> None:
	"""지도 둘 나란히."""
	maps = [
		('ws_official/compare/slam_official_tb3_house_r3.pgm',
			'기존 그대로 — 17%', '방이 겹치고 지도가 돌아감 (3판 모두)'),
		('ws_official/compare/slam_overlay_tb3_house_r3.pgm',
			'기존 + 우리 보완 — 61%', '방 모양은 맞음, 벽이 두 겹으로 그려져 깎임'),
	]
	fig, axes = plt.subplots(1, 2, figsize=(16, 7.6), facecolor=BG)
	for ax, (path, title, note) in zip(axes, maps):
		im = np.array(Image.open(ROOT / path))
		ys, xs = np.where(im != 205)
		pad = 8
		im = im[max(ys.min() - pad, 0):ys.max() + pad,
			max(xs.min() - pad, 0):xs.max() + pad]
		ax.imshow(im, cmap='gray', vmin=0, vmax=255)
		ax.set_title(title, fontsize=18, pad=12)
		ax.set_xticks([])
		ax.set_yticks([])
		for sp in ax.spines.values():
			sp.set_visible(False)
		ax.text(0.5, -0.06, note, transform=ax.transAxes, ha='center',
			fontsize=14, color=NOTE)
	fig.text(0.01, 0.01,
		'같은 집(TB3 House)을 같은 길로 한 바퀴(약 60 m). '
		'흰색 = 빈 곳, 검정 = 벽, 회색 = 모름.', fontsize=12, color=NOTE)
	fig.savefig(OUT / '그림3_지도.png', dpi=100, bbox_inches='tight',
		facecolor=BG)


def figure4() -> None:
	"""걷는 동안 IMU 자세(롤·피치)와 자이로 — 기록(bag)에서."""
	csv = OUT / 'imu_walk.csv'
	if not csv.exists():
		print('imu_walk.csv 없음 — 컨테이너에서 먼저 뽑는다')
		return
	d = np.genfromtxt(csv, delimiter=',', skip_header=1)
	t = d[:, 0] - d[0, 0]
	fig, axes = plt.subplots(2, 1, figsize=(16, 7), facecolor=BG,
		sharex=True)
	for ax in axes:
		ax.set_facecolor(BG)
		ax.grid(color='#ddd')
		ax.tick_params(labelsize=13)
		for sp in ('top', 'right'):
			ax.spines[sp].set_visible(False)
	axes[0].plot(t, d[:, 1], color='#1f77d4', lw=1.2, label='롤')
	axes[0].plot(t, d[:, 2], color='#e8632a', lw=1.2, label='피치')
	axes[0].axhline(0, color='#999', lw=0.8)
	axes[0].set_ylabel('몸 기울기 (°)', fontsize=13)
	axes[0].legend(frameon=False, fontsize=12, loc='upper right')
	axes[0].set_title(
		'걷는 동안 IMU가 잰 몸 자세 (기존 madgwick /imu, imu_link 장착 −90°를 '
		'되돌려 몸 기준으로)', loc='left', fontsize=16, pad=10)
	axes[1].plot(t, np.degrees(d[:, 3]), color='#1aa876', lw=1.0)
	axes[1].axhline(0, color='#999', lw=0.8)
	axes[1].set_ylabel('요 각속도 (°/s)', fontsize=13)
	axes[1].set_xlabel('시간 (s)', fontsize=13)
	axes[1].set_title('자이로 z (회전 속도) — 제자리 회전·걷기 구간이 보인다',
		loc='left', fontsize=15, pad=10)
	fig.savefig(OUT / '그림4_IMU.png', dpi=100, bbox_inches='tight',
		facecolor=BG)


if __name__ == '__main__':
	figure1()
	figure2()
	figure3()
	figure4()
	print('saved')
