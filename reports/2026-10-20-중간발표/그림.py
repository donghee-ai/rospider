#!/usr/bin/env python3
"""중간 발표 그림: 그림1 구조(세 층), 그림2 장면 결과 표(채점 숫자는
compare/results.tsv).

    python3 reports/2026-10-20-중간발표/그림.py
"""
import pathlib
from typing import Any

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402 — 백엔드를 먼저 고른다
from matplotlib import font_manager  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = pathlib.Path(__file__).resolve().parent
font_manager.fontManager.addfont(
	'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams['font.family'] = 'Noto Sans CJK JP'
plt.rcParams['axes.unicode_minus'] = False
BG = '#fafaf8'
BLUE, BLUE_BG = '#1f77d4', '#e4eefc'
ORANGE, ORANGE_BG = '#e8632a', '#fde8dc'


def box(
	ax: Any, x: float, y: float, w: float, h: float, text: str, fc: str,
	ec: str, fs: int = 12, weight: str = 'normal'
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


def arrow(
	ax: Any, x0: float, y0: float, x1: float, y1: float, color: str = '#555'
) -> None:
	"""(x0, y0) → (x1, y1) 화살표."""
	ax.annotate(
		'', xy=(x1, y1), xytext=(x0, y0),
		arrowprops=dict(arrowstyle='-|>', lw=1.6, color=color)
	)


def figure1() -> None:
	"""구조: 가상 세계 → 가상 하드웨어 → 공식 노드 → 세 층의 '말로 시키기'."""
	fig, ax = plt.subplots(figsize=(18, 9), facecolor=BG)
	ax.set_xlim(0, 18)
	ax.set_ylim(0, 9)
	ax.axis('off')
	ax.set_facecolor(BG)
	box(ax, 0.3, 0.8, 3.0, 4.2,
		'가상 세계\nGazebo Fortress\n\n집·험지 월드\n시뮬 URDF(공식 URDF\n+ 센서·제어기)',
		'#f1efe9', '#999', 12)
	box(ax, 3.9, 3.6, 3.3, 1.4, '시뮬 보드 (서보 24 · IMU)', ORANGE_BG, ORANGE,
		12)
	box(ax, 3.9, 2.2, 3.3, 1.2, 'LD19 라이다 대역', ORANGE_BG, ORANGE, 12)
	box(ax, 3.9, 0.8, 3.3, 1.2, 'Aurora 카메라 대역', ORANGE_BG, ORANGE, 12)
	box(ax, 7.8, 0.8, 4.4, 4.2,
		'기존 ROS 2 노드 25개\n(Hiwonder, 한 줄도 안 고침)\n\n보행 IK · IMU · 레이저\n'
		'EKF · Nav2 · 11장 대형 모델\n(agent_process · vllm_navigation …)',
		BLUE_BG, BLUE, 12)
	box(ax, 12.8, 3.0, 4.9, 2.0,
		'우리 덧씌우기\n다리 오도메트리 · Cartographer(IMU) · 다리 Nav2\n'
		'의미 지도(semantic_mapper) · 탐색(explore_lite)', ORANGE_BG, ORANGE,
		11)
	box(ax, 12.8, 0.8, 4.9, 1.9,
		'음성 SDK 대역 speech\n(비공개 SDK 자리, 글로 묻고 글로 답함)', ORANGE_BG,
		ORANGE, 11)
	# 위층: 말로 시키는 세 층
	box(ax, 0.3, 6.0, 5.2, 2.4,
		'① 공식 11장 (강의 그대로)\n말로 걷기 11.2.3\n카메라 설명 11.3.3\n'
		'말로 장소 가서 확인 11.3.5', BLUE_BG, BLUE, 12, 'bold')
	box(ax, 6.2, 6.0, 5.2, 2.4,
		'② OpenClaw 에이전트\n(제조사가 미는 길, 구독 Claude)\n'
		'스킬: 이동·장소·카메라·센서·의미 지도\n"앞에 뭐 있어? 안전하면 걷고 설명해"',
		'#f3e8fc', '#7a3fb0', 12, 'bold')
	box(ax, 12.1, 6.0, 5.6, 2.4,
		'③ 우리: 처음 보는 집 탐색\nexplore_lite + Cartographer + Nav2\n'
		'VLM이 물건·방을 지도 좌표로 기억\n"box 어디 있어? 거기로 가"', ORANGE_BG,
		ORANGE, 12, 'bold')
	ax.text(9.0, 8.75,
		'모델: Claude Opus 5.5 (구독) — 공식 11장 노드도 OpenClaw 게이트웨이를 '
		'모델처럼 씀', ha='center', fontsize=12, color='#444')
	for y in (4.3, 2.8, 1.4):
		arrow(ax, 3.3, y, 3.9, y)
		arrow(ax, 7.2, y, 7.8, y)
	arrow(ax, 12.2, 4.0, 12.8, 4.0)
	arrow(ax, 12.2, 1.7, 12.8, 1.7)
	for x in (2.9, 8.8, 14.9):
		arrow(ax, x, 6.0, x, 5.2, '#888')
	ax.text(0.3, 0.3,
		'실물이 오면 주황 세 상자(가상 하드웨어)만 진짜 드라이버로. '
		'파란 상자(공식)는 그대로, 위층 셋도 같은 토픽이라 그대로.', fontsize=12,
		color='#444')
	fig.savefig(OUT / '그림1_구조.png', dpi=100, bbox_inches='tight',
		facecolor=BG)


if __name__ == '__main__':
	figure1()
	print('그림1_구조.png')
