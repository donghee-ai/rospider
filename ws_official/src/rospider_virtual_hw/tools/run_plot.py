#!/usr/bin/env python3
"""판 하나의 그림: 정답 벽 윤곽 + 완성 지도 + 참값·오도메트리 궤적 + 길찾기 목표 + 로봇 자리 (실험-0025).

    python3 run_plot.py <판 접두어> --world <SDF> --start x y yaw \\
        [--title …] [--out …png]

읽는 것 (있는 것만): ``<접두어>.odom.csv``(odom_log.py — 첫 자세 기준 상대 좌표),
``<접두어>.yaml``(저장한 지도), ``<접두어>.log``(nav_check PASS/FAIL 줄).
지도는 ``--start``(지도를 시작한 월드 자세)로 월드 틀에 놓는다 (map_check와 같은
규칙). 궤적은 CSV 머리의 ``# origin_true``(기록 시작 때의 절대 자세)로, 없으면
``--start``로 놓는다.
로봇은 참값 궤적 위에 60초마다 육각 몸(반지름 0.18 m)과 앞 방향으로 그린다. 컨테이너에 한글 글꼴이 없어 글자는 영문.
"""
import argparse
import math
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from rospider_navigation import map_check

BODY_RADIUS = 0.18
MARK_EVERY_S = 60
ASCII = (
	('정밀도', 'P'), ('재현율', 'R'), ('통과', 'pass'), ('오차', 'err'),
	('분', 'min')
)


def ascii_title(text: str) -> str:
	"""컨테이너에 한글 글꼴이 없어 알려진 낱말만 영문으로, 나머지 비ASCII는 지운다."""
	for ko, en in ASCII:
		text = text.replace(ko, en)
	return re.sub(r'[^\x20-\x7e]', '', text)


def load_csv(path: Path) -> tuple[np.ndarray, tuple | None] | None:
	"""odom_log.py CSV → (행렬 (t, ox, oy, oyaw_deg, tx, ty, tyaw_deg, …),
	참값 절대 원점 x y yaw 또는 None)."""
	if not path.exists():
		return None
	origin = None
	for line in path.read_text().splitlines()[:4]:
		if line.startswith('# origin_true'):
			origin = tuple(float(v) for v in line.split()[2:5])
	data = np.genfromtxt(path, delimiter=',', skip_header=1, comments='#')
	return (data.reshape(-1, 10), origin) if data.size else None


def load_goals(path: Path) -> list[tuple[bool, float, float, float]]:
	"""nav_check 로그의 PASS/FAIL 줄 → (통과, x, y, 오차 cm)."""
	if not path.exists():
		return []
	pattern = re.compile(
		r'(PASS|FAIL) \d+/\d+ .*?\(([-\d.]+), ([-\d.]+)\).*?([\d.]+) cm'
	)
	return [
		(m[1] == 'PASS', float(m[2]), float(m[3]), float(m[4]))
		for m in (pattern.search(line)
			for line in path.read_text().splitlines())
		if m
	]


def load_route(path: Path) -> np.ndarray:
	"""route_drive 길 파일(yaml)의 경유점 (N×2, 월드)."""
	import yaml
	data = yaml.safe_load(path.read_text())
	points = data.get('points', data.get('waypoints', data.get('goals', [])))
	return np.array([[float(p[0]), float(p[1])] for p in points]).reshape(-1, 2)


def fit_yaw(
	x: np.ndarray, y: np.ndarray, start: tuple, route: np.ndarray
) -> tuple:
	"""시작 자리를 고정하고, 궤적이 길 폴리라인에 가장 가까워지는 방향을 0.5° 간격으로 찾는다."""
	if len(route) < 2:
		return start
	segs = list(zip(route[:-1], route[1:]))

	def cost(yaw: float) -> float:
		w = map_check.to_world(x, y, (start[0], start[1], yaw))
		total = 0.0
		for px, py in w[::5]:
			best = min(
				_point_segment(px, py, a, b) for a, b in segs
			)
			total += best
		return total

	yaws = np.radians(np.arange(-180.0, 180.0, 0.5))
	best_yaw = min(yaws, key=cost)
	return (start[0], start[1], float(best_yaw))


def _point_segment(px: float, py: float, a: np.ndarray, b: np.ndarray) -> float:
	"""점과 선분 사이 거리."""
	ab = b - a
	t = np.clip(
		((px - a[0]) * ab[0] + (py - a[1]) * ab[1]) / max(float(ab @ ab), 1e-9),
		0.0, 1.0
	)
	return float(math.hypot(px - (a[0] + t * ab[0]), py - (a[1] + t * ab[1])))


def draw_robot(ax: plt.Axes, x: float, y: float, yaw: float, color: str,
		alpha: float = 0.35) -> None:
	"""육각 몸 + 앞 방향 선."""
	angles = yaw + np.linspace(0, 2 * math.pi, 7)
	ax.fill(x + BODY_RADIUS * np.cos(angles), y + BODY_RADIUS * np.sin(angles),
		color=color, alpha=alpha, lw=0)
	ax.plot([x, x + 1.6 * BODY_RADIUS * math.cos(yaw)],
		[y, y + 1.6 * BODY_RADIUS * math.sin(yaw)], color=color, lw=1.2)


def main() -> int:
	"""그림 한 장."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('prefix')
	parser.add_argument('--world', required=True)
	parser.add_argument('--start', nargs=3, type=float, required=True)
	parser.add_argument('--title', default='')
	parser.add_argument('--out', default='')
	parser.add_argument(
		'--route', default='', help='옛 CSV(원점 없음)의 방향을 맞출 길 yaml')
	args = parser.parse_args()
	prefix = Path(args.prefix)
	start = tuple(args.start)

	fig, ax = plt.subplots(figsize=(13, 9))
	ax.set_facecolor('#f4f4f1')
	walls = map_check.outline_points(args.world)
	ax.scatter(walls[:, 0], walls[:, 1], s=2, color='#999', label='true walls')

	map_yaml = prefix.with_suffix('.yaml')
	if map_yaml.exists():
		mx, my = map_check.occupied(str(map_yaml))
		if len(mx):
			w = map_check.to_world(mx, my, start)
			ax.scatter(w[:, 0], w[:, 1], s=1.5, color='#111',
				label='map (occupied)')

	loaded = load_csv(Path(str(prefix) + '.odom.csv'))
	if loaded is not None:
		data, origin = loaded
		# 궤적 CSV는 기록을 시작한 첫 자세 기준이다. 절대 원점이 적혀 있으면 그것으로 놓는다.
		# 없으면(옛 기록) 자리는 시작 자세, 방향은 길 경유점(--route)에 가장 잘 맞는 각으로 찾는다 —
		# 기록 시작 때 로봇이 첫 경유점 쪽으로 이미 돌고 있어 첫 자세 방향이 0°가 아니었다
		path_start = origin or start
		if origin is None and args.route:
			path_start = fit_yaw(
				data[:, 4], data[:, 5], start, load_route(Path(args.route)))
		truth = map_check.to_world(data[:, 4], data[:, 5], path_start)
		odom = map_check.to_world(data[:, 1], data[:, 2], path_start)
		ax.plot(truth[:, 0], truth[:, 1], color='#1aa876', lw=1.8,
			label='true path')
		ax.plot(odom[:, 0], odom[:, 1], color='#e8632a', lw=1.2, ls='--',
			label='odom path')
		for i in range(0, len(data), MARK_EVERY_S):
			yaw = math.radians(data[i, 6]) + path_start[2]
			draw_robot(ax, truth[i, 0], truth[i, 1], yaw, '#1aa876')
		yaw = math.radians(data[-1, 6]) + path_start[2]
		draw_robot(ax, truth[-1, 0], truth[-1, 1], yaw, '#0b5c3f', alpha=0.8)
		ax.plot(truth[0, 0], truth[0, 1], 'o', color='#1aa876', ms=8,
			label='start')

	for ok, gx, gy, err in load_goals(prefix.with_suffix('.log')):
		ax.plot(gx, gy, '*', ms=16, color='#1aa876' if ok else '#d33',
			markeredgecolor='#222')
		ax.annotate(f'{err:.0f} cm', (gx, gy), xytext=(6, 6),
			textcoords='offset points', fontsize=9)

	ax.set_aspect('equal'); ax.grid(color='#ddd', lw=0.5)
	ax.set_xlabel('world x [m]'); ax.set_ylabel('world y [m]')
	ax.legend(loc='upper right', fontsize=9, framealpha=0.9)
	ax.set_title(ascii_title(args.title or prefix.name), fontsize=12)
	out = args.out or str(prefix) + '.png'
	fig.savefig(out, dpi=110, bbox_inches='tight')
	print(out)
	return 0


if __name__ == '__main__':
	raise SystemExit(main())
