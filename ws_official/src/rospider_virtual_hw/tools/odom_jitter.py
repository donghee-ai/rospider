#!/usr/bin/env python3
"""짧은 구간 오도메트리 흔들림: ``/odom``과 시뮬 정답의 0.2 s·1 s 이동 차 (시뮬 전용, 실험-0025).

SLAM은 스캔 사이(0.1 s 남짓) 움직임을 오도메트리로 메운다. 한 바퀴 누적 오차가 작아도
걸음마다 출렁이면 벽이 두꺼워진다. 걷는 동안 ``--seconds`` 받아, 창마다
(오도메트리 이동 − 정답 이동)을 몸 기준으로 재 중앙·p90을 낸다.

    python3 odom_jitter.py --seconds 30     # 걷는 중에
"""
import argparse
import bisect
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rospider_virtual_hw import topics


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


def pose(m: Odometry) -> tuple:
	"""(x, y, yaw)."""
	p = m.pose.pose
	return p.position.x, p.position.y, yaw_of(p.orientation)


def delta(a: tuple, b: tuple) -> tuple:
	"""a → b 이동을 a 몸 기준으로 (앞, 옆, 회전)."""
	dx, dy = b[0] - a[0], b[1] - a[1]
	c, s = math.cos(-a[2]), math.sin(-a[2])
	dyaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
	return c * dx - s * dy, s * dx + c * dy, dyaw


def at(series: list, t: float) -> tuple:
	"""받은 시각 t에 가장 가까운 앞 값."""
	times = [s[0] for s in series]
	i = max(0, bisect.bisect_right(times, t) - 1)
	return series[i][1]


def main() -> None:
	"""받고 → 창마다 차를 재고 → 요약."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('--seconds', type=float, default=30.0)
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('odom_jitter')
	odom: list = []
	true: list = []
	node.create_subscription(
		Odometry, '/odom',
		lambda m: odom.append((time.monotonic(), pose(m))), 50
	)
	node.create_subscription(
		Odometry, topics.TOPIC_GROUND_TRUTH,
		lambda m: true.append((time.monotonic(), pose(m))), 50
	)
	end = time.monotonic() + args.seconds
	while time.monotonic() < end:
		rclpy.spin_once(node, timeout_sec=0.01)
	t0 = max(odom[0][0], true[0][0]) + 0.5
	t1 = min(odom[-1][0], true[-1][0])
	print(f'/odom {len(odom) / args.seconds:.0f} Hz, '
		f'정답 {len(true) / args.seconds:.0f} Hz')
	for window in (0.2, 1.0):
		errs, yerrs = [], []
		t = t0
		while t + window < t1:
			do = delta(at(odom, t), at(odom, t + window))
			dt = delta(at(true, t), at(true, t + window))
			errs.append(math.hypot(do[0] - dt[0], do[1] - dt[1]) * 1000)
			yerrs.append(abs(math.degrees(do[2] - dt[2])))
			t += 0.05
		errs.sort()
		yerrs.sort()
		n = len(errs)
		print(f'{window:.1f} s 창 ({n}개): 위치 차 중앙 {errs[n // 2]:.1f} mm, '
			f'p90 {errs[int(n * 0.9)]:.1f} mm · 방향 차 중앙 {yerrs[n // 2]:.2f}°, '
			f'p90 {yerrs[int(n * 0.9)]:.2f}°')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
