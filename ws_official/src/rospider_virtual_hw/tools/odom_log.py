#!/usr/bin/env python3
"""``/odom``과 시뮬 정답(``/sim/ground_truth``)을 1초마다 CSV로 적는다 (시뮬 전용, 실험-0025).

둘 다 첫 자세를 원점·앞 방향으로 옮겨 견준다 — 지도 없이 오도메트리만의 누적 오차.
끝낼 때(Ctrl+C·SIGINT·SIGTERM) 마지막 줄과 최대 오차를 찍는다. 예전 스택(도메인 0)에서도 같은 이름으로 돈다.

    python3 odom_log.py /tmp/odom_drift.csv
"""
import math
import signal
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rospider_virtual_hw import topics


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


def rel(pose: object, origin: tuple) -> tuple:
	"""origin(x, y, yaw) 기준 상대 자세."""
	x0, y0, a0 = origin
	dx, dy = pose.position.x - x0, pose.position.y - y0
	c, s = math.cos(-a0), math.sin(-a0)
	yaw = math.atan2(math.sin(yaw_of(pose.orientation) - a0),
		math.cos(yaw_of(pose.orientation) - a0))
	return c * dx - s * dy, s * dx + c * dy, yaw


def main() -> None:
	"""받는 대로 최신 값을 두고 1초마다 한 줄."""
	out = open(sys.argv[1] if len(sys.argv) > 1 else 'odom_drift.csv', 'w')
	out.write('t,odom_x,odom_y,odom_yaw,true_x,true_y,true_yaw,'
		'err_xy,err_yaw_deg,path\n')
	rclpy.init()
	node = rclpy.create_node('odom_log')
	last: dict = {}
	node.create_subscription(
		Odometry, '/odom', lambda m: last.__setitem__('odom', m), 10
	)
	node.create_subscription(
		Odometry, topics.TOPIC_GROUND_TRUTH,
		lambda m: last.__setitem__('true', m), 10
	)
	stop = {'now': False}
	for sig in (signal.SIGINT, signal.SIGTERM):
		signal.signal(sig, lambda *_: stop.__setitem__('now', True))
	origin: dict = {}
	start = time.time()
	tick = start
	path = 0.0
	prev = None
	worst = (0.0, 0.0)
	row = ''
	while not stop['now']:
		rclpy.spin_once(node, timeout_sec=0.05)
		if 'odom' not in last or 'true' not in last or time.time() < tick:
			continue
		tick += 1.0
		po, pt = last['odom'].pose.pose, last['true'].pose.pose
		if not origin:
			origin['odom'] = (
				po.position.x, po.position.y, yaw_of(po.orientation)
			)
			origin['true'] = (
				pt.position.x, pt.position.y, yaw_of(pt.orientation)
			)
			# 절대 원점을 남긴다 — run_plot.py가 궤적을 월드 틀에 놓을 때 쓴다 (첫 자세가 시작 자세와 다를 수 있다)
			out.write('# origin_true %.4f %.4f %.4f\n' % origin['true'])
			out.write('# origin_odom %.4f %.4f %.4f\n' % origin['odom'])
		o, t = rel(po, origin['odom']), rel(pt, origin['true'])
		if prev:
			path += math.hypot(t[0] - prev[0], t[1] - prev[1])
		prev = t
		err = math.hypot(o[0] - t[0], o[1] - t[1])
		dyaw = math.degrees(
			math.atan2(math.sin(o[2] - t[2]), math.cos(o[2] - t[2]))
		)
		worst = (max(worst[0], err), max(worst[1], abs(dyaw)))
		row = (
			f'{time.time() - start:.0f},{o[0]:.3f},{o[1]:.3f},'
			f'{math.degrees(o[2]):.1f},{t[0]:.3f},{t[1]:.3f},'
			f'{math.degrees(t[2]):.1f},{err:.3f},{dyaw:.1f},{path:.2f}'
		)
		out.write(row + '\n')
		out.flush()
	print(f'마지막: {row}\n최대: 위치 {worst[0]:.2f} m, '
		f'방향 {worst[1]:.1f}° (걸은 길 {path:.1f} m)')
	out.close()
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
