#!/usr/bin/env python3
"""보정 창 들여다보기 (실험-0025): 로봇 스택이 새로 뜨면 처음 14초 동안
/sim/imu·imu_raw 자이로와 참값 각속도를 적는다.

    python3 calib_peek.py <결과 파일>   # 컨테이너 안, 다음 로봇 기동을 기다린다
"""
import math
import subprocess
import sys
import time
from typing import Any

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rospider_virtual_hw import topics
from sensor_msgs.msg import Imu

ROBOT_LOG = '/tmp/robot.log'
WINDOW_S = 14


def count_calib() -> int:
	"""로봇 로그에 '자이로 편향을 잡는다'가 몇 번 나왔나 (기동 횟수 대신)."""
	try:
		run = subprocess.run(
			['grep', '-c', '자이로 편향을 잡는다', ROBOT_LOG],
			capture_output=True, text=True
		)
		return int(run.stdout.strip() or 0)
	except Exception:  # noqa: BLE001 — 로그가 없으면 0
		return 0


def yaw(q: Any) -> float:
	"""쿼터니언 → yaw [rad]."""
	return math.atan2(
		2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def mean_or_nan(values: np.ndarray) -> float:
	"""비었으면 nan."""
	return float(values.mean()) if len(values) else float('nan')


def main() -> None:
	"""다음 기동을 기다렸다가 14 s 동안 자이로·참값을 모아 파일로."""
	out = sys.argv[1]
	base = count_calib()
	while count_calib() <= base:  # 새 로봇 기동(새 로그 파일) 또는 줄 증가
		time.sleep(1)
		if count_calib() == 0 and base > 0:
			base = 0
	rclpy.init()
	n = Node('calib_peek')
	sim: list = []
	raw: list = []
	truth: list = []
	n.create_subscription(
		Imu, '/sim/imu',
		lambda m: sim.append((time.time(), m.angular_velocity.z)),
		qos_profile_sensor_data
	)
	n.create_subscription(
		Imu, '/ros_robot_controller/imu_raw',
		lambda m: raw.append((time.time(), m.angular_velocity.z)),
		qos_profile_sensor_data
	)
	n.create_subscription(
		Odometry, topics.TOPIC_GROUND_TRUTH,
		lambda m: truth.append((
			time.time(), yaw(m.pose.pose.orientation), m.pose.pose.position.z
		)), 10
	)
	t0 = time.time()
	while time.time() - t0 < WINDOW_S:
		rclpy.spin_once(n, timeout_sec=0.02)
	with open(out, 'w', encoding='utf-8') as f:
		f.write(
			f'# 기동 후 {WINDOW_S} s: /sim/imu n={len(sim)} imu_raw n={len(raw)} '
			f'truth n={len(truth)}\n'
		)
		for name, arr in (('sim', sim), ('raw', raw)):
			a = np.array(arr)
			for s in range(0, WINDOW_S, 2):
				sel = a[(a[:, 0] >= t0 + s) & (a[:, 0] < t0 + s + 2)]
				f.write(
					f'{name} {s:2d}-{s + 2:2d}s n={len(sel):4d} gyro_z 평균 '
					f'{mean_or_nan(sel[:, 1]):+.5f}\n'
				)
		t = np.array(truth)
		if len(t) > 10:
			ty = np.unwrap(t[:, 1])
			rate = np.gradient(ty, t[:, 0])
			for s in range(0, WINDOW_S, 2):
				sel = (t[:, 0] >= t0 + s) & (t[:, 0] < t0 + s + 2)
				f.write(
					f'truth {s:2d}-{s + 2:2d}s yaw_rate 평균 '
					f'{mean_or_nan(rate[sel]):+.5f} z 평균 '
					f'{mean_or_nan(t[sel, 2]):.3f}\n'
				)
	subprocess.run([
		'bash', '-c',
		f'sleep 30; grep "자이로 편향 \\[" {ROBOT_LOG} | tail -1 >> {out}'
	])


if __name__ == '__main__':
	main()
