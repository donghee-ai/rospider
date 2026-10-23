#!/usr/bin/env python3
"""캡처용 Gazebo 창의 카메라를 로봇 기준 자리로 옮긴다 (시뮬 전용).

로봇 정답 위치(``/sim/ground_truth``)를 읽어, 로봇 앞 방향 기준 ``--azimuth``(도)·
``--dist``(m)·``--height``(m) 자리에서 로봇을 내려다보게 ``/gui/move_to/pose``를 부른다.
``--track``이면 끝날 때까지 계속 따라간다 (걷는 장면 녹화용).

    python3 gz_cam.py --azimuth 210 --dist 0.9 --height 0.55
    python3 gz_cam.py --azimuth 180 --dist 1.2 --height 0.8 --track --seconds 20
"""
import argparse
import math
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rospider_virtual_hw import topics


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


def quat(roll: float, pitch: float, yaw: float) -> tuple:
	"""오일러(ZYX) → 쿼터니언 (x, y, z, w)."""
	cr, sr = math.cos(roll / 2), math.sin(roll / 2)
	cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
	cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
	return (
		sr * cp * cy - cr * sp * sy,
		cr * sp * cy + sr * cp * sy,
		cr * cp * sy - sr * sp * cy,
		cr * cp * cy + sr * sp * sy,
	)


def move(
	x: float, y: float, z: float, tx: float, ty: float, tz: float
) -> None:
	"""카메라를 (x, y, z)에 두고 (tx, ty, tz)를 보게 한다."""
	yaw = math.atan2(ty - y, tx - x)
	pitch = math.atan2(z - tz, math.hypot(tx - x, ty - y))
	qx, qy, qz, qw = quat(0.0, pitch, yaw)
	req = (
		f'pose: {{position: {{x: {x:.3f}, y: {y:.3f}, z: {z:.3f}}}, '
		f'orientation: {{x: {qx:.4f}, y: {qy:.4f}, z: {qz:.4f}, w: {qw:.4f}}}}}'
	)
	subprocess.run(
		[
			'ign', 'service', '-s', '/gui/move_to/pose',
			'--reqtype', 'ignition.msgs.GUICamera',
			'--reptype', 'ignition.msgs.Boolean',
			'--timeout', '1000', '--req', req,
		],
		stdout=subprocess.DEVNULL, check=False,
	)


def main() -> None:
	"""정답 위치를 읽어 카메라를 옮긴다."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('--azimuth', type=float, default=210.0,
		help='로봇 앞 방향 기준 카메라 방향 (도, 반시계)')
	parser.add_argument('--dist', type=float, default=0.9)
	parser.add_argument('--height', type=float, default=0.55)
	parser.add_argument('--look-z', type=float, default=0.08,
		help='바라볼 높이 (로봇 몸통)')
	parser.add_argument('--fixed-yaw', action='store_true',
		help='로봇 방향 대신 세계 x축 기준 (따라갈 때 화면이 돌지 않게)')
	parser.add_argument('--track', action='store_true')
	parser.add_argument('--seconds', type=float, default=20.0)
	parser.add_argument('--rate', type=float, default=5.0)
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('gz_cam')
	got: dict = {}
	node.create_subscription(
		Odometry, topics.TOPIC_GROUND_TRUTH,
		lambda m: got.__setitem__('m', m), 10
	)
	end = time.time() + (args.seconds if args.track else 0.0)
	while True:
		got.pop('m', None)
		while 'm' not in got:
			rclpy.spin_once(node, timeout_sec=0.1)
		pose = got['m'].pose.pose
		heading = 0.0 if args.fixed_yaw else yaw_of(pose.orientation)
		ang = heading + math.radians(args.azimuth)
		px, py = pose.position.x, pose.position.y
		move(
			px + args.dist * math.cos(ang), py + args.dist * math.sin(ang),
			args.height, px, py, args.look_z,
		)
		if not args.track or time.time() > end:
			break
		time.sleep(1.0 / args.rate)
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
