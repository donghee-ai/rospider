#!/usr/bin/env python3
"""휴대폰 앱 대역 — 공식 app 노드에 들어가기·모드·하트비트를 보내고 로봇
궤적을 남긴다.

공식 app 노드(``app/app/*.py``)는 ``~/enter``(Trigger)로 들어가고
``~/set_running``(SetInt64)으로 모드를 고른다. ``~/heartbeat``(SetBool)가
5 s 끊기면 스스로 나간다 — 휴대폰 앱이 보내는 것.

    python3 app_client.py lidar_app --mode 1 --seconds 60      # LiDAR 회피
    python3 app_client.py lidar_app --mode 2 --seconds 60      # 따라가기

참값(``/sim/ground_truth``)으로 2 s마다 자리를 찍고, LiDAR 최소 거리(``/scan``)를 같이 남긴다.
"""
import argparse
import math
import time

import rclpy
from interfaces.srv import SetInt64
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, Trigger
from rospider_virtual_hw import topics


def call(node: object, client: object, request: object) -> object:
	"""서비스 한 번 (5 s 안)."""
	client.wait_for_service(timeout_sec=10)
	future = client.call_async(request)
	rclpy.spin_until_future_complete(node, future, timeout_sec=5)
	return future.result()


def main() -> None:
	"""들어가기 → 모드 → 하트비트·기록 → 나가기."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('app', help='노드 이름 (예: lidar_app)')
	parser.add_argument('--mode', type=int, default=1)
	parser.add_argument('--seconds', type=float, default=60.0)
	parser.add_argument('--color', help='~/set_color로 고를 색 (lab_config 이름)')
	parser.add_argument(
		'--bool', action='store_true',
		help='set_running이 SetBool인 앱 (self_balancing 등)'
	)
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('app_client')
	state: dict = {'min_scan': math.inf}

	def on_truth(msg: Odometry) -> None:
		p, q = msg.pose.pose.position, msg.pose.pose.orientation
		state['xy'] = (p.x, p.y)
		state['roll'] = math.degrees(math.atan2(
			2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
		state['pitch'] = math.degrees(math.asin(
			max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))

	def on_scan(msg: LaserScan) -> None:
		valid = [
			r for r in msg.ranges if math.isfinite(r) and r > msg.range_min
		]
		if valid:
			state['scan'] = min(valid)
			state['min_scan'] = min(state['min_scan'], state['scan'])

	node.create_subscription(Odometry, topics.TOPIC_GROUND_TRUTH, on_truth, 10)
	node.create_subscription(LaserScan, topics.TOPIC_SCAN, on_scan, 10)
	enter = node.create_client(Trigger, f'/{args.app}/enter')
	running_type = SetBool if args.bool else SetInt64
	running = node.create_client(running_type, f'/{args.app}/set_running')
	heart = node.create_client(SetBool, f'/{args.app}/heartbeat')
	leave = node.create_client(Trigger, f'/{args.app}/exit')
	print('enter:', call(node, enter, Trigger.Request()))
	if args.color:
		from interfaces.srv import SetString
		color = node.create_client(SetString, f'/{args.app}/set_color')
		reply = call(node, color, SetString.Request(data=args.color))
		print('set_color:', reply)
	mode = bool(args.mode) if args.bool else args.mode
	print('set_running:', call(node, running, running_type.Request(data=mode)))
	start = time.monotonic()
	last_beat = last_log = 0.0
	path = []
	while time.monotonic() - start < args.seconds:
		now = time.monotonic()
		if now - last_beat > 2.0:
			heart.call_async(SetBool.Request(data=True))
			last_beat = now
		if now - last_log > 2.0 and 'xy' in state:
			path.append(state['xy'])
			print(f'{now - start:5.1f} s  '
				f'자리 ({state["xy"][0]:+.3f}, {state["xy"][1]:+.3f})  '
				f'스캔 최소 {state.get("scan", math.nan):.2f} m  '
				f'몸 롤 {state["roll"]:+.1f}° 피치 {state["pitch"]:+.1f}°')
			last_log = now
		rclpy.spin_once(node, timeout_sec=0.05)
	call(node, running, running_type.Request(data=False if args.bool else 0))
	call(node, leave, Trigger.Request())
	travel = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
	print(f'걸은 거리 {travel:.2f} m, 스캔 최소 {state["min_scan"]:.2f} m')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
