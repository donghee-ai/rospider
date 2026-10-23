#!/usr/bin/env python3
"""공식 보행 점검 — /controller/cmd_vel로 걷게 하고 시뮬 참값으로 실제 이동을 잰다.

    python3 walk_check.py --vx 0.05 --seconds 10
    python3 walk_check.py --wz 0.3 --seconds 10

공식 move_controller가 받는 토픽에 명령을 계속 낸다 (공식 teleop처럼 10 Hz). 참값은
``/sim/ground_truth``(시뮬 시각). 명령은 시스템 시각으로 잰다 — 공식 노드와 같은 시계.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from kinematics_msgs.msg import Traveling
from nav_msgs.msg import Odometry
from rospider_virtual_hw import topics


def wrap(angle: float) -> float:
	"""−π~π로."""
	return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q: object) -> float:
	"""쿼터니언 → yaw."""
	return math.atan2(
		2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
	)


def main() -> None:
	"""명령을 내고 참값 변화를 표로."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('--vx', type=float, default=0.0)
	parser.add_argument('--vy', type=float, default=0.0)
	parser.add_argument('--wz', type=float, default=0.0)
	parser.add_argument('--seconds', type=float, default=10.0)
	parser.add_argument('--topic', default=topics.TOPIC_CMD_VEL)
	args = parser.parse_args()
	rclpy.init()
	node = rclpy.create_node('walk_check')
	pub = node.create_publisher(Twist, args.topic, 10)
	state: dict = {}

	def on_truth(msg: Odometry) -> None:
		p, q = msg.pose.pose.position, msg.pose.pose.orientation
		yaw = yaw_of(q)
		if 'pose' in state:  # 누적 회전 (±180°에서 접히지 않게)
			last = state['pose'][3]
			yaw = last + math.atan2(math.sin(yaw - last), math.cos(yaw - last))
		state['pose'] = (p.x, p.y, p.z, yaw)
		state['stamp'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

	node.create_subscription(Odometry, topics.TOPIC_GROUND_TRUTH, on_truth, 10)
	# 로봇 자체 추정도 같이 (있으면): 공식/덧씌우기 EKF와 다리 오도메트리
	estimates: dict = {}
	for topic in ('/odom', '/odom_leg'):
		node.create_subscription(
			Odometry, topic,
			lambda m, t=topic: estimates.__setitem__(t, (
				m.pose.pose.position.x, m.pose.pose.position.y,
				yaw_of(m.pose.pose.orientation)
			)), 10
		)
	settle_until = time.monotonic() + 1.0  # 자체 추정도 한 번씩 받게
	while 'pose' not in state or time.monotonic() < settle_until:
		rclpy.spin_once(node, timeout_sec=0.1)
	start, sim0, wall0 = state['pose'], state['stamp'], time.monotonic()
	est_start = dict(estimates)
	cmd = Twist()
	cmd.linear.x, cmd.linear.y, cmd.angular.z = args.vx, args.vy, args.wz
	while time.monotonic() - wall0 < args.seconds:
		pub.publish(cmd)
		end_spin = time.monotonic() + 0.1
		while time.monotonic() < end_spin:
			rclpy.spin_once(node, timeout_sec=0.02)
	pub.publish(Twist())
	settle = time.monotonic() + 3.0  # 공식은 걸음을 마저 마치고 선다
	while time.monotonic() < settle:
		pub.publish(Twist())
		rclpy.spin_once(node, timeout_sec=0.1)
	# 공식 멈춤 — cmd_vel 0만으로는 제자리걸음이 이어진다 (실험-0026 멈춤 검증)
	stand = node.create_publisher(Traveling, topics.TOPIC_TRAVELING, 1)
	stop = Traveling()
	stop.gait = 0
	stop.time = 1.0
	stand.publish(stop)
	rclpy.spin_once(node, timeout_sec=0.2)
	end, sim1, wall1 = state['pose'], state['stamp'], time.monotonic()
	dx, dy = end[0] - start[0], end[1] - start[1]
	dyaw = end[3] - start[3]
	sim_dt, wall_dt = sim1 - sim0, wall1 - wall0
	along = dx * math.cos(start[3]) + dy * math.sin(start[3])  # 출발 방향 기준
	side = -dx * math.sin(start[3]) + dy * math.cos(start[3])
	print(f'명령 vx {args.vx} vy {args.vy} wz {args.wz} × {args.seconds} s '
		'(+3 s 정지)')
	print(f'시간: 시스템 {wall_dt:.1f} s, 시뮬 {sim_dt:.1f} s '
		f'(실시간 계수 {sim_dt / wall_dt:.2f})')
	print(f'이동: 앞 {along * 1000:.0f} mm, 옆 {side * 1000:.0f} mm, '
		f'회전 {math.degrees(dyaw):.1f}°')
	print(f'명령 구간 평균: 앞 {along / args.seconds * 1000:.1f} mm/s, '
		f'회전 {math.degrees(dyaw) / args.seconds:.1f} °/s')
	print(f'몸 높이: {start[2] * 1000:.0f} → {end[2] * 1000:.0f} mm')
	for topic, (x1, y1, yaw1) in estimates.items():
		if topic not in est_start:
			continue
		x0, y0, yaw0 = est_start[topic]
		dist = math.hypot(x1 - x0, y1 - y0)
		print(f'{topic}: 이동 {dist * 1000:.0f} mm '
			f'(참값 {math.hypot(dx, dy) * 1000:.0f}), '
			f'회전 {math.degrees(wrap(yaw1 - yaw0)):.1f}°')
	node.destroy_node()
	rclpy.try_shutdown()


if __name__ == '__main__':
	main()
