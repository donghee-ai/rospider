#!/usr/bin/env python3
"""상태 추정(/odom)을 시뮬 참값과 비교한다: 제자리 회전·직진·옆걸음.

    python3 odom_check.py            # 세 동작 차례로
    python3 odom_check.py --selftest

동작마다 참값과 /odom의 이동 거리·회전 각을 0.5 s마다 펼쳐 더해 비교한다.
통과 기준: 회전 비 95~105 %, 회전 중 가짜 이동 < 5 cm, 직진·옆 거리 비 80~120 %.
"""
import argparse
import math
import sys
from typing import Final, NamedTuple

from rospider_locomotion.walk import walk_speeds

ROTATE_TOLERANCE: Final = (0.95, 1.05)
DISTANCE_TOLERANCE: Final = (0.8, 1.2)
MAX_FAKE_TRANSLATION: Final[float] = 0.05  # m


class Motion(NamedTuple):
	"""시험 동작 하나."""

	name: str
	vx: float
	vy: float
	wz: float
	seconds: float


WALK_SPEED: Final[float] = walk_speeds()[0]  # m/s (config/walk.yaml)
MOTIONS: Final = (
	Motion('제자리 회전', 0.0, 0.0, 0.12, 30.0),
	Motion('직진', WALK_SPEED, 0.0, 0.0, 20.0),
	Motion('옆걸음', 0.0, WALK_SPEED, 0.0, 20.0),
)


def wrap(angle: float) -> float:
	"""[−π, π)."""
	return (angle + math.pi) % (2 * math.pi) - math.pi


def judge(
	motion: Motion, truth: tuple[float, float], odom: tuple[float, float]
) -> tuple[bool, str]:
	"""(이동 거리, 회전 각) 참값 대 /odom → 통과 여부와 요약."""
	(t_dist, t_turn), (o_dist, o_turn) = truth, odom
	if motion.wz:
		ratio = o_turn / t_turn if abs(t_turn) > 1e-6 else float('inf')
		fake = o_dist - t_dist
		is_ok = (
			ROTATE_TOLERANCE[0] <= ratio <= ROTATE_TOLERANCE[1] and
			fake < MAX_FAKE_TRANSLATION
		)
		return is_ok, (
			f'회전 참값 {math.degrees(t_turn):+.0f}° '
			f'/odom {math.degrees(o_turn):+.0f}° ({ratio * 100:.0f}%), '
			f'이동 참값 {t_dist * 100:.1f} cm /odom '
			f'{o_dist * 100:.1f} cm'
		)
	ratio = o_dist / t_dist if t_dist > 1e-6 else float('inf')
	is_ok = DISTANCE_TOLERANCE[0] <= ratio <= DISTANCE_TOLERANCE[1]
	return is_ok, (
		f'거리 참값 {t_dist * 100:.1f} cm /odom {o_dist * 100:.1f} cm '
		f'({ratio * 100:.0f}%), 회전 오차 {math.degrees(o_turn - t_turn):+.1f}°'
	)


def run(motion: Motion) -> tuple[tuple[float, float], tuple[float, float]]:
	"""동작을 하며 참값·/odom의 (이동 거리, 누적 회전)을 잰다."""
	import rclpy
	from geometry_msgs.msg import Twist
	from nav_msgs.msg import Odometry
	from rclpy.node import Node
	from rclpy.parameter import Parameter

	from rospider_sim_client.sim_client import robot_state

	node = Node(
		'odom_check',
		parameter_overrides=[Parameter('use_sim_time', value=True)]
	)
	latest = {}

	def odom_callback(msg: Odometry) -> None:
		q = msg.pose.pose.orientation
		latest['odom'] = (
			msg.pose.pose.position.x, msg.pose.pose.position.y,
			math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
		)

	node.create_subscription(Odometry, '/odom', odom_callback, 10)
	pub = node.create_publisher(Twist, 'cmd_vel', 10)
	clock = node.get_clock()
	while clock.now().nanoseconds == 0 or 'odom' not in latest:
		rclpy.spin_once(node, timeout_sec=0.05)
	command = Twist()
	command.linear.x, command.linear.y = motion.vx, motion.vy
	command.angular.z = motion.wz
	start = clock.now().nanoseconds
	truth0 = robot_state()
	previous = {'truth': truth0[5], 'odom': latest['odom'][2]}
	odom0 = latest['odom']
	turns = {'truth': 0.0, 'odom': 0.0}
	next_sample = 0.5
	while (clock.now().nanoseconds - start) / 1e9 < motion.seconds:
		pub.publish(command)
		rclpy.spin_once(node, timeout_sec=0.05)
		if (clock.now().nanoseconds - start) / 1e9 >= next_sample:
			now = {'truth': robot_state()[5], 'odom': latest['odom'][2]}
			for key in turns:
				turns[key] += wrap(now[key] - previous[key])
			previous = now
			next_sample += 0.5
	pub.publish(Twist())
	truth1 = robot_state()
	odom1 = latest['odom']
	node.destroy_node()
	return (
		(math.dist(truth0[:2], truth1[:2]), turns['truth']),
		(math.dist(odom0[:2], odom1[:2]), turns['odom']),
	)


def selftest() -> None:
	"""판정 규칙."""
	spin = MOTIONS[0]
	assert judge(spin, (0.003, 2.7), (0.01, 2.68))[0]
	assert not judge(spin, (0.003, 2.7), (1.3, 2.68))[0]  # 가짜 이동
	assert not judge(spin, (0.003, 2.7), (0.01, 3.8))[0]  # 회전 과대
	walk = MOTIONS[1]
	assert judge(walk, (0.8, 0.0), (0.75, 0.01))[0]
	assert not judge(walk, (0.8, 0.0), (0.4, 0.0))[0]
	print('selftest OK')


def main() -> int:
	"""세 동작을 차례로."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	argparse.ArgumentParser(description=__doc__).parse_args()
	import rclpy
	rclpy.init()
	failures = 0
	for motion in MOTIONS:
		is_ok, summary = judge(motion, *run(motion))
		failures += not is_ok
		print(f'{"✓" if is_ok else "✗"} {motion.name:8s} {summary}', flush=True)
	rclpy.shutdown()
	return 1 if failures else 0


if __name__ == '__main__':
	sys.exit(main())
