#!/usr/bin/env python3
"""위치를 주지 않고 집기: 팔 카메라로 블록을 찾아 정한 자리로 옮긴다.

    ros2 run rospider_task vision_pick --place 0.185 0.0   # 놓을 곳 (로봇 기준 m)
    ros2 run rospider_task vision_pick --place 0.185 0.0 --yaw 45 # 놓는 방향 (°)

1. 팔을 관찰 자세로 (카메라가 작업 영역을 내려다본다)
2. `block_finder`로 보이는 블록을 찾는다 — 참값을 쓰지 않는다
3. 가장 낮은 층(바닥에 흩어진) 블록을 골라 `arm_pick_node`로 옮긴다 (찾은 층 높이로)
4. 시뮬 참값으로 놓인 자리를 채점한다 (채점에만 참값을 쓴다)

로봇 자세는 Gazebo 참값이다 (jenga_task와 같다 — 실기체라면 상태 추정).
"""
import argparse
import math
import subprocess
import sys
import time
from typing import Final

from rospider_perception.block_finder import BLOCK_HEIGHT, capture, find_blocks
from rospider_task.jenga_task import model_poses, to_world
from rospider_sim.sim_truth import robot_state

# 관찰 자세 (joint1~5, rad) = (0°, 28°, −77°, −119°, 0°). 카메라 축이 탑 자리
# (로봇 앞 0.19 m 바닥)를 0.26 m 떨어져 바로 본다. 팔을 몸 앞에만 두는 자세 중
# 가장 멀다 — 팔을 몸 위로 젖히면 0.28 m지만 실기체에선 몸·라이다에 걸린다
OBSERVE_JOINTS: Final = (0.0, 0.489, -1.344, -2.077, 0.0)
ARM_JOINTS: Final = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')
SETTLE_SECONDS: Final[float] = 2.5  # 팔이 도착한 뒤 흔들림이 가라앉기를


def observe(
	joints: tuple[float, ...] = OBSERVE_JOINTS,
	seconds: float = 2.0,
	settle: float = SETTLE_SECONDS,
) -> None:
	"""팔을 관찰 자세(joints)로 seconds 동안 보내고, 도착한 뒤 settle만큼 기다린다."""
	import rclpy
	from builtin_interfaces.msg import Duration
	from rclpy.node import Node
	from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

	rclpy.init()
	node = Node('vision_pick_observe')
	pub = node.create_publisher(
		JointTrajectory, '/arm_controller/joint_trajectory', 10
	)
	for _ in range(20):  # 구독자(팔 제어기) 연결을 기다린다 (최대 1 s)
		if pub.get_subscription_count() > 0:
			break
		time.sleep(0.05)
	message = JointTrajectory()
	message.joint_names = list(ARM_JOINTS)
	point = JointTrajectoryPoint()
	point.positions = [float(v) for v in joints]
	point.time_from_start = Duration(
		sec=int(seconds), nanosec=int((seconds % 1) * 1e9)
	)
	message.points = [point]
	pub.publish(message)
	time.sleep(0.5)
	node.destroy_node()
	rclpy.shutdown()
	time.sleep(max(0.0, seconds + settle - 0.5))


def main() -> int:
	"""찾고, 집고, 채점한다."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--place', type=float, nargs=2, required=True)
	parser.add_argument('--yaw', type=float, default=0.0, help='로봇 기준 °')
	args = parser.parse_args()

	observe()
	rgb, intrinsics, camera = capture()
	found = find_blocks(rgb, intrinsics, camera)
	if not found:
		print('블록을 못 찾았다')
		return 1
	x, y, height, roll, pitch, yaw = robot_state()
	robot = (x, y, yaw)
	place = to_world((*args.place, BLOCK_HEIGHT / 2), robot)
	# 낮은 층부터 (바닥에 흩어진 블록), 같은 층이면 놓을 곳에서 먼 것
	block = min(
		found,
		key=lambda b: (b.layer, -math.hypot(b.x - place[0], b.y - place[1]))
	)
	pick_z = BLOCK_HEIGHT * block.layer - BLOCK_HEIGHT / 2
	print(
		f'찾음 {len(found)}개. 집을 것 ({block.x:.4f}, {block.y:.4f}) '
		f'{block.layer}층 yaw {math.degrees(block.yaw):+.1f}°'
	)
	arguments = {
		'use_sim_time': 'true',
		'use_odom': 'false',
		'robot_xy': f'[{x}, {y}]',
		'robot_yaw': yaw,
		'base_height': height,
		'robot_tilt': f'[{roll}, {pitch}]',
		'target': f'[{block.x}, {block.y}, {pick_z}]',
		'target_yaw': block.yaw,
		'place': f'[{place[0]}, {place[1]}, {place[2]}]',
		'place_yaw': yaw + math.radians(args.yaw),
		'release_open': 0.0,
		'all_models': '[' + ', '.join(f'jenga_{i}' for i in range(9)) + ']',
	}
	# 파지 보조가 붙일 모델은 **가장 가까운 모델 이름**이 필요하다 (시뮬 전용
	# 장치 — 실기체엔 없다). 위치는 영상 추정값을 그대로 쓴다
	poses = model_poses()
	name = min(
		(k for k in poses if k.startswith('jenga_')),
		key=lambda k: math.hypot(poses[k][0] - block.x, poses[k][1] - block.y)
	)
	arguments['grasp_model'] = name
	tx, ty, _, tyaw = poses[name]  # 채점용 참값 (집기에는 안 쓴다)
	print(
		f'  추정 오차 {math.hypot(tx - block.x, ty - block.y) * 1000:.1f} mm, '
		f'{(math.degrees(block.yaw - tyaw) + 90) % 180 - 90:+.1f}° ({name})'
	)
	command = [
		'ros2', 'run', 'rospider_manipulation', 'arm_pick_node', '--ros-args'
	]
	for key, value in arguments.items():
		command += ['-p', f'{key}:={value}']
	result = subprocess.run(command, capture_output=True, text=True)
	if '완료' not in result.stdout + result.stderr:
		print((result.stdout + result.stderr)[-600:])
		return 1
	# 채점 (참값)
	bx, by, _, byaw = model_poses()[name]
	error = math.hypot(bx - place[0], by - place[1])
	error_yaw = (math.degrees(byaw - yaw) - args.yaw + 90) % 180 - 90
	print(
		f'{name} 놓인 자리 오차 {error * 1000:.1f} mm, yaw {error_yaw:+.1f}° '
		f'({"통과" if error <= 0.005 and abs(error_yaw) <= 5 else "실패"})'
	)
	return 0 if error <= 0.005 else 1


if __name__ == '__main__':
	sys.exit(main())
