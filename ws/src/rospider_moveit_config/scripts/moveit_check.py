#!/usr/bin/env python3
"""MoveIt으로 팔을 계획·실행해 보고 도착 오차를 잰다 (회의 4-5).

    ros2 launch rospider_moveit_config move_group.launch.py   # 시뮬 백엔드가 떠 있을 때
    ros2 run rospider_moveit_config moveit_check.py --count 10

목표 두 종류:
- 무작위 관절 목표 (가동 범위 안, `/check_state_validity`로 충돌 없는 것만)
- 바닥 블록 집기 자세 — `rospider_manipulation arm_ik`가 손끝이 아래를 향하게 푼 관절각
  (팔이 5축이라 MoveIt IK는 위치만 맞춘다. 방향이 중요한 집기는 우리 IK로 풀고 MoveIt은
  충돌 없는 관절 공간 길만 찾는다)

통과: 계획·실행 성공, 끝 관절각이 목표 0.03 rad 안.
"""
import argparse
import random
import sys
import time
from typing import Final

GROUP: Final[str] = 'arm'
JOINTS: Final[tuple[str, ...]] = (
	'joint1', 'joint2', 'joint3', 'joint4', 'joint5'
)
SAMPLE_LIMIT: Final[float] = 1.5  # rad, 무작위 목표 범위 (가동 범위 ±2.09 안)
TOLERANCE: Final[float] = 0.03  # rad
ACTION: Final[str] = '/move_action'
VALIDITY: Final[str] = '/check_state_validity'
# 바닥 블록을 잡을 공구점 (base_footprint 기준 m). 서 있으면 base_footprint가 바닥 0.048 m
# 아래라 z = 0.048 + 블록 중심 0.0075 + 잡는 높이 0.019 (arm_pick_node 기본값)
PICK_Z: Final[float] = 0.0745
PICK_TARGETS: Final = (
	(0.20, 0.0, PICK_Z), (0.17, 0.08, PICK_Z), (0.17, -0.08, PICK_Z)
)


def pick_goals() -> list[list[float]]:
	"""arm_ik로 손끝이 아래를 향한 집기 관절각."""
	import math
	from rospider_manipulation import arm_ik
	goals = []
	for target in PICK_TARGETS:
		joints, _ = arm_ik.solve(
			arm_ik.to_shoulder(target), preferred_pitch=math.pi, tool=0.082
		)
		if joints is not None:
			goals.append([float(j) for j in joints])
	return goals


def main(argv: list[str] | None = None) -> int:
	"""계획·실행하고 결과 표를 찍는다. 다 통과하면 0."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--count', type=int, default=10, help='무작위 목표 수')
	parser.add_argument('--seed', type=int, default=1)
	args = parser.parse_args(argv)

	import rclpy
	from moveit_msgs.action import MoveGroup
	from moveit_msgs.msg import Constraints, JointConstraint, RobotState
	from moveit_msgs.srv import GetStateValidity
	from rclpy.action import ActionClient
	from rclpy.node import Node
	from sensor_msgs.msg import JointState

	rclpy.init()
	node = Node('moveit_check')
	state: dict = {}
	node.create_subscription(
		JointState, '/joint_states', lambda m: state.update(joints=m), 10
	)
	action = ActionClient(node, MoveGroup, ACTION)
	validity = node.create_client(GetStateValidity, VALIDITY)
	if not action.wait_for_server(timeout_sec=60.0):
		print('move_group 액션이 없다 — move_group.launch.py를 띄울 것')
		return 1
	validity.wait_for_service(timeout_sec=30.0)
	while 'joints' not in state:
		rclpy.spin_once(node, timeout_sec=0.1)

	def wait(future: object, seconds: float) -> object:
		end = time.monotonic() + seconds
		while not future.done() and time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.05)
		return future.result() if future.done() else None

	def is_valid(goal: list[float]) -> bool:
		joint_state = state['joints']
		positions = dict(zip(joint_state.name, joint_state.position))
		positions.update(zip(JOINTS, goal))
		request = GetStateValidity.Request()
		request.group_name = GROUP
		request.robot_state = RobotState()
		request.robot_state.joint_state.name = list(positions)
		request.robot_state.joint_state.position = list(positions.values())
		response = wait(validity.call_async(request), 10.0)
		return bool(response and response.valid)

	rng = random.Random(args.seed)
	goals = []
	while len(goals) < args.count:
		goal = [rng.uniform(-SAMPLE_LIMIT, SAMPLE_LIMIT) for _ in JOINTS]
		if is_valid(goal):
			goals.append(('무작위', goal))
	goals += [('집기', goal) for goal in pick_goals()]

	passed = 0
	for index, (kind, goal) in enumerate(goals, start=1):
		request = MoveGroup.Goal()
		plan = request.request
		plan.group_name = GROUP
		plan.num_planning_attempts = 5
		plan.allowed_planning_time = 5.0
		plan.max_velocity_scaling_factor = 0.5
		plan.max_acceleration_scaling_factor = 0.5
		constraints = Constraints()
		for name, value in zip(JOINTS, goal):
			constraint = JointConstraint()
			constraint.joint_name, constraint.position = name, value
			constraint.tolerance_above = constraint.tolerance_below = 0.01
			constraint.weight = 1.0
			constraints.joint_constraints.append(constraint)
		plan.goal_constraints = [constraints]
		request.planning_options.plan_only = False
		handle = wait(action.send_goal_async(request), 30.0)
		result = wait(handle.get_result_async(), 120.0) if handle else None
		code = result.result.error_code.val if result else None
		time.sleep(1.0)
		for _ in range(20):
			rclpy.spin_once(node, timeout_sec=0.05)
		now = dict(zip(state['joints'].name, state['joints'].position))
		error = max(abs(now[name] - value) for name, value in zip(JOINTS, goal))
		is_ok = code == 1 and error < TOLERANCE
		passed += is_ok
		print(
			f'{"PASS" if is_ok else "FAIL"} {index:2d} {kind} '
			f'목표 {[round(v, 2) for v in goal]} 결과 {code} '
			f'오차 {error:.3f} rad', flush=True
		)
	print(f'{passed}/{len(goals)} 통과')
	node.destroy_node()
	rclpy.try_shutdown()
	return 0 if passed == len(goals) else 1


if __name__ == '__main__':
	sys.exit(main())
