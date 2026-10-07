#!/usr/bin/env python3
"""집기·놓기 액션 서버 — `/manipulation/pick`, `/manipulation/place`.

    ros2 run rospider_manipulation pick_server --ros-args -p use_sim_time:=true

`arm_pick_node`(13단계)를 띄워 둔 채 부른다 (`arm_runner`). 좌표는 goal의 `robot_pose`가
정한 틀이다 — `/perception/find_blocks`에 준 것과 같은 틀을 주면 찾은 좌표를 그대로 쓸 수 있다.
빈 `robot_pose`는 base_footprint 아래 바닥 틀 (x y yaw 0, z = stand_height).
"""
import sys
import threading
from typing import Final

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from rospider_interfaces.action import Pick, Place
from rospider_manipulation.arm_runner import close_arm, run_arm

NODE_NAME: Final[str] = 'pick_server'
ACTION_PICK: Final[str] = '/manipulation/pick'
ACTION_PLACE: Final[str] = '/manipulation/place'


def vector(values: tuple[float, ...]) -> str:
	"""`-p` 목록 문자열."""
	return '[' + ', '.join(str(float(v)) for v in values) + ']'


def robot_arguments(
	robot_pose: tuple[float, ...], stand_height: float
) -> dict:
	"""goal의 로봇 자세 → arm_pick_node 파라미터."""
	x, y, z, roll, pitch, yaw = (
		robot_pose or (0.0, 0.0, stand_height, 0.0, 0.0, 0.0)
	)
	return {
		'use_odom': 'false', 'robot_xy': vector((x, y)), 'robot_yaw': yaw,
		'base_height': z, 'robot_tilt': vector((roll, pitch)),
	}


def pick_arguments(goal: Pick.Goal, stand_height: float) -> dict:
	"""Pick goal → arm_pick_node 파라미터 (stage=pick)."""
	point = (goal.block.x, goal.block.y, goal.block.z)
	return {
		**robot_arguments(tuple(goal.robot_pose), stand_height),
		'stage': 'pick', 'target': vector(point), 'place': vector(point),
		'target_yaw': goal.yaw, 'grasp_model': goal.model,
	}


def place_arguments(goal: Place.Goal, stand_height: float) -> dict:
	"""Place goal → arm_pick_node 파라미터 (stage=place)."""
	point = (goal.place.x, goal.place.y, goal.place.z)
	return {
		**robot_arguments(tuple(goal.robot_pose), stand_height),
		'stage': 'place', 'target': vector(point), 'place': vector(point),
		'place_yaw': goal.yaw, 'grasp_model': goal.model,
	}


class PickServer(Node):
	"""Pick·Place 액션. 팔은 하나라 한 번에 하나만 한다."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)
		# ── 1) 파라미터 ──
		self.declare_parameter('stand_height', -0.048)  # arm_pick_node 기본
		# ── 2) 상태 ──
		self._lock = threading.Lock()
		# ── 3) 액션 ──
		group = ReentrantCallbackGroup()
		self._pick = ActionServer(
			self, Pick, ACTION_PICK, self.pick_callback, callback_group=group
		)
		self._place = ActionServer(
			self, Place, ACTION_PLACE, self.place_callback, callback_group=group
		)

	def _execute(
		self, handle: object, arguments: dict, result: object
	) -> object:
		"""팔을 한 번 돌려 결과를 채운다 (팔이 하나라 잠근다)."""
		with self._lock:
			is_ok, log = run_arm(arguments)
		result.success = is_ok
		result.message = log[-400:]
		if is_ok:
			handle.succeed()
		else:
			handle.abort()
		return result

	def pick_callback(self, handle: object) -> Pick.Result:
		"""블록 하나를 집어 든다."""
		stand = float(self.get_parameter('stand_height').value)
		handle.publish_feedback(Pick.Feedback(status='집는 중'))
		return self._execute(
			handle, pick_arguments(handle.request, stand), Pick.Result()
		)

	def place_callback(self, handle: object) -> Place.Result:
		"""든 블록을 놓는다."""
		stand = float(self.get_parameter('stand_height').value)
		handle.publish_feedback(Place.Feedback(status='놓는 중'))
		return self._execute(
			handle, place_arguments(handle.request, stand), Place.Result()
		)


def selftest() -> None:
	"""goal → 파라미터."""
	goal = Pick.Goal()
	goal.block.x, goal.block.y, goal.block.z = 0.2, 0.0, 0.0075
	goal.yaw, goal.model = 0.5, 'jenga_0'
	arguments = pick_arguments(goal, -0.048)
	assert arguments['stage'] == 'pick' and arguments['base_height'] == -0.048
	assert arguments['target'] == '[0.2, 0.0, 0.0075]'
	assert arguments['robot_xy'] == '[0.0, 0.0]'
	goal = Place.Goal()
	goal.robot_pose = [1.0, 2.0, -0.05, 0.0, 0.0, 1.5]
	arguments = place_arguments(goal, -0.048)
	assert arguments['robot_yaw'] == 1.5 and arguments['base_height'] == -0.05
	print('selftest OK')


def main(args: list[str] | None = None) -> int:
	"""노드 진입점."""
	if '--selftest' in sys.argv:
		selftest()
		return 0
	rclpy.init(args=args)
	node = PickServer()
	executor = MultiThreadedExecutor()
	executor.add_node(node)
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		close_arm()
		node.destroy_node()
		rclpy.try_shutdown()
	return 0


if __name__ == '__main__':
	sys.exit(main())
