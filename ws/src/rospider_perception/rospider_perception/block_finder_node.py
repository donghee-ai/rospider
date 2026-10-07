#!/usr/bin/env python3
"""블록 찾기 서비스 — `/perception/find_blocks` (rospider_interfaces/FindBlocks).

    ros2 run rospider_perception block_finder_node \
        --ros-args -p use_sim_time:=true
    ros2 service call /perception/find_blocks \
        rospider_interfaces/srv/FindBlocks "{mode: near, move_arm: true}"

`block_finder`의 함수(find_blocks·coarse_blocks·square_pose)를 그대로 부른다. 결과는 요청의
`robot_pose`가 정한 틀이다 (부르는 쪽의 위치 추정 틀). 빈 배열이면 base_footprint 아래 바닥 틀.
`move_arm`이면 모드별 보기 자세로 팔을 옮기고 기다린 뒤 찍는다.
"""
import sys
import time
from typing import Final

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose2D
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rospider_interfaces.srv import FindBlocks
from rospider_perception import block_finder

NODE_NAME: Final[str] = 'block_finder_node'
SERVICE: Final[str] = '/perception/find_blocks'
TOPIC_ARM: Final[str] = '/arm_controller/joint_trajectory'
ARM_JOINTS: Final = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')


class BlockFinderNode(Node):
	"""FindBlocks 서비스 하나."""

	def __init__(self, context: Context) -> None:
		super().__init__(NODE_NAME, context=context)
		# ── 1) 파라미터 ──
		self.declare_parameter(
			'near_joints', [0.0, 0.489, -1.344, -2.077, 0.0]
		)  # vision_pick.OBSERVE_JOINTS: 앞 0.09~0.34 m
		self.declare_parameter(
			'far_joints', [0.0, 0.0, -0.2, -2.0, 0.0]
		)  # scatter_task.SCAN_JOINTS: 바닥 0.39~2.2 m
		self.declare_parameter('arm_seconds', 2.0)  # 팔 옮기는 시간
		self.declare_parameter('settle_seconds', 1.0)  # 옮긴 뒤 흔들림
		# 서 있을 때 base_footprint 높이 (바닥 위, 공식 기본 자세) — arm_pick_node와 같다
		self.declare_parameter('stand_height', -0.048)
		# ── 3) Pub / 서비스 ──
		self._arm_pub = self.create_publisher(JointTrajectory, TOPIC_ARM, 10)
		self._service = self.create_service(
			FindBlocks, SERVICE, self.find_callback
		)

	def move_arm(self, joints: list[float]) -> None:
		"""보기 자세로 팔을 옮기고 기다린다."""
		seconds = float(self.get_parameter('arm_seconds').value)
		trajectory = JointTrajectory(joint_names=list(ARM_JOINTS))
		trajectory.points = [JointTrajectoryPoint(
			positions=[float(v) for v in joints],
			time_from_start=Duration(sec=int(seconds),
				nanosec=int(seconds % 1 * 1e9))
		)]
		self._arm_pub.publish(trajectory)
		time.sleep(seconds + float(self.get_parameter('settle_seconds').value))

	def find_callback(
		self, request: FindBlocks.Request, response: FindBlocks.Response
	) -> FindBlocks.Response:
		"""찍어서 찾는다."""
		mode = request.mode
		if mode not in ('near', 'far', 'square'):
			response.message = f'모르는 mode: {mode}'
			return response
		if request.move_arm:
			name = 'far_joints' if mode == 'far' else 'near_joints'
			self.move_arm(list(self.get_parameter(name).value))
		pose = tuple(request.robot_pose) or (
			0.0, 0.0, float(self.get_parameter('stand_height').value),
			0.0, 0.0, 0.0
		)
		rgb, intrinsics, camera = block_finder.capture(lambda: pose)
		if mode == 'near':
			found = block_finder.find_blocks(rgb, intrinsics, camera)
			blocks = [(b.x, b.y, b.yaw, b.layer) for b in found]
		elif mode == 'far':
			coarse = block_finder.coarse_blocks(rgb, intrinsics, camera)
			blocks = [(x, y, yaw or 0.0, 0) for x, y, yaw in coarse]
		else:
			square = block_finder.square_pose(
				rgb, intrinsics, camera, request.expected_yaw
			)
			blocks = [(*square, 0)] if square else []
		response.blocks = [
			Pose2D(x=x, y=y, theta=yaw) for x, y, yaw, _ in blocks
		]
		response.layers = [int(layer) for *_, layer in blocks]
		response.success = True
		response.message = f'{len(blocks)}개'
		return response


def main(args: list[str] | None = None) -> int:
	"""노드 진입점. 서비스 노드는 따로 만든 context에 띄운다 —
	`block_finder.capture()`가 기본 context를 init·shutdown하기 때문이다.
	"""
	context = Context()
	rclpy.init(args=args, context=context)
	node = BlockFinderNode(context)
	executor = SingleThreadedExecutor(context=context)
	executor.add_node(node)
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		context.try_shutdown()
	return 0


if __name__ == '__main__':
	sys.exit(main())
