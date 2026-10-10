#!/usr/bin/env python3
"""Gazebo 백엔드의 시뮬 서비스: 참값·순간이동·파지 보조 (백엔드 계약).

    /world/<world>/pose/info ─(브리지)→ /sim/pose_info ─→ 이 노드
        ─→ /sim/ground_truth, /sim/model_poses
    /sim/set_model_pose (SetModelPose.srv)
        → ign service /world/<world>/set_pose
    /sim/grasp_assist (GraspAssist.srv)
        → ign topic /rospider/<model>/attach|detach

작업 코드는 시뮬레이터를 모르고 이 이름만 쓴다 (`rospider_sim_client`). Isaac 브리지가
같은 이름을 낸다. 참값은 채점·참값 판·진단에만 쓴다 — 실기체에는 없다.

파지 보조는 ROS → GZ 브리지를 거치지 않고 `ign topic -p`로 직접 보낸다. 브리지
발행기와 플러그인 사이 연결이 한 토픽에서만 끊겨, 놓은 블록이 손에 붙은 채 남은
적이 있다 (docs/2-우리가한것/실행방법/ko/SIMULATION.md 막힌 곳 123). 한 번에 0.9 s.
`ign topic -p`도 가끔 닿지 않아(종료 코드는 0) 플러그인 상태(`/rospider/<model>/state`,
브리지로 받음)가 바뀌었는지 보고, 안 바뀌면 다시 보낸다. 중복 요청은 플러그인이 무시한다.
"""
import math
import subprocess
import sys
import time
from typing import Final

import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from rospider_interfaces.msg import ModelPoses
from rospider_interfaces.srv import GraspAssist, SetModelPose
from rospider_sim_client.contract import (
	SERVICE_GRASP, SERVICE_SET_POSE, TOPIC_GROUND_TRUTH, TOPIC_MODEL_POSES,
	TOPIC_POSE_INFO, pose_info_to_contract
)

NODE_NAME: Final[str] = 'sim_services_node'
TOPIC_GRASP: Final[str] = '/rospider/{model}/{action}'  # urdf graspable 매크로
CLI_TIMEOUT: Final[float] = 10.0  # s
GRASP_CONFIRM: Final[float] = 1.5  # s, 보낸 뒤 상태가 바뀌기를 기다리는 시간
GRASP_TRIES: Final[int] = 3


def set_pose_request(name: str, pose: Pose) -> str:
	"""`ign service .../set_pose`의 요청 문자열."""
	p, q = pose.position, pose.orientation
	return (
		f'name: "{name}", position: {{x: {p.x}, y: {p.y}, z: {p.z}}}, '
		f'orientation: {{x: {q.x}, y: {q.y}, z: {q.z}, w: {q.w}}}'
	)


class SimServicesNode(Node):
	"""참값을 내고 순간이동·파지 보조 요청을 Gazebo에 넘긴다."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)
		# ── 1) 파라미터 ──
		self.declare_parameter('world', 'rospider')
		self.declare_parameter('robot_model', 'rospider')
		# 파지 보조 플러그인이 있는 모델 (상태 토픽을 미리 듣는다)
		self.declare_parameter('grasp_models', [''])
		self._world = self.get_parameter('world').value
		self._robot = self.get_parameter('robot_model').value
		models = [m for m in self.get_parameter('grasp_models').value if m]

		# ── 2) 상태 ──
		self._grasp_state: dict[str, str] = {}  # 모델 → 'attached'|'detached'

		# ── 3) Pub / Sub / 서비스 ──
		group = ReentrantCallbackGroup()  # 서비스가 0.9 s 막혀도 참값은 계속
		self._truth_pub = self.create_publisher(
			Odometry, TOPIC_GROUND_TRUTH, 10
		)
		self._poses_pub = self.create_publisher(
			ModelPoses, TOPIC_MODEL_POSES, 10
		)
		self._pose_sub = self.create_subscription(
			TFMessage, TOPIC_POSE_INFO, self.pose_info_callback, 10
		)
		self._set_pose_srv = self.create_service(
			SetModelPose, SERVICE_SET_POSE, self.set_pose_callback,
			callback_group=group
		)
		self._grasp_srv = self.create_service(
			GraspAssist, SERVICE_GRASP, self.grasp_callback,
			callback_group=group
		)
		self._state_subs = [
			self.create_subscription(
				String, TOPIC_GRASP.format(model=model, action='state'),
				lambda msg, model=model: self._grasp_state.__setitem__(
					model, msg.data
				),
				10, callback_group=group
			) for model in models
		]

	def pose_info_callback(self, msg: TFMessage) -> None:
		"""gz 모델 자세 묶음 → /sim/model_poses, 로봇은 /sim/ground_truth."""
		stamp = self.get_clock().now().to_msg()
		truth, poses = pose_info_to_contract(msg, self._robot, stamp)
		if truth is not None:
			self._truth_pub.publish(truth)
		self._poses_pub.publish(poses)

	def set_pose_callback(
		self, request: SetModelPose.Request, response: SetModelPose.Response
	) -> SetModelPose.Response:
		"""모델 하나를 순간이동한다."""
		result = subprocess.run(
			[
				'ign', 'service', '-s', f'/world/{self._world}/set_pose',
				'--reqtype', 'ignition.msgs.Pose',
				'--reptype', 'ignition.msgs.Boolean', '--timeout', '3000',
				'--req', set_pose_request(request.name, request.pose)
			],
			capture_output=True, text=True, timeout=CLI_TIMEOUT, check=False
		)
		response.success = result.returncode == 0 and 'true' in result.stdout
		response.message = (result.stdout + result.stderr).strip()[-200:]
		return response

	def grasp_callback(
		self, request: GraspAssist.Request, response: GraspAssist.Response
	) -> GraspAssist.Response:
		"""파지 보조를 붙이거나 푼다 (GZ로 직접, 상태가 바뀔 때까지).

		상태 토픽을 한 번도 못 받은 모델이면 보내기만 하고 종료 코드로 판단한다.
		"""
		action = 'attach' if request.attach else 'detach'
		want = 'attached' if request.attach else 'detached'
		topic = TOPIC_GRASP.format(model=request.model, action=action)
		for attempt in range(1, GRASP_TRIES + 1):
			result = subprocess.run(
				[
					'ign', 'topic', '-t', topic, '-m', 'ignition.msgs.Empty',
					'-p', ' '
				],
				capture_output=True, text=True, timeout=CLI_TIMEOUT, check=False
			)
			response.success = result.returncode == 0
			response.message = result.stderr.strip()[-200:]
			if request.model not in self._grasp_state:
				return response
			end = time.monotonic() + GRASP_CONFIRM
			while time.monotonic() < end:
				if self._grasp_state[request.model] == want:
					if attempt > 1:
						self.get_logger().warn(
							f'{request.model} {action}: {attempt}번째에 먹었다'
						)
					return response
				time.sleep(0.05)
		response.success = False
		response.message = f'{request.model} {action}: 상태가 안 바뀜'
		self.get_logger().error(response.message)
		return response


def selftest() -> None:
	"""요청 문자열을 본다."""
	pose = Pose()
	pose.position.x, pose.position.z = 0.5, 0.0075
	yaw = math.pi / 2
	pose.orientation.z = math.sin(yaw / 2)
	pose.orientation.w = math.cos(yaw / 2)
	text = set_pose_request('jenga_0', pose)
	assert text.startswith('name: "jenga_0", position: {x: 0.5, y: 0.0')
	assert 'w: 0.7071' in text
	print('selftest OK')


def main(args: list[str] | None = None) -> int:
	"""노드 진입점."""
	if '--selftest' in sys.argv:
		selftest()
		return 0
	rclpy.init(args=args)
	node = SimServicesNode()
	executor = MultiThreadedExecutor()
	executor.add_node(node)
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
	return 0


if __name__ == '__main__':
	sys.exit(main())
