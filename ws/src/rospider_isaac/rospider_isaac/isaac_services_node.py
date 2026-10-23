#!/usr/bin/env python3
"""Isaac 백엔드의 시뮬 서비스: 참값·순간이동·파지 보조 (백엔드 계약).

Isaac 브리지(`tools/isaac_bridge.py`)는 Isaac의 Python 3.12에서 돌아 우리 메시지
(`rospider_interfaces`, 3.10용으로 빌드)를 못 쓴다. 그래서 브리지는 표준 메시지로만
말하고, 이 노드가 계약 이름으로 바꾼다 (Gazebo의 `sim_services_node`와 같은 자리).

    브리지 ─/sim/pose_info (TFMessage)→ 이 노드 ─→ /sim/ground_truth, /sim/model_poses
    /sim/set_model_pose ─→ /sim/isaac/set_pose (TFMessage) ─→ 브리지
    /sim/grasp_assist   ─→ /sim/isaac/grasp (String "attach jenga_0") ─→ 브리지
    브리지가 처리하면 /sim/isaac/done에 같은 글을 되돌린다 ("set_pose jenga_0")
"""
import sys
import threading
from typing import Final

import rclpy
from geometry_msgs.msg import TransformStamped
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
	TOPIC_POSE_INFO, WORLD_FRAME, pose_info_to_contract
)

NODE_NAME: Final[str] = 'isaac_services_node'
TOPIC_SET_POSE: Final[str] = '/sim/isaac/set_pose'
TOPIC_GRASP: Final[str] = '/sim/isaac/grasp'
TOPIC_DONE: Final[str] = '/sim/isaac/done'
REPLY_TIMEOUT: Final[float] = 10.0  # s (Isaac이 느릴 때도 기다린다)


class IsaacServicesNode(Node):
	"""참값을 내고 순간이동·파지 보조 요청을 Isaac 브리지에 넘긴다."""

	def __init__(self) -> None:
		super().__init__(NODE_NAME)
		# ── 1) 파라미터 ──
		self.declare_parameter('robot_model', 'rospider')
		self._robot = self.get_parameter('robot_model').value

		# ── 2) 상태 ── 기다리는 요청 글 → 끝났을 때 세울 깃발
		self._waiting: dict[str, threading.Event] = {}
		self._lock = threading.Lock()

		# ── 3) Pub / Sub / 서비스 ──
		group = ReentrantCallbackGroup()  # 서비스가 기다리는 동안 done을 받는다
		self._truth_pub = self.create_publisher(
			Odometry, TOPIC_GROUND_TRUTH, 10
		)
		self._poses_pub = self.create_publisher(
			ModelPoses, TOPIC_MODEL_POSES, 10
		)
		self._set_pose_pub = self.create_publisher(
			TFMessage, TOPIC_SET_POSE, 10
		)
		self._grasp_pub = self.create_publisher(String, TOPIC_GRASP, 10)
		self._pose_sub = self.create_subscription(
			TFMessage, TOPIC_POSE_INFO, self.pose_info_callback, 10
		)
		self._done_sub = self.create_subscription(
			String, TOPIC_DONE, self.done_callback, 10, callback_group=group
		)
		self._set_pose_srv = self.create_service(
			SetModelPose, SERVICE_SET_POSE, self.set_pose_callback,
			callback_group=group
		)
		self._grasp_srv = self.create_service(
			GraspAssist, SERVICE_GRASP, self.grasp_callback,
			callback_group=group
		)

	def pose_info_callback(self, msg: TFMessage) -> None:
		"""Isaac 모델 자세 묶음 → 계약 토픽 둘."""
		# 브리지가 실은 시뮬 시각을 쓴다. 노드 시계(/clock 구독)는 수신이 몰려
		# 참값 stamp가 1 s 단위로 뭉쳤다(실험-0026 10-18). 없으면 예전처럼 노드 시계
		stamp = self.get_clock().now().to_msg()
		if msg.transforms and (
			msg.transforms[0].header.stamp.sec
			or msg.transforms[0].header.stamp.nanosec
		):
			stamp = msg.transforms[0].header.stamp
		truth, poses = pose_info_to_contract(msg, self._robot, stamp)
		if truth is not None:
			self._truth_pub.publish(truth)
		self._poses_pub.publish(poses)

	def done_callback(self, msg: String) -> None:
		"""브리지가 끝낸 요청의 깃발을 세운다."""
		with self._lock:
			event = self._waiting.get(msg.data)
		if event is not None:
			event.set()

	def _request(self, key: str, send: object) -> bool:
		"""요청을 보내고 브리지가 같은 글을 되돌릴 때까지 기다린다."""
		event = threading.Event()
		with self._lock:
			self._waiting[key] = event
		send()
		is_done = event.wait(REPLY_TIMEOUT)
		with self._lock:
			self._waiting.pop(key, None)
		return is_done

	def set_pose_callback(
		self, request: SetModelPose.Request, response: SetModelPose.Response
	) -> SetModelPose.Response:
		"""모델 하나를 순간이동한다."""
		transform = TransformStamped()
		transform.header.frame_id = WORLD_FRAME
		transform.child_frame_id = request.name
		p, q = request.pose.position, request.pose.orientation
		transform.transform.translation.x = p.x
		transform.transform.translation.y = p.y
		transform.transform.translation.z = p.z
		transform.transform.rotation = q
		message = TFMessage(transforms=[transform])
		response.success = self._request(
			f'set_pose {request.name}',
			lambda: self._set_pose_pub.publish(message)
		)
		response.message = '' if response.success else 'Isaac 브리지 응답 없음'
		return response

	def grasp_callback(
		self, request: GraspAssist.Request, response: GraspAssist.Response
	) -> GraspAssist.Response:
		"""파지 보조를 붙이거나 푼다 (손목 link5 ↔ 블록 고정 관절)."""
		action = 'attach' if request.attach else 'detach'
		text = f'{action} {request.model}'
		response.success = self._request(
			text, lambda: self._grasp_pub.publish(String(data=text))
		)
		response.message = '' if response.success else 'Isaac 브리지 응답 없음'
		return response


def main(args: list[str] | None = None) -> int:
	"""노드 진입점."""
	rclpy.init(args=args)
	node = IsaacServicesNode()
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
