"""시뮬 참값·순간이동·파지 보조 클라이언트 — 백엔드 계약(/sim/*)만 쓴다.

Gazebo(`rospider_gazebo sim_services_node`)든 Isaac(`rospider_isaac` 브리지)이든
같은 이름을 내므로 이 모듈은 시뮬레이터를 모른다. **채점·참값 판·진단·시험 배치에만** 쓴다 — 실기체에는
이 토픽·서비스가 없다.

    from rospider_sim_client.sim_client import (
        model_poses, robot_state, set_pose)

부를 때마다 **부른 뒤에 도착한** 메시지를 돌려준다 (예전 `ign topic -e -n 1`과 같은 뜻).
노드는 처음 부를 때 따로 만든 context에 한 번 띄워 둔다 (호출하는 쪽의 rclpy와 섞이지 않게).
"""
import math
import time
from typing import Final

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry

from rospider_interfaces.msg import ModelPoses
from rospider_interfaces.srv import GraspAssist, SetModelPose
from rospider_sim_client.contract import (
	SERVICE_GRASP, SERVICE_SET_POSE, TOPIC_GROUND_TRUTH, TOPIC_MODEL_POSES
)

TIMEOUT: Final[float] = 20.0  # s (시뮬이 느릴 때도 기다린다)

State = tuple[float, float, float, float, float, float]
_CLIENT: dict = {}


def quaternion_to_rpy(
	x: float, y: float, z: float, w: float
) -> tuple[float, float, float]:
	"""쿼터니언 → (roll, pitch, yaw) [rad]."""
	roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
	pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
	yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
	return roll, pitch, yaw


def _node() -> dict:
	"""클라이언트 노드를 한 번 띄워 둔다."""
	if _CLIENT:
		return _CLIENT
	import rclpy
	from rclpy.context import Context
	from rclpy.executors import SingleThreadedExecutor
	from rclpy.node import Node

	context = Context()
	rclpy.init(context=context)
	node = Node('rospider_sim_client', context=context)
	executor = SingleThreadedExecutor(context=context)
	executor.add_node(node)
	state = _CLIENT  # 콜백이 고치는 것과 읽는 것이 같은 딕셔너리여야 한다
	state.update(node=node, executor=executor, truth=None, poses=None,
		truth_count=0, poses_count=0)

	def on_truth(msg: Odometry) -> None:
		state['truth'], state['truth_count'] = msg, state['truth_count'] + 1

	def on_poses(msg: ModelPoses) -> None:
		state['poses'], state['poses_count'] = msg, state['poses_count'] + 1

	node.create_subscription(Odometry, TOPIC_GROUND_TRUTH, on_truth, 1)
	node.create_subscription(ModelPoses, TOPIC_MODEL_POSES, on_poses, 1)
	state['set_pose'] = node.create_client(SetModelPose, SERVICE_SET_POSE)
	state['grasp'] = node.create_client(GraspAssist, SERVICE_GRASP)
	return _CLIENT


def _fresh(key: str):  # noqa: ANN202 — Odometry | ModelPoses
	"""부른 뒤에 도착한 메시지 하나를 기다린다."""
	client = _node()
	start = client[f'{key}_count']
	end = time.monotonic() + TIMEOUT
	while client[f'{key}_count'] == start:
		if time.monotonic() > end:
			raise RuntimeError(f'시뮬 참값({key})이 안 온다 — 백엔드가 떠 있나')
		client['executor'].spin_once(timeout_sec=0.05)
	return client[key]


def robot_state() -> State:
	"""로봇 참값 (x, y, z, roll, pitch, yaw) [m, rad], 월드 틀."""
	pose = _fresh('truth').pose.pose
	q = pose.orientation
	roll, pitch, yaw = quaternion_to_rpy(q.x, q.y, q.z, q.w)
	p = pose.position
	return p.x, p.y, p.z, roll, pitch, yaw


def model_poses() -> dict[str, tuple[float, float, float, float]]:
	"""모델 이름 → (x, y, z, yaw), 월드 틀."""
	msg = _fresh('poses')
	result = {}
	for name, pose in zip(msg.names, msg.poses):
		q = pose.orientation
		yaw = quaternion_to_rpy(q.x, q.y, q.z, q.w)[2]
		result[name] = (pose.position.x, pose.position.y, pose.position.z, yaw)
	return result


def _call(key: str, request):  # noqa: ANN001, ANN202 — 서비스 요청·응답
	"""서비스를 부르고 응답을 기다린다."""
	client = _node()
	service = client[key]
	if not service.wait_for_service(timeout_sec=TIMEOUT):
		raise RuntimeError(f'시뮬 서비스 {service.srv_name}가 없다')
	future = service.call_async(request)
	end = time.monotonic() + TIMEOUT
	while not future.done():
		if time.monotonic() > end:
			raise RuntimeError(f'{service.srv_name} 응답이 없다')
		client['executor'].spin_once(timeout_sec=0.05)
	return future.result()


def set_pose(
	name: str,
	position: tuple[float, float, float],
	yaw: float = 0.0,
	orientation: tuple[float, float, float, float] | None = None,
) -> None:
	"""모델을 월드 자세로 순간이동한다 (시험 배치용). 실패하면 RuntimeError.

	orientation (x, y, z, w)을 주면 yaw 대신 그 방향으로 (기울인 체커보드 등).
	"""
	request = SetModelPose.Request()
	request.name = name
	pose = Pose()
	pose.position.x, pose.position.y, pose.position.z = position
	if orientation is None:
		orientation = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
	q = pose.orientation
	q.x, q.y, q.z, q.w = orientation
	request.pose = pose
	response = _call('set_pose', request)
	if not response.success:
		raise RuntimeError(f'{name} 순간이동 실패: {response.message}')


def grasp_assist(model: str, is_attached: bool) -> bool:
	"""파지 보조를 붙이거나(True) 푼다. 성공이면 True."""
	request = GraspAssist.Request()
	request.model, request.attach = model, is_attached
	return bool(_call('grasp', request).success)


def selftest() -> None:
	"""쿼터니언 변환을 본다."""
	yaw = 1.0
	roll, pitch, got = quaternion_to_rpy(0.0, 0.0, math.sin(yaw / 2),
		math.cos(yaw / 2))
	assert abs(got - yaw) < 1e-12 and abs(roll) < 1e-12 and abs(pitch) < 1e-12
	print('selftest OK')


if __name__ == '__main__':
	selftest()
