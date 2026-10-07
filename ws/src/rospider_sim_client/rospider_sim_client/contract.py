"""시뮬 백엔드 계약의 이름과 변환 — Gazebo·Isaac 시뮬 서비스 노드가 같이 쓴다.

백엔드는 모델 자세 묶음을 `tf2_msgs/TFMessage`(child_frame_id = 모델 이름, 월드 틀)로
`/sim/pose_info`에 낸다. 그 메시지를 계약 토픽 두 개로 바꾸는 것이 여기 있다.
"""
from typing import Final

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

from rospider_interfaces.msg import ModelPoses

TOPIC_POSE_INFO: Final[str] = '/sim/pose_info'
TOPIC_GROUND_TRUTH: Final[str] = '/sim/ground_truth'
TOPIC_MODEL_POSES: Final[str] = '/sim/model_poses'
SERVICE_SET_POSE: Final[str] = '/sim/set_model_pose'
SERVICE_GRASP: Final[str] = '/sim/grasp_assist'
WORLD_FRAME: Final[str] = 'world'
ROBOT_FRAME: Final[str] = 'base_footprint'


def pose_info_to_contract(
	msg: TFMessage, robot: str, stamp: object
) -> tuple[Odometry | None, ModelPoses]:
	"""모델 자세 묶음 → (로봇 참값 또는 None, 모델 자세 목록).

	같은 이름이 여러 번 오면 첫 것만 쓴다 (Gazebo는 모델 뒤에 링크가 온다).
	"""
	poses = ModelPoses()
	poses.header.stamp = stamp
	poses.header.frame_id = WORLD_FRAME
	truth = None
	for transform in msg.transforms:
		name = transform.child_frame_id
		if not name or name in poses.names:
			continue
		pose = Pose()
		pose.position.x = transform.transform.translation.x
		pose.position.y = transform.transform.translation.y
		pose.position.z = transform.transform.translation.z
		pose.orientation = transform.transform.rotation
		poses.names.append(name)
		poses.poses.append(pose)
		if name == robot:
			truth = Odometry()
			truth.header = poses.header
			truth.child_frame_id = ROBOT_FRAME
			truth.pose.pose = pose
	return truth, poses


def selftest() -> None:
	"""중복 이름은 첫 것만, 로봇은 참값으로."""
	from builtin_interfaces.msg import Time
	from geometry_msgs.msg import TransformStamped
	msg = TFMessage()
	for name, x in (('rospider', 1.0), ('jenga_0', 2.0), ('rospider', 9.0)):
		transform = TransformStamped()
		transform.child_frame_id = name
		transform.transform.translation.x = x
		msg.transforms.append(transform)
	truth, poses = pose_info_to_contract(msg, 'rospider', Time())
	assert list(poses.names) == ['rospider', 'jenga_0']
	assert truth is not None and truth.pose.pose.position.x == 1.0
	print('selftest OK')


if __name__ == '__main__':
	selftest()
