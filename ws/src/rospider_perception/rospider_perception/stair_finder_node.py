"""단 찾기 노드 — 깊이 영상에서 앞 단의 거리·높이·모서리 각을 5 Hz로 낸다 (ADR-0017).

구독: 깊이 영상(32FC1, m, 앞 축 거리)·카메라 정보. TF로 카메라 → 몸 틀,
몸의 바닥 높이는 발끝 TF(``block_finder.feet_floor_z``).
발행: ``/stair/edge`` (geometry_msgs/Vector3Stamped — x 거리 m, y 높이 m,
z 몸을 돌릴 각 rad). 단이 없으면 안 낸다.

    ros2 run rospider_perception stair_finder_node \\
        --ros-args -p camera_frame:=depth_cam_link
    ros2 run rospider_perception stair_finder_node --once   # 한 번 찍고 출력
"""
import sys
from typing import Final

import numpy as np

from .block_finder import BASE_FRAME, feet_floor_z
from .stair_finder import Step, depth_to_points, find_step, height_map

TOPIC_DEPTH: Final[str] = '/depth_cam/depth/image_raw'
TOPIC_INFO: Final[str] = '/depth_cam/rgb/camera_info'
TOPIC_EDGE: Final[str] = '/stair/edge'
CAMERA_FRAME: Final[str] = 'depth_cam_link'  # 공식 스택 (예전 스택은 depth_cam_lens)
RATE_HZ: Final[float] = 5.0


def quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
	"""쿼터니언 → 회전 행렬."""
	return np.array([
		[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
		[2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
		[2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
	])


def decode_depth(msg: object) -> np.ndarray:
	"""sensor_msgs/Image(32FC1 또는 16UC1 mm) → (H, W) m."""
	if msg.encoding == '32FC1':
		depth = np.frombuffer(msg.data, np.float32)
		return depth.reshape(msg.height, msg.width).astype(float)
	if msg.encoding == '16UC1':
		raw = np.frombuffer(msg.data, np.uint16)
		return raw.reshape(msg.height, msg.width).astype(float) / 1000.0
	raise ValueError(f'모르는 깊이 인코딩 {msg.encoding}')


class StairFinderNode:
	"""깊이 영상을 받아 단을 찾고 발행한다."""

	def __init__(self, is_once: bool = False) -> None:
		import rclpy
		import tf2_ros
		from geometry_msgs.msg import Vector3Stamped
		from rclpy.node import Node
		from sensor_msgs.msg import CameraInfo, Image

		self.node = Node('stair_finder')
		self.node.declare_parameter('camera_frame', CAMERA_FRAME)
		self.node.declare_parameter('base_frame', BASE_FRAME)
		self.node.declare_parameter('min_height', 0.02)
		self.camera_frame = str(self.node.get_parameter('camera_frame').value)
		self.base_frame = str(self.node.get_parameter('base_frame').value)
		self.min_height = float(self.node.get_parameter('min_height').value)
		self.is_once = is_once
		self.depth = None
		self.info = None
		self.buffer = tf2_ros.Buffer()
		tf2_ros.TransformListener(self.buffer, self.node)
		self.node.create_subscription(Image, TOPIC_DEPTH, self._on_depth, 1)
		self.node.create_subscription(CameraInfo, TOPIC_INFO, self._on_info, 1)
		self.pub = self.node.create_publisher(Vector3Stamped, TOPIC_EDGE, 1)
		self.node.create_timer(1.0 / RATE_HZ, self._tick)
		self._rclpy = rclpy
		self._msg_type = Vector3Stamped

	def _on_depth(self, msg: object) -> None:
		self.depth = msg

	def _on_info(self, msg: object) -> None:
		self.info = msg

	def camera_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
		"""카메라 → 몸 회전과 카메라 원점(몸 틀, z는 발끝 바닥 기준). TF 없으면 None."""
		try:
			tr = self.buffer.lookup_transform(
				self.base_frame, self.camera_frame, self._rclpy.time.Time()
			).transform
		except Exception:  # noqa: BLE001 — TF 아직 없음
			return None
		q, t = tr.rotation, tr.translation
		rotation = quat_matrix(q.x, q.y, q.z, q.w)
		try:
			floor = feet_floor_z(self.buffer, self.base_frame)
		except Exception:  # noqa: BLE001 — 발끝 TF 없으면 몸 틀 원점을 바닥으로
			floor = 0.0
		origin = np.array([t.x, t.y, t.z - floor])
		return rotation, origin

	def detect(self) -> Step | None:
		"""지금 받은 깊이 영상에서 단을 찾는다."""
		if self.depth is None or self.info is None:
			return None
		pose = self.camera_pose()
		if pose is None:
			return None
		k = self.info.k
		points = depth_to_points(
			decode_depth(self.depth), (k[0], k[4], k[2], k[5]), pose)
		return find_step(height_map(points), self.min_height)

	def _tick(self) -> None:
		step = self.detect()
		if step is None:
			ready = self.depth is not None and self.info is not None
			if self.is_once and ready:
				print('단 없음')
				raise SystemExit(0)
			return
		msg = self._msg_type()
		msg.header.stamp = self.node.get_clock().now().to_msg()
		msg.header.frame_id = self.base_frame
		msg.vector.x, msg.vector.y, msg.vector.z = \
			step.distance, step.height, step.yaw
		self.pub.publish(msg)
		if self.is_once:
			print(f'단: 거리 {step.distance:.3f} m, 높이 {step.height:.3f} m, '
				f'돌 각 {np.degrees(step.yaw):+.1f}°, 줄 {step.lanes}')
			raise SystemExit(0)


def main() -> None:
	"""노드 실행. ``--once``면 한 번 찾고 끝낸다."""
	import rclpy

	once = '--once' in sys.argv
	argv = [a for a in sys.argv if a != '--once']
	rclpy.init(args=argv)
	finder = StairFinderNode(is_once=once)
	try:
		rclpy.spin(finder.node)
	except SystemExit:
		pass
	finally:
		finder.node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
