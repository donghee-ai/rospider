"""Aurora930 깊이 카메라 드라이버 대역 — 시뮬 영상을 공식 드라이버 토픽
모양으로.

공식은 ``deptrum-ros-driver-aurora930``를
``peripherals/launch/include/aurora930.launch.py`` 설정으로 띄운다
(``align_mode: True`` — 깊이를 컬러에 맞춤, 깊이 150~4000 mm만, 토픽은
``/depth_cam/*``로 remap). 그 드라이버 소스는 공식 저장소에 없어 아래는
**공식 예제 코드가 받는 모양**에서 정했다.

토픽 — 모양 — 근거

- ``/depth_cam/rgb/image_raw`` — rgb8, 프레임 ``rgb_camera_link``
  — 공식 정적 TF (depth_cam_link → rgb_camera_link, 광학 축)
- ``/depth_cam/rgb/camera_info`` — 시뮬 내부 행렬
- ``/depth_cam/depth/image_raw`` — **16UC1, mm**, 150 mm 미만·4000 mm
  넘음·없음 = 0 — 공식 예제가 uint16 mm로 읽는다 (track_and_grab 등)
- ``/depth_cam/depth/camera_info`` — 컬러와 같은 행렬, 프레임
  ``depth_camera_link`` — align_mode라 깊이가 컬러 격자에 있다.
  실물 IR 행렬은 미확인

시뮬 카메라(gz)는 ``depth_cam_lens``(시뮬 URDF에서 덧붙인 링크)에 달려
깊이를 m(32FC1)로 낸다. IR 영상·포인트클라우드(``/depth_cam/ir/image``,
``/depth_cam/points2``)는 아직 내지 않는다.
"""
from typing import Final

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from rospider_virtual_hw import topics

DEPTH_MIN_MM: Final[int] = 150
DEPTH_MAX_MM: Final[int] = 4000
RGB_FRAME: Final[str] = 'rgb_camera_link'
DEPTH_FRAME: Final[str] = 'depth_camera_link'
FRAME_MEMORY: Final[int] = 16  # 기억할 최근 프레임 수


def depth_to_mm(msg: Image) -> Image:  # stamp은 부르는 쪽이 찍는다
	"""32FC1 m → 16UC1 mm (드라이버 거리 필터 포함)."""
	meters = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(
		msg.height, msg.width
	)
	with np.errstate(invalid='ignore'):
		mm = np.where(np.isfinite(meters), np.round(meters * 1000.0), 0.0)
	mm[(mm < DEPTH_MIN_MM) | (mm > DEPTH_MAX_MM)] = 0
	out = Image()
	out.header.frame_id = DEPTH_FRAME
	out.height, out.width = msg.height, msg.width
	out.encoding = '16UC1'
	out.is_bigendian = 0
	out.step = msg.width * 2
	out.data = mm.astype(np.uint16).tobytes()
	return out


class AuroraSim(Node):
	"""``/sim/camera/*`` → ``/depth_cam/*``."""

	def __init__(self) -> None:
		super().__init__('aurora930_node', namespace='aurora')
		self._frames: dict = {}
		qos = qos_profile_sensor_data
		self._rgb = self.create_publisher(Image, topics.TOPIC_RGB, 10)
		self._rgb_info = self.create_publisher(
			CameraInfo, '/depth_cam/rgb/camera_info', 10
		)
		self._depth = self.create_publisher(
			Image, '/depth_cam/depth/image_raw', 10
		)
		self._depth_info = self.create_publisher(
			CameraInfo, '/depth_cam/depth/camera_info', 10
		)
		self.create_subscription(Image, '/sim/camera/image', self._on_rgb, qos)
		self.create_subscription(
			CameraInfo, '/sim/camera/camera_info', self._on_info, qos
		)
		self.create_subscription(
			Image, '/sim/camera/depth_image', self._on_depth, qos
		)

	def _stamp(self, sim_stamp: object) -> object:
		"""한 프레임(같은 시뮬 시각)의 토픽에 같은 시스템 시각을 찍는다.

		실물 드라이버는 한 번 찍은 컬러·깊이·내부 행렬에 같은 시각을 붙인다. 공식 예제는 셋을
		0.03 s 안으로 맞춰 받는다 (track_and_grab ApproximateTimeSynchronizer).
		시뮬은 셋이 따로
		도착하므로 처음 도착한 순간의 시스템 시각을 그 프레임 모두에 쓴다.
		"""
		key = (sim_stamp.sec, sim_stamp.nanosec)
		stamp = self._frames.get(key)
		if stamp is None:
			stamp = self.get_clock().now().to_msg()
			self._frames[key] = stamp
			while len(self._frames) > FRAME_MEMORY:
				self._frames.pop(next(iter(self._frames)))
		return stamp

	def _on_rgb(self, msg: Image) -> None:
		msg.header.stamp = self._stamp(msg.header.stamp)
		msg.header.frame_id = RGB_FRAME
		self._rgb.publish(msg)

	def _on_info(self, msg: CameraInfo) -> None:
		msg.header.stamp = self._stamp(msg.header.stamp)
		msg.header.frame_id = RGB_FRAME
		self._rgb_info.publish(msg)
		depth = CameraInfo()
		depth.header.stamp = msg.header.stamp
		depth.header.frame_id = DEPTH_FRAME
		depth.height, depth.width = msg.height, msg.width
		depth.distortion_model = msg.distortion_model
		depth.d, depth.k, depth.r, depth.p = msg.d, msg.k, msg.r, msg.p
		self._depth_info.publish(depth)

	def _on_depth(self, msg: Image) -> None:
		if msg.encoding != '32FC1':
			self.get_logger().warn(
				f'깊이 형식 {msg.encoding} — 32FC1만 바꾼다', once=True
			)
			return
		out = depth_to_mm(msg)
		out.header.stamp = self._stamp(msg.header.stamp)
		self._depth.publish(out)


def main() -> None:
	"""노드를 띄운다."""
	rclpy.init()
	node = AuroraSim()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
