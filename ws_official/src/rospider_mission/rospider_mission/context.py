"""단계들이 공유하는 ROS 연결 — 토픽·서비스·액션 클라이언트 묶음.

단계(``steps``)는 이 객체만 통해 로봇과 말한다. 이름은 공식 스택과
``rospider_openclaw`` 노드의 것 그대로.
"""
import json
import math
import pathlib
import threading
import time
from typing import Any, Final

import cv2
import numpy as np
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from interfaces.srv import SetString
from kinematics_msgs.msg import Traveling
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

TOPIC_SCAN: Final[str] = '/scan'
TOPIC_IMU: Final[str] = '/imu'
TOPIC_RGB: Final[str] = '/depth_cam/rgb/image_raw'
TOPIC_CHASSIS: Final[str] = '/claw_move_control/chassis_command'
TOPIC_TRAVELING: Final[str] = '/controller/traveling'
SERVICE_MOVE_STATUS: Final[str] = '/claw_move_control/move_status'
SERVICE_NAV_SET: Final[str] = '/claw_navigation_manager/set_pose'
SERVICE_NAV_STATUS: Final[str] = '/claw_navigation_manager/navigation_status'
SERVICE_NAV_LIST: Final[str] = '/claw_navigation_manager/list_positions'
SERVICE_SEM_LOOK: Final[str] = '/semantic_mapper/look'
SERVICE_SEM_FIND: Final[str] = '/semantic_mapper/find'
SERVICE_SEM_LIST: Final[str] = '/semantic_mapper/list'
SECTOR_HALF_DEG: Final[float] = 30.0


class MissionContext:
	"""노드 하나 위의 클라이언트 묶음. 단계가 쓰는 동작은 전부 메서드."""

	def __init__(self, node: Node, log_dir: pathlib.Path) -> None:
		self.node = node
		self.log_dir = log_dir
		self.log_dir.mkdir(parents=True, exist_ok=True)
		self._group = ReentrantCallbackGroup()
		self._bridge = CvBridge()
		self._lock = threading.Lock()
		self._scan: LaserScan | None = None
		self._imu: Imu | None = None
		self._rgb: Image | None = None
		node.create_subscription(
			LaserScan, TOPIC_SCAN, self._scan_callback, 1,
			callback_group=self._group)
		node.create_subscription(
			Imu, TOPIC_IMU, self._imu_callback, 1, callback_group=self._group)
		node.create_subscription(
			Image, TOPIC_RGB, self._rgb_callback, 1, callback_group=self._group)
		self._chassis_pub = node.create_publisher(String, TOPIC_CHASSIS, 1)
		self._stand_pub = node.create_publisher(Traveling, TOPIC_TRAVELING, 1)
		self._tf_buffer = Buffer()
		self._tf = TransformListener(self._tf_buffer, node)
		self._clients: dict[str, Any] = {}
		self._navigator: Any = None
		self._llm: Any = None

	# --- 센서 ---------------------------------------------------------------

	def _scan_callback(self, msg: LaserScan) -> None:
		with self._lock:
			self._scan = msg

	def _imu_callback(self, msg: Imu) -> None:
		with self._lock:
			self._imu = msg

	def _rgb_callback(self, msg: Image) -> None:
		with self._lock:
			self._rgb = msg

	def sense(self) -> dict[str, Any]:
		"""라이다 구역 최단 거리와 몸 기울기 (rospider-sense 스킬과 같은 뜻)."""
		with self._lock:
			scan, imu = self._scan, self._imu
		out: dict[str, Any] = {}
		if scan is not None:
			sectors = (('front_m', 0.0), ('left_m', 90.0), ('right_m', -90.0))
			for key, center in sectors:
				out[key] = self._sector_min(scan, center)
		if imu is not None:
			roll, pitch = self._body_roll_pitch(imu)
			out['roll_deg'] = round(roll, 1)
			out['pitch_deg'] = round(pitch, 1)
		return out

	@staticmethod
	def _sector_min(scan: LaserScan, center_deg: float) -> float | None:
		best = None
		for index, value in enumerate(scan.ranges):
			angle = math.degrees(scan.angle_min + index * scan.angle_increment)
			delta = (angle - center_deg + 180.0) % 360.0 - 180.0
			if abs(delta) > SECTOR_HALF_DEG or not math.isfinite(value):
				continue
			if value < scan.range_min:
				continue
			if best is None or value < best:
				best = value
		return round(best, 2) if best is not None else None

	@staticmethod
	def _body_roll_pitch(imu: Imu) -> tuple[float, float]:
		q = imu.orientation
		gx = 2.0 * (q.x * q.z - q.w * q.y)
		gy = 2.0 * (q.w * q.x + q.y * q.z)
		gz = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z
		bx, by = gy, -gx  # imu_link는 몸통에 yaw −90°
		pitch = math.degrees(math.atan2(-bx, math.hypot(by, gz)))
		roll = math.degrees(math.atan2(by, gz))
		return roll, pitch

	def snapshot(
		self, name: str,
	) -> tuple[pathlib.Path | None, np.ndarray | None]:
		"""팔 카메라 한 장을 JPEG로 저장하고 BGR 배열도 돌려준다."""
		with self._lock:
			rgb = self._rgb
		if rgb is None:
			return None, None
		bgr = self._bridge.imgmsg_to_cv2(rgb, 'bgr8')
		path = self.log_dir / f'{time.strftime("%H%M%S")}_{name}.jpg'
		cv2.imwrite(str(path), bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])
		return path, bgr

	def describe(self, bgr: np.ndarray, question: str) -> str:
		"""VLM에 묻는다 (공식 11장 대역과 같은 뒷단, llm.yaml)."""
		if self._llm is None:
			from speech import speech
			self._llm = speech.OpenAIAPI()
		return self._llm.vllm(
			question, bgr,
			'You are the eyes of a small six-legged indoor robot. Answer in '
			'Korean, at most two sentences.')

	def robot_xy(self) -> tuple[float, float] | None:
		"""지도 틀 로봇 자리 (map → base_footprint)."""
		try:
			t = self._tf_buffer.lookup_transform(
				'map', 'base_footprint', Time())
		except Exception:  # noqa: BLE001
			return None
		return t.transform.translation.x, t.transform.translation.y

	# --- 서비스 -------------------------------------------------------------

	def call(
		self, name: str, kind: Any, request: Any, timeout: float = 15.0,
	) -> Any:
		"""서비스 한 번. 없으면 None."""
		client = self._clients.get(name)
		if client is None:
			client = self.node.create_client(
				kind, name, callback_group=self._group)
			self._clients[name] = client
		if not client.wait_for_service(timeout_sec=5.0):
			self.node.get_logger().warning(f'{name} 없음')
			return None
		future = client.call_async(request)
		deadline = time.monotonic() + timeout
		while not future.done():
			if time.monotonic() > deadline:
				return None
			time.sleep(0.05)
		return future.result()

	def trigger(self, name: str) -> str | None:
		"""Trigger 서비스의 message."""
		result = self.call(name, Trigger, Trigger.Request())
		return None if result is None else str(result.message)

	# --- 동작 ---------------------------------------------------------------

	def walk(self, command: str, timeout: float = 60.0) -> bool:
		"""시간 기반 걷기 (`forward 3, left 2`) — 끝날 때까지 기다린다."""
		msg = String()
		msg.data = command
		self._chassis_pub.publish(msg)
		time.sleep(1.0)
		deadline = time.monotonic() + timeout
		while time.monotonic() < deadline:
			if self.trigger(SERVICE_MOVE_STATUS) == 'stop':
				return True
			time.sleep(1.0)
		return False

	def stand_still(self) -> None:
		"""공식 멈춤(traveling gait 0) — Nav2·cmd_vel 0 뒤에도 다리가 제자리걸음을
		이어 가므로(실험-0026) 도착하면 보낸다."""
		stop = Traveling()
		stop.gait = 0
		stop.time = 1.0
		self._stand_pub.publish(stop)

	def go_to_place(self, place: str, timeout: float = 420.0) -> bool:
		"""이름 붙인 장소로 (claw_navigation_manager) — 도착까지."""
		request = SetString.Request()
		request.data = place
		result = self.call(SERVICE_NAV_SET, SetString, request)
		if result is None or not result.success:
			self.node.get_logger().warning(
				f'장소 {place!r} 보내기 실패: {getattr(result, "message", None)}')
			return False
		deadline = time.monotonic() + timeout
		while time.monotonic() < deadline:
			status = self.trigger(SERVICE_NAV_STATUS)
			if status == 'finish':
				self.stand_still()
				return True
			time.sleep(3.0)
		return False

	def places(self) -> list[str]:
		"""갈 수 있는 장소 이름."""
		text = self.trigger(SERVICE_NAV_LIST) or ''
		return [p for p in text.split(',') if p]

	def remember(self) -> bool:
		"""의미 지도에 지금 한 번 보라고."""
		return (self.trigger(SERVICE_SEM_LOOK) or '').startswith('보는')

	# --- 기억·찾아가기 -------------------------------------------------------

	def find(self, name: str) -> dict[str, Any]:
		"""기억에서 물건 찾기 (JSON)."""
		request = SetString.Request()
		request.data = name
		result = self.call(SERVICE_SEM_FIND, SetString, request)
		if result is None:
			return {'found': False, 'known': []}
		return json.loads(result.message)

	def memory(self) -> dict[str, Any]:
		"""기억 전체."""
		text = self.trigger(SERVICE_SEM_LIST)
		return json.loads(text) if text else {'objects': [], 'rooms': []}

	def go_near(
		self, x: float, y: float, stand_off: float, timeout: float = 420.0,
	) -> bool:
		"""지도 점 앞 stand_off m 지점으로 Nav2 액션 직접."""
		robot = self.robot_xy()
		if robot is None:
			return False
		dx, dy = x - robot[0], y - robot[1]
		dist = math.hypot(dx, dy)
		if dist < 1e-3:
			return True
		ratio = max(dist - stand_off, 0.0) / dist
		gx, gy = robot[0] + dx * ratio, robot[1] + dy * ratio
		yaw = math.atan2(dy, dx)
		if self._navigator is None:
			from nav2_simple_commander.robot_navigator import BasicNavigator
			self._navigator = BasicNavigator()
		from nav2_simple_commander.robot_navigator import TaskResult
		pose = PoseStamped()
		pose.header.frame_id = 'map'
		pose.header.stamp = self._navigator.get_clock().now().to_msg()
		pose.pose.position.x, pose.pose.position.y = gx, gy
		pose.pose.orientation.z = math.sin(yaw / 2)
		pose.pose.orientation.w = math.cos(yaw / 2)
		self._navigator.goToPose(pose)
		deadline = time.monotonic() + timeout
		while not self._navigator.isTaskComplete():
			if time.monotonic() > deadline:
				self._navigator.cancelTask()
				return False
			time.sleep(1.0)
		return self._navigator.getResult() == TaskResult.SUCCEEDED
