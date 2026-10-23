"""의미 지도 — 팔 카메라 RGB-D + VLM → "무엇이 어디(지도 좌표)에 있나".

주기마다(또는 ``~/look`` 서비스로) RGB 한 장을 VLM에 보내 물건 이름과 영상
안 중심(cx, cy)을 JSON으로 받고, 그 화소의 깊이로 카메라 틀 3D 점을 만들어
TF로 지도 틀에 놓는다. 같은 이름이 가까이 또 보이면 합친다. 기억은 yaml
파일과 RViz 마커로 내고, ``~/find``(SetString 이름)로 물어볼 수 있다.

VLM 뒷단은 공식 11장 대역과 같은 ``speech._backend``(``llm.yaml``).
"""
import json
import math
import pathlib
import re
import threading
import time
from typing import Any, Final

import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from interfaces.srv import SetString
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from speech import _backend
from rospider_virtual_hw import topics

PATCH_HALF: Final[int] = 4  # 깊이는 중심 ±4 화소 중앙값


class SemanticMapper(Node):
	"""VLM이 본 것을 지도 좌표로 기억한다."""

	def __init__(self) -> None:
		super().__init__('semantic_mapper')
		self.declare_parameter('rgb_topic', topics.TOPIC_RGB)
		self.declare_parameter('depth_topic', '/depth_cam/depth/image_raw')
		self.declare_parameter(
			'camera_info_topic', '/depth_cam/depth/camera_info')
		self.declare_parameter('map_frame', 'map')
		self.declare_parameter('period_seconds', 12.0)
		self.declare_parameter('min_move_m', 0.3)
		self.declare_parameter('merge_distance_m', 0.6)
		self.declare_parameter('max_depth_m', 4.0)
		# 지도 틀 높이 범위 밖(바닥 아래·천장 위)은 깊이 오류 — 기억하지 않는다 (실험-0026 2판 9단계)
		self.declare_parameter('min_z_m', -0.1)
		self.declare_parameter('max_z_m', 1.5)
		self.declare_parameter(
			'memory_file', '~/rospider_voice/semantic_map.yaml')
		self.declare_parameter('marker_topic', '/rospider/semantic_markers')
		self.declare_parameter('prompt', '')
		get = lambda name: self.get_parameter(name).value  # noqa: E731
		self._map_frame = str(get('map_frame'))
		self._period = float(get('period_seconds'))
		self._min_move = float(get('min_move_m'))
		self._merge = float(get('merge_distance_m'))
		self._max_depth = float(get('max_depth_m'))
		self._z_range = (float(get('min_z_m')), float(get('max_z_m')))
		self._memory_path = pathlib.Path(
			str(get('memory_file'))).expanduser()
		self._prompt = str(get('prompt'))

		self._bridge = CvBridge()
		self._rgb: Image | None = None
		self._depth: Image | None = None
		self._info: CameraInfo | None = None
		self._last_xy: tuple[float, float] | None = None
		self._lock = threading.Lock()
		self._busy = False
		self._memory: dict[str, Any] = {'objects': [], 'rooms': []}
		self._load_memory()
		self._backend = _backend.Backend(
			_backend.load_config(), self.get_logger())
		self._config = _backend.load_config()

		self._tf_buffer = Buffer()
		self._tf = TransformListener(self._tf_buffer, self)
		self.create_subscription(
			Image, str(get('rgb_topic')), self.rgb_callback, 1)
		self.create_subscription(
			Image, str(get('depth_topic')), self.depth_callback, 1)
		self.create_subscription(
			CameraInfo, str(get('camera_info_topic')), self.info_callback, 1)
		self._marker_pub = self.create_publisher(
			MarkerArray, str(get('marker_topic')), 1)
		self.create_service(Trigger, '~/look', self.look_callback)
		self.create_service(SetString, '~/find', self.find_callback)
		self.create_service(Trigger, '~/list', self.list_callback)
		self.create_timer(self._period, self.timer_callback)
		self.get_logger().info(
			f'의미 지도 — {self._period}s마다, 기억 {self._memory_path}')

	# --- 입력 --------------------------------------------------------------

	def rgb_callback(self, msg: Image) -> None:
		"""최근 컬러."""
		self._rgb = msg

	def depth_callback(self, msg: Image) -> None:
		"""최근 깊이."""
		self._depth = msg

	def info_callback(self, msg: CameraInfo) -> None:
		"""카메라 내부 파라미터."""
		self._info = msg

	# --- 기억 --------------------------------------------------------------

	def _load_memory(self) -> None:
		if self._memory_path.is_file():
			with open(self._memory_path, encoding='utf-8') as file:
				self._memory = yaml.safe_load(file) or self._memory
			self.get_logger().info(
				f'기억 {len(self._memory["objects"])}개 불러옴')

	def _save_memory(self) -> None:
		self._memory_path.parent.mkdir(parents=True, exist_ok=True)
		with open(self._memory_path, 'w', encoding='utf-8') as file:
			yaml.safe_dump(self._memory, file, allow_unicode=True)
		self._publish_markers()

	def _remember(self, name: str, x: float, y: float, z: float) -> str:
		name = name.strip().lower()
		for item in self._memory['objects']:
			if item['name'] == name and math.dist(
					(item['x'], item['y']), (x, y)) < self._merge:
				n = item['seen'] + 1
				item['x'] = (item['x'] * item['seen'] + x) / n
				item['y'] = (item['y'] * item['seen'] + y) / n
				item['z'] = (item['z'] * item['seen'] + z) / n
				item['seen'] = n
				return 'again'
		self._memory['objects'].append({
			'name': name, 'x': round(float(x), 2), 'y': round(float(y), 2),
			'z': round(float(z), 2), 'seen': 1,
			'time': time.strftime('%H:%M:%S')})
		return 'new'

	def _remember_room(self, room: str, x: float, y: float) -> None:
		room = room.strip().lower()
		if not room or room == 'unknown':
			return
		self._memory['rooms'].append({
			'room': room, 'x': round(float(x), 2), 'y': round(float(y), 2)})

	# --- 한 번 보기 ---------------------------------------------------------

	def timer_callback(self) -> None:
		"""주기마다, 충분히 움직였으면 본다."""
		xy = self._robot_xy()
		if xy is None:
			return
		if self._last_xy is not None and math.dist(
				xy, self._last_xy) < self._min_move:
			return
		self._look_async()

	def look_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""지금 한 번 보라고 시킨다 (결과는 로그·기억)."""
		started = self._look_async()
		response.success = started
		response.message = '보는 중' if started else '바쁨 또는 입력 없음'
		return response

	def _look_async(self) -> bool:
		with self._lock:
			if self._busy or self._rgb is None or self._depth is None \
					or self._info is None:
				return False
			self._busy = True
		threading.Thread(target=self._look, daemon=True).start()
		return True

	def _look(self) -> None:
		try:
			rgb, depth, info = self._rgb, self._depth, self._info
			stamp = rgb.header.stamp
			bgr = self._bridge.imgmsg_to_cv2(rgb, 'bgr8')
			depth_mm = self._bridge.imgmsg_to_cv2(depth, 'passthrough')
			answer = self._ask(bgr)
			if answer is None:
				return
			robot = self._robot_xy()
			if robot is not None:
				self._remember_room(str(answer.get('room', '')), *robot)
			self._last_xy = robot
			found: list[str] = []
			for item in answer.get('objects', []):
				try:
					name = str(item['name'])
					cx, cy = float(item['cx']), float(item['cy'])
				except (KeyError, TypeError, ValueError):
					continue
				point = self._to_map(cx, cy, depth_mm, info, stamp)
				if point is None:
					continue
				if not self._z_range[0] <= point[2] <= self._z_range[1]:
					self.get_logger().info(
						f'{name} 높이 {point[2]:.2f} m — 범위 밖, 버림')
					continue
				how = self._remember(name, *point)
				found.append(f'{name}({how} {point[0]:.1f},{point[1]:.1f})')
			self._save_memory()
			room = answer.get('room', '?')
			self.get_logger().info(
				f'방 {room} · ' + (', '.join(found) or '물건 없음'))
		except Exception as error:  # noqa: BLE001 — 한 번 실패가 노드를 죽이지 않게
			self.get_logger().error(f'보기 실패: {error}')
		finally:
			self._busy = False

	def _ask(self, bgr: np.ndarray) -> dict[str, Any] | None:
		messages = [
			{'role': 'system', 'content': self._prompt},
			{'role': 'user', 'content': [
				{'type': 'image',
					'jpeg_b64': _backend.encode_image(bgr, self._config)},
				{'type': 'text', 'text': 'What do you see? JSON only.'},
			]},
		]
		text, _ = self._backend.chat(messages, kind='vlm')
		match = re.search(r'\{.*\}', text, re.S)
		if not match:
			self.get_logger().warning(f'JSON 아님: {text[:80]!r}')
			return None
		try:
			return json.loads(match.group(0))
		except json.JSONDecodeError:
			self.get_logger().warning(f'JSON 깨짐: {text[:80]!r}')
			return None

	# --- 기하 --------------------------------------------------------------

	def _to_map(
		self,
		cx: float,
		cy: float,
		depth_mm: np.ndarray,
		info: CameraInfo,
		stamp: Any,
	) -> tuple[float, float, float] | None:
		height, width = depth_mm.shape[:2]
		u = min(max(int(cx * width), 0), width - 1)
		v = min(max(int(cy * height), 0), height - 1)
		patch = depth_mm[
			max(v - PATCH_HALF, 0):v + PATCH_HALF + 1,
			max(u - PATCH_HALF, 0):u + PATCH_HALF + 1].astype(float)
		valid = patch[(patch > 0) & np.isfinite(patch)]
		if valid.size == 0:
			return None
		z = float(np.median(valid)) / 1000.0
		if z > self._max_depth:
			return None
		fx, fy = info.k[0], info.k[4]
		px, py = info.k[2], info.k[5]
		# camera_info의 틀(depth_camera_link)은 광학 틀이 아니라 REP 103 링크 틀
		# (x 앞, y 왼쪽, z 위 — TF점검: 롤 0). 광학 좌표(x 오른쪽, y 아래, z 앞)를
		# 링크 틀로 돌린다. 10-14 1판은 이걸 빠뜨려 z에 깊이가 들어갔다
		x_opt, y_opt = (u - px) * z / fx, (v - py) * z / fy
		point = PointStamped()
		point.header.frame_id = info.header.frame_id
		point.header.stamp = stamp
		point.point.x = z
		point.point.y = -x_opt
		point.point.z = -y_opt
		try:
			transform = self._tf_buffer.lookup_transform(
				self._map_frame, info.header.frame_id, rclpy.time.Time(),
				timeout=rclpy.duration.Duration(seconds=0.5))
		except Exception as error:  # noqa: BLE001
			self.get_logger().warning(f'TF 없음: {error}')
			return None
		out = do_transform_point(point, transform)
		return float(out.point.x), float(out.point.y), float(out.point.z)

	def _robot_xy(self) -> tuple[float, float] | None:
		try:
			t = self._tf_buffer.lookup_transform(
				self._map_frame, 'base_footprint', rclpy.time.Time())
		except Exception:  # noqa: BLE001
			return None
		return t.transform.translation.x, t.transform.translation.y

	# --- 질의 --------------------------------------------------------------

	def find_callback(
		self, request: SetString.Request, response: SetString.Response,
	) -> SetString.Response:
		"""이름(부분 일치)으로 기억을 찾는다. 답은 JSON."""
		query = request.data.strip().lower()
		hits = [o for o in self._memory['objects']
			if query in o['name'] or o['name'] in query]
		if not hits:
			response.success = False
			response.message = json.dumps(
				{'found': False, 'known': sorted(
					{o['name'] for o in self._memory['objects']})},
				ensure_ascii=False)
			return response
		best = max(hits, key=lambda o: o['seen'])
		response.success = True
		response.message = json.dumps({
			'found': True, 'name': best['name'], 'x': best['x'],
			'y': best['y'], 'seen': best['seen'],
			'room': self._nearest_room(best['x'], best['y'])},
			ensure_ascii=False)
		return response

	def list_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""기억 전체 (JSON)."""
		response.success = True
		response.message = json.dumps(self._memory, ensure_ascii=False)
		return response

	def _nearest_room(self, x: float, y: float) -> str:
		rooms = self._memory['rooms']
		if not rooms:
			return 'unknown'
		best = min(rooms, key=lambda r: math.dist((r['x'], r['y']), (x, y)))
		return str(best['room'])

	def _publish_markers(self) -> None:
		markers = MarkerArray()
		clear = Marker()
		clear.action = Marker.DELETEALL
		markers.markers.append(clear)
		for index, item in enumerate(self._memory['objects']):
			shapes = ((Marker.SPHERE, 0.0), (Marker.TEXT_VIEW_FACING, 0.25))
			for kind, offset in shapes:
				marker = Marker()
				marker.header.frame_id = self._map_frame
				marker.ns = 'semantic'
				marker.id = index * 2 + (1 if offset else 0)
				marker.type = kind
				marker.action = Marker.ADD
				marker.pose.position.x = float(item['x'])
				marker.pose.position.y = float(item['y'])
				marker.pose.position.z = float(item['z']) + offset
				marker.pose.orientation.w = 1.0
				marker.scale.x = marker.scale.y = marker.scale.z = 0.15
				marker.color.r, marker.color.g, marker.color.b = 1.0, 0.3, 0.1
				marker.color.a = 1.0
				marker.text = str(item['name'])
				markers.markers.append(marker)
		self._marker_pub.publish(markers)


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = SemanticMapper()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
