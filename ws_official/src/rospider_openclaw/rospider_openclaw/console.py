#!/usr/bin/env python3
"""ROSpider 콘솔 — 한 화면에 로봇 상태(카메라·추정/참값/오차·작은 지도·조종·임무)와
OpenClaw 대화(오른쪽 사이드바).

	ros2 run rospider_openclaw console            # http://127.0.0.1:18800/
	ros2 run rospider_openclaw console --ros-args -p port:=18800

가운데는 로봇이 보는 것과 상태, 오른쪽은 OpenClaw 에이전트(``main``, 스킬 포함)와의
대화다. 대화는 ``openclaw agent --agent main --message``로 보내므로
(세션이 이어진다) 게이트웨이가 떠 있어야 한다(``tools/openclaw_run.sh gateway``).

HTTP:
	GET  /                 화면 (web/index.html)
	GET  /api/state        자세·참값(지도 틀)·오차·임무·길찾기·앞 거리·IMU·기억 (JSON)
	GET  /api/camera.jpg   팔 카메라 최신 장면
	GET  /api/map.png      지도 + 로봇 + 기억한 물건
	POST /api/chat         {"text": …} → {"reply": …}
	GET  /api/chat/log     지금까지의 대화
	POST /api/stop         멈춤 (cmd_vel 0 + 공식 traveling gait 0)
	POST /api/drive        {"vx", "wz", "slow"} 조종 한 틱 (키 놓으면 0,0 → 쉼)
	POST /api/posture      {"pose": slam|forward} 공식 자세
	                       slam: SLAM_POSE + 팔 접기 (카메라 29° 아래)
	                       forward: 공식 rtabmap 팔 자세 (카메라 거의 수평 −4°)
	POST /api/slam         {"action": start|save|stop} 지도 세션
	GET  /openclaw         OpenClaw Control UI로 (토큰 포함 주소)

컨테이너는 호스트 네트워크라 호스트 브라우저에서 바로 연다.
"""
import asyncio
import json
import math
import pathlib
import subprocess
import threading
import time
from typing import Any, Final

import cv2
import numpy as np
import rclpy
from aiohttp import web
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from kinematics_msgs.msg import Traveling
from kinematics_msgs.srv import SetPose1
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu, LaserScan
from rospider_virtual_hw import servo_map
from servo_controller_msgs.msg import ServosPosition
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rospider_navigation import map_check
from tf2_ros import Buffer, TransformListener

TOPIC_RGB: Final[str] = '/depth_cam/rgb/image_raw'
TOPIC_MAP: Final[str] = '/map'
TOPIC_SCAN: Final[str] = '/scan'
TOPIC_IMU: Final[str] = '/imu'
TOPIC_TRUTH: Final[str] = '/sim/ground_truth'
TOPIC_MISSION: Final[str] = '/rospider/mission/status'
TOPIC_CMD_VEL: Final[str] = '/controller/cmd_vel'
TOPIC_TRAVELING: Final[str] = '/controller/traveling'
SERVICES: Final[dict[str, str]] = {
	'nav': '/claw_navigation_manager/navigation_status',
	'move': '/claw_move_control/move_status',
	'memory': '/semantic_mapper/list',
}
FRONT_HALF_ANGLE: Final[float] = math.radians(15)
SERVICE_POSE1: Final[str] = '/controller/set_pose_1'
TOOLS: Final[str] = '/home/dev/ws_official/src/rospider_virtual_hw/tools'
# 공식 조이스틱 지도 모드와 같은 값 (peripherals/joystick_control.py): BIG_STEP 0.15/주기 1.0/2,
# 회전 25°/1.0/2, 지도 자세 SLAM_POSE. 팔 자세(펄스)는 servo_map.ARM_POSES 한 곳
JOY_SPEED: Final[float] = 0.15 / 1.0 / 2
JOY_TURN: Final[float] = math.radians(25) / 1.0 / 2
SLOW_STRIDE_MM: Final[float] = 15.0  # 느린 보행 (실험-0026: ≈30 mm/s)
AGENT_TIMEOUT_S: Final[float] = 600.0
MAP_MAX_PX: Final[int] = 960
MAP_MAX_LABELS: Final[int] = 25


def yaw_of(q: Any) -> float:
	"""쿼터니언 → yaw [rad]."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


def web_dir() -> pathlib.Path:
	"""web/ 폴더 (설치 공간, 없으면 소스 트리)."""
	try:
		from ament_index_python.packages import get_package_share_directory
		path = pathlib.Path(
			get_package_share_directory('rospider_openclaw')
		) / 'web'
		if path.exists():
			return path
	except (ImportError, LookupError):
		pass
	return pathlib.Path(__file__).resolve().parents[1] / 'web'


class Console(Node):
	"""로봇 쪽 구독·서비스와 멈춤 명령."""

	def __init__(self) -> None:
		super().__init__('rospider_console')
		self.declare_parameter('port', 18800)
		self.declare_parameter('agent', 'main')
		self.port = int(self.get_parameter('port').value)
		self.agent = str(self.get_parameter('agent').value)
		self._group = ReentrantCallbackGroup()
		self._bridge = CvBridge()
		self._lock = threading.Lock()
		self.latest: dict[str, Any] = {}
		self._tf_buffer = Buffer()
		self._tf = TransformListener(self._tf_buffer, self)
		latched = QoSProfile(
			depth=1, reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.TRANSIENT_LOCAL
		)
		for topic, kind, key, qos in (
			(TOPIC_RGB, Image, 'rgb', 1),
			(TOPIC_MAP, OccupancyGrid, 'map', latched),
			(TOPIC_SCAN, LaserScan, 'scan', 1), (TOPIC_IMU, Imu, 'imu', 1),
			(TOPIC_TRUTH, Odometry, 'truth', 1),
			(TOPIC_MISSION, String, 'mission', latched),
		):
			self.create_subscription(
				kind, topic, lambda m, k=key: self._store(k, m), qos,
				callback_group=self._group
			)
		self._triggers = {  # rclpy Node의 _clients와 겹치지 않게
			key: self.create_client(Trigger, name, callback_group=self._group)
			for key, name in SERVICES.items()
		}
		self._cmd_pub = self.create_publisher(Twist, TOPIC_CMD_VEL, 1)
		self._stand_pub = self.create_publisher(Traveling, TOPIC_TRAVELING, 1)
		self._servo_pub = self.create_publisher(
			ServosPosition, servo_map.TOPIC_SERVO, 1)
		self._pose1 = self.create_client(
			SetPose1, SERVICE_POSE1, callback_group=self._group)
		self.declare_parameter(
			'world_sdf', '/home/dev/ws/install/rospider_gazebo/'
			'share/rospider_gazebo/worlds/rospider_tb3_house.sdf'
		)
		self.declare_parameter('map_start', [-1.0, 0.45, 0.0])
		self._start = tuple(
			float(v) for v in self.get_parameter('map_start').value
		)
		try:
			self._walls = map_check.outline_points(
				str(self.get_parameter('world_sdf').value))
		except Exception as error:  # noqa: BLE001 — 월드 파일이 없으면 정답 벽 없이
			self.get_logger().warning(f'정답 벽 없음: {error}')
			self._walls = None
		self._drive_mode = ''
		self._slam_started = 0.0
		self.score: dict[str, Any] = {}
		self.create_timer(10.0, self._score_tick, callback_group=self._group)
		self.chat_log: list[dict[str, Any]] = []
		self.get_logger().info(f'콘솔 http://127.0.0.1:{self.port}/')

	def _store(self, key: str, msg: Any) -> None:
		with self._lock:
			self.latest[key] = msg

	def get(self, key: str) -> Any:
		"""최신 메시지 (없으면 None)."""
		with self._lock:
			return self.latest.get(key)

	def trigger(self, key: str, timeout: float = 3.0) -> str | None:
		"""Trigger 서비스를 부르고 message를 돌려준다 (없으면 None)."""
		client = self._triggers[key]
		if not client.service_is_ready():
			return None
		future = client.call_async(Trigger.Request())
		deadline = time.monotonic() + timeout
		while not future.done() and time.monotonic() < deadline:
			time.sleep(0.02)
		result = future.result() if future.done() else None
		return result.message if result is not None else None

	def pose(self) -> dict[str, float] | None:
		"""지도 틀의 로봇 자세 (TF map→base_footprint, 없으면 odom)."""
		for frame in ('map', 'odom'):
			try:
				t = self._tf_buffer.lookup_transform(
					frame, 'base_footprint', rclpy.time.Time()
				)
			except Exception:  # noqa: BLE001 — TF가 아직 없으면 다음 틀
				continue
			return {
				'frame': frame, 'x': t.transform.translation.x,
				'y': t.transform.translation.y,
				'yaw': yaw_of(t.transform.rotation),
			}
		return None

	def state(self) -> dict[str, Any]:
		"""화면의 상태 패널 한 묶음."""
		out: dict[str, Any] = {'time': time.time(), 'pose': self.pose()}
		truth = self.get('truth')
		if truth is not None:
			p = truth.pose.pose
			out['truth'] = {
				'x': p.position.x, 'y': p.position.y,
				'yaw': yaw_of(p.orientation),
			}
			out['truth_map'] = self._truth_in_map(out['truth'])
			pose = out['pose']
			if pose is not None and pose['frame'] == 'map':
				tm = out['truth_map']
				dyaw = (pose['yaw'] - tm['yaw'] + math.pi) % (2 * math.pi) \
					- math.pi
				out['error'] = {
					'dx': pose['x'] - tm['x'], 'dy': pose['y'] - tm['y'],
					'dist': math.hypot(
						pose['x'] - tm['x'], pose['y'] - tm['y']),
					'yaw_deg': math.degrees(dyaw),
				}
		scan = self.get('scan')
		if scan is not None:
			angles = scan.angle_min + scan.angle_increment * np.arange(
				len(scan.ranges)
			)
			ranges = np.array(scan.ranges)
			front = np.abs(np.arctan2(np.sin(angles), np.cos(angles))) \
				< FRONT_HALF_ANGLE
			ok = front & np.isfinite(ranges) & (ranges > scan.range_min)
			out['front_m'] = float(ranges[ok].min()) if ok.any() else None
		imu = self.get('imu')
		if imu is not None:
			q = imu.orientation
			roll = math.atan2(
				2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)
			)
			pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
			out['roll_deg'] = math.degrees(roll)
			out['pitch_deg'] = math.degrees(pitch)
		mission = self.get('mission')
		if mission is not None:
			try:
				out['mission'] = json.loads(mission.data)
			except json.JSONDecodeError:
				out['mission'] = {'raw': mission.data}
		out['nav'] = self.trigger('nav', 1.0)
		out['move'] = self.trigger('move', 1.0)
		memory = self.trigger('memory', 1.0)
		if memory:
			try:
				out['memory'] = json.loads(memory)
			except json.JSONDecodeError:
				out['memory'] = None
		out['camera'] = self.get('rgb') is not None
		out['score'] = self.score
		out['drive'] = self._drive_mode
		grid = self.get('map')
		out['map'] = grid is not None
		if grid is not None:  # 지도 세션을 새로 올리면 옛 지도가 남아 보일 수 있다 — 나이로 구분
			stamp = grid.header.stamp.sec + grid.header.stamp.nanosec * 1e-9
			now = self.get_clock().now().nanoseconds * 1e-9
			out['map_age_s'] = round(now - stamp, 1)
		return out

	def _truth_in_map(self, truth: dict[str, float]) -> dict[str, float]:
		"""시뮬 참값(월드 틀) → 지도 틀 (지도 원점 = 지도 시작 자세 ``map_start``)."""
		sx, sy, syaw = self._start
		c, sn = math.cos(-syaw), math.sin(-syaw)
		tx, ty = truth['x'] - sx, truth['y'] - sy
		return {
			'frame': 'map', 'x': c * tx - sn * ty, 'y': sn * tx + c * ty,
			'yaw': (truth['yaw'] - syaw + math.pi) % (2 * math.pi) - math.pi,
		}

	def camera_jpeg(self) -> bytes | None:
		"""최신 RGB를 JPEG로."""
		msg = self.get('rgb')
		if msg is None:
			return None
		bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
		ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
		return buf.tobytes() if ok else None

	def map_png(self) -> bytes | None:
		"""점유 격자 + 로봇 + 기억한 물건을 PNG로."""
		grid = self.get('map')
		if grid is None:
			return None
		gw, gh = grid.info.width, grid.info.height
		data = np.array(grid.data, dtype=np.int16).reshape(gh, gw)
		res = grid.info.resolution
		gx, gy = grid.info.origin.position.x, grid.info.origin.position.y
		# 그림 범위 = 지도 격자 ∪ 정답 벽 (지도가 아직 작아도 집 전체가 보이게)
		walls_map = self._walls_in_map()
		x0, y0 = gx, gy
		x1, y1 = gx + gw * res, gy + gh * res
		if walls_map is not None:
			x0 = min(x0, walls_map[:, 0].min() - 0.5)
			y0 = min(y0, walls_map[:, 1].min() - 0.5)
			x1 = max(x1, walls_map[:, 0].max() + 0.5)
			y1 = max(y1, walls_map[:, 1].max() + 0.5)
		ox, oy = x0, y0
		w, h = int((x1 - x0) / res) + 1, int((y1 - y0) / res) + 1
		img = np.full((h, w), 128, np.uint8)
		col, row = int((gx - ox) / res), int((gy - oy) / res)
		cell = np.full((gh, gw), 128, np.uint8)
		cell[data == 0] = 235
		cell[data > 50] = 30
		img[row:row + gh, col:col + gw] = cell[:h - row, :w - col]
		img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

		def px(x: float, y: float) -> tuple[int, int]:
			return int((x - ox) / res), int((y - oy) / res)

		memory = self.get('__memory__')
		objects = sorted(
			(memory or {}).get('objects', []),
			key=lambda o: -int(o.get('seen', 1))
		)
		labels: list[tuple[int, int, str]] = []  # 이름표는 뒤집은 뒤에 쓴다
		for rank, item in enumerate(objects):
			cx, cy = px(float(item['x']), float(item['y']))
			if not (0 <= cx < w and 0 <= cy < h):
				continue
			cv2.circle(img, (cx, cy), 3, (40, 120, 230), -1)
			if rank < MAP_MAX_LABELS:  # 많이 본 것만 이름표 (겹침 방지)
				labels.append((cx, cy, str(item['name'])[:14]))
		if walls_map is not None:  # 정답 벽 (회색) — 1:1 비교
			for mx, my in walls_map:
				cx, cy = px(float(mx), float(my))
				if 0 <= cx < w and 0 <= cy < h:
					img[cy, cx] = (150, 150, 150)
		truth = self.get('truth')
		if truth is not None:  # 참값 (파랑) — SLAM 추정(초록)과의 차이가 곧 오차
			p = truth.pose.pose
			tm = self._truth_in_map({
				'x': p.position.x, 'y': p.position.y,
				'yaw': yaw_of(p.orientation)})
			cx, cy = px(tm['x'], tm['y'])
			if 0 <= cx < w and 0 <= cy < h:
				cv2.circle(img, (cx, cy), 5, (200, 120, 40), 2)
		pose = self.pose()
		if pose is not None and pose['frame'] == 'map':
			cx, cy = px(pose['x'], pose['y'])
			tip = (
				int(cx + 10 * math.cos(pose['yaw'])),
				int(cy + 10 * math.sin(pose['yaw']))
			)
			cv2.circle(img, (cx, cy), 6, (60, 170, 60), -1)
			cv2.line(img, (cx, cy), tip, (60, 170, 60), 2)
		img = cv2.flip(img, 0)  # 격자 y는 위로, 화면은 아래로
		scale = MAP_MAX_PX / max(w, h)  # 큰 지도는 줄이고 작은 지도는 키운다
		if abs(scale - 1.0) > 0.05:
			img = cv2.resize(img, None, fx=scale, fy=scale,
				interpolation=cv2.INTER_NEAREST)
		# 이름표: 뒤집기·배율 뒤 화면 좌표에 바로 쓴다 (글자가 거꾸로·늘어나지 않게).
		# 오른쪽 끝에 걸리면 점 왼쪽에 쓴다
		font, size, thick = cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1
		iw = img.shape[1]
		for cx, cy, name in labels:
			sx, sy = int(cx * scale), int((h - 1 - cy) * scale)
			(tw, _), _ = cv2.getTextSize(name, font, size, thick)
			x = sx + 6 if sx + 6 + tw < iw else max(0, sx - 6 - tw)
			cv2.putText(
				img, name, (x, max(12, sy - 4)), font, size, (40, 120, 230),
				thick, cv2.LINE_AA
			)
		ok, buf = cv2.imencode('.png', img)
		return buf.tobytes() if ok else None

	def _walls_in_map(self) -> np.ndarray | None:
		"""정답 벽 점을 지도 틀(시작 자세 원점)로."""
		if self._walls is None:
			return None
		sx, sy, syaw = self._start
		c, sn = math.cos(-syaw), math.sin(-syaw)
		dx, dy = self._walls[:, 0] - sx, self._walls[:, 1] - sy
		return np.stack([c * dx - sn * dy, sn * dx + c * dy], axis=1)

	def remember_memory(self, memory: dict[str, Any] | None) -> None:
		"""지도 그림에 쓰려고 기억 목록을 담아 둔다."""
		with self._lock:
			self.latest['__memory__'] = memory

	def stop(self) -> None:
		"""멈춤 — cmd_vel 0 뒤 공식 traveling gait 0 (실험-0026 멈춤 검증)."""
		self._cmd_pub.publish(Twist())
		halt = Traveling()
		halt.gait = 0
		halt.time = 1.0
		self._stand_pub.publish(halt)

	def drive(self, vx: float, wz: float, is_slow: bool) -> str:
		"""조종 한 틱 — 공식 조이스틱처럼 cmd_vel, 느린 직진은 traveling 15 mm.

		키를 놓으면(0, 0) 공식 멈춤(traveling gait 0)을 보내 쉬게 한다.
		같은 traveling을 매번 보내면 걸음이 다시 시작되므로 상태가 바뀔 때만.
		쉬다가 걷기 시작할 때 팔을 보행 자세(앞 보기)로 (ADR-0012).
		"""
		if (vx != 0.0 or wz != 0.0) and self._drive_mode in ('', 'rest'):
			self._servo_pub.publish(servo_map.arm_pose_msg())
		if vx == 0.0 and wz == 0.0:
			if self._drive_mode != 'rest':
				self.stop()
				self._drive_mode = 'rest'
			return 'rest'
		if is_slow and wz == 0.0 and vx > 0:
			if self._drive_mode != 'slow':
				msg = Traveling()
				msg.gait, msg.stride, msg.height = 2, SLOW_STRIDE_MM, 20.0
				msg.time, msg.steps, msg.interrupt = 1.0, 0, True
				self._stand_pub.publish(msg)
				self._drive_mode = 'slow'
			return 'slow'
		twist = Twist()
		twist.linear.x, twist.angular.z = vx, wz
		self._cmd_pub.publish(twist)
		self._drive_mode = 'cmd'
		return 'cmd'

	def posture(self, pose: str = 'slam') -> str:
		"""공식 자세 — slam: 몸 SLAM_POSE + 팔 접기(카메라 29° 아래, 바닥),
		forward: 공식 rtabmap 팔 자세(카메라 거의 수평, 앞을 본다). 몸은 그대로.
		펄스는 servo_map.ARM_POSES 한 곳."""
		if pose == 'forward':
			self._servo_pub.publish(servo_map.arm_pose_msg('forward'))
			return '앞 보기 자세 (공식 rtabmap 팔, 카메라 −4°)'
		if self._pose1.wait_for_service(timeout_sec=2.0):
			req = SetPose1.Request()
			req.pose, req.duration = 'SLAM_POSE', 2.0
			self._pose1.call_async(req)
		self._servo_pub.publish(servo_map.arm_pose_msg('look_down'))
		return 'SLAM_POSE + 팔 접기 (카메라 29° 아래)'

	def slam_control(self, action: str) -> str:
		"""지도 세션 — start: 덧씌우기 SLAM(다리 오도메트리·기본 Cartographer), save, stop."""
		if action == 'start':
			if time.time() - self._slam_started < 90.0:
				return '지도 세션이 방금 시작됐다 — 두 번 올리면 Cartographer가 죽는다'
			self._slam_started = time.time()
			with self._lock:  # 옛 지도·점수는 지운다
				self.latest.pop('map', None)
			self.score = {}
			# 길 따라가기·비교 판이 남아 있으면 같이 내린다 (사용자가 확인함)
			subprocess.run(['pkill', '-9', '-f', 'tools/compare.sh slam'])
			subprocess.run(['pkill', '-9', '-f', '[r]oute_drive'])
			subprocess.run([f'{TOOLS}/stack.sh', 'stop-overlay'], timeout=60)
			subprocess.run(
				['python3', f'{TOOLS}/reset_pose.py']
				+ [str(v) for v in self._start], timeout=30
			)
			subprocess.Popen([
				f'{TOOLS}/stack.sh', 'overlay', 'odom:=leg',
				'slam:=cartographer'  # 점유 가중 20은 느린 보행 기록에서 나빠져 기본 설정으로
			])
			return '지도 시작 (덧씌우기 SLAM 올리는 중, 30 s)'
		if action == 'save':
			name = time.strftime('/home/dev/maps/console_%m%d_%H%M%S')
			pathlib.Path('/home/dev/maps').mkdir(exist_ok=True)
			subprocess.run([
				'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', name,
				'--ros-args', '-p', 'use_sim_time:=true'
			], timeout=60)
			return f'저장: {name}.pgm/.yaml'
		if action == 'stop':
			subprocess.run([f'{TOOLS}/stack.sh', 'stop-overlay'], timeout=60)
			return '지도 세션 끝'
		return '모르는 동작'

	def _score_tick(self) -> None:
		"""지금 지도를 정답 벽과 견준다 (10 s마다, ICP 정렬 뒤)."""
		grid = self.get('map')
		if grid is None or self._walls is None:
			return
		try:
			w, h = grid.info.width, grid.info.height
			data = np.array(grid.data, dtype=np.int16).reshape(h, w)
			ys, xs = np.nonzero(data > 50)
			if len(xs) < 50:
				return
			res = grid.info.resolution
			local = np.stack([
				grid.info.origin.position.x + (xs + 0.5) * res,
				grid.info.origin.position.y + (ys + 0.5) * res
			], axis=1)
			ours = map_check.to_world(local[:, 0], local[:, 1], self._start)
			precision, recall = map_check.precision_recall(ours, self._walls)
			self.score = {'precision': precision, 'recall': recall,
				'cells': int(len(xs)), 'time': time.time()}
		except Exception as error:  # noqa: BLE001
			self.get_logger().warning(f'채점 실패: {error}')

	def ask_agent(self, text: str) -> dict:
		"""OpenClaw 에이전트에게 한 마디 (CLI, 세션 유지) → 기록 항목."""
		started = time.time()
		info: dict = {}
		try:
			run = subprocess.run(
				['openclaw', 'agent', '--agent', self.agent, '--message', text,
					'--json'],
				capture_output=True, text=True, timeout=AGENT_TIMEOUT_S
			)
			reply, info = parse_agent_json(run.stdout or '')
			if not reply:
				reply = (run.stdout or '').strip() or (run.stderr or '').strip()
		except subprocess.TimeoutExpired:
			reply = f'(에이전트가 {AGENT_TIMEOUT_S:.0f}초 안에 답하지 않음)'
			info = {'status': 'timeout'}
		except FileNotFoundError:
			reply = '(openclaw 명령이 없음 — 컨테이너 안에서 돌려야 한다)'
			info = {'status': 'missing'}
		entry = {
			'time': started, 'seconds': round(time.time() - started, 1),
			'user': text, 'reply': reply, **info,
		}
		self.chat_log.append(entry)
		return entry


def parse_agent_json(raw: str) -> tuple[str, dict]:
	"""`openclaw agent --json` 결과 → (답 글, 활동 요약).

	활동 요약은 Control UI의 '도구 활동 줄'과 같은 정보다: 도구 호출 수·이름,
	실패 수, 모델, 걸린 시간, 끝난 이유. 없는 항목은 빼고 돌려준다.
	"""
	try:
		data = json.loads(raw)
	except ValueError:
		return '', {}
	result = data.get('result') or {}
	meta = result.get('meta') or {}
	text = ''
	for payload in result.get('payloads') or []:
		text += str(payload.get('text') or '')
	text = text.strip() or str(meta.get('finalAssistantVisibleText') or '')
	tools = meta.get('toolSummary') or {}
	execution = meta.get('executionTrace') or {}
	completion = meta.get('completion') or {}
	info = {
		'status': data.get('status'),
		'summary': data.get('summary'),
		'model': execution.get('winnerModel'),
		'duration_ms': meta.get('durationMs'),
		'tool_calls': tools.get('calls'),
		'tool_failures': tools.get('failures'),
		'tools': tools.get('tools') or [],
		'finish': (
			completion.get('stopReason') or completion.get('finishReason')
		),
		'refusal': completion.get('refusal'),
	}
	return text, {k: v for k, v in info.items() if v not in (None, '')}


def dashboard_url() -> str | None:
	"""OpenClaw Control UI 주소 (토큰 포함). 게이트웨이가 없으면 None."""
	try:
		run = subprocess.run(
			['openclaw', 'dashboard', '--no-open', '--json'],
			capture_output=True, text=True, timeout=10
		)
		info = json.loads(run.stdout)
		return str(info.get('url') or info.get('dashboardUrl') or '') or None
	except Exception:  # noqa: BLE001 — 없으면 링크만 빠진다
		return None


def make_app(node: Console) -> web.Application:
	"""aiohttp 라우팅."""
	app = web.Application()
	index = web_dir() / 'index.html'

	async def root(_: web.Request) -> web.Response:
		return web.Response(text=index.read_text(encoding='utf-8'),
			content_type='text/html')

	async def state(_: web.Request) -> web.Response:
		loop = asyncio.get_running_loop()
		data = await loop.run_in_executor(None, node.state)
		node.remember_memory(data.get('memory'))
		return web.json_response(data)

	async def camera(_: web.Request) -> web.Response:
		data = node.camera_jpeg()
		if data is None:
			raise web.HTTPNotFound(text='카메라 영상이 아직 없다')
		return web.Response(body=data, content_type='image/jpeg')

	async def map_image(_: web.Request) -> web.Response:
		data = node.map_png()
		if data is None:
			raise web.HTTPNotFound(text='지도가 아직 없다')
		return web.Response(body=data, content_type='image/png')

	async def chat(request: web.Request) -> web.Response:
		body = await request.json()
		text = str(body.get('text', '')).strip()
		if not text:
			raise web.HTTPBadRequest(text='text가 비었다')
		entry = await asyncio.get_running_loop().run_in_executor(
			None, node.ask_agent, text
		)
		return web.json_response({'reply': entry['reply'], 'log': entry})

	async def chat_log(_: web.Request) -> web.Response:
		return web.json_response(node.chat_log)

	async def drive(request: web.Request) -> web.Response:
		body = await request.json()
		mode = node.drive(
			float(body.get('vx', 0.0)), float(body.get('wz', 0.0)),
			bool(body.get('slow', True))
		)
		return web.json_response({'mode': mode})

	async def posture(request: web.Request) -> web.Response:
		body = await request.json() if request.can_read_body else {}
		message = node.posture(str(body.get('pose', 'slam')))
		return web.json_response({'ok': True, 'message': message})

	async def slam(request: web.Request) -> web.Response:
		body = await request.json()
		loop = asyncio.get_running_loop()
		message = await loop.run_in_executor(
			None, node.slam_control, str(body.get('action', '')))
		return web.json_response({'ok': True, 'message': message})

	async def stop(_: web.Request) -> web.Response:
		node.stop()
		return web.json_response({'ok': True})

	async def openclaw(_: web.Request) -> web.Response:
		url = await asyncio.get_running_loop().run_in_executor(
			None, dashboard_url
		)
		if url is None:
			raise web.HTTPNotFound(text='OpenClaw 게이트웨이가 없다')
		raise web.HTTPFound(url)

	app.add_routes([
		web.get('/', root), web.get('/api/state', state),
		web.get('/api/camera.jpg', camera), web.get('/api/map.png', map_image),
		web.post('/api/chat', chat), web.get('/api/chat/log', chat_log),
		web.post('/api/stop', stop), web.get('/openclaw', openclaw),
		web.post('/api/drive', drive), web.post('/api/posture', posture),
		web.post('/api/slam', slam),
	])
	return app


def main() -> None:
	"""ROS는 뒤 스레드에서 돌리고 aiohttp가 앞에서 돈다."""
	rclpy.init()
	node = Console()
	executor = MultiThreadedExecutor(num_threads=4)
	executor.add_node(node)
	spinner = threading.Thread(target=executor.spin, daemon=True)
	spinner.start()
	try:
		web.run_app(make_app(node), host='0.0.0.0', port=node.port,
			print=None)
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
