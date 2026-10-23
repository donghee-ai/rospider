#!/usr/bin/env python3
"""ROSpider 콘솔 — 한 화면에 로봇 상태(카메라·추정/참값/오차·작은 지도·조종·임무)와
OpenClaw 대화(오른쪽 사이드바).

	ros2 run rospider_openclaw console            # http://127.0.0.1:18800/
	ros2 run rospider_openclaw console --ros-args -p port:=18800

이 파일은 ROS 노드만이다: 구독·서비스·발행(조종·멈춤·자세)과 상태 묶음.
HTTP 경로는 ``console_web``, 지도 세션·에이전트 호출(subprocess)은 ``console_ops``,
지도 그림과 시뮬 전용 채점은 ``console_map``에 있다. 대화는 ``openclaw agent``로
보내므로 게이트웨이가 떠 있어야 한다(``tools/openclaw_run.sh gateway``).

파라미터: ``port``(18800) ``agent``(main) ``world_sdf``(정답 벽 — 빈 값이면 채점·참값
없이 돈다: 실기체) ``map_start``(지도 시작 자세) ``tools_dir``(stack.sh·reset_pose.py)
``maps_dir``(저장 위치). 컨테이너는 호스트 네트워크라 호스트 브라우저에서 바로 연다.
"""
import json
import math
import pathlib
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
from rospider_virtual_hw import servo_map, topics
from sensor_msgs.msg import Image, Imu, LaserScan
from servo_controller_msgs.msg import ServosPosition
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from rospider_openclaw import console_map, console_ops, console_web

TOPIC_MAP: Final[str] = '/map'
TOPIC_MISSION: Final[str] = '/rospider/mission/status'
SERVICES: Final[dict[str, str]] = {
	'nav': '/claw_navigation_manager/navigation_status',
	'move': '/claw_move_control/move_status',
	'memory': '/semantic_mapper/list',
}
FRONT_HALF_ANGLE: Final[float] = math.radians(15)
SERVICE_POSE1: Final[str] = '/controller/set_pose_1'
# 공식 조이스틱 지도 모드와 같은 값 (peripherals/joystick_control.py): BIG_STEP 0.15/주기 1.0/2,
# 회전 25°/1.0/2, 지도 자세 SLAM_POSE. 팔 자세(펄스)는 servo_map.ARM_POSES 한 곳
JOY_SPEED: Final[float] = 0.15 / 1.0 / 2
JOY_TURN: Final[float] = math.radians(25) / 1.0 / 2
SLOW_STRIDE_MM: Final[float] = 15.0  # 느린 보행 (실험-0026: ≈30 mm/s)
SCORE_PERIOD_S: Final[float] = 10.0


def yaw_of(q: Any) -> float:
	"""쿼터니언 → yaw [rad]."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
	)


class Console(Node):
	"""로봇 쪽 구독·서비스와 조종·멈춤·자세 명령, 화면용 상태 묶음."""

	def __init__(self) -> None:
		super().__init__('rospider_console')
		self.declare_parameter('port', 18800)
		self.declare_parameter('agent', 'main')
		self.declare_parameter('world_sdf', console_ops.default_world_sdf())
		self.declare_parameter('map_start', [-1.0, 0.45, 0.0])
		self.declare_parameter(
			'tools_dir', str(console_ops.default_tools_dir()))
		self.declare_parameter('maps_dir', '~/maps')
		self.port = int(self.get_parameter('port').value)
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
			(topics.TOPIC_RGB, Image, 'rgb', 1),
			(TOPIC_MAP, OccupancyGrid, 'map', latched),
			(topics.TOPIC_SCAN, LaserScan, 'scan', 1),
			(topics.TOPIC_IMU, Imu, 'imu', 1),
			(topics.TOPIC_GROUND_TRUTH, Odometry, 'truth', 1),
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
		self._cmd_pub = self.create_publisher(Twist, topics.TOPIC_CMD_VEL, 1)
		self._stand_pub = self.create_publisher(
			Traveling, topics.TOPIC_TRAVELING, 1)
		self._servo_pub = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 1)
		self._pose1 = self.create_client(
			SetPose1, SERVICE_POSE1, callback_group=self._group)
		start = tuple(
			float(v) for v in self.get_parameter('map_start').value)
		self.scorer = self._make_scorer(
			str(self.get_parameter('world_sdf').value), start)
		self.slam = console_ops.SlamSession(
			pathlib.Path(str(self.get_parameter('tools_dir').value)),
			pathlib.Path(
				str(self.get_parameter('maps_dir').value)).expanduser(),
			start, self._on_slam_start,
		)
		self.chat = console_ops.AgentChat(
			str(self.get_parameter('agent').value))
		self._drive_mode = ''
		if self.scorer is not None:
			self.create_timer(
				SCORE_PERIOD_S, self._score_tick, callback_group=self._group)
		self.get_logger().info(f'콘솔 http://127.0.0.1:{self.port}/')

	def _make_scorer(
		self, world_sdf: str, start: tuple[float, float, float]
	) -> console_map.MapScorer | None:
		"""월드 SDF가 있으면 채점기 (시뮬). 없으면 None (실기체)."""
		if not world_sdf:
			self.get_logger().info('world_sdf 없음 — 참값·채점 없이 돈다')
			return None
		try:
			return console_map.MapScorer(world_sdf, start)
		except Exception as error:  # noqa: BLE001 — 월드 파일이 없으면 정답 벽 없이
			self.get_logger().warning(f'정답 벽 없음: {error}')
			return None

	# --- 수신 ---------------------------------------------------------------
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

	def truth(self) -> dict[str, float] | None:
		"""시뮬 참값 (월드 틀). 없으면 None."""
		msg = self.get('truth')
		if msg is None:
			return None
		p = msg.pose.pose
		return {
			'x': p.position.x, 'y': p.position.y, 'yaw': yaw_of(p.orientation)}

	def remember_memory(self, memory: dict[str, Any] | None) -> None:
		"""지도 그림에 쓰려고 기억 목록을 담아 둔다."""
		with self._lock:
			self.latest['__memory__'] = memory

	# --- 화면용 상태 ----------------------------------------------------------
	def state(self) -> dict[str, Any]:
		"""화면의 상태 패널 한 묶음."""
		out: dict[str, Any] = {'time': time.time(), 'pose': self.pose()}
		truth = self.truth()
		if truth is not None:
			out['truth'] = truth
			if self.scorer is not None:
				out['truth_map'] = self.scorer.truth_in_map(truth)
				pose = out['pose']
				if pose is not None and pose['frame'] == 'map':
					out['error'] = self.scorer.error(pose, out['truth_map'])
		out['front_m'] = self._front_distance()
		imu = self.get('imu')
		if imu is not None:
			out['roll_deg'], out['pitch_deg'] = self._roll_pitch(imu)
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
		out['score'] = self.scorer.score if self.scorer is not None else {}
		out['drive'] = self._drive_mode
		grid = self.get('map')
		out['map'] = grid is not None
		if grid is not None:  # 지도 세션을 새로 올리면 옛 지도가 남아 보일 수 있다 — 나이로 구분
			stamp = grid.header.stamp.sec + grid.header.stamp.nanosec * 1e-9
			now = self.get_clock().now().nanoseconds * 1e-9
			out['map_age_s'] = round(now - stamp, 1)
		return out

	def _front_distance(self) -> float | None:
		"""라이다 정면 ±15° 최소 거리 [m]."""
		scan = self.get('scan')
		if scan is None:
			return None
		angles = scan.angle_min + scan.angle_increment * np.arange(
			len(scan.ranges)
		)
		ranges = np.array(scan.ranges)
		front = np.abs(np.arctan2(np.sin(angles), np.cos(angles))) \
			< FRONT_HALF_ANGLE
		ok = front & np.isfinite(ranges) & (ranges > scan.range_min)
		return float(ranges[ok].min()) if ok.any() else None

	@staticmethod
	def _roll_pitch(imu: Imu) -> tuple[float, float]:
		"""IMU 자세 → (롤, 피치) [deg]."""
		q = imu.orientation
		roll = math.atan2(
			2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)
		)
		pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
		return math.degrees(roll), math.degrees(pitch)

	def camera_jpeg(self) -> bytes | None:
		"""최신 RGB를 JPEG로."""
		msg = self.get('rgb')
		if msg is None:
			return None
		bgr = self._bridge.imgmsg_to_cv2(msg, 'bgr8')
		ok, buf = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
		return buf.tobytes() if ok else None

	def map_png(self) -> bytes | None:
		"""점유 격자 + 로봇 + 기억 (+ 시뮬이면 정답 벽·참값)을 PNG로."""
		grid = self.get('map')
		if grid is None:
			return None
		walls_map = truth_map = None
		if self.scorer is not None:
			walls_map = self.scorer.walls_in_map()
			truth = self.truth()
			if truth is not None:
				truth_map = self.scorer.truth_in_map(truth)
		return console_map.render_map(
			grid, self.get('__memory__'), self.pose(), walls_map, truth_map)

	def _score_tick(self) -> None:
		grid = self.get('map')
		if grid is None or self.scorer is None:
			return
		try:
			self.scorer.update(grid)
		except Exception as error:  # noqa: BLE001
			self.get_logger().warning(f'채점 실패: {error}')

	def _on_slam_start(self) -> None:
		"""지도 세션 시작: 옛 지도·점수를 지운다."""
		with self._lock:
			self.latest.pop('map', None)
		if self.scorer is not None:
			self.scorer.reset()

	# --- 명령 ---------------------------------------------------------------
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


def main() -> None:
	"""ROS는 뒤 스레드에서 돌리고 aiohttp가 앞에서 돈다."""
	rclpy.init()
	node = Console()
	executor = MultiThreadedExecutor(num_threads=4)
	executor.add_node(node)
	spinner = threading.Thread(target=executor.spin, daemon=True)
	spinner.start()
	try:
		web.run_app(console_web.make_app(node), host='0.0.0.0',
			port=node.port, print=None)
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
