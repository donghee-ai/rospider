#!/usr/bin/env python3
"""공식 팔 IK + 공식 서보 명령으로 바닥 블록 집기 (공식 스택, 시뮬 전용 시험).

우리 IK(`rospider_manipulation.arm_ik`) 대신 공식 ``/arm_kinematics/set_pose_target``
(aarch64 .so)에 목표를 주고 돌려받은 펄스를 ``/servo_controller``로 보낸다 — 실물과
같은 경로다 (ADR-0013). 블록은 시뮬 참값으로 로봇 앞에 놓는다(블록 찾기는 별도).

	python3 official_pick.py                 # 블록을 목표 자리에 놓고 집어 올려 본다
	python3 official_pick.py 0.01 0.01 10    # 블록을 목표에서 (dx, dy m, yaw °) 비낌
	python3 official_pick.py --assist        # 파지 보조(DetachableJoint)도 붙여서
	python3 official_pick.py --find 0.02 0.03 25   # 블록을 비껴 놓고, 참값 대신
	                                         # 카메라(block_finder)로 찾은 자리를 집는다
	python3 official_pick.py --walk 0.6 0 0.05 20  # 블록을 0.6 m 앞(+비낌)에 두고 멀리서
	                                         # 찾아 돌고 걸어간(공식 보행·/odom) 뒤 찾아 집기
	python3 official_pick.py --stack 3       # 블록 3개를 차례로 찾아 걸어가 집고, 탑 자리
	                                         # (빨간 네모)로 걸어가 한 기둥으로 쌓기
	python3 official_pick.py --stack 3 --odom  # 로봇 자세도 참값 대신 /odom: 제자리에서
	                                         # 둘러보며 블록·네모를 odom 틀로 모은 뒤 진행

공식 IK 틀: 원점은 base_link 기준 (+0.067, +0.004, −0.066) — joint1 축 아래, joint2에서
0.192 m 아래, 서 있을 때 바닥 위 약 5 cm (arm_check.py로 추정, 10-24). 피치 90° = 손끝이
아래. 손끝 점은 공식 정의(joint4 축에서 0.167 m, 메시 손가락 끝보다 8 mm 바깥).
10-24 결과: 앞 0.19 m에서 닿는 가장 낮은 손끝 점 5 mm, 집기 3/4 (블록이 1 cm 가까이 +
1.5 cm 옆 + 10° 돌아 있으면 놓침), 파지 보조 없이 46 mm 들어올림.
``--find``: 관찰 자세(예전 vision_pick의 관절각을 펄스로, joint4는 공식 한계 −110°)에서
``block_finder``(컬러 + 높이 평면, 공식 카메라 틀 depth_cam_link)로 블록을 찾아 그 자리로
집는다. 손목(joint5)은 예전 규칙(그리퍼 yaw = joint1 − joint5)으로 블록 긴 축에 맞춘다.
"""
import argparse
import math
import re
import subprocess
import time
from typing import Final

import numpy as np
import rclpy
from arm_kinematics_msgs.srv import SetRobotPose
from geometry_msgs.msg import Pose, Twist
from kinematics_msgs.msg import Traveling
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rospider_interfaces.msg import ModelPoses
from rospider_interfaces.srv import GraspAssist, SetModelPose
from rospider_perception.block_finder import feet_floor_z
from rospider_sim_client.contract import TOPIC_GROUND_TRUTH, TOPIC_MODEL_POSES
from rospider_virtual_hw import topics
from servo_controller_msgs.msg import ServoPosition, ServosPosition
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# 공식 IK 틀 원점 (base_link 기준, m) — arm_check.py 추정값
IK_ORIGIN: Final[np.ndarray] = np.array([0.067, 0.004, -0.066])
# URDF의 base_footprint → base_link 0.116 m은 관절 0 자세 값. 실제 선 자세(공식 70 mm)는
# 3.9 cm 낮아 base_link가 바닥 위 0.0775 m — 발끝 TF로 잰다(block_finder.feet_floor_z).
# 0.116으로 두면 손끝 명령이 실제보다 3.9 cm 낮게 가 2층부터 아래 블록을 밀었다(21판)
URDF_BASE_Z: Final[float] = 0.116
REACH: Final[float] = 0.19  # 집는 점: 로봇 중심 앞 (m)
HOVER_Z: Final[float] = 0.06  # 손끝 점 높이 (바닥 기준, m)
GRASP_MARGIN: Final[float] = 0.005  # 닿는 가장 낮은 높이 위로 이만큼
# 그리퍼 펄스 (ID 24): 열기, 쥐기(안쪽 간격 23 mm ≈ 우리 GRIP_CLOSE −0.235 rad, 공식 예제 450),
# 놓기(31 mm)
OPEN: Final[int] = 600
CLOSE: Final[int] = 444
RELEASE: Final[int] = 476
REST: Final[tuple[tuple[int, int], ...]] = (
	(19, 500), (20, 700), (21, 155), (22, 70), (23, 500), (24, 500))
# 관찰 자세: 예전 vision_pick OBSERVE_JOINTS (0, 0.489, −1.344, −2.077, 0) rad를 펄스로,
# joint4는 공식 한계 −110°(펄스 42)로. 카메라(공식 depth_cam_link)가 앞 0.19 m를 본다
OBSERVE: Final[tuple[tuple[int, int], ...]] = (
	(19, 500), (20, 617), (21, 179), (22, 42), (23, 500))
CAMERA_FRAME: Final[str] = 'depth_cam_link'  # 공식 틀 (x 앞)
# 접근은 공식 traveling의 걸음 수 명령으로 (cmd_vel은 한 주기 단위 — 0.05에 107 mm,
# 0.3 rad/s에 66° — 로만 움직여 정밀하게 못 선다. 10-24 실측). 걸음당 (참값):
# 앞 = 보폭 × 1.9, 회전 = rotation × 1.9 (rad), 옆걸음(direction ±90°) = 보폭 × 1.6
STEP_FORWARD_GAIN: Final[float] = 1.9
STEP_TURN_GAIN: Final[float] = 1.9
STEP_SIDE_GAIN: Final[float] = 1.6
STRIDE_MAX_MM: Final[float] = 40.0
STRIDE_MIN_MM: Final[float] = 5.0
TURN_PER_STEP: Final[float] = math.radians(10.0)
STEP_TIME: Final[float] = 1.0
WALK_TOL: Final[float] = 0.015  # m
TURN_SKIP: Final[float] = math.radians(5.0)  # 이보다 작으면 안 돌고 IK 옆 범위로 집는다
# 도착 뒤 다시 본 블록이 집는 점에서 이보다 멀면 한 번 더 다가간다 (옆은 옆걸음으로)
NEAR_X_TOL: Final[float] = 0.025
NEAR_Y_TOL: Final[float] = 0.025
OTHER_BLOCKS_AWAY: Final[tuple[float, float]] = (3.0, 3.0)  # 시험 때 나머지 블록 치울 곳
# 쌓기 시험: 블록 자리(로봇 시작 자세 기준 앞, 옆, 회전°)와 탑 네모 자리. 한 기둥으로 쌓는다
# (옆에 붙여 놓으려면 예전처럼 틈을 두고 미는 단계가 필요 — 다음)
STACK_BLOCKS: Final[tuple[tuple[float, float, float], ...]] = (
	(0.55, 0.25, 20.0), (0.6, -0.2, -35.0), (0.75, 0.05, 70.0))
STACK_SQUARE: Final[tuple[float, float, float]] = (0.45, 0.55, 0.0)
SQUARE_MODEL: Final[str] = 'stack_square'
# 목표(블록·탑) 앞 이 거리에서 방향·옆을 맞춘 뒤 곧게 들어간다 — 가까이서 돌거나 옆걸음하면
# 다리가 블록·탑을 찬다 (10-24: 탑 옆 12 cm 옆걸음에 1층 블록이 8 cm 밀려남)
LEAD_IN: Final[float] = 0.45
LEAD_Y_TOL: Final[float] = 0.02
LAYER_MM: Final[float] = 15.0  # 블록 높이
PLACE_CLEAR_MM: Final[float] = 2.0  # 놓을 때 쥘 때보다 이만큼 위
RAD_PER_TICK: Final[float] = math.radians(240.0) / 1000  # servo_map과 같다
# arm_pick_node와 같다: 그리퍼 yaw = joint1 + WRIST_SIGN·joint5
WRIST_SIGN: Final[float] = -1.0
FOUND_LINE: Final[re.Pattern] = re.compile(
	r'블록 \(([-\d.]+), ([-\d.]+)\) yaw ([-+\d.]+)°')
SQUARE_LINE: Final[re.Pattern] = re.compile(
	r'네모 \(([-\d.]+), ([-\d.]+)\) yaw ([-+\d.]+)°')
SURVEY_TURNS: Final[int] = 8  # 둘러보기: 45°씩 8번
SURVEY_MERGE_M: Final[float] = 0.10  # 이보다 가까운 두 관측은 같은 블록
SURVEY_MAX_M: Final[float] = 1.1  # 이보다 먼 관측은 버린다 (멀리 보기는 1 m까지)
# 운반 자세: 손끝 점 (앞, 높이) — 몸 가까이·위로 들고 걷는다. 쥠 확인(block_finder --held)
# 은 이 자세의 카메라 창 나무색 비율로: 든 채 0.54, 빈손 0.07 (10-24 보정, 실험-0027 ⑩)
CARRY: Final[tuple[float, float]] = (0.15, 0.10)
HELD_MIN: Final[float] = 0.25  # 든 채 0.39~0.58, 빈손 0.07 (10판에 0.39 → 0.4에서 내림)
HELD_LINE: Final[re.Pattern] = re.compile(r'쥠 ([\d.]+)')
# 든 채 네모를 볼 때 손목(ID 23)을 쥘 때 각도에서 90° 돌린다: 블록의 긴 축이 카메라 쪽으로
# 뻗으면 0.30~0.35 m에서 네모가 가려져 옆으로 11~18 cm 틀리게 보인다 (예전 스택 holding_pose)
HOLD_WRIST_TURN: Final[int] = 375  # 90° (240°/1000 펄스)
RELOOK: Final[float] = 0.30  # 탑 네모를 이 거리에서 한 번 더 본다 (0.19 m는 가려서 안 됨)
RELOOK_X_TOL: Final[float] = 0.015  # 다시 본 앞거리가 odom 추정과 이보다 다르면 odom 값
# 덧씌우기 다리 오도메트리는 앞걷기 변위를 참값의 0.913배로 잰다(0.12·0.30 m 5번, 10-24).
# 마지막 곧게 들어가기에서 odom 변위에 이 배율을 곱해 네모 자리를 옮긴다
ODOM_SCALE: Final[float] = 1 / 0.913
TOP_TOL: Final[float] = 0.05  # 윗블록 다시 찾기가 예상 자리와 이보다 멀면 안 믿는다
RETREAT: Final[float] = 0.15  # 놓은 뒤 곧게 물러나는 거리 — 제자리 회전이 앞발로 탑을 찬다(16판)
BLOCK: Final[str] = 'jenga_0'
BLOCK_HALF_HEIGHT: Final[float] = 0.0075
LIFT_OK_M: Final[float] = 0.03


class OfficialPick(Node):
	"""공식 IK·서보로 집기 한 번."""

	def __init__(self) -> None:
		super().__init__('official_pick')
		self._ik = self.create_client(
			SetRobotPose, '/arm_kinematics/set_pose_target')
		self._set_pose = self.create_client(
			SetModelPose, '/sim/set_model_pose')
		self._assist = self.create_client(GraspAssist, '/sim/grasp_assist')
		for client in (self._ik, self._set_pose, self._assist):
			client.wait_for_service(timeout_sec=10)
		self._servo = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 1)
		self._cmd = self.create_publisher(Twist, topics.TOPIC_CMD_VEL, 1)
		self._stand = self.create_publisher(
			Traveling, topics.TOPIC_TRAVELING, 1)
		self.odom: Pose | None = None
		self.create_subscription(
			Odometry, '/odom', lambda m: setattr(self, 'odom', m.pose.pose), 10)
		self.truth: Pose | None = None
		self.held_name: str | None = None  # 쥠 확인 때 참값으로 떠 있던 블록(진단)
		self.last_wrist = 500  # 마지막 move()의 손목 펄스
		self.base_z = URDF_BASE_Z  # spin()이 발끝 TF로 한 번 잰다
		self._tf_buffer = None
		self.grasp_wrist = 500  # 쥘 때 손목 펄스 (든 채 볼 때 여기서 90° 돌린다)
		self.grasp_z = GRASP_MARGIN
		self.is_odom = False  # 로봇 자세를 /odom으로 (참값 없이)
		self.models: dict[str, Pose] = {}
		self.create_subscription(
			Odometry, TOPIC_GROUND_TRUTH,
			lambda m: setattr(self, 'truth', m.pose.pose), 10)
		self.create_subscription(
			ModelPoses, TOPIC_MODEL_POSES, self._on_models, 10)

	def _on_models(self, msg: ModelPoses) -> None:
		for name, pose in zip(msg.names, msg.poses):
			self.models[name] = pose

	def spin(self, seconds: float) -> None:
		"""콜백을 돌리며 기다린다. 처음엔 발끝 TF로 선 높이(base_z)를 잰다."""
		if self._tf_buffer is None:
			import tf2_ros
			self._tf_buffer = tf2_ros.Buffer()
			self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			rclpy.spin_once(self, timeout_sec=0.05)
		if self.base_z == URDF_BASE_Z:
			floor = feet_floor_z(self._tf_buffer, 'base_footprint')
			if floor != 0.0:
				self.base_z = URDF_BASE_Z + floor
				print(f'선 높이: base_link 바닥 위 {self.base_z:.4f} m (발끝 TF)')

	def call(self, client: object, request: object) -> object:
		"""서비스 한 번 (5 s)."""
		future = client.call_async(request)
		rclpy.spin_until_future_complete(self, future, timeout_sec=5)
		return future.result()

	def servos(self, pairs: tuple, duration: float = 1.5) -> None:
		"""공식 서보 위치 명령 (펄스)."""
		msg = ServosPosition()
		msg.duration, msg.position_unit = duration, 'pulse'
		msg.position = [
			ServoPosition(id=i, position=float(p)) for i, p in pairs]
		self._servo.publish(msg)

	def solve(self, x: float, y: float, z_ground: float, pitch: float) -> list:
		"""base_link 목표(바닥 기준 높이) → 공식 IK 펄스 (없으면 빈 목록)."""
		target = np.array([x, y, z_ground - self.base_z]) - IK_ORIGIN
		req = SetRobotPose.Request()
		req.position = [float(v) for v in target]
		req.pitch, req.pitch_range = pitch, [-180.0, 180.0]
		req.resolution, req.duration = 1.0, 1.0
		res = self.call(self._ik, req)
		if res is None or not res.success or len(res.pulse) < 4:
			return []
		return list(res.pulse)

	def move(
		self, x: float, y: float, z_ground: float, pitch: float = 90.0,
		grip_yaw: float = 0.0,
	) -> bool:
		"""IK 해를 서보로 보내고 2.5 s 기다린다. grip_yaw: 그리퍼 yaw (base_link, rad)."""
		pulse = self.solve(x, y, z_ground, pitch)
		if not pulse:
			self.get_logger().warning(f'IK 해 없음 {(x, y, z_ground, pitch)}')
			return False
		joint1 = (pulse[0] - 500) * RAD_PER_TICK
		wrist = (grip_yaw - joint1) / WRIST_SIGN
		wrist = (wrist + math.pi / 2) % math.pi - math.pi / 2
		wrist_pulse = int(round(500 + wrist / RAD_PER_TICK))
		self.last_wrist = wrist_pulse
		self.servos(((19, pulse[0]), (20, pulse[1]), (21, pulse[2]),
			(22, pulse[3]), (23, wrist_pulse)))
		self.spin(2.5)
		return True

	def lowest(self, x: float, pitch: float = 90.0) -> float | None:
		"""앞 x에서 IK가 푸는 가장 낮은 손끝 점 높이 (바닥 기준, 5 mm 단위)."""
		for z in np.arange(-0.02, 0.06, 0.005):
			if self.solve(x, 0.0, float(z), pitch):
				return float(z)
		return None

	def robot_yaw(self) -> tuple[float, float, float]:
		"""로봇 자세 (x, y, yaw) — 참값, 또는 --odom이면 /odom (odom 틀)."""
		if self.is_odom:
			return self.odom_xy_yaw()
		p = self.truth
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		return p.position.x, p.position.y, yaw

	def find_block(
		self, pose: tuple[tuple[int, int], ...] = OBSERVE, is_far: bool = False,
		layer: int = 1,
	) -> tuple[float, float, float] | None:
		"""팔 자세 pose에서 block_finder로 가장 가까운 블록 → base_link (x, y, 상대 yaw).

		block_finder는 자기 노드를 띄우므로 따로 돌린다(subprocess). 월드 좌표는
		로봇 참값으로 base_link 틀로 돌린다 (로봇 자세는 시뮬 지름길).
		가까운 관찰은 OBSERVE(0.19 m 앞), 먼 관찰은 REST(카메라 47° 아래, 0.23~1 m).
		"""
		self.servos(pose, 1.5)
		self.spin(3.0)
		run = subprocess.run(
			['ros2', 'run', 'rospider_perception', 'block_finder',
				'--camera-frame', CAMERA_FRAME, '--layer', str(layer),
				'--pose', 'odom' if self.is_odom else 'truth']
			+ (['--far'] if is_far else []),
			capture_output=True, text=True, timeout=60)
		self.last_found = [
			(float(m[1]), float(m[2]), math.radians(float(m[3])))
			for m in FOUND_LINE.finditer(run.stdout)]
		rx, ry, ryaw = self.robot_yaw()
		c, sn = math.cos(ryaw), math.sin(ryaw)
		best = None
		for m in FOUND_LINE.finditer(run.stdout):
			wx, wy, wyaw = float(m[1]), float(m[2]), math.radians(float(m[3]))
			dx, dy = wx - rx, wy - ry
			bx, by = c * dx + sn * dy, -sn * dx + c * dy
			rel = (wyaw - ryaw + math.pi / 2) % math.pi - math.pi / 2
			nearer = best is None or math.hypot(bx, by) < math.hypot(*best[:2])
			if nearer:
				best = (bx, by, rel)
		print('찾은 블록 (base_link):', best and tuple(round(v, 3) for v in best))
		return best

	def odom_xy_yaw(self) -> tuple[float, float, float]:
		"""공식 /odom (x, y, yaw)."""
		p = self.odom
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		return p.position.x, p.position.y, yaw

	def stop(self) -> None:
		"""공식 멈춤: cmd_vel 0 뒤 traveling gait 0 (cmd_vel 0만으론 제자리걸음)."""
		self._cmd.publish(Twist())
		halt = Traveling()
		halt.gait, halt.time = 0, 1.0
		self._stand.publish(halt)
		self.spin(2.0)

	def steps(
		self, count: int, stride_mm: float = 0.0, rotation: float = 0.0,
		direction: float = 0.0,
	) -> None:
		"""공식 traveling 걸음 count번 (gait 2) 보내고 끝날 때까지 기다린 뒤 선다."""
		msg = Traveling()
		msg.gait, msg.steps, msg.time = 2, int(count), STEP_TIME
		msg.stride, msg.height = float(stride_mm), 20.0
		msg.rotation, msg.direction = float(rotation), float(direction)
		msg.interrupt, msg.relative_height = True, False
		self._stand.publish(msg)
		self.spin(STEP_TIME * count + 2.5)
		self.stop()

	def turn(self, angle: float) -> None:
		"""제자리 회전 angle [rad] — 걸음당 약 10°씩, 회전만 (보폭 0)."""
		if abs(angle) < TURN_SKIP:
			return
		_, _, yaw0 = self.odom_xy_yaw()
		count = max(1, round(abs(angle) / TURN_PER_STEP))
		self.steps(count, 0.0, angle / (STEP_TURN_GAIN * count))
		_, _, yaw = self.odom_xy_yaw()
		turned = (yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi
		print(f'  돌기 {math.degrees(angle):+.1f}° ({count}걸음) → odom '
			f'{math.degrees(turned):+.1f}°')

	def walk(self, distance: float) -> None:
		"""앞(+)·뒤(−)로 distance [m] — 보폭 ≤ 40 mm 걸음 수로 (뒤는 direction 180°)."""
		if abs(distance) <= WALK_TOL:
			return
		x0, y0, _ = self.odom_xy_yaw()
		per_step = STRIDE_MAX_MM / 1000 * STEP_FORWARD_GAIN
		count = max(1, math.ceil(abs(distance) / per_step))
		stride = max(
			STRIDE_MIN_MM, abs(distance) * 1000 / (STEP_FORWARD_GAIN * count))
		self.steps(count, stride, 0.0, 0.0 if distance > 0 else math.pi)
		x, y, _ = self.odom_xy_yaw()
		print(f'  걷기 {distance:.3f} m ({count}걸음 × {stride:.0f} mm) → odom '
			f'{math.hypot(x - x0, y - y0):.3f} m')

	def sidestep(self, offset: float) -> None:
		"""옆으로 offset [m] (+ 왼쪽) — direction ±90° 걸음."""
		if abs(offset) < WALK_TOL:
			return
		per_step = STRIDE_MAX_MM / 1000 * STEP_SIDE_GAIN
		count = max(1, math.ceil(abs(offset) / per_step))
		stride = max(
			STRIDE_MIN_MM, abs(offset) * 1000 / (STEP_SIDE_GAIN * count))
		self.steps(count, stride, 0.0, math.copysign(math.pi / 2, offset))
		print(f'  옆걸음 {offset * 1000:+.0f} mm ({count}걸음 × {stride:.0f} mm)')

	def clear_others(self) -> None:
		"""시험용: 집을 블록 말고 나머지 젠가 블록을 멀리 치운다."""
		for i in range(9):
			name = f'jenga_{i}'
			if name == BLOCK:
				continue
			req = SetModelPose.Request()
			req.name = name
			req.pose.position.x = OTHER_BLOCKS_AWAY[0]
			req.pose.position.y = OTHER_BLOCKS_AWAY[1] + 0.1 * i
			req.pose.position.z = BLOCK_HALF_HEIGHT
			req.pose.orientation.w = 1.0
			self.call(self._set_pose, req)

	def place_block(
		self, dx: float, dy: float, dyaw_deg: float, ahead: float = REACH
	) -> None:
		"""블록을 로봇 앞 ahead(+비낌)에 참값으로 놓는다."""
		p = self.truth
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		ox, oy = ahead + dx, dy
		req = SetModelPose.Request()
		req.name = BLOCK
		c, sn = math.cos(yaw), math.sin(yaw)
		req.pose.position.x = p.position.x + ox * c - oy * sn
		req.pose.position.y = p.position.y + ox * sn + oy * c
		req.pose.position.z = BLOCK_HALF_HEIGHT
		q = quaternion_from_euler(0.0, 0.0, yaw + math.radians(dyaw_deg))
		(req.pose.orientation.x, req.pose.orientation.y,
			req.pose.orientation.z, req.pose.orientation.w) = q
		self.call(self._set_pose, req)
		self.spin(1.5)

	def approach(self) -> bool:
		"""멀리서 찾아(REST 자세) 돌고 걸어가 블록을 앞 REACH에 둔다.

		도착 뒤 가까운 자세로 다시 보고, 집는 점에서 많이 벗어나 있으면 한 번 더 다가간다.
		"""
		found = self.find_block(REST[:5], is_far=True)
		if found is None:
			print('멀리서 블록을 못 찾았다')
			return False
		for attempt in range(3):
			bx, by, _ = found
			print(f'  본 블록: 앞 {bx:.3f} 옆 {by:.3f}')
			near = abs(bx - REACH) < NEAR_X_TOL and abs(by) < NEAR_Y_TOL
			if attempt and near:
				return True
			if attempt == 0:  # 멀리서: 돌아서 똑바로 보고 걷는다
				self.turn(math.atan2(by, bx))
				self.walk(math.hypot(bx, by) - REACH)
			else:  # 가까이서: 옆걸음·앞걸음으로 맞춘다
				self.sidestep(by)
				self.walk(bx - REACH)
			found = self.find_block()
			if found is None:
				found = self.find_block(REST[:5], is_far=True)
			if found is None:
				print('다가간 뒤 블록을 못 찾았다')
				return False
		return True

	def model_xy_yaw(self, name: str) -> tuple[float, float, float]:
		"""시뮬 모델 참값 (x, y, yaw)."""
		p = self.models[name]
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		return p.position.x, p.position.y, yaw

	def relative(self, wx: float, wy: float, wyaw: float = 0.0) -> tuple:
		"""월드 점 → base_link (x, y, 상대 yaw) — 로봇 참값으로."""
		rx, ry, ryaw = self.robot_yaw()
		c, sn = math.cos(ryaw), math.sin(ryaw)
		dx, dy = wx - rx, wy - ry
		rel = (wyaw - ryaw + math.pi / 2) % math.pi - math.pi / 2
		return c * dx + sn * dy, -sn * dx + c * dy, rel

	def set_model(
		self, name: str, x: float, y: float, z: float, yaw: float
	) -> None:
		"""모델을 월드 자세로 (시뮬 지름길)."""
		req = SetModelPose.Request()
		req.name = name
		req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, z
		q = quaternion_from_euler(0.0, 0.0, yaw)
		(req.pose.orientation.x, req.pose.orientation.y,
			req.pose.orientation.z, req.pose.orientation.w) = q
		self.call(self._set_pose, req)

	def hold_wrist(self) -> int:
		"""든 채 볼 때 손목 펄스: 쥘 때 각도에서 90°."""
		wrist = self.grasp_wrist + HOLD_WRIST_TURN
		return wrist - 2 * HOLD_WRIST_TURN if wrist > 1000 else wrist

	def find_square(
		self, is_holding: bool = False,
	) -> tuple[float, float, float] | None:
		"""쉬는 자세에서 block_finder --square로 탑 네모 → base_link (x, y, 상대 yaw)."""
		wrist = self.hold_wrist() if is_holding else 500
		self.servos(REST[:4] + ((23, wrist),), 1.5)
		self.spin(3.0)
		_, _, ryaw = self.robot_yaw()
		run = subprocess.run(
			['ros2', 'run', 'rospider_perception', 'block_finder',
				'--camera-frame', CAMERA_FRAME, '--square',
				f'{math.degrees(ryaw):.1f}',
				'--pose', 'odom' if self.is_odom else 'truth'],
			capture_output=True, text=True, timeout=60)
		m = SQUARE_LINE.search(run.stdout)
		if m is None:
			print('  카메라로 네모를 못 찾았다')
			return None
		self.last_square = (
			float(m[1]), float(m[2]), math.radians(float(m[3])))
		found = self.relative(
			float(m[1]), float(m[2]), math.radians(float(m[3])))
		print('  카메라로 본 네모 (base_link):', tuple(round(v, 3) for v in found))
		return found

	def diag_held(self, x: float, y: float, z: float, yaw: float) -> None:
		"""진단(시뮬 참값): 놓기 직전 든 블록이 명령한 자리에서 얼마나 벗어나 있나."""
		if not self.held_name or self.truth is None:
			return
		p, m = self.truth, self.models[self.held_name]
		ryaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		byaw = euler_from_quaternion([
			m.orientation.x, m.orientation.y, m.orientation.z,
			m.orientation.w])
		dx, dy = m.position.x - p.position.x, m.position.y - p.position.y
		c, sn = math.cos(ryaw), math.sin(ryaw)
		bx, by = c * dx + sn * dy, -sn * dx + c * dy
		bz = m.position.z  # 바닥 기준 (블록 참값 z는 월드)
		rel = (byaw[2] - ryaw - yaw + math.pi / 2) % math.pi - math.pi / 2
		print(f'    [참값] 놓기 직전 든 블록: 명령보다 앞 {(bx - x) * 1000:+.0f} '
			f'옆 {(by - y) * 1000:+.0f} 높이 {bz * 1000:.0f}(손끝 {z * 1000:.0f}) '
			f'mm, yaw {math.degrees(rel):+.1f}°, 롤·피치 '
			f'{math.degrees(byaw[0]):+.0f}/{math.degrees(byaw[1]):+.0f}°')

	def diag_blocks(self, label: str, names: list) -> None:
		"""진단(시뮬 참값): 블록들의 네모 중심 거리 (mm) — 어느 단계에서 탑이 밀리는지."""
		if SQUARE_MODEL not in self.models:
			return
		tx, ty, _ = self.model_xy_yaw(SQUARE_MODEL)
		print(f'    [참값] {label} 블록들(네모 중심에서 mm):', {
			n: round(math.hypot(
				self.models[n].position.x - tx,
				self.models[n].position.y - ty) * 1000)
			for n in names if n in self.models})

	def diag_square(self, label: str, est: tuple | None) -> None:
		"""진단(시뮬 참값): 네모의 base_link 자리와 추정의 차이를 찍는다."""
		if SQUARE_MODEL not in self.models or self.truth is None:
			return
		tx, ty, tyaw = self.model_xy_yaw(SQUARE_MODEL)
		p = self.truth
		ryaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		dx, dy = tx - p.position.x, ty - p.position.y
		c, sn = math.cos(ryaw), math.sin(ryaw)
		bx, by = c * dx + sn * dy, -sn * dx + c * dy
		rel = (tyaw - ryaw + math.pi / 4) % (math.pi / 2) - math.pi / 4
		line = f'    [참값] {label}: 네모 앞 {bx:.3f} 옆 {by:.3f} yaw {rel:+.2f}'
		if est is not None:
			line += (f' — 추정 차 {(est[0] - bx) * 1000:+.0f}/'
				f'{(est[1] - by) * 1000:+.0f} mm')
		print(line)

	def survey(self) -> tuple[list, tuple | None]:
		"""제자리에서 45°씩 돌며 멀리 보기 — 블록들과 네모를 (odom/월드) 틀 좌표로 모은다."""
		blocks: list = []
		square = None
		for look in range(SURVEY_TURNS):
			self.find_block(REST[:5], is_far=True)
			rx, ry, ryaw = self.robot_yaw()
			seen = getattr(self, 'last_found', [])
			print(f'  보기 {look + 1} (로봇 {rx:.2f}, {ry:.2f}, '
				f'{math.degrees(ryaw):.0f}°): ' + ', '.join(
					f'({wx:.2f}, {wy:.2f}) {math.hypot(wx - rx, wy - ry):.2f} m'
					for wx, wy, _ in seen))
			for wx, wy, wyaw in seen:
				if math.hypot(wx - rx, wy - ry) > SURVEY_MAX_M:
					continue
				if all(math.hypot(wx - bx, wy - by) > SURVEY_MERGE_M
						for bx, by, _ in blocks):
					blocks.append((wx, wy, wyaw))
			if square is None and self.find_square() is not None:
				square = self.last_square
			self.turn(2 * math.pi / SURVEY_TURNS)
		print(f'  둘러보기: 블록 {len(blocks)}개, 네모 '
			f'{"있음" if square else "없음"}')
		return blocks, square

	def lead_in(self, wx: float, wy: float) -> tuple[float, float]:
		"""월드 점(참값)이 앞 LEAD_IN에 똑바로 오도록 돌고 걸어간다."""
		for attempt in range(3):
			bx, by, _ = self.relative(wx, wy)
			print(f'  목표 점: 앞 {bx:.3f} 옆 {by:.3f}')
			if abs(by) < LEAD_Y_TOL and abs(bx - LEAD_IN) < 0.06:
				break
			self.turn(math.atan2(by, bx))
			bx, by, _ = self.relative(wx, wy)
			self.walk(math.hypot(bx, by) - LEAD_IN)
		bx, by, _ = self.relative(wx, wy)
		if abs(by) >= LEAD_Y_TOL:
			self.turn(math.atan2(by, bx))
			bx, by, _ = self.relative(wx, wy)
		return bx, by

	def straight_in(self, bx: float) -> None:
		"""앞 bx에 있는 목표가 REACH에 오도록 곧게 걷는다 (한 번 더 보정)."""
		print(f'  곧게 들어가기: 앞 {bx:.3f}')
		self.walk(bx - REACH)

	def approach_point(self, wx: float, wy: float) -> tuple[float, float]:
		"""월드 점(참값)이 앞 REACH에 오도록 (lead_in → straight_in). 도착 뒤 상대 위치."""
		bx, _ = self.lead_in(wx, wy)
		self.straight_in(bx)
		bx, by, _ = self.relative(wx, wy)
		if abs(bx - REACH) > NEAR_X_TOL:
			self.walk(bx - REACH)
			bx, by, _ = self.relative(wx, wy)
		print(f'  도착: 앞 {bx:.3f} 옆 {by:.3f}')
		return bx, by

	def pick_found(self, x: float, y: float, yaw: float) -> bool:
		"""base_link (x, y, yaw)의 바닥 블록을 집어 들고 든 채로 끝난다."""
		self.servos(((24, OPEN),), 1.0)
		self.spin(1.2)
		low = self.lowest(math.hypot(x, y))
		grasp_z = max(low if low is not None else 0.0, 0.0) + GRASP_MARGIN
		self.grasp_z = grasp_z
		self.move(x, y, HOVER_Z, grip_yaw=yaw)
		self.move(x, y, grasp_z, grip_yaw=yaw)
		self.servos(((24, CLOSE),), 0.8)
		self.spin(1.5)
		self.grasp_wrist = self.last_wrist
		self.move(x, y, HOVER_Z + 0.02, grip_yaw=yaw)
		return self.is_held()

	def advance(
		self, target: tuple[float, float, float], pose0: tuple,
	) -> tuple[float, float, float]:
		"""pose0(odom)에서 본 base_link 목표를 지금 odom 자세 기준으로 옮긴다 (배율 보정)."""
		bx, by, rel = target
		x, y, yaw = self.odom_xy_yaw()
		dx, dy = (x - pose0[0]) * ODOM_SCALE, (y - pose0[1]) * ODOM_SCALE
		c, sn = math.cos(pose0[2]), math.sin(pose0[2])
		fx, fy = c * dx + sn * dy, -sn * dx + c * dy  # 이동을 옛 base 틀로
		dyaw = (yaw - pose0[2] + math.pi) % (2 * math.pi) - math.pi
		c2, s2 = math.cos(dyaw), math.sin(dyaw)
		return (c2 * (bx - fx) + s2 * (by - fy),
			-s2 * (bx - fx) + c2 * (by - fy), rel - dyaw)

	def carry(self) -> bool:
		"""운반 자세로 (든 채 걷기·쥠 확인)."""
		return self.move(CARRY[0], 0.0, CARRY[1])

	def is_held(self) -> bool:
		"""운반 자세에서 카메라로 블록을 쥐고 있는지 (시뮬 서보 위치 읽기는 명령값만 돌려줘
		못 쓴다 — 실기체도 같은 길을 쓸 수 있게 카메라로)."""
		self.carry()
		self.spin(1.0)
		run = subprocess.run(
			['ros2', 'run', 'rospider_perception', 'block_finder',
				'--camera-frame', CAMERA_FRAME, '--held'],
			capture_output=True, text=True, timeout=60)
		m = HELD_LINE.search(run.stdout)
		frac = float(m[1]) if m else 0.0
		held = frac >= HELD_MIN
		lifted = [  # 진단(시뮬 참값): 실제로 떠 있는 블록
			n for n, p in self.models.items()
			if n.startswith('jenga_') and p.position.z > LIFT_OK_M]
		self.held_name = lifted[0] if lifted else None
		print(f'  쥠 확인: {frac:.2f} → {"들고 있음" if held else "빈손"}'
			f'  (참값으로 떠 있는 블록: {lifted})')
		return held

	def pick_retry(self) -> bool:
		"""빈손이면 가까이서 다시 찾아 한 번 더 집는다."""
		found = self.find_block()
		if found is None:
			self.walk(-0.04)
			found = self.find_block()
		if found is None:
			print('  다시 집기: 블록을 못 찾았다')
			return False
		return self.pick_found(*found)

	def place_held(self, x: float, y: float, yaw: float, layer: int) -> bool:
		"""든 블록을 base_link (x, y, yaw)의 layer층(0부터)에 놓는다."""
		z = self.grasp_z + (LAYER_MM * layer + PLACE_CLEAR_MM) / 1000
		self.move(x, y, HOVER_Z + LAYER_MM * layer / 1000, grip_yaw=yaw)
		self.move(x, y, z, grip_yaw=yaw)
		self.diag_held(x, y, z, yaw)
		self.servos(((24, RELEASE),), 0.8)
		self.spin(1.2)
		self.move(x, y, HOVER_Z + LAYER_MM * layer / 1000, grip_yaw=yaw)
		self.servos(REST, 2.0)
		self.spin(2.5)
		return True

	def survey_only(self) -> None:
		"""장면(블록 3개·네모)을 놓고 둘러보기 결과를 참값(odom 틀로 변환)과 견준다."""
		self.spin(2.0)
		self.clear_others()
		p = self.truth
		tyaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		tx, ty = p.position.x, p.position.y
		c, sn = math.cos(tyaw), math.sin(tyaw)
		for i, (ahead, side, deg) in enumerate(STACK_BLOCKS):
			self.set_model(f'jenga_{i}', tx + ahead * c - side * sn,
				ty + ahead * sn + side * c, BLOCK_HALF_HEIGHT,
				tyaw + math.radians(deg))
		qa, qs = STACK_SQUARE[:2]
		sx, sy = tx + qa * c - qs * sn, ty + qa * sn + qs * c
		self.set_model(SQUARE_MODEL, sx, sy, 0.0, tyaw)
		self.spin(1.5)
		ox, oy, oyaw = self.odom_xy_yaw()
		blocks, square = self.survey()
		# 참값 → odom 틀 (둘러보기 시작 때의 두 자세로)
		d = oyaw - tyaw
		cd, sd = math.cos(d), math.sin(d)
		for i in range(3):
			wx, wy, _ = self.model_xy_yaw(f'jenga_{i}')
			ex, ey = wx - tx, wy - ty
			qx, qy = ox + ex * cd - ey * sd, oy + ex * sd + ey * cd
			near = min(
				(math.hypot(qx - bx, qy - by) for bx, by, _ in blocks),
				default=float('nan'))
			print(f'  jenga_{i} 참값(odom 틀) ({qx:.2f}, {qy:.2f}) — '
				f'가장 가까운 관측 {near * 1000:.0f} mm')
		print('  네모 관측:', square)

	def stack(self, count: int) -> bool:
		"""블록 count개를 찾아 걸어가 집고, 탑 네모로 걸어가 한 기둥으로 쌓는다."""
		self.spin(2.0)
		self.clear_others()
		p = self.truth  # 장면 배치는 월드(참값) 틀 — --odom이어도
		ryaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		rx, ry = p.position.x, p.position.y
		c, sn = math.cos(ryaw), math.sin(ryaw)

		def world(ahead: float, side: float) -> tuple[float, float]:
			return rx + ahead * c - side * sn, ry + ahead * sn + side * c

		sx, sy = world(*STACK_SQUARE[:2])
		self.set_model(
			SQUARE_MODEL, sx, sy, 0.0, ryaw + math.radians(STACK_SQUARE[2]))
		names = [f'jenga_{i}' for i in range(count)]
		for name, (ahead, side, deg) in zip(names, STACK_BLOCKS):
			bx, by = world(ahead, side)
			self.set_model(
				name, bx, by, BLOCK_HALF_HEIGHT, ryaw + math.radians(deg))
		self.spin(1.5)
		seen_blocks: list = []
		seen_square = None
		if self.is_odom:  # 참값 없이: 둘러보며 블록·네모를 odom 틀로
			seen_blocks, seen_square = self.survey()
			if seen_square is None or len(seen_blocks) < count:
				print('둘러보기에서 다 못 찾았다')
				return False
		results = []
		for layer, name in enumerate(names):
			print(f'=== {name} → {layer + 1}층')
			if self.is_odom:
				rx, ry, _ = self.robot_yaw()
				wx, wy, _ = min(
					seen_blocks, key=lambda b: math.hypot(b[0] - rx, b[1] - ry))
				seen_blocks.remove((wx, wy, _))
			else:
				wx, wy, _ = self.model_xy_yaw(name)
			if self.is_odom:
				# 둘러보기 위치는 6~8 cm 틀린다 → 0.45 m 앞에서 다시 보고 들어간다
				self.lead_in(wx, wy)
				self.diag_blocks('블록 앞 도착', names)
				seen = self.find_block(REST[:5], is_far=True)
				if seen is not None and math.hypot(seen[0], seen[1]) < 0.8:
					if abs(math.atan2(seen[1], seen[0])) > TURN_SKIP:
						self.turn(math.atan2(seen[1], seen[0]))
						seen = self.find_block(REST[:5], is_far=True) or seen
					self.straight_in(math.hypot(seen[0], seen[1]))
				else:
					bx, _, _ = self.relative(wx, wy)
					self.straight_in(bx)
			else:
				self.approach_point(wx, wy)
			found = self.find_block()
			if found is None:  # 너무 가까우면 손가락 사이에 잘려 안 잡힌다 → 조금 물러나 다시
				self.walk(-0.04)
				found = self.find_block()
			if found is None:  # 한 번 더: 멀리 보기로 남은 어긋남을 맞추고
				seen = self.find_block(REST[:5], is_far=True)
				if seen is not None:
					self.sidestep(seen[1])
					self.walk(seen[0] - REACH)
					found = self.find_block()
			if found is None:
				print('블록을 못 찾았다')
				return False
			if not self.pick_found(*found) and not self.pick_retry():
				return False
			self.diag_blocks('집은 뒤', names)
			if self.is_odom:
				tx, ty, tyaw = seen_square
			else:
				tx, ty, tyaw = self.model_xy_yaw(SQUARE_MODEL)
			self.lead_in(tx, ty)
			self.diag_blocks('탑 0.45 m 도착', names)
			# 여기부터 카메라: 0.45 m 앞에서 본 네모로 방향을 맞추고, 곧게 걸은 거리(odom)를
			# 빼서 놓을 자리를 정한다. 0.19 m까지 다가가면 다리·집게에 가려 네모 중심이 10 cm
			# 틀린다 (3판) — 가까이서는 다시 보지 않는다
			square = self.find_square(is_holding=True)
			if square and abs(math.atan2(square[1], square[0])) > TURN_SKIP:
				self.turn(math.atan2(square[1], square[0]))
				square = self.find_square(is_holding=True) or square
			if square is None:
				bx, by, rel = self.relative(tx, ty, tyaw)
			else:
				bx, by, rel = square
			self.diag_square('0.45 m에서', (bx, by))
			if layer > 0:
				# 쌓인 윗블록을 여기서 찾아 그 위에 놓는다. 든 블록이 화면 아래를 가려 0.35 m보다
				# 가까운 건 안 보인다(0.35~0.45 m에서 2 mm 안, 10-24 정적 시험)
				top = self.find_block(
					REST[:4] + ((23, self.hold_wrist()),), layer=layer)
				self.diag_square('0.45 m 윗블록', top)
				if top is not None and math.hypot(
						top[0] - bx, top[1] - by) < TOP_TOL:
					bx, by, rel = top
					print('  윗블록을 봄:', tuple(round(v, 3) for v in top))
				elif top is not None:
					print('  윗블록 후보가 예상과 멀다 — 무시:',
						tuple(round(v, 3) for v in top))
			self.carry()
			# 0.30 m에서 한 번 더: 앞은 다시 본 값(odom 추정과 맞을 때만), 옆·yaw는 odom으로 옮김
			pose0 = self.odom_xy_yaw()
			self.walk(bx - RELOOK)
			bx, by, rel = self.advance((bx, by, rel), pose0)
			self.diag_square('0.30 m 걸은 뒤 odom 추정', (bx, by))
			again = self.find_square(is_holding=True)
			self.diag_square('0.30 m 다시 봄', again)
			if again is not None:
				# 앞거리만 다시 본 값으로: 옆·yaw는 0.45 m 시점(참값과 1 mm 안)을 odom으로
				# 옮긴 쪽이 낫다 — 든 블록 때문에 0.30 m 시점은 옆으로 6~11 mm 틀린다(16~18판)
				print(f'  다시 본 네모: 앞 {again[0]:.3f} (odom 추정 {bx:.3f})')
				if abs(again[0] - bx) < RELOOK_X_TOL:
					bx = again[0]
			self.carry()
			self.diag_blocks('0.30 m에서', names)
			pose0 = self.odom_xy_yaw()
			self.straight_in(bx)
			self.diag_blocks('들어간 뒤', names)
			bx, by, rel = self.advance((bx, by, rel), pose0)
			self.diag_square('들어간 뒤 odom 추정', (bx, by))
			if not self.is_held():  # 오다 떨어뜨렸으면 그 자리에서 다시 집는다
				print('  운반 중 떨어뜨림')
				if not self.pick_retry():
					return False
			print(f'  놓을 자리 (base_link): 앞 {bx:.3f} 옆 {by:.3f} yaw {rel:+.2f}')
			if abs(bx - REACH) > 0.06:
				print('  집는 점에서 너무 멀다 — 놓기 중단')
				return False
			self.place_held(bx, by, rel, layer)
			self.walk(-RETREAT)  # 탑 앞에서 돌면 앞발이 탑을 찬다 — 먼저 물러난다
			self.diag_blocks('물러난 뒤', names)
			tx, ty, tyaw = self.model_xy_yaw(SQUARE_MODEL)  # 채점은 참값으로
			name = self.held_name or name  # 실제로 든 블록으로 채점
			px, py, pyaw = self.model_xy_yaw(name)
			err = math.hypot(px - tx, py - ty)
			z = self.models[name].position.z
			dyaw = (math.degrees(pyaw - tyaw) + 45) % 90 - 45
			results.append((name, err, z, dyaw))
			print(f'  놓인 자리: 중심에서 {err * 1000:.1f} mm, z {z * 1000:.1f} mm, '
				f'yaw {dyaw:+.1f}°')
			print('  블록들(참값, 네모 중심에서 mm):', {
				n: round(math.hypot(
					self.models[n].position.x - tx,
					self.models[n].position.y - ty) * 1000)
				for n in names})
		print('결과:', [(n, round(e * 1000, 1), round(z * 1000, 1), round(d, 1))
			for n, e, z, d in results])
		return True

	def run(
		self, dx: float, dy: float, dyaw: float, is_assisted: bool,
		is_found: bool = False, walk_from: float = 0.0,
	) -> bool:
		"""놓기 → (멀리서 찾아 걷기) → (찾기) → 열기 → 위 → 내려 쥐기 → 들기 → 판정
		→ 내려놓기 → 쉼."""
		self.spin(2.0)
		if walk_from > 0:
			self.clear_others()
		self.place_block(dx, dy, dyaw, walk_from if walk_from > 0 else REACH)
		z0 = self.models[BLOCK].position.z
		x, y, yaw = REACH, 0.0, 0.0
		if walk_from > 0:
			is_found = True
			if not self.approach():
				return False
		if is_found:
			found = self.find_block()
			if found is None:
				print('블록을 못 찾았다')
				return False
			x, y, yaw = found
		self.servos(((24, OPEN),), 1.0)
		self.spin(1.2)
		low = self.lowest(math.hypot(x, y))
		grasp_z = max(low if low is not None else 0.0, 0.0) + GRASP_MARGIN
		print(f'닿는 가장 낮은 손끝 점 {low} m → 쥐는 높이 {grasp_z:.3f} m')
		self.move(x, y, HOVER_Z, grip_yaw=yaw)
		self.move(x, y, grasp_z, grip_yaw=yaw)
		self.servos(((24, CLOSE),), 0.8)
		self.spin(1.5)
		if is_assisted:
			self.call(
				self._assist, GraspAssist.Request(model=BLOCK, attach=True))
		self.move(x, y, HOVER_Z + 0.02, grip_yaw=yaw)
		self.spin(1.0)
		lift = self.models[BLOCK].position.z - z0
		ok = lift > LIFT_OK_M
		print(f'들어올림 {lift * 1000:.0f} mm → {"성공" if ok else "실패"}')
		self.is_held()  # 카메라 쥠 확인을 참값 들림과 견준다
		self.move(x, y, grasp_z + 0.005, grip_yaw=yaw)
		if is_assisted:
			self.call(
				self._assist, GraspAssist.Request(model=BLOCK, attach=False))
		self.servos(((24, RELEASE),), 0.8)
		self.spin(1.2)
		self.move(x, y, HOVER_Z, grip_yaw=yaw)
		self.servos(REST, 2.0)
		self.spin(2.5)
		return ok


def main() -> None:
	"""인자: [dx dy yaw°] [--assist]."""
	parser = argparse.ArgumentParser()
	parser.add_argument('offset', nargs='*', type=float, default=[])
	parser.add_argument('--assist', action='store_true')
	parser.add_argument(
		'--find', action='store_true', help='참값 대신 카메라로 찾은 자리를 집는다')
	parser.add_argument(
		'--walk', type=float, default=0.0, metavar='M',
		help='블록을 M m 앞에 두고 멀리서 찾아 걸어간 뒤 집는다 (--find 포함)')
	parser.add_argument(
		'--stack', type=int, default=0, metavar='N',
		help='블록 N개를 찾아 집어 탑 네모에 한 기둥으로 쌓는다')
	parser.add_argument(
		'--odom', action='store_true',
		help='로봇 자세를 참값 대신 /odom으로 (둘러보기로 블록·네모를 찾는다)')
	parser.add_argument(
		'--survey', action='store_true',
		help='장면을 놓고 둘러보기만 (관측과 참값을 견준다)')
	args = parser.parse_args()
	dx, dy, dyaw = (args.offset + [0.0, 0.0, 0.0])[:3]
	rclpy.init()
	node = OfficialPick()
	node.is_odom = args.odom
	try:
		if args.survey:
			node.survey_only()
		elif args.stack:
			node.stack(args.stack)
		else:
			node.run(dx, dy, dyaw, args.assist, args.find, args.walk)
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
