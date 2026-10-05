#!/usr/bin/env python3
"""팔로 블록을 집어 옮긴다. 역기구학은 **`arm_ik.py`(URDF 기준)**를 쓴다.

    목표 좌표(월드) ─→ 이 노드 ─→ /arm_controller/joint_trajectory
                          └→ /gripper_controller/joint_trajectory

공식 `inverse_kinematics.so`는 쓰지 않는다. 공식 모델과 URDF는 영점 자세부터
달라 부호를 어떻게 맞춰도 오차가 134 mm 밑으로 안 내려갔다
(`tools/calibrate_arm.py` 실측). URDF 치수로 직접 푼 `arm_ik.py`는 같은
조건에서 **4.5 mm**다.

좌표는 어깨(joint2) 기준이다. 어깨는 몸통 기준 (0.065, 0, 0.2416)에 있다.
로봇이 +x를 향한다고 본다 — 방향까지 다루려면 TF로 바꿔야 한다.

    ros2 run rospider_manipulation arm_pick_node --ros-args \\
        -p target:="[1.42, 0.0, 0.2275]"
"""
import math
import subprocess
import sys
from collections.abc import Callable, Sequence
from typing import Final

import numpy as np

import rclpy
from builtin_interfaces.msg import Duration
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.node import Node
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rospider_manipulation.arm_ik import SHOULDER_IN_BASE, Point, solve

NODE_NAME: Final[str] = 'arm_pick_node'
# ros2_control·EKF 표준 이름 그대로 (규칙.md 3부 예외)
TOPIC_ARM_TRAJECTORY: Final[str] = '/arm_controller/joint_trajectory'
TOPIC_GRIPPER_TRAJECTORY: Final[str] = '/gripper_controller/joint_trajectory'
TOPIC_ODOM: Final[str] = '/odom'
TOPIC_JOINT_STATES: Final[str] = '/joint_states'
# 파지 보조 (Gazebo DetachableJoint). 우리가 만든 토픽이라 /rospider/ 아래
TOPIC_ATTACH: Final[str] = '/rospider/{model}/attach'
TOPIC_DETACH: Final[str] = '/rospider/{model}/detach'

ARM_JOINTS: Final = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
# URDF의 <mimic> 배율 그대로. Fortress에서는 mimic이 안 걸려 직접 명령한다
GRIPPER_JOINTS: Final[list[str]] = [
	'r_joint', 'l_joint', 'l_in_joint', 'l_out_joint', 'r_in_joint',
	'r_out_joint'
]
GRIPPER_SIGNS: Final[list[float]] = [1.0, -1.0, -1.0, -1.0, -1.0, 1.0]
# 손가락을 실제로 들고 있는 관절 (URDF에서 끝 링크의 부모)
HOLD_JOINTS: Final = ('l_in_joint', 'r_in_joint')
# 밀 때: 그리퍼를 벌리고(+0.2) 90° 돌려 두 손가락이 블록 긴 옆면을 **56 mm
# 떨어진 두 곳**에서 민다. 손가락 하나(가운데 10 mm)로 밀면 블록이 지렛대처럼
# 돌아 7.7° 기울고 긴 축으로 6 mm 미끄러졌다
PUSH_OPEN: Final[float] = 0.2
# 손가락 앞·뒤면 (gripper_link x, m. tools/gripper_geometry.py). 공구점 기준으로
# 앞면이 3.1 mm, 뒷면이 6.1 mm라 어느 면으로 미는지에 따라 공구점을 옮긴다
FINGER_FRONT: Final[float] = 0.0031
FINGER_BACK: Final[float] = 0.0061
# 밀기를 이만큼씩 나눠 움직인다 (관절 보간이라 한 번에 가면 휘어 간다)
PUSH_STEP: Final[float] = 0.005
WRIST_LIMIT: Final[float] = 2.09  # joint5 한계 (URDF)
# 손끝이 아래를 볼 때 그리퍼의 월드 yaw = joint1 + WRIST_SIGN·joint5.
# 손목 축이 손끝 방향(아래)을 향해서 joint5를 +로 돌리면 위에서 볼 때
# 시계 방향이다
WRIST_SIGN: Final[float] = -1.0


def wrist_for(yaw: float, joint1: float) -> float:
	"""그리퍼 yaw를 블록 yaw에 맞추는 joint5를 구한다.

	블록은 180° 돌려도 같으니 ±90° 안으로 접는다.

	Args:
	    yaw: 맞출 블록 긴 축의 월드 yaw [rad].
	    joint1: 어깨 회전 [rad].

	Returns:
	    joint5 [rad], [−π/2, π/2).
	"""
	wrist = (yaw - joint1) / WRIST_SIGN
	return (wrist + math.pi / 2) % math.pi - math.pi / 2


def world_to_arm(
	world: Sequence[float],
	robot_pose: Sequence[float],
	base_height: float,
	tilt: Sequence[float] = (0.0, 0.0),
) -> Point:
	"""월드 좌표를 어깨(joint2) 기준으로 바꾼다. 로봇 자세만큼 되돌린다.

	작업 자세에서 몸통이 1.6° 앞으로 숙는다. 어깨 아래 0.19 m에서 약 5 mm라
	롤·피치까지 되돌린다 (실기체에선 IMU 값).

	Args:
		world: 월드 좌표 [m].
		robot_pose: 로봇 base_footprint의 월드 (x, y, yaw).
		base_height: base_footprint가 바닥에서 뜬 높이 [m].
		tilt: 몸통 (roll, pitch) [rad].

	Returns:
		어깨 기준 좌표 [m].
	"""
	x, y, yaw = robot_pose
	roll, pitch = tilt
	offset = np.array([world[0] - x, world[1] - y, world[2] - base_height])
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	rotation = np.array([  # Rz(yaw) · Ry(pitch) · Rx(roll)
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])
	local = rotation.T @ offset - np.asarray(SHOULDER_IN_BASE)
	return tuple(float(v) for v in local)


def seconds_to_duration(seconds: float) -> Duration:
	"""초를 ROS Duration으로 바꾼다."""
	return Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))


def rounded(values: Sequence[float], digits: int = 3) -> list[float]:
	"""로그용으로 반올림한다."""
	return [round(v, digits) for v in values]


class ArmPickNode(Node):
	"""블록 하나를 집어 정한 자리에 놓는 노드.

	`run()`이 13단계를 차례로 실행한다: 안전 높이 → 접근 → 열기 → 하강 →
	잡기 → 들기 → 안전 높이 → (옆으로) 안전 높이 → 접근 → 하강 → 놓기 →
	후퇴 → 안전 높이. 옆으로 옮기는 건 안전 높이에서만 한다.
	"""

	def __init__(self, **kwargs) -> None:
		# kwargs: Node 인자 (context, parameter_overrides) — 한 번 띄워 두고
		# 여러 번 부르는 쪽(scatter_task)이 쓴다
		super().__init__(NODE_NAME, **kwargs)

		# ── 1) 파라미터 ──
		self.declare_parameters(
			'',
			[
				('target', [1.42, 0.0, 0.2275]),  # 집을 것 (월드)
				('place', [1.42, 0.12, 0.2275]),  # 놓을 곳 (월드)
				# 블록 긴 축의 yaw (rad, 월드). 손목을 돌려 그리퍼를 여기에
				# 맞춘다. 안 맞추면 어깨가 옆으로 돈 만큼(y 0.08이면 47°) 블록이
				# 돌아간 채 놓인다
				('target_yaw', 0.0),
				('place_yaw', 0.0),
				('approach_height', 0.03),  # 목표 위에서 접근하는 높이
				# 옆으로 옮길 때는 이 높이까지 올렸다가 옮긴다 (목표 위, m). 관절
				# 보간이라 두 자세 사이에서 손끝이 양 끝보다 낮게 지나간다 — 바닥
				# 가까이서 바로 옮기면 손끝이 바닥을 긁어 로봇이 2.5 cm 밀렸다
				('safe_height', 0.08),
				# 잡을 때 공구점을 블록 중심보다 이만큼 위에 둔다 (m).
				# 손끝은 공구점보다 열었을 때(+0.2) 15 mm, 25 mm 블록에 닫혔을 때
				# 23 mm 아래다 (tools/gripper_geometry.py). 19 mm면
				# 닫힌 손끝이 블록 바닥 3.5 mm 위 — 패드가 옆면 11 mm를 쥐고
				# 바닥·아래층에 닿지 않는다. 예전 값 26 mm는 손끝을 31 mm로
				# 잘못 봐서, 패드가 윗면 3 mm만 걸치고 닫히다 블록 위로 빠졌다
				('grasp_height', 0.019),
				# 놓을 때 이만큼 띄워서 푼다. 딱 맞추면 아래 블록을 누른다
				('place_clearance', 0.003),
				# IK가 맞추는 건 손바닥(gripper_link)이다. 손가락 패드는 그보다
				# 82 mm 아래에서 닫힌다 (TF 실측: 손바닥 z 0.2723, 닫힌 패드
				# z 0.190). 그만큼 올려 잡는다.
				('tool_offset', 0.082),
				# 그리퍼 명령값별 손가락 안쪽면 간격 (충돌 메시 표면, URDF 순기구학 —
				# tools/gripper_geometry.py): +0.2 → 44.4 mm, 0.0 → 36.0,
				# −0.16 → 28.1, −0.22 → 25.0 (25 mm 블록에 닿음), −0.62 → 2.0.
				# 손가락 하나 두께 약 11 mm.
				# 열림값. 44.4 mm면 블록 양옆 9.7 mm 여유 (IK 오차 4 mm)
				('grip_open', 0.2),
				# 닫힘값. 닿는 값(−0.22)보다 조금만 더. 멀리(−0.62) 명령하면
				# 막힌 안쪽 관절과 달리 끝 관절(out)이 계속 돌아 패드가 11° 기울었다
				# — 실기체의 평행 링크에선 불가능한 자세다. 서보도 멈춘 채 힘을 쓴다
				('grip_close', -0.25),
				# 놓을 때 벌리는 값. 28.1 mm — 블록 양옆 1.5 mm. 더 벌리면 손가락
				# 바깥면이 이웃 블록을 민다 (바깥면이 블록 옆 12.9 mm까지 나온다)
				('release_open', -0.16),
				# 쥐었는지 판정: 닫은 뒤 안쪽 관절 둘이 명령보다 덜 닫힌 양의 합
				# (rad). 블록에 막히면 0.03쯤, 빈손이면 0에 가깝다. 실기체에선 서보
				# 위치 읽기로 같은 판정을 한다
				('hold_margin', 0.01),
				# 놓은 뒤 블록을 이웃 쪽으로 민다 (틈 없이 붙이기). 손가락 면이
				# push_from(블록 중심 높이, 월드)에서 push_to까지 간다 — 둘 다
				# **미는 면**의 위치다. 공구점은 손가락 두께만큼 뒤로 둔다
				('push', False),
				('push_from', [0.0, 0.0, 0.0]),
				('push_to', [0.0, 0.0, 0.0]),
				# 밀 때 공구점을 블록 중심보다 이만큼 위에 둔다. 벌린(+0.2) 손끝은
				# 공구점 15 mm 아래 → 블록 중심 3 mm 아래를 민다
				('push_height', 0.012),
				# 밀 때 그리퍼 명령값. 긴 옆면은 벌려(+0.2) 두 손가락으로, 끝면(폭
				# 25 mm)은 다 닫아(−0.62, 바깥 폭 24.7 mm) 민다
				('push_open', PUSH_OPEN),
				# 블록 중심이 아니라 긴 축으로 이만큼 떨어진 곳을 쥔다 (m, 부호는
				# 놓는 블록 긴 축 방향). 손가락이 이웃 블록 끝 너머에 오게 해서
				# 이웃에 바짝 붙여 놓을 수 있다. 0이면 가운데
				('grip_offset', 0.0),
				('tip_pitch', math.pi),  # 손끝 방향. π면 똑바로 아래
				('move_seconds', 2.5),
				# 밀기 걸음(내려가기·밀기·올라가기) 한 동작 시간 (s). 0이면 move_seconds.
				# 다른 동작을 빠르게 해도 블록·탑에 닿는 동안은 그대로 천천히 민다
				('push_seconds', 0.0),
				# 단계 사이 더 기다리는 시간 (팔이 도착한 뒤 흔들림, s)
				('step_pause', 0.5),
				# /odom이 없거나 믿기 어려울 때 로봇 위치를 직접 준다
				('robot_xy', [0.0, 0.0]),
				('robot_yaw', 0.0),  # 로봇이 보는 방향 (rad, 월드)
				('robot_tilt', [0.0, 0.0]),  # 몸통 롤·피치 (rad)
				# 서 있을 때 base_footprint가 바닥에서 뜬 높이 (m). 어깨는
				# base_footprint 기준 0.2416 위라 월드 높이는 이 값을 더해야 한다.
				# Gazebo 참값으로 잰 −0.048: 보행 노드가 도는 **공식 기본 자세**
				# (발끝 z −70 mm)에서 발끝 메시로 설 때다. 스폰 직후의 높은
				# 자세(MuJoCo용, 0.060)로 재면 어깨를 11 cm 높게 잡는다.
				# 빼먹으면 손이 블록 6.5 cm 위에서 닫히고, 파지 보조가 그 간격
				# 그대로 블록을 붙여 들고 다닌다 — 높이는 우연히 맞지만 손끝
				# 각도가 바뀔 때마다 그 6.5 cm 지렛대가 돌아 놓는 자리가 2~3 cm
				# 밀렸다
				('base_height', -0.048),
				('use_odom', True),
				# 파지 보조: 잡는 순간 손목과 이 모델을 고정한다
				# (DetachableJoint). 빈 값이면 안 쓴다
				('grasp_model', 'jenga_1'),
				('all_models', [f'jenga_{i}' for i in range(9)]),
				# 나눠 하기: 'pick'은 집어 들고 멈춘다 (들고 걸어가려고),
				# 'place'는 든 채로 시작해 놓는다. 'all'은 한 번에
				('stage', 'all'),
				# 'pick'일 때 놓을 때의 로봇 자세 (x, y, yaw) — 손끝각과 쥐는
				# 쪽을 놓는 자세 기준으로 정한다. 비우면 지금 자세
				('place_robot', [0.0]),
				# run() 시작 때 /clock·관절 상태를 받으며 기다리는 시간 (s). 띄워
				# 둔 노드는 이미 받고 있어 짧게 줘도 된다
				('start_wait', 1.0),
			]
		)
		self.load_parameters()
		is_odom_used = self.get_parameter('use_odom').value

		# ── 2) 상태 ──
		self._robot_pose: tuple[float, float, float] | None = None
		self._joints: dict[str, float] = {}
		# 파지 보조를 다 뗐나. 띄워 둔 노드는 처음 한 번만 (매번 9개 × 3번 0.3 s =
		# 2.7 s). 실패하면 다시 다 뗀다 — 붙은 채 남은 블록이 있을 수 있다
		self._released_all = False

		# ── 3) Pub / Sub ──
		self._arm_pub = self.create_publisher(
			JointTrajectory, TOPIC_ARM_TRAJECTORY, 10
		)
		self._grip_pub = self.create_publisher(
			JointTrajectory, TOPIC_GRIPPER_TRAJECTORY, 10
		)
		self._assist = {}
		for model in self.get_parameter('all_models').value:
			self._assist[model] = (
				self.create_publisher(
					Empty, TOPIC_ATTACH.format(model=model), 10
				),
				self.create_publisher(
					Empty, TOPIC_DETACH.format(model=model), 10
				)
			)
		self._joint_sub = self.create_subscription(
			JointState, TOPIC_JOINT_STATES, self.joint_states_callback, 10
		)
		if is_odom_used:
			self._odom_sub = self.create_subscription(
				Odometry, TOPIC_ODOM, self.odom_callback, 10
			)

	def load_parameters(self) -> None:
		"""한 번 옮기기에 쓸 파라미터를 읽는다 (띄워 둔 노드는 매번 다시).

		all_models·use_odom은 띄울 때만 본다 (구독·발행을 만든다).
		"""
		param = self.get_parameter
		self._approach = param('approach_height').value
		self._safe = param('safe_height').value
		self._grasp_height = param('grasp_height').value
		self._tool = param('tool_offset').value
		self._clearance = param('place_clearance').value
		self._open = param('grip_open').value
		self._release_open = param('release_open').value
		self._close = param('grip_close').value
		self._hold_margin = param('hold_margin').value
		self._push = (
			param('push_from').value,
			param('push_to').value
		) if param('push').value else None
		self._push_height = param('push_height').value
		self._push_open = param('push_open').value
		self._grip_offset = param('grip_offset').value
		self._pitch = param('tip_pitch').value
		self._seconds = param('move_seconds').value
		self._push_seconds = param('push_seconds').value or self._seconds
		self._step_seconds = self._seconds  # 지금 단계의 동작 시간
		self._pause = param('step_pause').value
		self._base_height = param('base_height').value
		self._yaw_in = param('target_yaw').value
		self._yaw_out = param('place_yaw').value
		self._grasp_model = param('grasp_model').value
		self._fixed_pose = (*param('robot_xy').value, param('robot_yaw').value)
		self._tilt = tuple(param('robot_tilt').value)
		self._stage = param('stage').value
		place_robot = list(param('place_robot').value)
		self._place_robot = place_robot if len(place_robot) == 3 else None
		self._start_wait = param('start_wait').value

	def odom_callback(self, msg: Odometry) -> None:
		"""로봇 위치·방향(x, y, yaw)을 저장한다."""
		position = msg.pose.pose.position
		q = msg.pose.pose.orientation
		yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
		self._robot_pose = (position.x, position.y, yaw)

	def joint_states_callback(self, msg: JointState) -> None:
		"""관절 위치를 저장한다 (그리퍼 쥠 판정용)."""
		self._joints.update(zip(msg.name, msg.position))

	def is_holding(self) -> bool:
		"""손가락이 무언가에 막혀 명령만큼 못 닫혔으면 True."""
		shortfall = sum(
			abs(self._close) - abs(self._joints.get(name, 0.0))
			for name in HOLD_JOINTS
		)
		self.get_logger().info(f'쥠 판정: 덜 닫힌 양 {shortfall:.3f} rad')
		return shortfall > self._hold_margin

	def to_arm_frame(
		self, world: Sequence[float], robot_pose: Sequence[float]
	) -> Point:
		"""월드 좌표를 어깨 기준으로 바꾼다."""
		return world_to_arm(world, robot_pose, self._base_height, self._tilt)

	def move_arm(
		self,
		target_world: Sequence[float],
		robot_pose: Sequence[float],
		yaw: float = 0.0,
		pitch: float | None = None,
		wrist: float | None = None,
		fold: bool = True,
	) -> bool:
		"""손가락 패드를 월드 목표로 보낸다.

		공구 길이는 IK 안에서 마지막 링크에 붙인다. 손목(joint5)은 공구
		축으로 돌아 패드 위치를 안 바꾸므로 나중에 따로 정한다.

		Args:
		    target_world: 패드가 갈 월드 좌표 [m].
		    robot_pose: 로봇 월드 위치·방향 (x, y, yaw).
		    yaw: 맞출 블록 긴 축의 월드 yaw [rad].
		    pitch: 먼저 시도할 손끝 각 [rad]. 없으면 tip_pitch.

		Returns:
		    해를 찾아 명령했으면 True.
		"""
		local = self.to_arm_frame(target_world, robot_pose)
		wanted = self._pitch if pitch is None else pitch
		joints, pitch = solve(local, wanted, tool=self._tool)
		if not joints:
			self.get_logger().warn(
				f'해 없음: 월드 {rounded(target_world)} '
				f'→ 팔 기준 {rounded(local)}'
			)
			return False
		# 블록 yaw는 월드 기준, 손목은 로봇 기준이라 로봇 방향을 뺀다
		if wrist is None and fold:
			wrist = wrist_for(yaw - robot_pose[2], joints[0])
		elif wrist is None:  # yaw가 그리퍼 yaw 그대로 (뒤집지 않는다)
			wrist = unfolded_wrist(yaw - robot_pose[2], joints[0])
		joints = list(joints[:4]) + [wrist]
		message = JointTrajectory()
		message.joint_names = ARM_JOINTS
		point = JointTrajectoryPoint()
		point.positions = [float(v) for v in joints]
		point.time_from_start = seconds_to_duration(self._step_seconds)
		message.points = [point]
		self._arm_pub.publish(message)
		self.get_logger().info(
			f'팔 → {rounded(local)} 손끝각 {math.degrees(pitch):.0f}° '
			f'(관절 {rounded(joints, 2)})'
		)
		return True

	def grip(self, value: float) -> None:
		"""그리퍼를 연다(+)·닫는다(−). 손가락 6개에 부호를 붙여 보낸다."""
		message = JointTrajectory()
		message.joint_names = GRIPPER_JOINTS
		point = JointTrajectoryPoint()
		point.positions = [float(value) * sign for sign in GRIPPER_SIGNS]
		point.time_from_start = Duration(sec=1)
		message.points = [point]
		self._grip_pub.publish(message)

	def attach(self, is_on: bool) -> bool:
		"""파지 보조를 붙이거나(True) 푼다(False). 받는 쪽이 없으면 False."""
		if not self._grasp_model or self._grasp_model not in self._assist:
			return True
		pub = self._assist[self._grasp_model][0 if is_on else 1]
		# 받는 쪽(ros_gz 브리지)이 붙은 걸 확인하고 보낸다. 안 붙은 채 보내면
		# 메시지가 사라져 블록이 마찰로만 들렸다 — 팔을 크게 움직이자 기울거나
		# 공중에서 빠졌다 (실험-0015)
		for _ in range(50):
			if pub.get_subscription_count() > 0:
				break
			self.wait(0.1)
		else:
			# 브리지가 없으면 블록이 마찰로만 들려 팔을 크게 움직일 때 기울거나
			# 빠졌다 — 시험 스크립트가 launch를 죽여 브리지가 사라졌던 적이 있다
			self.get_logger().error('파지 보조 브리지(grasp_bridge)가 없다')
			return False
		for _ in range(3):  # 브리지가 늦게 붙어도 받도록 몇 번 보낸다
			pub.publish(Empty())
			self.wait(0.1)
		# GZ로도 직접 한 번 보낸다 (새 연결, 0.9 s). 브리지 발행기와 플러그인 사이
		# 연결이 한 토픽에서만 끊겨, 놓았다던 블록이 손에 붙은 채 다음 블록을 찾다
		# 카메라를 가렸다 (실험-0015). 플러그인은 이미 그 상태면 무시한다
		topic = (TOPIC_ATTACH if is_on else TOPIC_DETACH).format(
			model=self._grasp_model
		)
		subprocess.run(
			[
				'ign', 'topic', '-t', topic, '-m', 'ignition.msgs.Empty',
				'-p', ' '
			],
			capture_output=True, timeout=10, check=False
		)
		return True

	def release_all(self) -> None:
		"""파지 보조를 전부 푼다. 플러그인은 붙은 채로 시작한다."""
		for _, detach in self._assist.values():
			for _ in range(3):
				detach.publish(Empty())
				self.wait(0.1)

	def wait(self, seconds: float) -> None:
		"""노드 시계로 seconds만큼 콜백을 돌리며 기다린다.

		use_sim_time이면 시뮬 시계다. 벽시계로 기다리면 시뮬이 느려질 때
		(손가락이 블록에 닿으면 실시간 계수 0.02까지 떨어졌다) 팔이 도착하기
		전에 다음 단계로 넘어가 빈손을 쥐었다. 실기체에선 시뮬 시계가 없어 벽시계와 같다.
		"""
		clock = self.get_clock()
		# 자기 실행기가 있으면(띄워 둔 노드는 따로 context) 그것으로 돌린다
		executor = self.executor
		while clock.now().nanoseconds == 0:  # /clock을 아직 못 받음
			rclpy.spin_once(self, executor=executor, timeout_sec=0.05)
		end = clock.now().nanoseconds + int(seconds * 1e9)
		while clock.now().nanoseconds < end:
			rclpy.spin_once(self, executor=executor, timeout_sec=0.05)

	def run(self, target: Sequence[float], place: Sequence[float]) -> bool:
		"""블록 하나를 집어 옮긴다.

		Args:
		    target: 집을 블록 중심 월드 좌표 [m].
		    place: 놓을 자리 블록 중심 월드 좌표 [m].

		Returns:
		    13단계를 모두 마쳤으면 True.
		"""
		# 로봇 위치를 알아야 팔 기준 좌표를 만든다. /odom이 없으면 고정값
		self.wait(self._start_wait)  # /clock·관절 상태를 받을 때까지
		# 'place'는 든 블록을 붙인 채로 시작한다
		if self._stage != 'place' and not self._released_all:
			self.release_all()
			self._released_all = True
		robot_pose = self._robot_pose or self._fixed_pose
		# 놓을 때 로봇 자세. 'pick'이면 나중에 설 자세, 아니면 지금
		place_pose = (
			self._place_robot
			if self._stage == 'pick' and self._place_robot else robot_pose
		)
		self.get_logger().info(
			f'로봇 위치 {rounded(robot_pose[:2])}, '
			f'방향 {math.degrees(robot_pose[2]):.1f}°'
		)

		# 그리퍼 yaw (손목을 ±90°로 접지 않고 이대로). 끝을 쥘 때만 정해 둔다 —
		# 접기에 맡기면 어깨각이 조금 바뀔 때 그리퍼가 180° 뒤집혀 반대 끝을 쥔다
		heading_in = heading_out = None
		if self._grip_offset:
			target, place, heading_in, heading_out = self.offset_grip(
				target, place, robot_pose, place_pose
			)
		# 공구점 목표. 블록 중심보다 grasp_height 위를 잡고 같은 높이로 놓는다
		lift = self._grasp_height
		target = [target[0], target[1], target[2] + lift]
		above = [target[0], target[1], target[2] + self._approach]
		place = [place[0], place[1], place[2] + lift + self._clearance]
		above_place = [place[0], place[1], place[2] + self._approach]
		safe = [target[0], target[1], target[2] + self._safe]
		safe_place = [place[0], place[1], place[2] + self._safe]

		yaw_in, yaw_out = self._yaw_in, self._yaw_out
		# 모든 단계에서 손끝 각을 되도록 같게 한다. 블록은 손에 붙어 있으니 각이
		# 바뀐 만큼 기운다 — 접근을 146°, 놓기를 163°로 하자 내려가며 17° 기운
		# 블록 끝이 아래층을 쳤다. 어깨 높이 근처(윗층)에선 팔이 수직으로 못
		# 내려와 놓는 각이 166°까지 기운다 — 그 각으로 집으면 수평으로 놓인다
		_, grip_pitch = solve(
			self.to_arm_frame(place, place_pose), self._pitch, tool=self._tool
		)
		grip_pitch = self._pitch if grip_pitch is None else grip_pitch
		self.get_logger().info(f'잡기·놓기 손끝각 {math.degrees(grip_pitch):.0f}°')

		def grasp() -> bool:
			# 먼저 손가락을 닫아 블록을 가운데로 모은 뒤에 고정한다.
			# 동시에 하면 치우친 채로 붙어 놓을 때 수 cm 어긋난다 (48 mm 실측).
			# 고정(파지 보조)은 손가락이 블록에 막혔을 때만 — 마찰만으로는
			# Gazebo에서 들리지 않아 보조를 쓰지만, 못 쥔 블록까지 붙이면 안 된다
			self.grip(self._close)
			self.wait(1.5)
			if not self.is_holding():
				return False
			return self.attach(True)

		def release() -> bool:
			self.attach(False)
			self.grip(self._release_open)
			return True

		def open_gripper() -> bool:
			self.grip(self._open)
			return True

		def to(
			point: list[float], yaw: float, heading: float | None
		) -> Callable[[], bool]:
			if heading is None:
				return lambda: self.move_arm(point, robot_pose, yaw, grip_pitch)
			return lambda: self.move_arm(
				point, robot_pose, heading, grip_pitch, fold=False
			)

		steps: list[tuple[str, Callable[[], bool]]] = [
			('블록 위 안전 높이로', to(safe, yaw_in, heading_in)),
			('블록 위로', to(above, yaw_in, heading_in)),
			('그리퍼 열기', open_gripper),
			('내려가기', to(target, yaw_in, heading_in)),
			('잡기', grasp),
			('들어올리기', to(above, yaw_in, heading_in)),
			('블록 위 안전 높이로', to(safe, yaw_in, heading_in)),
		]
		place_steps: list[tuple[str, Callable[[], bool]]] = [
			('옮길 곳 안전 높이로', to(safe_place, yaw_out, heading_out)),
			('옮길 곳 위로', to(above_place, yaw_out, heading_out)),
			('내려놓기', to(place, yaw_out, heading_out)),
			('놓기', release),
			('물러나기', to(above_place, yaw_out, heading_out)),
			('옮길 곳 안전 높이로', to(safe_place, yaw_out, heading_out)),
		]
		if self._push:
			place_steps += self.push_steps(robot_pose, yaw_out)
		if self._stage == 'place':
			steps = place_steps
		elif self._stage != 'pick':
			steps += place_steps
		for name, action, *seconds in steps:  # 셋째 값이 있으면 그 단계 동작 시간
			self.get_logger().info(f'— {name}')
			self._step_seconds = seconds[0] if seconds else self._seconds
			if not action():
				self.get_logger().error(f'{name}에서 실패. 중단')
				self._released_all = False
				return False
			self.wait(self._step_seconds + self._pause)
		self.get_logger().info('완료')
		return True


	def gripper_axis(
		self, point: Sequence[float], yaw: float, robot_pose: Sequence[float]
	) -> np.ndarray:
		"""point에서 블록 yaw에 맞출 때 그리퍼 yaw 방향 (월드 단위 벡터).

		손목은 ±90° 안으로 접히므로(wrist_for) 블록 yaw와 같거나 180° 반대다.
		"""
		local = self.to_arm_frame(point, robot_pose)
		joint1 = math.atan2(local[1], local[0])
		wrist = wrist_for(yaw - robot_pose[2], joint1)
		heading = robot_pose[2] + joint1 + WRIST_SIGN * wrist
		return np.array([math.cos(heading), math.sin(heading)])

	def offset_grip(
		self,
		target: Sequence[float],
		place: Sequence[float],
		robot_pose: Sequence[float],
		place_pose: Sequence[float],
	) -> tuple[list[float], list[float], float, float]:
		"""블록 끝 쪽을 쥐도록 집기·놓기 공구점과 그리퍼 방향을 정한다.

		Returns:
		    (집기 공구점, 놓기 공구점, 집기 그리퍼 yaw, 놓기 그리퍼 yaw) — 월드.
		"""
		tool_pick, tool_place, heading_in, heading_out = end_grip(
			target, place, self._yaw_in, self._yaw_out, self._grip_offset,
			robot_pose, place_pose,
			lambda point, pose: self.to_arm_frame(point, pose)
		)
		return (
			[*tool_pick, target[2]], [*tool_place, place[2]], heading_in,
			heading_out
		)

	def push_steps(
		self, robot_pose: Sequence[float], block_yaw: float
	) -> list[tuple[str, Callable[[], bool]]]:
		"""놓은 블록을 이웃 쪽으로 미는 단계들.

		그리퍼 x축을 미는 방향에 맞춘다 (블록 긴 축과 90°). 손목을 접지 않고
		돌려 **어느 손가락 면이 앞인지** 정한 뒤 공구점을 그만큼 뒤로 둔다.
		"""
		face_start, face_end = (np.array(p, dtype=float) for p in self._push)
		direction = face_end[:2] - face_start[:2]
		direction /= np.linalg.norm(direction)
		heading = math.atan2(direction[1], direction[0])
		joint1 = math.atan2(
			*reversed(self.to_arm_frame(face_start, robot_pose)[:2])
		)
		wrist, offset = push_wrist(heading - robot_pose[2], joint1)
		back = np.array([*(-offset * direction), self._push_height])
		start, end = face_start + back, face_end + back
		count = max(1, math.ceil(np.linalg.norm(end - start) / PUSH_STEP))

		def to(point: Sequence[float]) -> Callable[[], bool]:
			# 어깨가 도는 만큼 손목을 되돌려 그리퍼 yaw를 밀기 내내 같게 둔다.
			# 손목을 시작값에 묶어 두면 26 mm 미는 동안 어깨가 6.7° 돌아 그리퍼도
			# 같이 돌고, 두 손가락이 블록을 그만큼 돌렸다 (실험-0008, −7.7°)
			local = self.to_arm_frame(point, robot_pose)
			held = hold_yaw(wrist, joint1, math.atan2(local[1], local[0]))
			return lambda: self.move_arm(
				list(point), robot_pose, heading, wrist=held
			)

		def spread() -> bool:
			self.grip(self._push_open)
			return True

		lift = np.array([0.0, 0.0, self._safe])
		steps = [
			('밀 곳 안전 높이로', to(start + lift)),
			('그리퍼 벌리기', spread),
			('밀 곳으로 내려가기', to(start), self._push_seconds),
		]
		steps += [
			(
				f'밀기 {i}/{count}', to(start + (end - start) * i / count),
				self._push_seconds
			)
			for i in range(1, count + 1)
		]
		steps.append(('밀고 올라가기', to(end + lift), self._push_seconds))
		return steps


def unfolded_wrist(yaw: float, joint1: float) -> float:
	"""그리퍼 yaw(로봇 기준)를 그대로 맞추는 joint5, [−π, π)."""
	wrist = (yaw - joint1) / WRIST_SIGN
	return (wrist + math.pi) % (2 * math.pi) - math.pi


def end_grip(
	target: Sequence[float],
	place: Sequence[float],
	yaw_in: float,
	yaw_out: float,
	offset: float,
	pick_pose: Sequence[float],
	place_pose: Sequence[float],
	to_arm: Callable[[Sequence[float], Sequence[float]], Point],
) -> tuple[np.ndarray, np.ndarray, float, float]:
	"""블록 중심에서 긴 축으로 offset 떨어진 곳을 쥐는 공구점과 그리퍼 yaw.

	쥔 블록은 그리퍼와 함께 돈다. 그리퍼 yaw 방향 단위벡터를 u라 하면 블록
	중심은 늘 공구점 − |offset|·side·u다 (side는 ±1, 쥘 때 정해진다). 놓을 때
	공구점은 place + offset·(yaw_out 방향)이어야 하니, 놓는 그리퍼 yaw를 먼저
	정하고(손목을 덜 돌리는 쪽) side를 구한다. 집을 때는 블록 yaw와 그 반대 두
	방향 중 손목 한계 안이고 덜 돌리는 쪽을 고른다 — 방향에 따라 쥐는 끝이 바뀐다.

	Returns:
	    (집기 공구점 xy, 놓기 공구점 xy, 집기 그리퍼 yaw, 놓기 그리퍼 yaw) — 월드.
	"""
	distance = abs(offset)
	want = math.copysign(1.0, offset) * np.array(
		[math.cos(yaw_out), math.sin(yaw_out)]
	)
	tool_place = np.array(place[:2]) + distance * want

	def wrist_at(tool: np.ndarray, z: float, heading: float,
					pose: Sequence[float]) -> float:
		local = to_arm([*tool, z], pose)
		return unfolded_wrist(
			heading - pose[2], math.atan2(local[1], local[0])
		)

	heading_out = min(
		(yaw_out, yaw_out + math.pi),
		key=lambda h: abs(wrist_at(tool_place, place[2], h, place_pose))
	)
	u_out = np.array([math.cos(heading_out), math.sin(heading_out)])
	side = math.copysign(1.0, u_out @ want)
	options = []
	for heading in (yaw_in, yaw_in + math.pi):
		u = np.array([math.cos(heading), math.sin(heading)])
		tool = np.array(target[:2]) + distance * side * u
		wrist = abs(wrist_at(tool, target[2], heading, pick_pose))
		if wrist <= WRIST_LIMIT:
			options.append((wrist, tool, heading))
	_, tool_pick, heading_in = min(options, key=lambda o: o[0])
	return tool_pick, tool_place, heading_in, heading_out


def hold_yaw(wrist: float, joint1_from: float, joint1_to: float) -> float:
	"""어깨가 joint1_from → joint1_to로 돌 때 그리퍼 yaw를 그대로 두는 joint5.

	그리퍼 yaw = joint1 + WRIST_SIGN × joint5 (wrist_for의 역).
	"""
	return wrist + (joint1_from - joint1_to) / WRIST_SIGN


def push_wrist(heading: float, joint1: float) -> tuple[float, float]:
	"""미는 방향 heading(로봇 기준)으로 손가락 면을 세우는 joint5와 그 면까지 거리.

	손끝이 아래를 볼 때 gripper_link x축은 "그리퍼 yaw"의 **반대**를 본다
	(yaw 0이면 x축이 −x, forward_exact로 확인). 그래서 yaw를 heading에 맞추면
	뒷면(x −6.1 mm)이, heading+π에 맞추면 앞면(x +3.1 mm)이 미는 쪽에 온다.
	관절 한계(±2.09) 안에서 덜 돌리는 쪽을 고른다.

	Returns:
	    (joint5 [rad], 공구점에서 미는 면까지 [m]).
	"""
	options = []
	for flip, offset in ((0.0, FINGER_BACK), (math.pi, FINGER_FRONT)):
		wrist = (heading + flip - joint1) / WRIST_SIGN
		wrist = (wrist + math.pi) % (2 * math.pi) - math.pi
		if abs(wrist) <= WRIST_LIMIT:
			options.append((abs(wrist), wrist, offset))
	_, wrist, offset = min(options)
	return wrist, offset


def selftest_end_grip() -> None:
	"""끝 쥐기: 어떤 방향으로 놓인 블록이든 쥔 끝이 놓을 때와 같은 쪽인가."""
	import random
	rng = random.Random(0)

	def to_arm(point: Sequence[float], pose: Sequence[float]) -> Point:
		return world_to_arm(point, pose, -0.044)

	for _ in range(500):
		pick_pose = (rng.uniform(-1, 1), rng.uniform(-1, 1),
						rng.uniform(-math.pi, math.pi))
		place_pose = (0.0, 0.0, rng.uniform(-0.2, 0.2))
		center = np.array(to_arm_inverse(pick_pose, rng))
		place = np.array([0.19 + rng.uniform(-0.03, 0.03),
							rng.uniform(-0.03, 0.03), 0.04])
		place[:2] = [
			place_pose[0] + math.cos(place_pose[2]) * place[0] -
			math.sin(place_pose[2]) * place[1],
			place_pose[1] + math.sin(place_pose[2]) * place[0] +
			math.cos(place_pose[2]) * place[1]
		]
		yaw_in = rng.uniform(-math.pi / 2, math.pi / 2)
		yaw_out = rng.uniform(-math.pi / 2, math.pi / 2)
		offset = rng.choice((-0.031, 0.031))
		tool_pick, tool_place, h_in, h_out = end_grip(
			[*center, 0.03], place, yaw_in, yaw_out, offset, pick_pose,
			place_pose, to_arm
		)
		u_in = np.array([math.cos(h_in), math.sin(h_in)])
		u_out = np.array([math.cos(h_out), math.sin(h_out)])
		# 그리퍼 기준 블록 중심 (앞 성분) — 집을 때와 놓을 때 같아야 한다
		assert abs((center - tool_pick) @ u_in -
					(place[:2] - tool_place) @ u_out) < 1e-9
		assert abs(abs((center - tool_pick) @ u_in) - 0.031) < 1e-9
		# 그리퍼 yaw는 블록 긴 축과 나란하다
		assert abs(math.sin(h_in - yaw_in)) < 1e-9
		assert abs(math.sin(h_out - yaw_out)) < 1e-9
		# 놓는 공구점은 블록 중심에서 offset 방향
		want = math.copysign(1, offset) * np.array(
			[math.cos(yaw_out), math.sin(yaw_out)]
		)
		assert np.allclose(tool_place - place[:2], 0.031 * want)


def to_arm_inverse(
	pose: Sequence[float], rng: 'random.Random'
) -> tuple[float, float]:
	"""로봇 앞 0.19 m 근처 월드 점 (끝 쥐기 시험용)."""
	ahead = 0.19 + rng.uniform(-0.01, 0.01)
	side = rng.uniform(-0.01, 0.01)
	return (
		pose[0] + math.cos(pose[2]) * ahead - math.sin(pose[2]) * side,
		pose[1] + math.sin(pose[2]) * ahead + math.cos(pose[2]) * side
	)


def selftest() -> None:
	"""손목 계산이 맞는지 본다."""
	selftest_end_grip()
	# 어깨가 안 돌았으면 손목도 0
	assert abs(wrist_for(0.0, 0.0)) < 1e-9
	# 어깨가 돈 만큼 손목이 되돌린다
	assert abs(wrist_for(0.0, -0.8) - 0.8 / WRIST_SIGN) < 1e-9
	# 90° 층은 ±90°로 접힌다
	assert abs(abs(wrist_for(math.pi / 2, 0.0)) - math.pi / 2) < 1e-9
	# 180° 돌린 블록은 같은 블록
	assert abs(wrist_for(math.pi, 0.0)) < 1e-9
	# 밀기: yaw를 미는 쪽에 맞추면 뒷면(6.1 mm), 반대로 돌리면 앞면
	wrist, offset = push_wrist(0.0, 0.0)
	assert abs(wrist) < 1e-9 and offset == FINGER_BACK
	wrist, offset = push_wrist(math.pi - 0.1, 0.0)  # 뒷면이면 2.9 rad라 한계 밖
	# 밀기 동안 어깨가 9.85° → 3.15° 돌아도 그리퍼 yaw는 그대로
	j1_from, j1_to = math.radians(9.85), math.radians(3.15)
	held = hold_yaw(wrist, j1_from, j1_to)
	yaw_from = j1_from + WRIST_SIGN * wrist
	assert abs(j1_to + WRIST_SIGN * held - yaw_from) < 1e-12
	assert offset == FINGER_FRONT and abs(wrist) < 0.2, (wrist, offset)
	# 로봇이 (1, 2)에서 +y(90°)를 볼 때, 앞 0.2 m 점은 어깨 앞 0.2 − 0.065 m
	local = world_to_arm((1.0, 2.2, 0.3), (1.0, 2.0, math.pi / 2), 0.05)
	assert np.allclose(
		local,
		(0.2 - SHOULDER_IN_BASE[0], 0.0, 0.3 - 0.05 - SHOULDER_IN_BASE[2]),
		atol=1e-9
	), local
	# 몸통이 앞으로 숙어도(피치 +) 어깨 기준으로 되돌리면 같은 점
	pitch = math.radians(1.6)
	base = np.array([0.2, 0.0, -0.1])
	world = np.array([
		base[0] * math.cos(pitch) + base[2] * math.sin(pitch), 0.0,
		-base[0] * math.sin(pitch) + base[2] * math.cos(pitch) + 0.05
	])
	local = world_to_arm(world, (0.0, 0.0, 0.0), 0.05, (0.0, pitch))
	assert np.allclose(local, base - np.asarray(SHOULDER_IN_BASE), atol=1e-9)
	print('selftest OK')


def main(args: list[str] | None = None) -> int:
	"""노드 진입점. 13단계를 다 마치면 0, 실패하면 1을 돌려준다."""
	if '--selftest' in sys.argv:
		selftest()
		return 0
	rclpy.init(args=args)
	node = ArmPickNode()
	is_done = False
	try:
		target = list(node.get_parameter('target').value)
		place = list(node.get_parameter('place').value)
		is_done = node.run(target, place)
	except KeyboardInterrupt:
		node.get_logger().info('중단')
	finally:
		node.destroy_node()
		rclpy.shutdown()
	return 0 if is_done else 1


if __name__ == '__main__':
	sys.exit(main())
