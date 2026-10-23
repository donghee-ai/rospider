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
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rospider_interfaces.msg import ModelPoses
from rospider_interfaces.srv import GraspAssist, SetModelPose
from rospider_sim_client.contract import TOPIC_GROUND_TRUTH, TOPIC_MODEL_POSES
from rospider_virtual_hw import topics
from servo_controller_msgs.msg import ServoPosition, ServosPosition
from tf_transformations import euler_from_quaternion, quaternion_from_euler

# 공식 IK 틀 원점 (base_link 기준, m) — arm_check.py 추정값
IK_ORIGIN: Final[np.ndarray] = np.array([0.067, 0.004, -0.066])
BASE_Z: Final[float] = 0.116  # 서 있을 때 base_link의 바닥 높이 (m)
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
RAD_PER_TICK: Final[float] = math.radians(240.0) / 1000  # servo_map과 같다
# arm_pick_node와 같다: 그리퍼 yaw = joint1 + WRIST_SIGN·joint5
WRIST_SIGN: Final[float] = -1.0
FOUND_LINE: Final[re.Pattern] = re.compile(
	r'블록 \(([-\d.]+), ([-\d.]+)\) yaw ([-+\d.]+)°')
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
		self.truth: Pose | None = None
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
		"""콜백을 돌리며 기다린다."""
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			rclpy.spin_once(self, timeout_sec=0.05)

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
		target = np.array([x, y, z_ground - BASE_Z]) - IK_ORIGIN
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
		"""참값 (x, y, yaw)."""
		p = self.truth
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		return p.position.x, p.position.y, yaw

	def find_block(self) -> tuple[float, float, float] | None:
		"""관찰 자세에서 block_finder로 가장 가까운 블록 → base_link (x, y, 상대 yaw).

		block_finder는 자기 노드를 띄우므로 따로 돌린다(subprocess). 월드 좌표는
		로봇 참값으로 base_link 틀로 돌린다 (로봇 자세는 시뮬 지름길).
		"""
		self.servos(OBSERVE, 1.5)
		self.spin(3.0)
		run = subprocess.run(
			['ros2', 'run', 'rospider_perception', 'block_finder',
				'--camera-frame', CAMERA_FRAME, '--layer', '1'],
			capture_output=True, text=True, timeout=60)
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

	def place_block(self, dx: float, dy: float, dyaw_deg: float) -> None:
		"""블록을 로봇 앞 집는 점(+비낌)에 참값으로 놓는다."""
		p = self.truth
		yaw = euler_from_quaternion([
			p.orientation.x, p.orientation.y, p.orientation.z,
			p.orientation.w])[2]
		ox, oy = REACH + dx, dy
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

	def run(
		self, dx: float, dy: float, dyaw: float, is_assisted: bool,
		is_found: bool = False,
	) -> bool:
		"""놓기 → (찾기) → 열기 → 위 → 내려 쥐기 → 들기 → 판정 → 내려놓기 → 쉼."""
		self.spin(2.0)
		self.place_block(dx, dy, dyaw)
		z0 = self.models[BLOCK].position.z
		x, y, yaw = REACH, 0.0, 0.0
		if is_found:
			found = self.find_block()
			if found is None:
				print('블록을 못 찾았다')
				return False
			x, y, yaw = found
		self.servos(((24, OPEN),), 1.0)
		self.spin(1.2)
		low = self.lowest(math.hypot(x, y))
		grasp_z = (low if low is not None else 0.0) + GRASP_MARGIN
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
	args = parser.parse_args()
	dx, dy, dyaw = (args.offset + [0.0, 0.0, 0.0])[:3]
	rclpy.init()
	node = OfficialPick()
	try:
		node.run(dx, dy, dyaw, args.assist, args.find)
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
