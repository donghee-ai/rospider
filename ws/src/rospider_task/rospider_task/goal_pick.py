#!/usr/bin/env python3
"""목표에서 객체 잡기 (회의 4-6): Nav2로 가서 → 찾고 → 집고 → Nav2로 옮겨 → 놓는다.

    ros2 launch rospider_bringup sim.launch.py mode:=nav   # 방·지도·AMCL·Nav2
    ros2 run rospider_perception block_finder_node \
        --ros-args -p use_sim_time:=true
    ros2 run rospider_manipulation pick_server \
        --ros-args -p use_sim_time:=true
    ros2 run rospider_task goal_pick --trials 5

작업 코드는 **표준 인터페이스만** 쓴다: `navigate_to_pose`(Nav2), `/perception/find_blocks`,
`/manipulation/pick`·`place`, `cmd_vel`, TF `map → base_footprint`. 시뮬 참값은 시험 배치
(블록을 목표 자리에 놓기), 파지 보조 대상 이름, 채점에만 쓴다.

한 번 = 블록을 `--block` 근처(시도마다 조금씩 다른 자리·방향)에 놓고, 그 0.2 m 앞까지 Nav2로
간 뒤, 팔이 닿는 자리까지 cmd_vel로 조금 맞추고 찾아 집는다. `--place` 앞으로 가서 놓는다.
통과: 놓인 블록이 목표 3 cm·10° 안 — 로봇이 믿은 자리(지도 추정) 기준. 지도·위치 추정 오차를
뺀 작업 실행 오차다. 월드 기준(절대) 오차와 그때의 위치 추정 오차도 함께 찍는다.
"""
import argparse
import math
import random
import sys
import time
from typing import Final

BLOCK_HALF: Final[float] = 0.0075  # m, 바닥 블록 중심 높이
STAND_HEIGHT: Final[float] = -0.048  # m, 서 있을 때 base_footprint (바닥 = 0)
REACH: Final[float] = 0.19  # m, 로봇 앞 이 거리의 블록을 집는다 (팔이 닿는 고리 가운데)
APPROACH: Final[float] = 0.20  # m, Nav2 목표 = 대상 앞 이만큼
NUDGE_SPEED: Final[float] = 0.02  # m/s
NUDGE_TOLERANCE: Final[float] = 0.012  # m
NUDGE_TIMEOUT: Final[float] = 40.0  # s
FIND_RADIUS: Final[float] = 0.12  # m, 기대 자리에서 이만큼 안의 블록만
FAR_RADIUS: Final[float] = 0.5  # m, 가까이서 못 찾으면 멀리 보기로 이만큼 안
SUCCESS_XY: Final[float] = 0.03  # m
SUCCESS_YAW: Final[float] = math.radians(10.0)
SPREAD: Final[float] = 0.15  # m, 시도마다 블록 자리를 흩는 폭
ACTION_NAV: Final[str] = 'navigate_to_pose'
ACTION_PICK: Final[str] = '/manipulation/pick'
ACTION_PLACE: Final[str] = '/manipulation/place'
SERVICE_FIND: Final[str] = '/perception/find_blocks'
MAP_FRAME: Final[str] = 'map'
BASE_FRAME: Final[str] = 'base_footprint'


def wrap(angle: float) -> float:
	"""[−π, π)."""
	return (angle + math.pi) % (2 * math.pi) - math.pi


def stand_pose(
	target: tuple[float, float], heading: float, distance: float = APPROACH
) -> tuple[float, float, float]:
	"""target을 heading 방향으로 distance 앞에 두고 서는 자세 (x, y, yaw)."""
	return (
		target[0] - distance * math.cos(heading),
		target[1] - distance * math.sin(heading), heading
	)


def in_robot(
	point: tuple[float, float], robot: tuple[float, float, float]
) -> tuple[float, float]:
	"""지도 틀 점 → 로봇 틀 (앞 x, 왼 y)."""
	dx, dy = point[0] - robot[0], point[1] - robot[1]
	c, s = math.cos(robot[2]), math.sin(robot[2])
	return c * dx + s * dy, -s * dx + c * dy


def yaw_error(a: float, b: float) -> float:
	"""블록 긴 축 차이 (180° 대칭) [rad]."""
	return abs((a - b + math.pi / 2) % math.pi - math.pi / 2)


class GoalPick:
	"""표준 인터페이스 클라이언트 묶음 (노드 하나)."""

	def __init__(self) -> None:
		import rclpy
		import tf2_ros
		from geometry_msgs.msg import Twist
		from nav2_msgs.action import NavigateToPose
		from rclpy.action import ActionClient
		from rclpy.node import Node

		from rospider_interfaces.action import Pick, Place
		from rospider_interfaces.srv import FindBlocks

		rclpy.init()
		self.node = Node('goal_pick', parameter_overrides=[
			rclpy.parameter.Parameter('use_sim_time', value=True)
		])
		self._tf = tf2_ros.Buffer()
		self._listener = tf2_ros.TransformListener(self._tf, self.node)
		self._cmd = self.node.create_publisher(Twist, 'cmd_vel', 10)
		self._nav = ActionClient(self.node, NavigateToPose, ACTION_NAV)
		self._pick = ActionClient(self.node, Pick, ACTION_PICK)
		self._place = ActionClient(self.node, Place, ACTION_PLACE)
		self._find = self.node.create_client(FindBlocks, SERVICE_FIND)
		self.types = (NavigateToPose, Pick, Place, FindBlocks, Twist)
		for client in (self._nav, self._pick, self._place):
			if not client.wait_for_server(timeout_sec=60.0):
				raise RuntimeError(f'액션 서버 없음: {client._action_name}')
		if not self._find.wait_for_service(timeout_sec=60.0):
			raise RuntimeError(f'서비스 없음: {SERVICE_FIND}')

	def spin(self, seconds: float) -> None:
		"""콜백을 돌리며 기다린다."""
		import rclpy
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			rclpy.spin_once(self.node, timeout_sec=0.02)

	def wait(self, future: object, seconds: float) -> object:
		"""future가 끝날 때까지 (시간 넘으면 None)."""
		import rclpy
		end = time.monotonic() + seconds
		while not future.done() and time.monotonic() < end:
			rclpy.spin_once(self.node, timeout_sec=0.05)
		return future.result() if future.done() else None

	def pose(self) -> tuple[float, float, float]:
		"""지도 틀 로봇 자세 (x, y, yaw) — AMCL·EKF가 낸 TF."""
		import rclpy
		for _ in range(100):
			try:
				t = self._tf.lookup_transform(
					MAP_FRAME, BASE_FRAME, rclpy.time.Time()
				).transform
				q = t.rotation
				yaw = math.atan2(
					2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
				)
				return t.translation.x, t.translation.y, yaw
			except Exception:  # noqa: BLE001 — TF가 아직 없음
				self.spin(0.1)
		raise RuntimeError('TF map → base_footprint가 없다 (mode:=nav인가)')

	def robot_pose(self) -> list[float]:
		"""FindBlocks·Pick에 줄 자세 (지도 틀, 바닥 = 0)."""
		x, y, yaw = self.pose()
		return [x, y, STAND_HEIGHT, 0.0, 0.0, yaw]

	def navigate(self, x: float, y: float, yaw: float) -> bool:
		"""Nav2 NavigateToPose. 도착했다고 하면 True."""
		NavigateToPose = self.types[0]
		goal = NavigateToPose.Goal()
		goal.pose.header.frame_id = MAP_FRAME
		goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
		goal.pose.pose.orientation.z = math.sin(yaw / 2)
		goal.pose.pose.orientation.w = math.cos(yaw / 2)
		handle = self.wait(self._nav.send_goal_async(goal), 30.0)
		if handle is None or not handle.accepted:
			return False
		result = self.wait(handle.get_result_async(), 600.0)
		return result is not None and result.status == 4  # SUCCEEDED

	def nudge(self, point: tuple[float, float], ahead: float = REACH) -> bool:
		"""point가 로봇 앞 ahead에 오도록 cmd_vel로 조금 걷는다 (옆걸음 포함)."""
		Twist = self.types[4]
		end = time.monotonic() + NUDGE_TIMEOUT
		is_done = False
		while time.monotonic() < end:
			fx, fy = in_robot(point, self.pose())
			ex, ey = fx - ahead, fy
			if math.hypot(ex, ey) < NUDGE_TOLERANCE:
				is_done = True
				break
			scale = NUDGE_SPEED / max(math.hypot(ex, ey), NUDGE_SPEED)
			command = Twist()
			command.linear.x, command.linear.y = ex * scale, ey * scale
			self._cmd.publish(command)
			self.spin(0.1)
		self._cmd.publish(Twist())
		self.spin(1.0)  # 멈춘 뒤 흔들림
		return is_done

	def find_near(
		self, expected: tuple[float, float], mode: str = 'near',
		radius: float = FIND_RADIUS
	) -> tuple[float, float, float, int] | None:
		"""보기 자세로 찍어 expected 근처 블록 (x, y, yaw, 층)."""
		FindBlocks = self.types[3]
		request = FindBlocks.Request()
		request.mode, request.move_arm = mode, True
		request.robot_pose = self.robot_pose()
		response = self.wait(self._find.call_async(request), 60.0)
		if response is None or not response.success:
			return None
		found = [
			(b.x, b.y, b.theta, layer)
			for b, layer in zip(response.blocks, response.layers)
			if math.dist((b.x, b.y), expected) <= radius
		]
		return min(
			found, key=lambda b: math.dist(b[:2], expected), default=None
		)

	def arm(self, kind: str, point: tuple[float, float, float], yaw: float,
			model: str) -> bool:
		"""Pick·Place 액션 한 번."""
		Pick, Place = self.types[1], self.types[2]
		goal = (Pick if kind == 'pick' else Place).Goal()
		target = goal.block if kind == 'pick' else goal.place
		target.x, target.y, target.z = point
		goal.yaw, goal.model = yaw, model
		goal.robot_pose = self.robot_pose()
		client = self._pick if kind == 'pick' else self._place
		handle = self.wait(client.send_goal_async(goal), 30.0)
		if handle is None or not handle.accepted:
			return False
		result = self.wait(handle.get_result_async(), 300.0)
		if result is None or not result.result.success:
			reason = result.result.message[-300:] if result else '응답 없음'
			print(f'  {kind} 실패: {reason}')
			return False
		return True

	def close(self) -> None:
		"""노드를 내린다."""
		import rclpy
		self.node.destroy_node()
		rclpy.try_shutdown()


def trial(
	robot: GoalPick, block: tuple[float, float, float],
	place: tuple[float, float, float], model: str
) -> tuple[bool, str]:
	"""한 번 해 보고 (통과, 설명)."""
	from rospider_sim_client.sim_client import model_poses, set_pose

	set_pose(model, (block[0], block[1], BLOCK_HALF), block[2])  # 시험 배치
	x, y, _ = robot.pose()
	heading = math.atan2(block[1] - y, block[0] - x)
	if not robot.navigate(*stand_pose(block[:2], heading)):
		return False, 'Nav2: 블록 앞에 못 감'
	if not robot.nudge(block[:2]):
		return False, '블록 앞 맞추기 실패'
	seen = robot.find_near(block[:2])
	if seen is None:
		# 목표는 지도 틀이라 위치 추정이 틀린 만큼 블록이 비켜 있다 — 멀리 보기로
		# 둘러봐 대략 자리를 찾아 다가간 뒤 다시 본다
		rough = robot.find_near(block[:2], 'far', FAR_RADIUS)
		if rough is not None:
			robot.nudge(rough[:2])
			seen = robot.find_near(rough[:2])
	if seen is None:
		return False, '블록을 못 찾음'
	robot.nudge(seen[:2])  # 찾은 자리로 한 번 더
	seen = robot.find_near(seen[:2]) or seen
	poses = model_poses()  # 파지 보조 대상 이름 (시뮬 전용 장치)
	name = min(
		(k for k in poses if k.startswith('jenga_')),
		key=lambda k: math.dist(poses[k][:2], seen[:2])
	)
	z = BLOCK_HALF + 0.015 * (seen[3] - 1)
	if not robot.arm('pick', (seen[0], seen[1], z), seen[2], name):
		return False, '집기 실패'
	x, y, _ = robot.pose()
	heading = math.atan2(place[1] - y, place[0] - x)
	if not robot.navigate(*stand_pose(place[:2], heading)):
		return False, 'Nav2: 놓을 곳 앞에 못 감'
	robot.nudge(place[:2])
	# 위치 추정 오차 (지도 추정 대 참값) — 놓인 자리 오차에서 팔 몫을 가르려고
	from rospider_sim_client.sim_client import robot_state
	truth = robot_state()
	estimate = robot.pose()
	localization = math.dist(truth[:2], estimate[:2])
	if not robot.arm('place', (place[0], place[1], BLOCK_HALF), place[2], name):
		return False, '놓기 실패'
	bx, by, _, byaw = model_poses()[name]  # 채점 (참값)
	# 상대 오차: 로봇이 믿은 자리 기준으로 목표와 놓인 블록 비교 (놓는 동안 로봇은
	# 서 있다) — 지도·위치 추정 오차를 뺀 작업 실행 오차. 절대 오차는 월드 기준
	truth_pose = (truth[0], truth[1], truth[5])
	relative = math.dist(
		in_robot(place[:2], estimate), in_robot((bx, by), truth_pose)
	)
	relative_angle = yaw_error(
		byaw - truth_pose[2], place[2] - estimate[2]
	)
	absolute = math.dist((bx, by), place[:2])
	is_ok = relative <= SUCCESS_XY and relative_angle <= SUCCESS_YAW
	return is_ok, (
		f'상대 오차 {relative * 1000:.0f} mm·'
		f'{math.degrees(relative_angle):.1f}°, 절대 {absolute * 1000:.0f} mm '
		f'(위치 추정 오차 {localization * 1000:.0f} mm, '
		f'yaw {math.degrees(abs(wrap(truth[5] - estimate[2]))):.1f}°)'
	)


def selftest() -> None:
	"""자세 계산."""
	stand = stand_pose((1.0, 0.0), 0.0)
	assert math.isclose(stand[0], 0.8) and stand[2] == 0.0
	assert in_robot((1.0, 1.0), (0.0, 0.0, math.pi / 2))[0] > 0.99
	assert math.isclose(yaw_error(0.1, math.pi + 0.1), 0.0, abs_tol=1e-9)
	print('selftest OK')


def main(argv: list[str] | None = None) -> int:
	"""시도를 돌리고 통과 수를 낸다."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'--block', type=float, nargs=3, default=(1.6, 1.0, 0.0),
		metavar=('X', 'Y', 'YAW'), help='블록을 놓을 대략 자리 (지도 틀, m·rad)'
	)
	parser.add_argument(
		'--place', type=float, nargs=3, default=(-1.2, -1.0, 0.0),
		metavar=('X', 'Y', 'YAW'), help='옮겨 놓을 자리 (지도 틀)'
	)
	parser.add_argument('--model', default='jenga_0', help='쓸 시뮬 블록')
	parser.add_argument('--trials', type=int, default=5)
	parser.add_argument('--seed', type=int, default=1)
	args = parser.parse_args(argv)
	rng = random.Random(args.seed)
	robot = GoalPick()
	passed = 0
	try:
		for index in range(1, args.trials + 1):
			block = (
				args.block[0] + rng.uniform(-SPREAD, SPREAD),
				args.block[1] + rng.uniform(-SPREAD, SPREAD),
				args.block[2] + rng.uniform(-math.pi / 2, math.pi / 2)
			)
			start = time.monotonic()
			is_ok, note = trial(robot, block, tuple(args.place), args.model)
			passed += is_ok
			print(
				f'{"PASS" if is_ok else "FAIL"} {index}/{args.trials} '
				f'블록 ({block[0]:.2f}, {block[1]:.2f}) — {note} '
				f'({(time.monotonic() - start) / 60:.1f}분)', flush=True
			)
	finally:
		robot.close()
	print(f'{passed}/{args.trials} 통과')
	return 0 if passed * 5 >= args.trials * 4 else 1


if __name__ == '__main__':
	sys.exit(main())
