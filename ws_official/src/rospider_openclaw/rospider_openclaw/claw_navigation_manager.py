"""이름으로 길찾기 — OpenClaw 스킬 ``claw-navigation-manager``가 부른다.

장소 yaml(``navigation_positions: 이름: {x, y, roll, pitch, yaw[도]}``)을
읽고, ``~/set_pose``(interfaces/SetString)로 이름을 받으면 공식
``navigation_controller/set_pose``(SetPose2D)에 넘긴다. 도착은
``navigation_controller/reach_goal``(Bool). 상태 ``~/navigation_status``:
``ready`` / ``moving to <이름>`` / ``finish``.

원본(Hiwonder ``claw_navigation_manager.py``, normal 모드)과 다른 점: yaml
경로가 파라미터(기본은 rospider_sim_overlay의 TB3 집 장소), 공장·커뮤니티
모드 없음, ``/init_pose`` 대기 없음, 별칭(aliases)도 이름으로 받는다.
"""
import pathlib
from typing import Final

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from interfaces.srv import SetPose2D, SetString
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rospider_virtual_hw import servo_map
from servo_controller_msgs.msg import ServosPosition
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rospider_virtual_hw import topics

TOPIC_REACH_GOAL: Final[str] = 'navigation_controller/reach_goal'
SERVICE_NAV_SET_POSE: Final[str] = 'navigation_controller/set_pose'
DEFAULT_PLACES: Final[str] = 'places_tb3_house.yaml'


def load_places(path: pathlib.Path) -> dict[str, list[float]]:
	"""yaml → {이름(별칭 포함): [x, y, roll, pitch, yaw]}."""
	with open(path, encoding='utf-8') as file:
		data = yaml.safe_load(file)
	places: dict[str, list[float]] = {}
	for name, pose in data['navigation_positions'].items():
		places[str(name)] = [
			float(pose['x']), float(pose['y']), float(pose.get('roll', 0.0)),
			float(pose.get('pitch', 0.0)), float(pose.get('yaw', 0.0))]
	for name, extra in (data.get('aliases') or {}).items():
		for alias in extra:
			places.setdefault(str(alias), places[str(name)])
	return places


class ClawNavigationManager(Node):
	"""장소 이름 → Nav2 목표."""

	def __init__(self) -> None:
		super().__init__('claw_navigation_manager')
		share = get_package_share_directory('rospider_sim_overlay')
		default = str(pathlib.Path(share) / 'config' / DEFAULT_PLACES)
		self.declare_parameter('places', default)
		# 출발 때 팔 자세 (servo_map.ARM_POSES 이름, '' 이면 안 바꿈) — ADR-0012
		self.declare_parameter('walk_arm_pose', servo_map.WALK_ARM_POSE)
		self._arm_pose = str(self.get_parameter('walk_arm_pose').value)
		path = pathlib.Path(str(self.get_parameter('places').value))

		self._places = load_places(path)
		self._status = 'ready'
		self._target = ''

		group = ReentrantCallbackGroup()
		self.create_subscription(
			Bool, TOPIC_REACH_GOAL, self.reach_goal_callback, 1,
			callback_group=group)
		self._nav_client = self.create_client(
			SetPose2D, SERVICE_NAV_SET_POSE, callback_group=group)
		self._servo_pub = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 1)
		self.create_service(SetString, '~/set_pose', self.set_pose_callback)
		self.create_service(
			Trigger, '~/navigation_status', self.status_callback)
		self.create_service(
			Trigger, '~/list_positions', self.list_callback)
		self.create_service(
			Trigger, '~/get_navigation_mode', self.mode_callback)
		self.get_logger().info(f'장소 {len(self._places)}개 ← {path}')

	def reach_goal_callback(self, msg: Bool) -> None:
		"""공식 navigation_controller의 도착 신호."""
		if msg.data:
			self._status = 'finish'
			self.get_logger().info(f'도착: {self._target}')

	def set_pose_callback(
		self, request: SetString.Request, response: SetString.Response,
	) -> SetString.Response:
		"""이름을 받아 Nav2 목표로."""
		name = request.data.strip()
		if name not in self._places:
			response.success = False
			response.message = f"can't find the navigation goal: {name}"
			return response
		if not self._nav_client.wait_for_service(timeout_sec=2.0):
			response.success = False
			response.message = 'navigation_controller/set_pose 없음'
			return response
		x, y, roll, pitch, yaw = self._places[name]
		goal = SetPose2D.Request()
		goal.data.x, goal.data.y = x, y
		goal.data.roll, goal.data.pitch, goal.data.yaw = roll, pitch, yaw
		self._target = name
		self._status = f'moving to {name}'
		if self._arm_pose:  # 보행 자세: 카메라가 진행 방향을 본다
			self._servo_pub.publish(servo_map.arm_pose_msg(self._arm_pose))
		self._nav_client.call_async(goal)
		self.get_logger().info(f'출발: {name} ({x}, {y}, {yaw}°)')
		response.success = True
		response.message = 'true'
		return response

	def status_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""``ready`` / ``moving to …`` / ``finish``."""
		response.success = True
		response.message = self._status
		return response

	def list_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""장소 이름 목록 (쉼표)."""
		response.success = True
		response.message = ','.join(sorted(self._places))
		return response

	def mode_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""원본과 같은 서비스 — 늘 normal."""
		response.success = True
		response.message = 'normal'
		return response


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = ClawNavigationManager()
	executor = MultiThreadedExecutor()
	executor.add_node(node)
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
