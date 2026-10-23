"""시간 기반 이동 — OpenClaw 스킬 ``claw-move-control``이 부른다.

``/claw_move_control/chassis_command``(String)로 ``forward 2, stop 0.5,
left 1`` 같은 문자열을 받아 ``/controller/cmd_vel``에 t초 동안 Twist를
내고 마지막에 정지한다. 상태는 ``~/move_status``(Trigger):
``stop``(쉬는 중) / ``moving``.

원본(Hiwonder ``claw_move_control.py``)과 다른 점: 속도는 ``config/
openclaw.yaml`` 파라미터, 회전은 제자리, 끝난 상태를 문서대로 ``stop``으로
(원본 코드는 ``finished``), 한 동작 시간 상한, ``/init_pose`` 대기 없음.
걷기 시작 때 팔을 보행 자세(``walk_arm_pose``, 기본 앞 보기)로 둔다 (ADR-0012).
"""
import queue
import threading
import time
from typing import Final

import rclpy
from geometry_msgs.msg import Twist
from kinematics_msgs.msg import Traveling
from rclpy.node import Node
from rospider_virtual_hw import servo_map
from servo_controller_msgs.msg import ServosPosition
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rospider_virtual_hw import topics

TOPIC_COMMAND: Final[str] = '~/chassis_command'
SERVICE_STATUS: Final[str] = '~/move_status'
DIRECTIONS: Final[tuple[str, ...]] = (
	'forward', 'backward', 'left', 'right', 'stop')


class ClawMoveControl(Node):
	"""문자열 명령을 받아 순서대로 걷는다."""

	def __init__(self) -> None:
		super().__init__('claw_move_control')
		self.declare_parameter('linear_speed', 0.05)
		self.declare_parameter('turn_speed', 0.3)
		self.declare_parameter('turn_linear_speed', 0.0)
		self.declare_parameter('default_move_seconds', 2.0)
		self.declare_parameter('default_stop_seconds', 0.5)
		self.declare_parameter('max_seconds', 20.0)
		self.declare_parameter('cmd_vel_topic', topics.TOPIC_CMD_VEL)
		self.declare_parameter('traveling_topic', topics.TOPIC_TRAVELING)
		# 걷기 시작 때 팔 자세 (servo_map.ARM_POSES 이름, '' 이면 안 바꿈)
		self.declare_parameter('walk_arm_pose', servo_map.WALK_ARM_POSE)
		self._arm_pose = str(self.get_parameter('walk_arm_pose').value)
		self._linear = float(self.get_parameter('linear_speed').value)
		self._turn = float(self.get_parameter('turn_speed').value)
		self._turn_linear = float(
			self.get_parameter('turn_linear_speed').value)
		self._move_seconds = float(
			self.get_parameter('default_move_seconds').value)
		self._stop_seconds = float(
			self.get_parameter('default_stop_seconds').value)
		self._max_seconds = float(self.get_parameter('max_seconds').value)
		topic = str(self.get_parameter('cmd_vel_topic').value)

		self._status = 'stop'
		self._queue: queue.Queue[str] = queue.Queue()

		self._cmd_pub = self.create_publisher(Twist, topic, 1)
		# 공식 보행은 cmd_vel 0으로는 제자리걸음을 이어 간다 — traveling gait 0이 멈춤
		# (실험-0026 멈춤 검증)
		self._stand_pub = self.create_publisher(
			Traveling, str(self.get_parameter('traveling_topic').value), 1)
		self._servo_pub = self.create_publisher(
			ServosPosition, topics.TOPIC_SERVO, 1)
		self.create_subscription(
			String, TOPIC_COMMAND, self.command_callback, 10)
		self.create_service(Trigger, SERVICE_STATUS, self.status_callback)
		threading.Thread(target=self._worker, daemon=True).start()
		self.get_logger().info(
			f'준비 — {topic}, 직진 {self._linear} m/s, 회전 {self._turn} rad/s')

	def status_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""``stop`` 또는 ``moving``."""
		response.success = True
		response.message = self._status
		return response

	def command_callback(self, msg: String) -> None:
		"""명령 문자열을 큐에 넣는다."""
		text = msg.data.strip()
		if text:
			self.get_logger().info(f'명령: {text}')
			self._queue.put(text)

	def _stand(self) -> None:
		"""공식 멈춤: traveling gait 0 (cmd_vel 0만으로는 다리가 계속 돈다)."""
		stop = Traveling()
		stop.gait = 0
		stop.time = 1.0
		self._stand_pub.publish(stop)

	def _twist(self, direction: str) -> Twist | None:
		twist = Twist()
		if direction == 'forward':
			twist.linear.x = self._linear
		elif direction == 'backward':
			twist.linear.x = -self._linear
		elif direction == 'left':
			twist.linear.x = self._turn_linear
			twist.angular.z = self._turn
		elif direction == 'right':
			twist.linear.x = self._turn_linear
			twist.angular.z = -self._turn
		elif direction != 'stop':
			return None
		return twist

	def _parse(self, text: str) -> list[tuple[str, float]]:
		actions: list[tuple[str, float]] = []
		for part in text.replace('，', ',').split(','):
			words = part.split()
			if not words:
				continue
			direction = words[0].lower()
			if direction not in DIRECTIONS:
				raise ValueError(f'모르는 방향 {direction!r}')
			default = (self._stop_seconds if direction == 'stop'
				else self._move_seconds)
			seconds = float(words[1]) if len(words) > 1 else default
			actions.append((direction, min(seconds, self._max_seconds)))
		return actions

	def _worker(self) -> None:
		while rclpy.ok():
			try:
				text = self._queue.get(timeout=0.5)
			except queue.Empty:
				continue
			try:
				actions = self._parse(text)
			except ValueError as error:
				self.get_logger().error(str(error))
				continue
			self._status = 'moving'
			if self._arm_pose:  # 보행 자세: 카메라가 진행 방향을 본다
				self._servo_pub.publish(servo_map.arm_pose_msg(self._arm_pose))
			for index, (direction, seconds) in enumerate(actions):
				twist = self._twist(direction)
				if twist is None:
					break
				self._cmd_pub.publish(twist)
				time.sleep(seconds)
				if index < len(actions) - 1:
					self._cmd_pub.publish(Twist())
					time.sleep(self._stop_seconds)
			self._cmd_pub.publish(Twist())
			self._stand()
			self._status = 'stop'
			self.get_logger().info('명령 끝')


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = ClawMoveControl()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
