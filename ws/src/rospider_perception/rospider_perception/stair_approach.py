"""단 접근 스킬 — 단을 보면 직각으로 맞추고 도움닫기를 확보한 뒤 보행 정책에 넘긴다 (ADR-0017).

``/stair/edge``(stair_finder_node)와 ``/imu`` 요를 읽고 ``/cmd_vel``(rospider_policy가
듣는 곳)에 명령을 낸다. 단계: 기다림 → 맞춤(모서리에 직각) → 물러남(거리 ``--backoff`` 확보) → 전진(헤딩 유지
``--go`` 초). 단 높이가 ``--max-height``를 넘으면 멈추고 2로 끝낸다. 정책 노드가 떠 있어야 한다.

    ros2 run rospider_perception stair_approach --backoff 0.5 --go 12
"""
import argparse
import math
import sys
import time
from typing import Final

ALIGN_TOL: Final[float] = math.radians(3.0)
ALIGN_GAIN: Final[float] = 1.0
HEADING_GAIN: Final[float] = 0.5
WZ_MAX: Final[float] = 0.6
BACK_VX: Final[float] = -0.10
GO_VX: Final[float] = 0.20
RATE_HZ: Final[float] = 20.0
EDGE_TIMEOUT: Final[float] = 1.0  # s, 이보다 오래 못 보면 없는 것


def wrap(angle: float) -> float:
	"""−π~π."""
	return math.atan2(math.sin(angle), math.cos(angle))


def quat_yaw(q: object) -> float:
	"""쿼터니언 → 요."""
	return math.atan2(
		2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class StairApproach:
	"""접근 스킬 상태 기계."""

	def __init__(self, args: argparse.Namespace) -> None:
		import rclpy
		from geometry_msgs.msg import Twist, Vector3Stamped
		from sensor_msgs.msg import Imu

		self.args = args
		self.node = rclpy.create_node('stair_approach')
		self.edge: tuple[float, float, float] | None = None  # 거리, 높이, 각
		self.edge_time = 0.0
		self.yaw: float | None = None
		self.node.create_subscription(
			Vector3Stamped, '/stair/edge', self._on_edge, 1)
		self.node.create_subscription(Imu, '/imu', self._on_imu, 10)
		self.pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
		self._twist = Twist
		self._rclpy = rclpy

	def _on_edge(self, msg: object) -> None:
		self.edge = (msg.vector.x, msg.vector.y, msg.vector.z)
		self.edge_time = time.time()

	def _on_imu(self, msg: object) -> None:
		self.yaw = quat_yaw(msg.orientation)

	def spin(self, seconds: float) -> None:
		"""콜백을 돌린다."""
		self._rclpy.spin_once(self.node, timeout_sec=seconds)

	def command(self, vx: float, wz: float) -> None:
		"""속도 명령 한 번."""
		msg = self._twist()
		msg.linear.x = vx
		msg.angular.z = max(-WZ_MAX, min(WZ_MAX, wz))
		self.pub.publish(msg)

	def edge_fresh(self) -> tuple[float, float, float] | None:
		"""최근 EDGE_TIMEOUT 안에 본 단."""
		if self.edge is None or time.time() - self.edge_time > EDGE_TIMEOUT:
			return None
		return self.edge

	def wait_edge(self, timeout: float) -> tuple[float, float, float] | None:
		"""단이 보일 때까지 (서서) 기다린다."""
		t0 = time.time()
		while time.time() - t0 < timeout:
			self.spin(0.05)
			edge = self.edge_fresh()
			if edge is not None and self.yaw is not None:
				return edge
			self.command(0.0, 0.0)
		return None

	def align(self, timeout: float = 10.0) -> bool:
		"""모서리에 직각이 되게 제자리에서 돈다."""
		t0 = time.time()
		good = 0
		while time.time() - t0 < timeout:
			self.spin(1.0 / RATE_HZ)
			edge = self.edge_fresh()
			if edge is None:
				self.command(0.0, 0.0)
				continue
			if abs(edge[2]) < ALIGN_TOL:
				good += 1
				if good >= 3:
					self.command(0.0, 0.0)
					return True
			else:
				good = 0
			self.command(0.0, ALIGN_GAIN * edge[2])
		return False

	def hold_heading(self, vx: float, target_yaw: float) -> None:
		"""헤딩 유지하며 vx."""
		err = wrap(target_yaw - self.yaw) if self.yaw is not None else 0.0
		self.command(vx, HEADING_GAIN * err)

	def back_off(self, target_yaw: float, timeout: float = 10.0) -> float:
		"""거리가 backoff 이상이 될 때까지 뒤로. 마지막 거리를 돌려준다."""
		t0 = time.time()
		distance = self.edge[0] if self.edge else 0.0
		while time.time() - t0 < timeout:
			self.spin(1.0 / RATE_HZ)
			edge = self.edge_fresh()
			if edge is not None:
				distance = edge[0]
			if distance >= self.args.backoff:
				self.command(0.0, 0.0)
				return distance
			self.hold_heading(BACK_VX, target_yaw)
		return distance

	def go(self, target_yaw: float) -> None:
		"""헤딩 유지하며 전진 — 정책이 단을 넘는다."""
		t0 = time.time()
		while time.time() - t0 < self.args.go:
			self.spin(1.0 / RATE_HZ)
			self.hold_heading(GO_VX, target_yaw)
		self.command(0.0, 0.0)

	def run(self) -> int:
		"""전체 순서. 0 성공, 1 단 없음, 2 너무 높음."""
		edge = self.wait_edge(self.args.wait)
		if edge is None:
			print('단 없음')
			return 1
		print(f'단: 거리 {edge[0]:.2f} m 높이 {edge[1]:.3f} m 각 '
			f'{math.degrees(edge[2]):+.1f}°')
		if edge[1] > self.args.max_height:
			print(f'너무 높다 ({edge[1]:.3f} > {self.args.max_height}) — 멈춤')
			return 2
		aligned = self.align()
		target_yaw = self.yaw if self.yaw is not None else 0.0
		print(f'맞춤 {"됨" if aligned else "시간 초과"}')
		distance = self.back_off(target_yaw)
		print(f'물러남 → 거리 {distance:.2f} m')
		self.go(target_yaw)
		print(f'전진 {self.args.go:.0f} s 끝')
		return 0


def main() -> None:
	"""콘솔 진입."""
	import rclpy

	parser = argparse.ArgumentParser()
	parser.add_argument('--backoff', type=float, default=0.5, help='도움닫기 m')
	parser.add_argument('--go', type=float, default=12.0, help='전진 초')
	parser.add_argument('--wait', type=float, default=5.0, help='단 기다림 초')
	parser.add_argument(
		'--max-height', type=float, default=0.07, help='정책 범위 m')
	args, ros_args = parser.parse_known_args()
	rclpy.init(args=sys.argv[:1] + ros_args)
	skill = StairApproach(args)
	try:
		code = skill.run()
	finally:
		skill.command(0.0, 0.0)
		skill.node.destroy_node()
		rclpy.shutdown()
	sys.exit(code)


if __name__ == '__main__':
	main()
