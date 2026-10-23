"""Cartographer 확률 지도 → 삼값 지도 (0 빈 칸 · 100 벽 · −1 모름).

explore_lite(m-explore)는 ``FREE_SPACE``(값 0)인 칸에서만 프런티어를 찾는데,
Cartographer의 ``/map``은 빈 칸을 1~30 같은 확률로 내보내 "clear cell"이
하나도 없다고 2초 만에 끝난다 (10-13 탐색 1판). 탐색용 문턱: 빈 < 50(모름보다
빈 쪽이면 — Cartographer는 몇 번 지나야 25 아래로 내려온다, 10-13 2판 33~49),
벽 > 65(map_saver와 같음).
"""
from typing import Final

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

TOPIC_IN: Final[str] = '/map'
TOPIC_OUT: Final[str] = '/map_trinary'
FREE_BELOW: Final[int] = 50
OCCUPIED_ABOVE: Final[int] = 65


class MapTrinary(Node):
	"""/map을 받아 삼값으로 다시 낸다 (지도처럼 latched)."""

	def __init__(self) -> None:
		super().__init__('map_trinary')
		latched = QoSProfile(
			depth=1, reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.TRANSIENT_LOCAL)
		self._pub = self.create_publisher(OccupancyGrid, TOPIC_OUT, latched)
		self.create_subscription(
			OccupancyGrid, TOPIC_IN, self.map_callback, latched)

	def map_callback(self, msg: OccupancyGrid) -> None:
		"""문턱으로 가른다."""
		out = OccupancyGrid()
		out.header = msg.header
		out.info = msg.info
		out.data = [
			-1 if v < 0 else (0 if v < FREE_BELOW
				else (100 if v > OCCUPIED_ABOVE else -1))
			for v in msg.data]
		self._pub.publish(out)


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = MapTrinary()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
