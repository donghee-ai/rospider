#!/usr/bin/env python3
"""백엔드 계약 점검 — 시뮬 백엔드(Gazebo·Isaac)가 약속한 토픽·액션·서비스·TF를 내는가.

    ros2 run rospider_bringup contract_check            # 한 번 재고 표로
    ros2 run rospider_bringup contract_check --wait 120  # 다 맞을 때까지 (최대 120 s)

작업 코드는 시뮬레이터를 모르고 이 계약만 쓴다. 두 백엔드에서 같은 결과가 나와야 한다.
주기는 **시뮬 시각** 기준으로 판정한다: 벽시계로 센 주기를 같은 구간의 실시간
계수(/clock 증가 ÷ 벽시계)로 나눈다. Isaac처럼 실시간보다 느린 백엔드도 같은 잣대로 본다.
"""
import argparse
import sys
import time
from typing import Final, NamedTuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message


class TopicRule(NamedTuple):
	"""토픽 하나의 약속."""

	name: str
	type_name: str
	min_hz: float
	frame_id: str = ''
	size: tuple[int, int] = (0, 0)  # 영상 (가로, 세로)


TOPICS: Final[tuple[TopicRule, ...]] = (
	TopicRule('/clock', 'rosgraph_msgs/msg/Clock', 50.0),
	TopicRule('/joint_states', 'sensor_msgs/msg/JointState', 20.0),
	TopicRule('/imu_corrected', 'sensor_msgs/msg/Imu', 30.0, 'imu_link'),
	TopicRule('/scan_raw', 'sensor_msgs/msg/LaserScan', 6.0, 'lidar_frame'),
	TopicRule(
		'/depth_cam/rgb/image_raw', 'sensor_msgs/msg/Image', 3.0,
		'depth_cam_lens', (640, 400)
	),
	TopicRule(
		'/depth_cam/rgb/camera_info', 'sensor_msgs/msg/CameraInfo', 3.0,
		'depth_cam_lens', (640, 400)
	),
	TopicRule(
		'/depth_cam/depth/image_raw', 'sensor_msgs/msg/Image', 3.0,
		'depth_cam_lens', (640, 400)
	),
	TopicRule('/sim/ground_truth', 'nav_msgs/msg/Odometry', 5.0),
	TopicRule('/sim/model_poses', 'rospider_interfaces/msg/ModelPoses', 5.0),
)
ACTIONS: Final[tuple[str, ...]] = tuple(
	f'/{name}_controller/follow_joint_trajectory'
	for name in ('leg', 'arm', 'gripper')
)
TRAJECTORY_TOPICS: Final[tuple[str, ...]] = tuple(
	f'/{name}_controller/joint_trajectory' for name in ('leg', 'arm', 'gripper')
)
SERVICES: Final[tuple[str, ...]] = ('/sim/set_model_pose', '/sim/grasp_assist')
FRAMES: Final[tuple[str, ...]] = ('lidar_frame', 'imu_link', 'depth_cam_lens')
BASE_FRAME: Final[str] = 'base_footprint'
JOINT_COUNT: Final[int] = 29
WINDOW: Final[float] = 4.0  # s, 주기를 재는 시간


class ContractCheck(Node):
	"""계약 표의 토픽을 듣고 주기·frame_id·크기를 모은다."""

	def __init__(self) -> None:
		super().__init__('contract_check')
		self._seen: dict[str, list] = {rule.name: [] for rule in TOPICS}
		self._last: dict[str, object] = {}
		self._real_time_factor = 0.0
		for rule in TOPICS:
			self.create_subscription(
				get_message(rule.type_name), rule.name,
				lambda msg, name=rule.name: self.on_message(name, msg),
				qos_profile_sensor_data
			)
		import tf2_ros
		self._tf = tf2_ros.Buffer()
		self._tf_listener = tf2_ros.TransformListener(self._tf, self)

	def on_message(self, name: str, msg: object) -> None:
		"""받은 시각과 마지막 메시지를 적는다."""
		self._seen[name].append(time.monotonic())
		self._last[name] = msg

	def measure(self, seconds: float) -> None:
		"""seconds 동안 콜백을 돌린다."""
		for times in self._seen.values():
			times.clear()
		start_wall, start_sim = time.monotonic(), self.sim_time()
		end = start_wall + seconds
		while time.monotonic() < end:
			rclpy.spin_once(self, timeout_sec=0.05)
		sim_span = self.sim_time() - start_sim
		self._real_time_factor = sim_span / (time.monotonic() - start_wall)

	def sim_time(self) -> float:
		"""마지막으로 받은 /clock [s] (없으면 0)."""
		clock = self._last.get('/clock')
		if clock is None:
			return 0.0
		return clock.clock.sec + clock.clock.nanosec * 1e-9

	@property
	def real_time_factor(self) -> float:
		"""마지막으로 잰 구간의 실시간 계수."""
		return self._real_time_factor

	def results(self) -> list[tuple[str, bool, str]]:
		"""(항목, 통과, 설명) 목록."""
		rows = []
		for rule in TOPICS:
			times = self._seen[rule.name]
			wall_hz = 0.0
			if len(times) > 2:
				wall_hz = (len(times) - 1) / (times[-1] - times[0])
			factor = self._real_time_factor
			hz = wall_hz / factor if factor > 0 else 0.0
			notes = [
				f'{hz:.1f} Hz (≥{rule.min_hz:g}, 벽시계 {wall_hz:.1f})'
			]
			is_ok = hz >= rule.min_hz
			msg = self._last.get(rule.name)
			if msg is not None and rule.frame_id:
				frame = msg.header.frame_id
				is_ok &= frame == rule.frame_id
				notes.append(f'frame {frame}')
			if msg is not None and rule.size != (0, 0):
				size = (msg.width, msg.height)
				is_ok &= size == rule.size
				notes.append(f'{size[0]}×{size[1]}')
			if msg is not None and rule.name == '/joint_states':
				is_ok &= len(msg.name) == JOINT_COUNT
				notes.append(f'관절 {len(msg.name)}개 (={JOINT_COUNT})')
			rows.append((rule.name, is_ok, ', '.join(notes)))
		topics = dict(self.get_topic_names_and_types())
		for action in ACTIONS:  # 액션 서버는 _action/status 토픽으로 보인다
			rows.append((action, f'{action}/_action/status' in topics, '액션'))
		for name in TRAJECTORY_TOPICS:
			rows.append((name, name in topics, '토픽 (구독자)'))
		services = dict(self.get_service_names_and_types())
		for name in SERVICES:
			rows.append((name, name in services, '서비스'))
		for frame in FRAMES:
			is_ok = self._tf.can_transform(BASE_FRAME, frame, rclpy.time.Time())
			rows.append((f'TF {BASE_FRAME}→{frame}', is_ok, 'TF'))
		return rows


def main(argv: list[str] | None = None) -> int:
	"""계약을 재서 표로 찍는다. 다 통과하면 0."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--wait', type=float, default=0.0,
		help='다 맞을 때까지 기다릴 최대 시간 (s)')
	args = parser.parse_args(argv)
	rclpy.init()
	node = ContractCheck()
	end = time.monotonic() + args.wait
	try:
		while True:
			node.measure(WINDOW)
			rows = node.results()
			if all(ok for _, ok, _ in rows) or time.monotonic() > end:
				break
	finally:
		node.destroy_node()
		rclpy.try_shutdown()
	print(f'실시간 계수 {node.real_time_factor:.2f}')
	for name, is_ok, note in rows:
		print(f'{"PASS" if is_ok else "FAIL"}  {name:48s} {note}')
	failed = sum(not ok for _, ok, _ in rows)
	print(f'계약 {len(rows)}개 중 실패 {failed}개')
	return 0 if failed == 0 else 1


if __name__ == '__main__':
	sys.exit(main())
