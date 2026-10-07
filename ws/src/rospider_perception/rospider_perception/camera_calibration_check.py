#!/usr/bin/env python3
"""시뮬 카메라 캘리브레이션 점검 — 체커보드를 카메라 앞 여러 자세로 옮겨 가며
찍고 내부 행렬을 푼다.

    ros2 launch rospider_bringup sim.launch.py   # 방 월드 (구석 3 m 위에 체커보드)
    ros2 run rospider_perception camera_calibration_check --views 20

`camera_calibration`(cameracalibrator)처럼 OpenCV calibrateCamera를 쓴다. 모서리는
더 정확한 findChessboardCornersSB로 찾는다 (cameracalibrator는
findChessboardCorners). GUI 없이 돈다.
풀린 fx·fy·cx·cy를 `/depth_cam/rgb/camera_info`와 비교한다.
보드 자세는 시뮬 계약(`/sim/set_model_pose`)으로 옮긴다 — 시뮬 전용.

실기체 절차 (같은 보드: 안쪽 모서리 8×6, 칸 30 mm, 인쇄해 판에 붙인다):
    ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.03 \\
        --ros-args -r image:=/depth_cam/rgb/image_raw -r camera:=/depth_cam/rgb
"""
import argparse
import math
import random
import sys
import time
from typing import Final

import numpy as np

BOARD: Final[str] = 'checkerboard'
INNER: Final[tuple[int, int]] = (8, 6)  # 안쪽 모서리 (가로, 세로)
SQUARE: Final[float] = 0.03  # m
PARK: Final[tuple[float, float, float]] = (-3.5, 3.5, 3.0)  # 평소 자리 (월드)
LOOK_JOINTS: Final = (0.0, 0.0, -0.2, -2.0, 0.0)  # scatter_task.SCAN_JOINTS
TOPIC_IMAGE: Final[str] = '/depth_cam/rgb/image_raw'
TOPIC_INFO: Final[str] = '/depth_cam/rgb/camera_info'
TOPIC_ARM: Final[str] = '/arm_controller/joint_trajectory'
ARM_JOINTS: Final = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')
CAMERA_FRAME: Final[str] = 'depth_cam_lens'
BASE_FRAME: Final[str] = 'base_footprint'
# s, 옮긴 뒤 기다림. 0.6이면 옮기는 도중 영상이 섞여 모서리가 두 겹으로 찍혔다
SETTLE: Final[float] = 1.5
# 통과 기준 (계획 P8)
FOCAL_TOLERANCE: Final[float] = 0.02  # 비율
RMS_LIMIT: Final[float] = 0.3  # px


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""rpy → 3×3."""
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


def quaternion(matrix: np.ndarray) -> tuple[float, float, float, float]:
	"""3×3 → (x, y, z, w)."""
	w = math.sqrt(max(0.0, 1 + matrix[0, 0] + matrix[1, 1] + matrix[2, 2])) / 2
	x = math.copysign(
		math.sqrt(max(0.0, 1 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2])) / 2,
		matrix[2, 1] - matrix[1, 2]
	)
	y = math.copysign(
		math.sqrt(max(0.0, 1 - matrix[0, 0] + matrix[1, 1] - matrix[2, 2])) / 2,
		matrix[0, 2] - matrix[2, 0]
	)
	z = math.copysign(
		math.sqrt(max(0.0, 1 - matrix[0, 0] - matrix[1, 1] + matrix[2, 2])) / 2,
		matrix[1, 0] - matrix[0, 1]
	)
	return x, y, z, w


def board_in_camera(rng: random.Random) -> np.ndarray:
	"""카메라 틀(x 앞) 기준 보드 자세 4×4. 보드 법선(+x)이 카메라를 본다."""
	matrix = np.eye(4)
	matrix[:3, :3] = rotation(0.0, 0.0, math.pi) @ rotation(
		rng.uniform(-0.3, 0.3), rng.uniform(-0.35, 0.35),
		rng.uniform(-0.35, 0.35)
	)
	matrix[:3, 3] = (
		rng.uniform(0.35, 0.6), rng.uniform(-0.08, 0.08),
		rng.uniform(-0.05, 0.05)
	)
	return matrix


def object_points() -> np.ndarray:
	"""보드 모서리의 보드 평면 좌표 (N×3)."""
	cols, rows = INNER
	grid = np.zeros((rows * cols, 3), np.float32)
	grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * SQUARE
	return grid


def calibrate(
	images: list[np.ndarray]
) -> tuple[float, np.ndarray, int] | None:
	"""(RMS, 내부 행렬, 쓴 장 수). 모서리를 찾은 영상이 셋 미만이면 None."""
	import cv2
	found = []
	for image in images:
		gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
		# 섹터 기반 검출기(OpenCV 4). cameracalibrator의 고전 검출기 +
		# cornerSubPix는 같은 시뮬 영상 30장에서 RMS 0.44 px, 이것은 0.12 px였다.
		# 둘을 섞으면 고전 쪽 한 장이 0.34 px로 끌어올렸다 (실험-0019)
		ok, corners = cv2.findChessboardCornersSB(
			gray, INNER, flags=cv2.CALIB_CB_ACCURACY
		)
		if ok:
			found.append(corners)
	if len(found) < 3:
		return None
	height, width = images[0].shape[:2]
	rms, matrix, _, _, _ = cv2.calibrateCamera(
		[object_points()] * len(found), found, (width, height), None, None
	)
	return float(rms), matrix, len(found)


def selftest() -> None:
	"""합성 영상으로 알려진 내부 행렬을 되찾는다."""
	import cv2
	fx, cx, cy = 426.2, 320.0, 200.0
	truth = np.array([[fx, 0, cx], [0, fx, cy], [0, 0, 1]])
	rng = random.Random(3)
	images = []
	cols, rows = INNER
	for _ in range(8):
		image = np.full((400, 640, 3), 255, np.uint8)
		rvec = np.array([rng.uniform(-0.4, 0.4), rng.uniform(-0.4, 0.4), 0.0])
		tvec = np.array([-0.1, -0.07, rng.uniform(0.35, 0.5)])
		for r in range(-1, rows):
			for c in range(-1, cols):
				if (r + c) % 2:
					continue
				square = np.array([
					[c, r, 0], [c + 1, r, 0], [c + 1, r + 1, 0], [c, r + 1, 0]
				], np.float32) * SQUARE
				pixels, _ = cv2.projectPoints(square, rvec, tvec, truth, None)
				polygon = pixels.reshape(-1, 2).astype(np.int32)
				cv2.fillPoly(image, [polygon], (0, 0, 0))
		images.append(image)
	result = calibrate(images)
	assert result is not None, '모서리를 못 찾았다'
	rms, matrix, count = result
	assert count >= 6 and abs(matrix[0, 0] - fx) / fx < 0.02, (matrix, count)
	print(f'selftest OK (fx {matrix[0, 0]:.1f}, RMS {rms:.2f} px, {count}장)')


def main(argv: list[str] | None = None) -> int:
	"""보드를 옮겨 가며 찍고 캘리브레이션해 기준과 비교한다."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--views', type=int, default=20)
	parser.add_argument('--seed', type=int, default=1)
	parser.add_argument('--save', help='찍은 영상을 둘 폴더')
	args = parser.parse_args(argv)

	import rclpy
	import tf2_ros
	from builtin_interfaces.msg import Duration
	from rclpy.node import Node
	from sensor_msgs.msg import CameraInfo, Image
	from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

	from rospider_sim_client.sim_client import robot_state, set_pose

	rclpy.init()
	node = Node('camera_calibration_check')
	state: dict = {'count': 0}

	def on_image(msg: Image) -> None:
		state['image'], state['count'] = msg, state['count'] + 1

	node.create_subscription(Image, TOPIC_IMAGE, on_image, 2)
	node.create_subscription(
		CameraInfo, TOPIC_INFO, lambda m: state.update(info=m), 2
	)
	arm_pub = node.create_publisher(JointTrajectory, TOPIC_ARM, 10)
	buffer = tf2_ros.Buffer()
	tf2_ros.TransformListener(buffer, node)

	def spin(seconds: float) -> None:
		end = time.monotonic() + seconds
		while time.monotonic() < end:
			rclpy.spin_once(node, timeout_sec=0.05)

	trajectory = JointTrajectory(joint_names=list(ARM_JOINTS))
	trajectory.points = [JointTrajectoryPoint(
		positions=list(LOOK_JOINTS), time_from_start=Duration(sec=2)
	)]
	spin(1.0)
	arm_pub.publish(trajectory)
	spin(4.0)
	transform = buffer.lookup_transform(
		BASE_FRAME, CAMERA_FRAME, rclpy.time.Time()
	).transform
	base_camera = np.eye(4)
	q = transform.rotation
	base_camera[:3, :3] = _matrix_from_quaternion(q.x, q.y, q.z, q.w)
	t = transform.translation
	base_camera[:3, 3] = (t.x, t.y, t.z)
	x, y, z, roll, pitch, yaw = robot_state()
	world_base = np.eye(4)
	world_base[:3, :3] = rotation(roll, pitch, yaw)
	world_base[:3, 3] = (x, y, z)
	world_camera = world_base @ base_camera

	rng = random.Random(args.seed)
	images = []
	for index in range(args.views):
		world_board = world_camera @ board_in_camera(rng)
		set_pose(
			BOARD, tuple(world_board[:3, 3]), orientation=quaternion(
				world_board[:3, :3]
			)
		)
		before = state['count']
		spin(SETTLE)
		while state['count'] <= before + 1:
			spin(0.05)
		msg = state['image']
		image = np.frombuffer(bytes(msg.data), np.uint8).reshape(
			msg.height, msg.width, -1
		)[:, :, :3].copy()
		images.append(image)
		if args.save:
			import pathlib
			from PIL import Image as PilImage
			pathlib.Path(args.save).mkdir(parents=True, exist_ok=True)
			PilImage.fromarray(image).save(f'{args.save}/view_{index:02d}.png')
	set_pose(BOARD, PARK)

	result = calibrate(images)
	info = state['info'].k
	node.destroy_node()
	rclpy.try_shutdown()
	if result is None:
		print(f'모서리를 찾은 영상이 셋이 안 된다 (영상 {len(images)}장)')
		return 1
	rms, matrix, count = result
	reference = {'fx': info[0], 'fy': info[4], 'cx': info[2], 'cy': info[5]}
	solved = {
		'fx': matrix[0, 0], 'fy': matrix[1, 1],
		'cx': matrix[0, 2], 'cy': matrix[1, 2]
	}
	print(f'모서리 찾은 영상 {count}/{len(images)}, 재투영 RMS {rms:.3f} px')
	for key in ('fx', 'fy', 'cx', 'cy'):
		print(
			f'  {key}: 풀림 {solved[key]:.1f}, '
			f'camera_info {reference[key]:.1f}'
		)
	focal_error = max(
		abs(solved[k] - reference[k]) / reference[k] for k in ('fx', 'fy')
	)
	is_ok = focal_error < FOCAL_TOLERANCE and rms < RMS_LIMIT
	print(
		f'{"통과" if is_ok else "실패"}: 초점 거리 차이 {focal_error * 100:.2f}% '
		f'(< {FOCAL_TOLERANCE * 100:.0f}%), RMS < {RMS_LIMIT} px'
	)
	return 0 if is_ok else 1


def _matrix_from_quaternion(
	x: float, y: float, z: float, w: float
) -> np.ndarray:
	return np.array([
		[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
		[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
		[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
	])


if __name__ == '__main__':
	sys.exit(main())
