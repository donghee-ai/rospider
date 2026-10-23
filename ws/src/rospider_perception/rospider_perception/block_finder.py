#!/usr/bin/env python3
"""팔 카메라 **컬러 영상**으로 바닥의 젠가 블록 위치·방향을 찾는다.

깊이는 쓰지 않는다. 실기체 깊이 카메라(Aurora930)는 0.3 m 안을 못 재는데, 팔
카메라와 작업 영역 거리는 관절 한계 안에서 최대 0.29 m다 (막힌 곳 91). 대신:

1. 나무색 픽셀을 고른다 (R·G가 B보다 뚜렷이 큰 곳)
2. 덩어리마다 윗면 픽셀(덩어리 안에서 밝은 쪽 — 위에서 빛을 받는다)을 고른다
3. 각 픽셀의 광선을 카메라 자세(TF + 로봇 자세)로 월드에 옮겨 **블록 윗면
   높이의 평면**과 만나는 점을 구한다
4. 그 점들의 중심과 주축 → 블록 중심 (x, y), 긴 축 yaw
5. 층을 모르면(더미) 1~MAX_LAYER층 높이를 다 해 보고 윗면이 75×25 mm에 가장
   가깝게 나오는 층을 고른다 — 잘못된 높이로 옮기면 크기가 틀린다

    ros2 run rospider_perception block_finder              # 한 장 찍어 찾은 블록을 찍는다
    ros2 run rospider_perception block_finder --truth      # 시뮬 참값과 비교
    ros2 run rospider_perception block_finder --selftest

로봇 자세는 지금 Gazebo 참값이다 (jenga_task와 같다). 실기체라면 상태 추정으로.
"""
import argparse
import math
import os
import sys
from typing import Final, NamedTuple

import numpy as np

BLOCK_LENGTH: Final[float] = 0.075
BLOCK_WIDTH: Final[float] = 0.025
BLOCK_HEIGHT: Final[float] = 0.015
TOPIC_IMAGE: Final[str] = '/depth_cam/rgb/image_raw'
TOPIC_INFO: Final[str] = '/depth_cam/rgb/camera_info'
CAMERA_FRAME: Final[str] = 'depth_cam_lens'  # Gazebo 센서 틀: x 앞, y 왼, z 위
BASE_FRAME: Final[str] = 'base_footprint'
# 나무색 판정 (R 대비 비율). 바닥·로봇은 회색(R≈G≈B), 바닥 네모는 빨강(G 낮음).
# 같은 블록이 렌더러·조명에 따라 채도가 크게 다르다.
# Gazebo (215, 197, 153): (R−B)/R 0.29, (G−B)/R 0.20, G/R 0.92.
# Isaac (221, 214, 188): 0.15, 0.12, 0.97 — 0.18·0.10이면 Isaac에서 가까이 본
# 블록을 못 찾았다 (실험-0023). 회색은 0 근처라 0.10·0.06도 여유가 있다.
# 실기체 카메라·조명에선 다시 잰다
MIN_RED_OVER_BLUE: Final[float] = 0.10
MIN_GREEN_OVER_BLUE: Final[float] = 0.06
MIN_GREEN: Final[float] = 0.75
MIN_BRIGHTNESS: Final[int] = 40  # 이보다 어두우면 색을 믿을 수 없다
MIN_PIXELS: Final[int] = 150  # 이보다 작은 덩어리는 버린다 (조각·가장자리)
# 둘러보기(멀리)에서 블록으로 볼 최소 픽셀. 1.5 m 앞 블록이 약 100 px
FAR_MIN_PIXELS: Final[int] = 25
# 주축 길이비가 이보다 커야 방향을 믿는다 (블록 윗면 3:1)
COARSE_ELONGATION: Final[float] = 1.6
MAX_LAYER: Final[int] = 6
# 윗면 크기가 75×25 mm에서 이만큼(길이 차 + 폭 차) 넘게 벗어나면 가려졌거나
# 잘린 것으로 보고 버린다 (손끝에 가린 블록이 31×25 mm로 나왔다)
MAX_MISFIT: Final[float] = 0.012
# 탑 자리 표시 (rospider_room.sdf stack_square): 빨간 띠 넷, 중심선 ±0.07 m
SQUARE_HALF: Final[float] = 0.07
SQUARE_HEIGHT: Final[float] = 0.001
SQUARE_MIN_PIXELS: Final[int] = 300
# 먼 모서리로 맞출 때 옆면이 더해져 길이·폭이 이만큼까지 커도 된다 (m)
SIDE_ALLOWANCE: Final[float] = 0.02


class Found(NamedTuple):
	"""찾은 블록 하나 (월드)."""

	x: float
	y: float
	yaw: float  # 긴 축, [−π/2, π/2)
	pixels: int
	layer: int  # 윗면 높이로 고른 층 (1부터)
	length: float  # 윗면 점들로 잰 길이·폭 (m) — 가려졌는지 판단용
	width: float


def wood_mask(rgb: np.ndarray) -> np.ndarray:
	"""나무색 픽셀 마스크.

	밝기에 비례해서 본다 (R 대비 차이). 그림자 속 블록(92, 84, 64)은 밝은 곳
	(215, 197, 153)과 비율이 같다 — 절대 차이로 자르면 그림자 쪽이 빠졌다.
	"""
	r, g, b = (rgb[:, :, i].astype(float) for i in range(3))
	red = np.maximum(r, 1.0)
	return (
		((r - b) / red > MIN_RED_OVER_BLUE) &
		((g - b) / red > MIN_GREEN_OVER_BLUE) & (g / red > MIN_GREEN) &
		(r > MIN_BRIGHTNESS)
	)


def pixel_rays(
	us: np.ndarray, vs: np.ndarray, fx: float, fy: float, cx: float, cy: float
) -> np.ndarray:
	"""픽셀 → 카메라 틀(x 앞, y 왼, z 위) 광선 방향 (N, 3)."""
	return np.stack([np.full(us.shape, 1.0), -(us - cx) / fx, -(vs - cy) / fy],
					axis=1)


def on_plane(
	origin: np.ndarray, rays: np.ndarray, height: float
) -> np.ndarray:
	"""월드 광선들이 z = height 평면과 만나는 점 (N, 3). 위를 향하면 nan."""
	t = (height - origin[2]) / rays[:, 2]
	t[t <= 0] = np.nan
	return origin + rays * t[:, None]


def fit_block(points: np.ndarray) -> tuple[float, float, float, float, float]:
	"""평면 위 점들 → (중심 x, 중심 y, 긴 축 yaw, 길이, 폭)."""
	xy = points[:, :2]
	center = xy.mean(axis=0)
	_, vectors = np.linalg.eigh(np.cov((xy - center).T))
	axis = vectors[:, 1]  # 가장 큰 고윳값
	yaw = math.atan2(axis[1], axis[0])
	yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
	along = (xy - center) @ axis
	across = (xy - center) @ np.array([-axis[1], axis[0]])
	# 끝 1%를 버린 길이 (가장자리 흐림 무시)
	length = float(np.percentile(along, 99) - np.percentile(along, 1))
	width = float(np.percentile(across, 99) - np.percentile(across, 1))
	# 윗면이 잘렸으면 중심을 모양의 가운데(최소·최대 중간)로
	middle = (np.percentile(along, 99) + np.percentile(along, 1)) / 2
	center = center + axis * middle
	return float(center[0]), float(center[1]), yaw, length, width


def find_blocks(
	rgb: np.ndarray,
	intrinsics: tuple[float, float, float, float],
	camera_to_world: tuple[np.ndarray, np.ndarray],
	layers: tuple[int, ...] = tuple(range(1, MAX_LAYER + 1)),
) -> list[Found]:
	"""영상에서 블록을 찾는다.

	Args:
		rgb: (H, W, 3) uint8.
		intrinsics: (fx, fy, cx, cy).
		camera_to_world: (회전 3×3, 위치 3) — 카메라 틀 → 월드.
		layers: 해 볼 층들. 윗면 크기가 가장 맞는 층을 고른다.
	"""
	from scipy import ndimage

	labels, count = ndimage.label(wood_mask(rgb))
	rotation, origin = camera_to_world
	brightness = rgb.astype(int).sum(axis=2)
	found = []
	for index in range(1, count + 1):
		vs, us = np.nonzero(labels == index)
		if len(us) < MIN_PIXELS:
			continue
		# 영상 가장자리에 닿은 덩어리는 잘렸다 — 크기·중심을 믿을 수 없다
		rows, cols = labels.shape
		if min(us) == 0 or min(vs) == 0 or max(us) == cols - 1 or max(
			vs
		) == rows - 1:
			continue
		# 윗면: 덩어리 안에서 밝은 절반 (옆면은 빛을 덜 받는다)
		level = np.median(brightness[vs, us])
		top = brightness[vs, us] >= level
		rays = pixel_rays(us[top].astype(float), vs[top].astype(float),
							*intrinsics) @ rotation.T
		best = None
		for layer in layers:
			points = on_plane(origin, rays, BLOCK_HEIGHT * layer)
			points = points[np.isfinite(points).all(axis=1)]
			if len(points) < MIN_PIXELS // 2:
				continue
			x, y, yaw, length, width = fit_block(points)
			misfit = abs(length - BLOCK_LENGTH) + abs(width - BLOCK_WIDTH)
			if best is None or misfit < best[0]:
				block = Found(x, y, yaw, int(len(us)), layer, length, width)
				best = (misfit, block)
		if best is None or best[0] > MAX_MISFIT:
			# 밝은 절반이 윗면이 아닐 때 (그림자가 반만 걸림): 덩어리 전체로
			# 카메라에서 먼 모서리 기준 맞추기
			all_rays = pixel_rays(us.astype(float), vs.astype(float),
									*intrinsics) @ rotation.T
			for layer in layers:
				points = on_plane(origin, all_rays, BLOCK_HEIGHT * layer)
				points = points[np.isfinite(points).all(axis=1)]
				if len(points) < MIN_PIXELS // 2:
					continue
				x, y, yaw, length, width = fit_far_edges(points, origin[:2])
				misfit = (
					max(0.0, BLOCK_LENGTH - length) +
					max(0.0, BLOCK_WIDTH - width) +
					max(0.0, length - BLOCK_LENGTH - SIDE_ALLOWANCE) +
					max(0.0, width - BLOCK_WIDTH - SIDE_ALLOWANCE)
				)
				if best is None or misfit < best[0]:
					block = Found(x, y, yaw, int(len(us)), layer, length, width)
					best = (misfit, block)
		if best is not None and best[0] <= MAX_MISFIT:
			found.append(best[1])
	return found


def fit_far_edges(
	points: np.ndarray, camera_xy: np.ndarray
) -> tuple[float, float, float, float, float]:
	"""덩어리 전체 점 → (중심 x, y, yaw, 길이, 폭). 먼 모서리에서 크기만큼.

	옆면은 카메라 쪽에만 보이고, 윗면 평면에 투영하면 가까운 모서리 바깥에
	떨어진다. 그래서 축마다 **카메라에서 먼 모서리**가 진짜 윗면 모서리다.
	길이·폭은 옆면까지 포함한 폭이라 실제보다 크게 나온다.
	"""
	xy = points[:, :2]
	center = xy.mean(axis=0)
	_, vectors = np.linalg.eigh(np.cov((xy - center).T))
	axes = (vectors[:, 1], np.array([-vectors[1, 1], vectors[0, 1]]))
	result = center.copy()
	extents = []
	for axis, size in zip(axes, (BLOCK_LENGTH, BLOCK_WIDTH)):
		along = (xy - center) @ axis
		low, high = np.percentile(along, 1), np.percentile(along, 99)
		extents.append(float(high - low))
		toward_camera = (camera_xy - center) @ axis
		# 카메라가 +쪽이면 −쪽 모서리가 멀다
		far = low if toward_camera > 0 else high
		middle = far + (size / 2 if toward_camera > 0 else -size / 2)
		result = result + axis * middle
	yaw = math.atan2(axes[0][1], axes[0][0])
	yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
	return float(result[0]), float(result[1]), yaw, extents[0], extents[1]


def coarse_blocks(
	rgb: np.ndarray,
	intrinsics: tuple[float, float, float, float],
	camera_to_world: tuple[np.ndarray, np.ndarray],
	min_pixels: int = FAR_MIN_PIXELS,
	height: float = BLOCK_HEIGHT,
) -> list[tuple[float, float, float | None]]:
	"""멀리 보이는 바닥 블록의 대략 위치·방향 (x, y, yaw 또는 None) — 둘러보기용.

	멀면 윗면이 몇 픽셀로 눌려 크기로 가려낼 수 없다. 나무색 덩어리 전체를
	블록 윗면 높이 평면에 투영해 가운데를 쓴다 (옆면 픽셀 때문에 카메라 쪽으로
	1~2 cm 당겨진다). 다가가서 find_blocks로 다시 찾는다.
	"""
	from scipy import ndimage

	labels, count = ndimage.label(wood_mask(rgb))
	rotation, origin = camera_to_world
	found = []
	for index in range(1, count + 1):
		vs, us = np.nonzero(labels == index)
		if len(us) < min_pixels:
			continue
		rays = pixel_rays(us.astype(float), vs.astype(float),
							*intrinsics) @ rotation.T
		points = on_plane(origin, rays, height)
		points = points[np.isfinite(points).all(axis=1)]
		if len(points) < 3:
			continue
		x, y = np.median(points[:, :2], axis=0)
		# 방향: 평면 위 점들의 주축. 길쭉하지 않으면(멀어서 뭉개짐) 모른다
		values, vectors = np.linalg.eigh(np.cov((points[:, :2] - (x, y)).T))
		yaw = None
		if values[1] > COARSE_ELONGATION**2 * max(values[0], 1e-12):
			yaw = math.atan2(vectors[1, 1], vectors[0, 1])
			yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2
		found.append((float(x), float(y), yaw))
	return found


def red_mask(rgb: np.ndarray) -> np.ndarray:
	"""빨간 테이프 픽셀 (탑 자리 표시)."""
	r, g, b = (rgb[:, :, i].astype(float) for i in range(3))
	red = np.maximum(r, 1.0)
	return (r > MIN_BRIGHTNESS) & (g / red < 0.45) & (b / red < 0.45)


SAVE_ENV: Final[str] = 'BLOCK_FINDER_SAVE'  # 있으면 찍은 영상을 그 폴더에 저장 (진단)
# 쥠 확인 창: 영상 아래쪽 HELD_ROWS, 가운데 HELD_COLS (집게 사이). 들고 있으면 나무색이 찬다
HELD_ROWS: Final[tuple[float, float]] = (0.55, 1.0)
HELD_COLS: Final[tuple[float, float]] = (0.3, 0.7)


def held_fraction(rgb: np.ndarray) -> float:
	"""집게 사이 창의 나무색 비율 (0~1)."""
	h, w = rgb.shape[:2]
	window = rgb[int(h * HELD_ROWS[0]):int(h * HELD_ROWS[1]),
		int(w * HELD_COLS[0]):int(w * HELD_COLS[1])]
	return float(wood_mask(window).mean())


def square_pose(
	rgb: np.ndarray,
	intrinsics: tuple[float, float, float, float],
	camera_to_world: tuple[np.ndarray, np.ndarray],
	expected_yaw: float,
	search_deg: float = 45.0,
) -> tuple[float, float, float] | None:
	"""바닥의 빨간 네모(탑 자리 표시)의 중심 (x, y)와 방향 yaw.

	search_deg: expected_yaw에서 이만큼 안에서 방향을 찾는다 (멀리서 볼 땐 좁힌다 —
	0.9 m 앞에서 ±45°로 찾으니 25° 틀린 방향을 잡았다).

	네모는 폭 10 mm 띠 넷, 띠 중심선이 중심에서 ±SQUARE_HALF다. 탑 블록에 일부
	가려도 되게, 방향은 띠가 가장 날카로운 봉우리를 이루는 각으로, 중심은 축마다
	두 띠(±SQUARE_HALF)에 가장 많은 점이 들어오는 곳으로 잡는다. yaw는 90°마다
	같으니 expected_yaw에 가까운 것을 고른다.
	"""
	vs, us = np.nonzero(red_mask(rgb))
	if len(us) < SQUARE_MIN_PIXELS:
		return None
	rotation, origin = camera_to_world
	rays = pixel_rays(us.astype(float), vs.astype(float),
						*intrinsics) @ rotation.T
	points = on_plane(origin, rays, SQUARE_HEIGHT)[:, :2]
	points = points[np.isfinite(points).all(axis=1)]
	middle = np.median(points, axis=0)
	def sharpness(angle: float) -> tuple:
		axes = np.array([
			[math.cos(angle), math.sin(angle)],
			[-math.sin(angle), math.cos(angle)]
		])
		local = (points - middle) @ axes.T
		sharp = sum(
			float((np.histogram(local[:, k], bins=160, range=(-0.2, 0.2))[0]**2
					).sum()) for k in (0, 1)
		)
		return sharp, angle, axes, local

	# 0.5° 간격으로 찾고 그 둘레를 0.05°로 다시 (0.5°만으론 ±1.5°를 오갔다 —
	# 탑까지 0.185 m에서 1.5°면 5 mm)
	best = max(
		(sharpness(expected_yaw + math.radians(step))
			for step in np.arange(-search_deg, search_deg, 0.5)),
		key=lambda b: b[0]
	)
	best = max(
		(sharpness(best[1] + math.radians(step))
			for step in np.arange(-0.5, 0.51, 0.05)),
		key=lambda b: b[0]
	)
	_, angle, axes, local = best
	center = []
	for k in (0, 1):
		values = local[:, k]
		shifts = np.arange(-0.05, 0.05, 0.0005)
		hits = [
			np.sum(np.abs(values - (c - SQUARE_HALF)) < 0.006) +
			np.sum(np.abs(values - (c + SQUARE_HALF)) < 0.006) for c in shifts
		]
		center.append(float(shifts[int(np.argmax(hits))]))
	x, y = middle + np.array(center) @ axes
	return float(x), float(y), float(angle)


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""Rz(yaw)·Ry(pitch)·Rx(roll)."""
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	return np.array([
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	])


# 발끝 기준점(end_*)은 고무 공 중심이라 바닥은 그보다 공 반지름 아래 (이슈-0008: 9.0 mm.
# 시뮬 참값으로도 발끝점 0.048 − 서 있는 높이 0.0385 = 9.5 mm)
FOOT_LINKS: Final[tuple[str, ...]] = (
	'end_RF', 'end_LF', 'end_RM', 'end_LM', 'end_RB', 'end_LB')
FOOT_BALL_RADIUS: Final[float] = 0.009


def feet_floor_z(buffer: object, base_frame: str) -> float:
	"""base_footprint의 바닥 기준 높이: 가장 낮은 발끝(TF)에서 공 반지름 아래가 바닥.

	URDF의 base_footprint는 관절 0 자세 기준이라 실제 선 자세(공식 70 mm)에선 바닥보다
	3.9 cm 아래다. z 0으로 두면 0.45 m 앞 추정이 2~4 cm 멀어진다 (실험-0027 ⑩).
	"""
	import rclpy
	lowest = None
	for link in FOOT_LINKS:
		try:
			z = buffer.lookup_transform(
				base_frame, link, rclpy.time.Time()).transform.translation.z
		except Exception:  # noqa: BLE001 — 그 발 TF 없음
			continue
		lowest = z if lowest is None else min(lowest, z)
	if lowest is None:
		return 0.0
	return -(lowest - FOOT_BALL_RADIUS)


def odom_state() -> tuple[float, float, float, float, float, float]:
	"""로봇 자체 추정 자세 (x, y, 0, 0, 0, yaw) — ``/odom`` 한 번 (odom 틀).

	롤·피치는 0으로 둔다(평지). 높이는 capture(is_feet_floor=True)가 발끝 TF로 넣는다.
	결과 좌표도 odom 틀이다.
	"""
	import rclpy
	from nav_msgs.msg import Odometry
	from rclpy.node import Node

	node = Node('block_finder_odom')
	got: dict = {}
	node.create_subscription(
		Odometry, '/odom', lambda m: got.setdefault('p', m.pose.pose), 10)
	while 'p' not in got:
		rclpy.spin_once(node, timeout_sec=0.1)
	node.destroy_node()
	p = got['p']
	q = p.orientation
	yaw = math.atan2(
		2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
	return p.position.x, p.position.y, 0.0, 0.0, 0.0, yaw


def capture(
	pose: 'Callable[[], tuple[float, ...]] | None' = None,
	camera_frame: str = CAMERA_FRAME, base_frame: str = BASE_FRAME,
	is_feet_floor: bool = False,
) -> tuple[np.ndarray, tuple, tuple[np.ndarray, np.ndarray]]:
	"""영상 한 장, 내부 파라미터, 카메라 → 월드 변환을 받는다 (ROS + Gazebo).

	pose: 로봇 자세 (x, y, z, roll, pitch, yaw)를 주는 함수. 없으면 시뮬 참값.
	로봇 자체 추정을 주면 결과도 그 추정의 틀(odom)이다.
	camera_frame: x 앞·y 왼·z 위 틀이어야 한다. 예전 스택은 ``depth_cam_lens``,
	공식 스택은 공식 ``depth_cam_link``(렌즈 7 mm 차이는 무시).
	"""
	import rclpy
	import tf2_ros
	from rclpy.node import Node
	from sensor_msgs.msg import CameraInfo, Image

	from rospider_sim_client.sim_client import robot_state

	rclpy.init()
	node = Node('block_finder')
	got = {}
	node.create_subscription(
		Image, TOPIC_IMAGE, lambda m: got.setdefault('image', m), 1
	)
	node.create_subscription(
		CameraInfo, TOPIC_INFO, lambda m: got.setdefault('info', m), 1
	)
	buffer = tf2_ros.Buffer()
	tf2_ros.TransformListener(buffer, node)
	transform = None
	while len(got) < 2 or transform is None:
		rclpy.spin_once(node, timeout_sec=0.1)
		try:
			transform = buffer.lookup_transform(
				base_frame, camera_frame, rclpy.time.Time()
			).transform
		except Exception:  # noqa: BLE001 — TF가 아직 없음
			pass
	image, info = got['image'], got['info']
	rgb = np.frombuffer(image.data, np.uint8).reshape(
		image.height, image.width, -1
	)[:, :, :3]
	save_dir = os.environ.get(SAVE_ENV)
	if save_dir:  # 진단: 찍은 영상을 모두 남긴다 (BLOCK_FINDER_SAVE=폴더)
		import cv2
		os.makedirs(save_dir, exist_ok=True)
		count = len(os.listdir(save_dir))
		cv2.imwrite(
			os.path.join(save_dir, f'look_{count:03d}.png'),
			cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR))
	k = info.k
	q, t = transform.rotation, transform.translation
	w, x, y, z = q.w, q.x, q.y, q.z
	camera_in_base = np.array([
		[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
		[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
		[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
	])
	rx, ry, rz, roll, pitch, yaw = (pose or robot_state)()
	if is_feet_floor:
		rz = feet_floor_z(buffer, base_frame)
	base_rotation = rpy_matrix(roll, pitch, yaw)
	rotation = base_rotation @ camera_in_base
	origin = np.array([rx, ry, rz]) + base_rotation @ np.array([t.x, t.y, t.z])
	node.destroy_node()
	rclpy.shutdown()
	return rgb, (k[0], k[4], k[2], k[5]), (rotation, origin)


def selftest() -> None:
	"""가짜 카메라로 평면 위 블록을 그려 되찾는지 본다."""
	fx = fy = 448.7
	cx, cy = 320.0, 200.0
	# 카메라: 높이 0.3 m, 아래로 60° 숙임, 월드 원점 위
	pitch = math.radians(60)
	rotation = rpy_matrix(0, pitch, 0)
	origin = np.array([0.0, 0.0, 0.3])
	truth = (0.17, 0.02, math.radians(25))
	# 윗면(z 0.015) 위 격자점 → 픽셀
	rgb = np.full((400, 640, 3), 180, np.uint8)
	c, s = math.cos(truth[2]), math.sin(truth[2])
	for a in np.linspace(-0.0375, 0.0375, 120):
		for b in np.linspace(-0.0125, 0.0125, 40):
			world = np.array(
				[truth[0] + a * c - b * s, truth[1] + a * s + b * c, 0.015]
			)
			cam = rotation.T @ (world - origin)
			u = cx - fx * cam[1] / cam[0]
			v = cy - fy * cam[2] / cam[0]
			rgb[int(round(v)), int(round(u))] = (215, 190, 140)
	found = find_blocks(rgb, (fx, fy, cx, cy), (rotation, origin))
	assert len(found) == 1, found
	assert found[0].layer == 1, found
	block = found[0]
	assert math.hypot(block.x - truth[0], block.y - truth[1]) < 0.002, block
	assert abs(block.yaw - truth[2]) < math.radians(2), block
	assert abs(block.length - BLOCK_LENGTH) < 0.006, block
	# 그림자가 윗면 반에 걸려도 (밝은 절반 = 윗면 규칙이 깨져도) 찾는다
	shaded = rgb.copy()
	for a in np.linspace(0.0, 0.0375, 60):
		for b in np.linspace(-0.0125, 0.0125, 40):
			world = np.array(
				[truth[0] + a * c - b * s, truth[1] + a * s + b * c, 0.015]
			)
			cam = rotation.T @ (world - origin)
			u = cx - fx * cam[1] / cam[0]
			v = cy - fy * cam[2] / cam[0]
			shaded[int(round(v)), int(round(u))] = (92, 84, 64)
	found = find_blocks(shaded, (fx, fy, cx, cy), (rotation, origin), (1, ))
	assert len(found) == 1, found
	assert math.hypot(found[0].x - truth[0], found[0].y - truth[1]) < 0.003
	assert abs(found[0].yaw - truth[2]) < math.radians(3), found
	# 빨간 네모: 중심 (0.19, −0.01), 40°. 한 변(띠 하나)의 반이 가려져도
	square = np.full((400, 640, 3), 180, np.uint8)
	sq = (0.19, -0.01, math.radians(40))
	c, s = math.cos(sq[2]), math.sin(sq[2])
	for a in np.linspace(-0.075, 0.075, 300):
		for b in np.linspace(-0.005, 0.005, 20):
			strips = (
				(a, 0.07 + b, a < 0), (a, -0.07 + b, True),
				(0.07 + b, a, True), (-0.07 + b, a, True)
			)
			for along, across, keep in strips:
				if not keep:
					continue
				world = np.array([sq[0] + along * c - across * s,
									sq[1] + along * s + across * c, 0.001])
				cam = rotation.T @ (world - origin)
				u = cx - fx * cam[1] / cam[0]
				v = cy - fy * cam[2] / cam[0]
				if 0 <= u < 640 and 0 <= v < 400:
					square[int(v), int(u)] = (230, 25, 25)
	found_square = square_pose(square, (fx, fy, cx, cy), (rotation, origin),
								math.radians(30))
	assert found_square is not None
	assert math.hypot(found_square[0] - sq[0], found_square[1] - sq[1]) < 0.002
	assert abs(found_square[2] - sq[2]) < math.radians(0.5), found_square
	coarse = coarse_blocks(rgb, (fx, fy, cx, cy), (rotation, origin))
	assert len(coarse) == 1
	assert math.hypot(coarse[0][0] - truth[0], coarse[0][1] - truth[1]) < 0.01
	assert abs(coarse[0][2] - truth[2]) < math.radians(5), coarse
	print('selftest OK')


def main() -> int:
	"""한 장 찍어 찾은 블록을 낸다 (--truth면 참값과 비교)."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
		return 0
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'--layer', type=int, help='층을 알면 (모르면 윗면 크기로 고른다)'
	)
	parser.add_argument('--truth', action='store_true', help='시뮬 참값과 비교')
	parser.add_argument('--save', help='영상을 이 경로(PNG)에 저장')
	parser.add_argument(
		'--camera-frame', default=CAMERA_FRAME,
		help='카메라 틀 (x 앞). 공식 스택은 depth_cam_link')
	parser.add_argument('--base-frame', default=BASE_FRAME)
	parser.add_argument(
		'--far', action='store_true',
		help='멀리 보기 (coarse_blocks): 작은 덩어리도 블록으로, 크기 검사 없이')
	parser.add_argument(
		'--square', type=float, metavar='YAW_DEG',
		help='블록 대신 빨간 네모(탑 자리)를 찾는다. 예상 방향(월드, °) ±45° 안에서')
	parser.add_argument(
		'--pose', choices=('truth', 'odom'), default='truth',
		help='로봇 자세 공급원: 시뮬 참값(월드 틀) 또는 /odom(odom 틀, 실기체 방식)')
	parser.add_argument(
		'--held', action='store_true',
		help='쥠 확인: 영상 아래 가운데(집게 사이)의 나무색 비율만 찍는다')
	args = parser.parse_args()
	rgb, intrinsics, camera = capture(
		odom_state if args.pose == 'odom' else None,
		is_feet_floor=args.pose == 'odom',
		camera_frame=args.camera_frame, base_frame=args.base_frame)
	if args.save:
		from PIL import Image as PImage
		PImage.fromarray(rgb).save(args.save)
	if args.held:
		print(f'쥠 {held_fraction(rgb):.3f}')
		return 0
	if args.square is not None:
		square = square_pose(
			rgb, intrinsics, camera, math.radians(args.square))
		if square is None:
			print('네모를 못 찾았다')
			return 1
		line = (f'네모 ({square[0]:.4f}, {square[1]:.4f}) yaw '
			f'{math.degrees(square[2]):+.1f}°')
		if args.truth:
			from rospider_sim_client.sim_client import model_poses
			tx, ty, _, tyaw = model_poses()['stack_square']
			dyaw = (math.degrees(square[2] - tyaw) + 45) % 90 - 45
			line += (f'  | 참값 오차 '
				f'{math.hypot(tx - square[0], ty - square[1]) * 1000:.1f} mm, '
				f'{dyaw:+.1f}°')
		print(line)
		return 0
	layers = (args.layer, ) if args.layer else tuple(range(1, MAX_LAYER + 1))
	if args.far:
		found = [
			Found(x, y, yaw if yaw is not None else 0.0, 0, 1, 0.0, 0.0)
			for x, y, yaw in coarse_blocks(rgb, intrinsics, camera)
		]
	else:
		found = find_blocks(rgb, intrinsics, camera, layers)
	poses = {}
	if args.truth:
		from rospider_sim_client.sim_client import model_poses
		poses = {
			k: v for k, v in model_poses().items() if k.startswith('jenga_')
		}
	for block in found:
		line = (
			f'블록 ({block.x:.4f}, {block.y:.4f}) yaw '
			f'{math.degrees(block.yaw):+.1f}°  {block.layer}층  '
			f'픽셀 {block.pixels}  '
			f'윗면 {block.length * 1000:.0f}×{block.width * 1000:.0f} mm'
		)
		if poses:
			name, (tx, ty, _, tyaw) = min(
				poses.items(),
				key=lambda kv: math.
				hypot(kv[1][0] - block.x, kv[1][1] - block.y)
			)
			error_yaw = (math.degrees(block.yaw - tyaw) + 90) % 180 - 90
			line += (
				f'  | {name} 오차 '
				f'{math.hypot(tx - block.x, ty - block.y) * 1000:.1f} mm, '
				f'{error_yaw:+.1f}°'
			)
		print(line)
	if not found:
		print('블록을 못 찾았다')
	return 0 if found else 1


if __name__ == '__main__':
	sys.exit(main())
