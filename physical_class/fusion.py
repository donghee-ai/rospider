#!/usr/bin/env python3
"""LiDAR + IMU 융합: 기울어진 2D 라이다의 바닥 오경보를 걸러 낸다.

몸이 앞으로 기울면 2D 라이다의 스캔 면이 바닥에 닿는다. 라이다만 보면
바닥이 '벽'처럼 보여 멀쩡한 길에서 감속·정지 판단을 낸다.
IMU의 roll·pitch로 점을 수평 좌표로 돌려 높이를 구하면 바닥 점을 버릴
수 있다.

좌표계 (ROS 규칙): x 앞, y 왼쪽, z 위. 각도 rad, 거리 m.
pitch +는 앞으로 숙임 (x축이 아래로 내려간다).

Isaac 없이 혼자 돌려 보기:
    python3 fusion.py      # 합성 스캔으로 자체 점검
"""
import math

import numpy as np

SENSOR_HEIGHT = 0.15  # m, 바닥에서 라이다까지 (ROSpider 근삿값)
FLOOR_Z = 0.03  # m, 이보다 낮은 점은 바닥으로 본다
FRONT_DEG = 30.0  # 정면 ±30° 만 판단에 쓴다
STOP_DIST = 0.4  # m, 이보다 가까우면 정지
SLOW_DIST = 1.0  # m, 이보다 가까우면 감속


def imu_to_lidar(quat_wxyz, mount_yaw_deg):
	"""IMU 자세를 LiDAR 자세로 바꾼다.

	IMU가 LiDAR와 다른 방향으로 달려 있으면(ROSpider는 z축으로 90° 돌아
	있다) 그대로 쓸 때 roll과 pitch가 뒤바뀐다. q_lidar = q_imu * q_z(yaw).

	Args:
	    mount_yaw_deg: IMU 좌표에서 본 LiDAR의 yaw (°).
	"""
	w1, x1, y1, z1 = quat_wxyz
	half = math.radians(mount_yaw_deg) / 2
	w2, z2 = math.cos(half), math.sin(half)
	return (
		w1 * w2 - z1 * z2, x1 * w2 + y1 * z2, y1 * w2 - x1 * z2,
		w1 * z2 + z1 * w2
	)


def roll_pitch(quat_wxyz):
	"""IMU 자세(쿼터니언 w,x,y,z)에서 roll·pitch(rad)를 뽑는다.

	yaw는 버린다. 로봇이 어느 쪽을 보든 '앞'은 로봇 앞이다.
	"""
	w, x, y, z = quat_wxyz
	roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
	pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
	return roll, pitch


def tilt_matrix(roll, pitch):
	"""센서 좌표 → 수평 좌표 회전 행렬. R = Ry(pitch) @ Rx(roll)."""
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
	ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
	return ry @ rx


def scan_to_points(ranges, azimuth):
	"""라이다 거리·방위각 → 센서 좌표 점 (N, 3). 2D라서 z = 0."""
	return np.stack(
		[ranges * np.cos(azimuth), ranges * np.sin(azimuth),
			np.zeros_like(ranges)],
		axis=1
	)


def decide(dist):
	"""가장 가까운 장애물 거리로 판단한다."""
	if dist < STOP_DIST:
		return '정지'
	if dist < SLOW_DIST:
		return '감속'
	return '안전'


def lidar_only(ranges, azimuth):
	"""라이다만 쓴 판단: 정면에서 가장 가까운 점이 곧 장애물."""
	front = np.abs(azimuth) < math.radians(FRONT_DEG)
	hits = ranges[front & np.isfinite(ranges)]
	dist = float(hits.min()) if len(hits) else math.inf
	return {'dist': dist, 'decision': decide(dist)}


def fuse(ranges, azimuth, quat_wxyz, height=SENSOR_HEIGHT):
	"""라이다 + IMU 판단.

	1) IMU로 roll·pitch  2) 점을 수평 좌표로 회전, 높이 더하기
	3) z < FLOOR_Z 는 바닥, 나머지는 장애물  4) 장애물 수평 거리로 판단

	Returns:
	    dist: 정면 장애물까지 수평 거리, see: 정면에서 바닥이 처음 보이는
	    거리(그 너머는 못 본다), points: 수평 좌표 점, is_floor: 바닥 여부.
	"""
	roll, pitch = roll_pitch(quat_wxyz)
	ok = np.isfinite(ranges)
	points = scan_to_points(ranges[ok], azimuth[ok]) @ tilt_matrix(
		roll, pitch
	).T
	points[:, 2] += height
	is_floor = points[:, 2] < FLOOR_Z
	front = np.abs(azimuth[ok]) < math.radians(FRONT_DEG)
	flat = np.hypot(points[:, 0], points[:, 1])

	obstacle = flat[front & ~is_floor]
	floor = flat[front & is_floor]
	dist = float(obstacle.min()) if len(obstacle) else math.inf
	return {
		'dist': dist,
		'decision': decide(dist),
		'see': float(floor.min()) if len(floor) else math.inf,
		'roll': roll,
		'pitch': pitch,
		'points': points,
		'is_floor': is_floor,
	}


def fake_scan(pitch_deg, wall_x=math.inf, beams=450):
	"""자체 점검용 합성 스캔: 평평한 바닥 + x = wall_x 의 벽."""
	azimuth = np.linspace(-math.pi, math.pi, beams, endpoint=False)
	rot = tilt_matrix(0.0, math.radians(pitch_deg))
	rays = scan_to_points(np.ones(beams), azimuth) @ rot.T
	with np.errstate(divide='ignore'):
		to_floor = np.where(rays[:, 2] < 0, SENSOR_HEIGHT / -rays[:, 2], np.inf)
		to_wall = np.where(rays[:, 0] > 0, wall_x / rays[:, 0], np.inf)
	half = math.radians(pitch_deg) / 2
	quat = (math.cos(half), 0.0, math.sin(half), 0.0)
	return np.minimum(to_floor, to_wall), azimuth, quat


if __name__ == '__main__':
	# 평지, 0.6 m 앞 벽: 둘 다 감속, 거리 0.6
	r, a, q = fake_scan(0, wall_x=0.6)
	assert lidar_only(r, a)['decision'] == '감속'
	assert abs(fuse(r, a, q)['dist'] - 0.6) < 1e-6

	# 10° 숙임, 벽 없음: 라이다만은 바닥(0.86 m)을 장애물로 오인
	r, a, q = fake_scan(10)
	alone, fused = lidar_only(r, a), fuse(r, a, q)
	assert alone['decision'] == '감속', alone
	assert fused['decision'] == '안전', fused['dist']
	assert abs(fused['see'] - SENSOR_HEIGHT / math.tan(math.radians(10))) < 0.01
	assert abs(math.degrees(fused['pitch']) - 10) < 1e-6

	# 10° 숙임, 0.6 m 벽: 융합은 벽을 바닥과 구분해 수평 거리 0.6
	r, a, q = fake_scan(10, wall_x=0.6)
	assert fuse(r, a, q)['decision'] == '감속'
	assert abs(fuse(r, a, q)['dist'] - 0.6) < 1e-6

	# IMU가 z축으로 -90° 돌아 달린 경우: 보정 안 하면 pitch가 roll로 간다
	q_imu = imu_to_lidar(q, -90)
	roll, pitch = roll_pitch(q_imu)
	assert abs(math.degrees(roll)) > 9 and abs(math.degrees(pitch)) < 1
	roll, pitch = roll_pitch(imu_to_lidar(q_imu, 90))
	assert abs(math.degrees(pitch) - 10) < 1e-6 and abs(roll) < 1e-6
	print('fusion.py 자체 점검 통과')
