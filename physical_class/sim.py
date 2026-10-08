#!/usr/bin/env python3
"""Isaac Sim 장면: 기울어진 센서 상자(IMU + 2D 라이다)와 앞의 장애물.

조건마다 상자를 기울이고 장애물을 옮긴 뒤 IMU·라이다를 한 번씩 읽어
data/<조건>.npz 로 저장한다. 장면 스크린샷도 data/<조건>.png 로 남긴다.
판단과 그림은 호스트에서 report.py 가 한다 (Isaac venv에 matplotlib 없음).

사용법은 README.md.
"""
import math
import os
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
# --gui: 이 PC 화면에 창.  --stream: 창 없이 WebRTC로 원격 송출
STREAM = '--stream' in sys.argv
LIVE = STREAM or '--gui' in sys.argv  # 사람이 보는 중: 조건을 반복해 보여 준다
# 볼 때는 보고서 데이터를 덮어쓰지 않는다
OUT = HERE / ('data_gui' if LIVE else 'data')
HOLD = 4.0  # s, 볼 때 조건 하나를 보여 주는 시간

# 이름, pitch(°, +는 앞으로 숙임), 장애물 앞면까지 거리(m, None이면 치움)
CONDITIONS = [
	('c1_flat_box06', 0, 0.6),
	('c2_tilt10_nobox', 10, None),
	('c3_tilt10_box06', 10, 0.6),
	('c4_tilt15_nobox', 15, None),
	('c5_flat_box08', 0, 0.8),
	('c6_back10_box08', -10, 0.8),
]
BOX = (0.2, 0.6, 0.25)  # 장애물 깊이·폭·높이 (m)

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({
	'headless': '--gui' not in sys.argv,
	'hide_ui': False,
	'width': 1280,
	'height': 720,
})
if STREAM:
	from isaacsim.core.utils.extensions import enable_extension
	# 클라이언트가 영상을 받을 주소. 안 주면 다른 IP를 알려 줘서 신호만
	# 붙고 영상 연결에서 끊겼다 (Tailscale 너머 노트북)
	if os.environ.get('LIVESTREAM_IP'):
		app.set_setting(
			'/app/livestream/publicEndpointAddress',
			os.environ['LIVESTREAM_IP']
		)
	app.set_setting('/app/window/drawMouse', True)
	enable_extension('omni.kit.livestream.webrtc')

import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import (  # noqa: E402
	FixedCuboid, GroundPlane, VisualCuboid
)
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.prims import create_prim  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.sensors.physics import IMUSensor  # noqa: E402
from isaacsim.sensors.physx import RotatingLidarPhysX  # noqa: E402
from omni.kit.viewport.utility import (  # noqa: E402
	capture_viewport_to_file, get_active_viewport
)
from pxr import PhysxSchema, UsdPhysics  # noqa: E402

sys.path.insert(0, str(HERE))
from fusion import SENSOR_HEIGHT, fuse, lidar_only  # noqa: E402

world = World(physics_dt=1 / 60, stage_units_in_meters=1.0)
GroundPlane('/World/ground', size=20.0)
# 조명이 없으면 스크린샷에 라이다 광선만 보인다
create_prim(
	'/World/light', 'DomeLight', attributes={'inputs:intensity': 1000.0}
)

# 6 m × 6 m 방 벽 (높이 0.5 m)
for i, (x, y, sx, sy) in enumerate(
	[(3, 0, 0.1, 6), (-3, 0, 0.1, 6), (0, 3, 6, 0.1), (0, -3, 6, 0.1)]
):
	FixedCuboid(
		f'/World/wall{i}',
		position=np.array([x, y, 0.25]),
		scale=np.array([sx, sy, 0.5]),
		color=np.array([0.6, 0.6, 0.6])
	)
box = FixedCuboid(
	'/World/box',
	position=np.array([-8.0, 8.0, BOX[2] / 2]),
	scale=np.array(BOX),
	color=np.array([0.9, 0.2, 0.2])
)

# 센서 상자: 원점이 라이다 위치. 충돌 없는 강체라 광선이 자기 몸에 막히지
# 않고, IMU가 붙을 강체도 된다. 중력을 꺼서 놓은 자세 그대로 떠 있다.
# (kinematic으로 두면 set_world_pose가 자세를 못 바꿨다 — IMU가 늘 수평)
create_prim('/World/rig', 'Xform', translation=(0, 0, SENSOR_HEIGHT))
rig_prim = world.stage.GetPrimAtPath('/World/rig')
UsdPhysics.RigidBodyAPI.Apply(rig_prim)
UsdPhysics.MassAPI.Apply(rig_prim).CreateMassAttr(1.0)
PhysxSchema.PhysxRigidBodyAPI.Apply(rig_prim).CreateDisableGravityAttr(True)
VisualCuboid(
	'/World/rig/body',
	translation=np.array([0, 0, -0.04]),
	scale=np.array([0.25, 0.18, 0.05]),
	color=np.array([0.2, 0.4, 0.9])
)
rig = SingleRigidPrim('/World/rig', name='rig')
imu = IMUSensor('/World/rig/imu', name='imu', frequency=60)
# 실기체 LD19와 같게: 360°, 0.8° 간격(450빔), 12 m. 회전 없이 한 번에 쏜다
lidar = RotatingLidarPhysX(
	'/World/rig/lidar',
	name='lidar',
	rotation_frequency=0,
	fov=(360.0, 1.0),
	resolution=(0.8, 1.0),
	valid_range=(0.05, 12.0)
)
lidar.add_linear_depth_data_to_frame()
lidar.add_azimuth_data_to_frame()
world.scene.add(rig)
world.reset()
imu.initialize()
lidar.initialize()
lidar.enable_visualization()

OUT.mkdir(exist_ok=True)
for name, pitch_deg, box_x in CONDITIONS * (1000 if LIVE else 1):
	if not app.is_running():
		break
	half = math.radians(pitch_deg) / 2
	rig.set_world_pose(
		position=np.array([0, 0, SENSOR_HEIGHT]),
		orientation=np.array([math.cos(half), 0, math.sin(half), 0])
	)
	rig.set_linear_velocity(np.zeros(3))
	rig.set_angular_velocity(np.zeros(3))
	if box_x is None:
		box.set_world_pose(position=np.array([-8.0, 8.0, BOX[2] / 2]))
	else:
		box.set_world_pose(
			position=np.array([box_x + BOX[0] / 2, 0, BOX[2] / 2])
		)
	for _ in range(30):  # 0.5 s: 자세·라이다가 새 상태로 바뀔 시간
		world.step(render=True)

	imu_frame = imu.get_current_frame()
	lidar_frame = lidar.get_current_frame()
	depth = np.asarray(lidar_frame['linear_depth'], dtype=float)
	# (450, 2)로 온다 — 수직 시야 1°라 줄이 둘. 한 줄만 쓴다
	ranges = depth[:, 0] if depth.ndim == 2 else depth.reshape(-1)
	azimuth = np.asarray(lidar_frame['azimuth'], dtype=float).reshape(-1)
	if np.nanmax(np.abs(azimuth)) > 2 * math.pi + 0.1:  # 도 단위면
		azimuth = np.radians(azimuth)
	azimuth = (azimuth + math.pi) % (2 * math.pi) - math.pi
	ranges = np.where(ranges >= 11.99, np.inf, ranges)  # 안 맞은 빔

	np.savez(
		OUT / f'{name}.npz',
		ranges=ranges,
		azimuth=azimuth,
		quat=np.asarray(imu_frame['orientation'], dtype=float),  # w,x,y,z
		lin_acc=np.asarray(imu_frame['lin_acc'], dtype=float),
		imu_time=float(imu_frame.get('time', world.current_time)),
		lidar_time=float(lidar_frame.get('time', world.current_time)),
		pitch_cmd=pitch_deg,
		box_x=np.nan if box_x is None else box_x
	)
	front = np.argmin(np.abs(azimuth))
	fused = fuse(ranges, azimuth, imu_frame['orientation'])
	print(
		f'{name}: IMU quat {np.round(imu_frame["orientation"], 4)}, '
		f'정면 거리 {ranges[front]:.3f} m, 빔 {len(ranges)}개 → '
		f'LiDAR만 {lidar_only(ranges, azimuth)["decision"]}, '
		f'LiDAR+IMU {fused["decision"]}',
		flush=True
	)

	set_camera_view(eye=[-1.2, -1.6, 1.0], target=[0.6, 0, 0.1])
	for _ in range(5):
		world.step(render=True)
	capture_viewport_to_file(get_active_viewport(), str(OUT / f'{name}.png'))
	for _ in range(10):  # 캡처는 비동기라 몇 프레임 더 그려야 파일이 써진다
		app.update()
	end = time.time() + (HOLD if LIVE else 0)
	while time.time() < end and app.is_running():
		world.step(render=True)
app.close()
