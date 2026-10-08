#!/usr/bin/env python3
"""Isaac Sim 장면 (로봇판): ROSpider가 다리로 몸을 숙이고 젖힌다.

sim.py 의 센서 상자 대신 실제 로봇 모델을 쓴다. IMU·LiDAR가 실제 달린
자리(imu_link, lidar_frame)에 있다. 로봇이 올라선 판을 천천히 앞뒤로
기울인다. 실제로 몇 도 기울었는지는 IMU가 잰다.
(해 본 다른 방법: 다리 femur만 굽히기 → 0.35 rad에서 뒤집힘. 뒷다리만
턱에 올리기 → 발이 턱 모서리에서 미끄러져 34°로 고꾸라짐)

필요한 것: 저장소의 로봇 USD (ws/build/sim51/rospider.usd,
isaac_sim.sh usd 로 만든다). 그래서 이 파일만으로는 돌지 않는다.
데이터는 data_robot/, 판단·그림은 `python3 report.py data_robot`.
"""
import math
import os
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
WS = pathlib.Path(os.environ.get('WS', '/ws'))
USD = WS / 'build' / 'sim51' / 'rospider.usd'
STREAM = '--stream' in sys.argv
LIVE = STREAM or '--gui' in sys.argv
OUT = HERE / ('data_robot_gui' if LIVE else 'data_robot')
HOLD = 4.0  # s, 볼 때 조건 하나를 보여 주는 시간
DT = 0.005  # s, 물리 주기 (isaac.yaml과 같다)

# 팔은 뒤로 접는다. 세워 두면(끝 높이 0.59 m) 앞으로 기울 때 무게중심이
# 앞발 밖으로 나가 얼굴부터 넘어졌다. +값이 뒤로 접힌다 (실험으로 확인)
ARM = {'joint2': 0.5, 'joint3': 0.8}  # (0.9, 1.4)는 뒤로 넘어졌다
# 기울이는 판. 발끝이 x -0.05~0.20 m에 있어 길이 0.36 m면 다 올라간다.
# 판에 올라서면 LiDAR가 0.29 m로 높아져서, 바닥이 1 m 안에 들어오려면
# 20°는 기울여야 한다 (0.29 / sin 20° = 0.85 m)
BOARD = (0.36, 0.5, 0.02)  # 길이·폭·두께 (m)
BOARD_Z = 0.075  # m, 판 중심 높이. 20° 기울여도 판 끝이 바닥에 안 닿는다
# IMU는 몸통에 z축 -90°로 달려 있다 (imu_joint rpy 0 0 -π/2).
# IMU 좌표에서 본 LiDAR는 +90°
MOUNT_YAW = 90.0

# 이름, 판 기울기(°, +는 앞으로 숙임), 장애물 앞면까지 거리(m)
# 뒤로는 10°만: 팔이 뒤로 접혀 있어 -20°에서는 뒤로 넘어졌다
CONDITIONS = [
	('r1_flat_box06', 0, 0.6),
	('r2_fwd20_nobox', 20, None),
	('r3_fwd20_box06', 20, 0.6),
	('r4_flat_box08', 0, 0.8),
	('r5_back10_box08', -10, 0.8),
]
BOX = (0.2, 0.6, 0.4)  # 장애물 깊이·폭·높이 (m). LiDAR(0.29 m)보다 높게

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({
	'headless': '--gui' not in sys.argv,
	'hide_ui': False,
	'width': 1280,
	'height': 720,
})
if STREAM:
	from isaacsim.core.utils.extensions import enable_extension
	if os.environ.get('LIVESTREAM_IP'):
		app.set_setting(
			'/app/livestream/publicEndpointAddress',
			os.environ['LIVESTREAM_IP']
		)
	enable_extension('omni.kit.livestream.webrtc')

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.materials import PhysicsMaterial  # noqa: E402
from isaacsim.core.api.objects import FixedCuboid, GroundPlane  # noqa: E402
from isaacsim.core.prims import (  # noqa: E402
	SingleArticulation, SingleXFormPrim
)
from isaacsim.core.utils.prims import create_prim  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from isaacsim.sensors.physics import IMUSensor  # noqa: E402
from isaacsim.sensors.physx import RotatingLidarPhysX  # noqa: E402
from omni.kit.viewport.utility import (  # noqa: E402
	capture_viewport_to_file, get_active_viewport
)
from pxr import PhysxSchema, Sdf, Usd, UsdPhysics  # noqa: E402

# 로봇을 여는 도우미는 저장소 것을 그대로 쓴다
sys.path.insert(0, str(WS / 'src' / 'rospider_isaac' / 'tools'))
sys.path.insert(0, str(HERE))
from fusion import fuse, imu_to_lidar, lidar_only  # noqa: E402
from isaac_check import find_articulation_root, find_stage  # noqa: E402
from isaac_bridge import (  # noqa: E402
	LIDAR_BEAMS, LIDAR_RANGE, NEGLIGIBLE_MASS, SPAWN_HEIGHT, STANCE_FILE,
	build_targets
)
import yaml  # noqa: E402

# 서 있는 자세·LiDAR 사양은 저장소 한 곳에서 읽는다 (Isaac 브리지와 같은 값)
STANCE = yaml.safe_load(STANCE_FILE.read_text(encoding='utf-8'))['stance']

omni.usd.get_context().open_stage(str(find_stage(USD)))
stage = omni.usd.get_context().get_stage()
variants = stage.GetDefaultPrim().GetVariantSets().GetVariantSet('Physics')
if variants.IsValid():  # 물리가 variant로 갈려 있으면 physx 쪽을 고른다
	physx = [n for n in variants.GetVariantNames() if 'physx' in n.lower()]
	if physx:
		variants.SetVariantSelection(physx[0])
stage.Load(Sdf.Path('/'))
for _ in range(20):
	app.update()

world = World(physics_dt=DT, stage_units_in_meters=1.0)
GroundPlane(
	'/World/ground',
	size=20.0,
	physics_material=PhysicsMaterial(
		'/World/ground_material', static_friction=1.0, dynamic_friction=1.0
	)
)
create_prim(
	'/World/light', 'DomeLight', attributes={'inputs:intensity': 1000.0}
)
board = FixedCuboid(
	'/World/board',
	position=np.array([-8.0, -8.0, BOARD_Z]),
	scale=np.array(BOARD),
	color=np.array([0.3, 0.45, 0.7]),
	physics_material=PhysicsMaterial(
		'/World/board_material', static_friction=1.5, dynamic_friction=1.5
	)
)
box = FixedCuboid(
	'/World/box',
	position=np.array([-8.0, 8.0, BOX[2] / 2]),
	scale=np.array(BOX),
	color=np.array([0.9, 0.2, 0.2])
)
robot = SingleArticulation(find_articulation_root(stage), name='rospider')
world.scene.add(robot)

# 충돌은 정강이(발끝 포함, tibla_*)와 손가락만 남긴다 — isaac_bridge.py의
# keep과 같아야 한다. 시뮬 URDF가 발 충돌을 end_*에서 tibla_* 메시로 옮겨서
# end_*만 남기면 바닥을 뚫고 떨어진다. LiDAR 하우징 충돌이 남아 있으면 광선
# 원점이 그 안이라 모든 빔이 0.05 m에서 막힌다. 인스턴스 안쪽은 못 고쳐서
# 인스턴스를 먼저 푼다
keep = ('tibla_', 'l_link', 'r_link', 'l_in_link', 'l_out_link', 'r_in_link',
		'r_out_link')
off = [
	prim for prim in Usd.PrimRange(
		stage.GetDefaultPrim(), Usd.TraverseInstanceProxies()
	) if prim.HasAPI(UsdPhysics.CollisionAPI) and
	not prim.GetPath().pathString.split('/')[2].startswith(keep)
]
paths = [prim.GetPath() for prim in off]
for prim in off:
	while prim.IsInstanceProxy():
		prim = prim.GetParent()
	if prim.IsInstance():
		prim.SetInstanceable(False)
for path in paths:
	UsdPhysics.CollisionAPI(stage.GetPrimAtPath(path)
							).CreateCollisionEnabledAttr(False)

# 질량 없는 링크(프레임·렌즈 등)에 아주 작은 질량. 비워 두면 PhysX가 링크마다
# 기본 질량을 줘서 머리가 무거워져 뒤집혔다 (isaac_bridge.py와 같다)
for prim in stage.Traverse():
	if prim.HasAPI(UsdPhysics.RigidBodyAPI):
		mass = UsdPhysics.MassAPI.Apply(prim).GetMassAttr()
		if not mass.Get():
			mass.Set(NEGLIGIBLE_MASS)

# 관절 게인. 5.1 임포터가 넣는 값 대신 isaac.yaml 값 (USD는 °당 단위)
for prim in stage.Traverse():
	if prim.IsA(UsdPhysics.RevoluteJoint) and prim.HasAPI(
		UsdPhysics.DriveAPI, 'angular'
	):
		drive = UsdPhysics.DriveAPI.Get(prim, 'angular')
		drive.GetTypeAttr().Set('force')
		is_arm = prim.GetName().startswith('joint')
		stiffness = 200.0 if is_arm else 20.0
		drive.GetStiffnessAttr().Set(stiffness * math.pi / 180)
		drive.GetDampingAttr().Set((5.0 if is_arm else 0.5) * math.pi / 180)
		if prim.GetName().startswith(('coxa_', 'femur_', 'tibla_')):
			drive.GetMaxForceAttr().Set(3.43)  # 실기체 서보 토크 (N·m)
# 그리퍼 mimic 관절 5개가 깨진 채 들어온다 (기준 관절 없음, 한계 ±무한).
# 그대로 두면 손가락에 드라이브가 없어 계속 꿈틀댄다. isaac_bridge.py처럼
# mimic을 떼고 r_joint의 한계·게인을 복사해 각자 위치 제어한다
reference = next(p for p in stage.Traverse() if p.GetName() == 'r_joint')
reference_drive = UsdPhysics.DriveAPI.Get(reference, 'angular')
for prim in stage.Traverse():
	if prim.GetRelationship('physxMimicJoint:rotX:referenceJoint'):
		prim.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, 'rotX')
		for attr in ('physics:lowerLimit', 'physics:upperLimit'):
			prim.GetAttribute(attr).Set(reference.GetAttribute(attr).Get())
		drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
		drive.GetTypeAttr().Set('force')
		for getter in ('GetStiffnessAttr', 'GetDampingAttr', 'GetMaxForceAttr'):
			value = getattr(reference_drive, getter)().Get()
			getattr(drive, getter)().Set(value)


def find_prim(name):
	return next(
		p.GetPath().pathString for p in stage.Traverse() if p.GetName() == name
	)


imu = IMUSensor(f'{find_prim("imu_link")}/imu', name='imu', frequency=50)
lidar_path = find_prim('lidar_frame')
lidar = RotatingLidarPhysX(
	f'{lidar_path}/lidar',
	name='lidar',
	rotation_frequency=0,
	fov=(360.0, 1.0),
	resolution=(360.0 / LIDAR_BEAMS, 1.0),
	valid_range=LIDAR_RANGE
)
lidar.add_linear_depth_data_to_frame()
lidar.add_azimuth_data_to_frame()

# reset 전에 0.20 m 위로 옮긴다. USD 기본 자리(발 z = 0)에서 reset하면
# 정강이 충돌 껍질이 바닥에 박혀 튕겨 올라 뒤집혔다 (isaac_bridge.py와 같다)
SingleXFormPrim(stage.GetDefaultPrim().GetPath().pathString).set_world_pose(
	position=np.array([0.0, 0.0, SPAWN_HEIGHT])
)
world.reset()
imu.initialize()
lidar.initialize()
lidar.enable_visualization()
dofs = list(robot.dof_names)
upright = np.array(build_targets(dofs, STANCE))  # 팔은 0 (세운 채)
stand = upright.copy()
for joint, angle in ARM.items():
	stand[dofs.index(joint)] = angle
robot.set_joint_positions(upright)
target = upright.copy()
controller = robot.get_articulation_controller()


def run(seconds):
	"""seconds 동안 지금 목표 자세를 유지하며 굴린다 (4스텝에 한 번 그림)."""
	for step in range(int(seconds / DT)):
		controller.apply_action(ArticulationAction(joint_positions=target))
		world.step(render=step % 4 == 0)


def lidar_pose():
	"""LiDAR의 월드 위치와 정면 방향(수평 단위벡터)."""
	prim = stage.GetPrimAtPath(lidar_path)
	matrix = omni.usd.get_world_transform_matrix(prim)
	position = np.array(matrix.ExtractTranslation())
	forward = np.array(matrix.TransformDir((1, 0, 0)))[:2]
	return position, forward / np.linalg.norm(forward)


run(2.0)  # 서기
# 팔은 서고 나서 관절 하나씩 3초에 걸쳐 접는다. 처음부터 접힌 자세로
# 시작하거나 둘을 한꺼번에 1.5초에 접으면 반동으로 뒤로 넘어졌다
for joint, angle in ARM.items():
	i = dofs.index(joint)
	for k in range(1, 301):
		target[i] = angle * k / 300
		run(DT * 2)
run(1.0)


def pitch_quat(deg):
	"""y축 회전 쿼터니언 (w,x,y,z). +는 앞(x)이 내려간다."""
	return np.array([math.cos(math.radians(deg) / 2), 0,
					math.sin(math.radians(deg) / 2), 0])


# 판을 로봇 밑(발은 바닥, 판은 그 위 공중 — 다리 충돌이 꺼져 있어 겹쳐도
# 된다)에 두고 로봇을 판 위로 옮겨 내려놓는다
base_pose = robot.get_world_pose()
board_xy = base_pose[0][:2]


def onto_board():
	"""판을 평평하게 하고 로봇을 그 위에 다시 올린다.

	판을 순간이동으로 기울이면 마찰이 제대로 안 걸려 로봇이 조금씩
	미끄러진다 (20°에서 몇 초면 판 끝으로 밀려났다). 조건마다 새로 올린다.
	"""
	board.set_world_pose(
		position=np.array([*board_xy, BOARD_Z]), orientation=pitch_quat(0)
	)
	robot.set_world_pose(
		base_pose[0] + np.array([0, 0, BOARD_Z + BOARD[2] / 2 + 0.01]),
		base_pose[1]
	)
	robot.set_joint_positions(stand)
	robot.set_joint_velocities(np.zeros(len(dofs)))
	robot.set_linear_velocity(np.zeros(3))
	robot.set_angular_velocity(np.zeros(3))
	run(1.5)


onto_board()
position, forward = lidar_pose()
print(f'LiDAR 높이 {position[2]:.3f} m, 정면 {forward.round(3)}', flush=True)


def sense():
	"""IMU·LiDAR를 한 번 읽고 두 가지 판단을 낸다."""
	imu_frame = imu.get_current_frame()
	lidar_frame = lidar.get_current_frame()
	depth = np.asarray(lidar_frame['linear_depth'], dtype=float)
	ranges = depth[:, 0] if depth.ndim == 2 else depth.reshape(-1)
	azimuth = np.asarray(lidar_frame['azimuth'], dtype=float).reshape(-1)
	if np.nanmax(np.abs(azimuth)) > 2 * math.pi + 0.1:
		azimuth = np.radians(azimuth)
	azimuth = (azimuth + math.pi) % (2 * math.pi) - math.pi
	ranges = np.where(ranges >= LIDAR_RANGE[1] - 0.01, np.inf, ranges)
	quat = np.asarray(imu_frame['orientation'], dtype=float)
	# 높이: 실기체에서는 다리 관절각으로 계산할 값. 여기선 시뮬 값을 쓴다
	height = float(lidar_pose()[0][2])
	return {
		'imu': imu_frame,
		'lidar': lidar_frame,
		'ranges': ranges,
		'azimuth': azimuth,
		'quat': quat,
		'height': height,
		'front': float(ranges[np.argmin(np.abs(azimuth))]),
		'alone': lidar_only(ranges, azimuth),
		'fused': fuse(ranges, azimuth, imu_to_lidar(quat, MOUNT_YAW), height),
	}


# 실시간 패널 (스트리밍·창으로 볼 때만). Kit 기본 글꼴에 한글이 없을 수 있어
# 영어로 쓴다
WORDS = {'정지': 'STOP', '감속': 'SLOW', '안전': 'SAFE'}
COLORS = {'정지': 0xFF4040FF, '감속': 0xFF30A0FF, '안전': 0xFF50D050}  # ABGR
panel = {}
if LIVE:
	import omni.ui as ui
	window = ui.Window('Sensor fusion', width=460, height=330)
	window.position_x, window.position_y = 30, 80
	with window.frame:
		with ui.VStack(spacing=6):
			for key in ('case', 'imu', 'lidar', 'height', 'alone', 'fused'):
				size = 24 if key in ('alone', 'fused') else 18
				panel[key] = ui.Label('', style={'font_size': size})


def fmt(dist):
	return 'none' if math.isinf(dist) else f'{dist:.2f} m'


def show(name, now):
	"""패널 글자를 지금 센서 값으로 바꾼다."""
	if not panel:
		return
	alone, fused = now['alone'], now['fused']
	panel['case'].text = f'{name}   board {board_angle[0]:+.0f} deg'
	panel['imu'].text = (
		f'IMU      roll {math.degrees(fused["roll"]):+5.1f}  '
		f'pitch {math.degrees(fused["pitch"]):+5.1f} deg'
	)
	panel['lidar'].text = f'LiDAR    front beam {fmt(now["front"])}'
	panel['height'].text = (
		f'LiDAR height {now["height"]:.3f} m   '
		f'floor seen from {fmt(fused["see"])}'
	)
	panel['alone'].text = (
		f'LiDAR only  -> {WORDS[alone["decision"]]} ({fmt(alone["dist"])})'
	)
	panel['fused'].text = (
		f'LiDAR + IMU -> {WORDS[fused["decision"]]} ({fmt(fused["dist"])})'
	)
	panel['alone'].style = {
		'font_size': 24, 'color': COLORS[alone['decision']]
	}
	panel['fused'].style = {
		'font_size': 24, 'color': COLORS[fused['decision']]
	}


board_angle = [0.0]
OUT.mkdir(exist_ok=True)
for name, tilt, box_x in CONDITIONS * (1000 if LIVE else 1):
	if not app.is_running():
		break
	# 상자는 판이 평평할 때 LiDAR 바로 아래 바닥점에서 정면으로 box_x 앞
	if box_x is None:
		box.set_world_pose(position=np.array([-8.0, 8.0, BOX[2] / 2]))
	else:
		center = position[:2] + forward * (box_x + BOX[0] / 2)
		box.set_world_pose(position=np.array([*center, BOX[2] / 2]))
	onto_board()
	for k in range(1, 201):  # 판을 2초에 걸쳐 목표 각도로
		board_angle[0] = tilt * k / 200
		board.set_world_pose(
			position=np.array([*board_xy, BOARD_Z]),
			orientation=pitch_quat(board_angle[0])
		)
		run(0.01)
		if k % 10 == 0:
			show(name, sense())
	run(0.5)

	now = sense()
	show(name, now)
	np.savez(
		OUT / f'{name}.npz',
		ranges=now['ranges'],
		azimuth=now['azimuth'],
		quat=now['quat'],
		mount_yaw=MOUNT_YAW,
		height=now['height'],
		lin_acc=np.asarray(now['imu']['lin_acc'], dtype=float),
		imu_time=float(now['imu'].get('time', world.current_time)),
		lidar_time=float(now['lidar'].get('time', world.current_time)),
		pitch_cmd=tilt,
		box_x=np.nan if box_x is None else float(
			(position[:2] + forward * box_x - lidar_pose()[0][:2]) @ forward
		)
	)
	fused = now['fused']
	print(
		f'{name}: pitch {math.degrees(fused["pitch"]):+.1f}° '
		f'roll {math.degrees(fused["roll"]):+.1f}°, '
		f'높이 {now["height"]:.3f} m, 정면 {now["front"]:.3f} m → '
		f'LiDAR만 {now["alone"]["decision"]}, LiDAR+IMU {fused["decision"]}',
		flush=True
	)

	robot_xy = robot.get_world_pose()[0]
	side = np.array([-forward[1], forward[0]])  # 로봇 왼쪽
	eye = robot_xy[:2] - forward * 0.5 - side * 0.9
	set_camera_view(
		eye=[eye[0], eye[1], 0.45],
		target=[*(robot_xy[:2] + forward * 0.35), 0.08]
	)
	for _ in range(5):
		world.step(render=True)
	capture_viewport_to_file(get_active_viewport(), str(OUT / f'{name}.png'))
	for _ in range(10):
		app.update()
	end = time.time() + (HOLD if LIVE else 0)
	while time.time() < end and app.is_running():
		run(0.1)
		show(name, sense())
app.close()
