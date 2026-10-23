#!/usr/bin/env python3
"""Isaac Sim 백엔드 — Gazebo와 같은 계약(토픽·서비스)을 Isaac에서 낸다.

ROS 쪽 제어기는 Gazebo와 같다. `topic_based_ros2_control`이 이 브리지와 관절
상태·명령을 주고받고, 그 위에 leg/arm/gripper JointTrajectoryController와
joint_state_broadcaster가 뜬다
(`ros2 launch rospider_isaac isaac_control.launch.py`).

    /isaac_joint_commands (JointState) ─→ 이 브리지 ─→ articulation 목표
    이 브리지 ─→ /isaac_joint_states, /clock, /imu_corrected, /scan_raw,
                 /depth_cam/rgb/image_raw·camera_info,
                 /depth_cam/depth/image_raw,
                 /sim/pose_info (모델 자세 묶음, TFMessage)
    /sim/isaac/set_pose (TFMessage), /sim/isaac/grasp (String) ─→ 이 브리지
                 ─→ /sim/isaac/done (String, 처리한 요청 글)

Isaac의 Python 3.12는 우리 메시지(`rospider_interfaces`, 3.10용)를 못 쓴다. 그래서
여기는 표준 메시지만 쓰고, `rospider_isaac isaac_services_node`가 계약 이름
(`/sim/ground_truth`·`/sim/model_poses`·`/sim/set_model_pose`·
`/sim/grasp_assist`)으로 바꾼다.

사용법 (호스트에서): `tools/isaac_sim.sh start`가 이 스크립트를 Isaac Sim 6.1 이미지
(`rospider-isaac:humble`)에서 띄운다. 직접 띄우는 명령은 그 스크립트의 `start` 절.

Isaac 없이 월드 읽기·이름 대응·자세 계산만 확인하려면:
    python3 isaac_bridge.py --selftest
"""
import argparse
import array
import math
import pathlib
import sys
import time
import xml.etree.ElementTree as ET
from typing import Final, NamedTuple

import numpy as np
import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
SRC: Final[pathlib.Path] = HERE.parents[1]
WS_DIR: Final[pathlib.Path] = HERE.parents[2]
DEFAULT_USD: Final[pathlib.Path] = WS_DIR / 'build' / 'sim51' / 'rospider.usd'
STANCE_FILE: Final[pathlib.Path] = (
	SRC / 'rospider_sim_description' / 'config' / 'stance.yaml'
)

TOPIC_CLOCK: Final[str] = '/clock'
TOPIC_JOINT_STATES: Final[str] = '/isaac_joint_states'
TOPIC_JOINT_COMMANDS: Final[str] = '/isaac_joint_commands'
TOPIC_IMU: Final[str] = '/imu_corrected'
TOPIC_SCAN: Final[str] = '/scan_raw'
TOPIC_RGB: Final[str] = '/depth_cam/rgb/image_raw'
TOPIC_CAMERA_INFO: Final[str] = '/depth_cam/rgb/camera_info'
TOPIC_DEPTH: Final[str] = '/depth_cam/depth/image_raw'
TOPIC_POSE_INFO: Final[str] = '/sim/pose_info'
TOPIC_SET_POSE: Final[str] = '/sim/isaac/set_pose'
TOPIC_GRASP: Final[str] = '/sim/isaac/grasp'
TOPIC_DONE: Final[str] = '/sim/isaac/done'

ROBOT_MODEL: Final[str] = 'rospider'
ROBOT_FRAME: Final[str] = 'base_footprint'
GRASP_LINK: Final[str] = 'link5'  # Gazebo DetachableJoint 부모와 같다
SPAWN_HEIGHT: Final[float] = 0.20  # m, gazebo.launch.py z 기본값
NEGLIGIBLE_MASS: Final[float] = 1e-4  # kg, 질량 없는 링크에
# 실제 제품 사양 (docs/3-사실과출처/하드웨어.md) — Gazebo 래퍼 xacro와 같은 값
LIDAR_BEAMS: Final[int] = 500  # STL-19P D500: 5000 점/s, 10 Hz
LIDAR_RANGE: Final[tuple[float, float]] = (0.05, 12.0)  # m
CAMERA_SIZE: Final[tuple[int, int]] = (640, 400)  # Aurora930 Pro
CAMERA_HFOV: Final[float] = 1.288  # rad (73.8°)
CAMERA_HZ: Final[float] = 12.0
CAMERA_CLIP: Final[tuple[float, float]] = (0.05, 10.0)  # m, 컬러
DEPTH_RANGE: Final[tuple[float, float]] = (0.15, 3.0)  # m, 작동 범위
LENS_OFFSET: Final[float] = 0.007  # m, depth_cam_link → 렌즈 (래퍼 xacro)
# 주기 [s]
PERIOD_CLOCK: Final[float] = 0.005
PERIOD_JOINTS: Final[float] = 0.01
PERIOD_IMU: Final[float] = 0.02
PERIOD_SCAN: Final[float] = 0.1
PERIOD_POSES: Final[float] = 0.05


class Box(NamedTuple):
	"""SDF 모델 안의 상자 하나 (모델 틀 기준)."""

	pose: tuple[float, ...]  # x y z roll pitch yaw
	size: tuple[float, float, float]
	rgba: tuple[float, ...]
	is_collision: bool


class SdfModel(NamedTuple):
	"""Isaac에 옮길 SDF 모델 하나."""

	name: str
	pose: tuple[float, ...]  # 월드 틀 x y z roll pitch yaw
	is_static: bool
	mass: float
	friction: float
	boxes: tuple[Box, ...]


def _numbers(text: str | None, default: str) -> tuple[float, ...]:
	return tuple(float(v) for v in (text or default).split())


def compose(
	outer: tuple[float, ...], inner: tuple[float, ...]
) -> tuple[float, ...]:
	"""SDF 자세 둘을 잇는다 (요만 돈 경우만 정확 — 우리 월드는 요뿐이다)."""
	x, y, z, roll, pitch, yaw = outer
	c, s = math.cos(yaw), math.sin(yaw)
	return (
		x + c * inner[0] - s * inner[1], y + s * inner[0] + c * inner[1],
		z + inner[2], roll + inner[3], pitch + inner[4], yaw + inner[5]
	)


def read_sdf_models(sdf_path: pathlib.Path) -> list[SdfModel]:
	"""Gazebo 월드(SDF)에서 상자로 된 모델을 읽는다 (바닥 제외).

	링크마다 충돌 상자가 있으면 그것을, 없으면 보이는 상자를 쓴다 (탑 자리 네모처럼
	보이기만 하는 모델).
	"""
	models = []
	for model in ET.parse(sdf_path).getroot().iter('model'):
		name = model.get('name')
		if name == 'ground_plane':
			continue
		boxes = []
		for link in model.iter('link'):
			link_pose = _numbers(link.findtext('pose'), '0 0 0 0 0 0')
			collisions = [
				c for c in link.iter('collision')
				if c.find('geometry/box/size') is not None
			]
			visuals = [
				v for v in link.iter('visual')
				if v.find('geometry/box/size') is not None
			]
			diffuse = next(
				(
					v.findtext('material/diffuse') for v in visuals
					if v.findtext('material/diffuse')
				), '0.6 0.6 0.6 1'
			)
			for element in collisions or visuals:
				boxes.append(Box(
					compose(link_pose, _numbers(
						element.findtext('pose'), '0 0 0 0 0 0'
					)),
					_numbers(element.findtext('geometry/box/size'), '0 0 0'),
					_numbers(
						element.findtext('material/diffuse') or diffuse, ''
					),
					element.tag == 'collision'
				))
		if not boxes:
			continue
		friction = model.findtext('.//surface/friction/ode/mu')
		models.append(SdfModel(
			name,
			_numbers(model.findtext('pose'), '0 0 0 0 0 0'),
			(model.findtext('static') or 'false').strip() == 'true',
			float(model.findtext('.//inertial/mass') or 0.016),
			float(friction or 1.0),
			tuple(boxes)
		))
	return models


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
	"""(roll, pitch, yaw) → 쿼터니언 (w, x, y, z), Isaac 순서."""
	cr, sr = math.cos(roll / 2), math.sin(roll / 2)
	cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
	cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
	return np.array([
		cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
		cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy
	])


def pose_matrix(position: np.ndarray, quat: np.ndarray) -> np.ndarray:
	"""위치 + 쿼터니언 (w, x, y, z) → 4×4 변환."""
	w, x, y, z = quat / np.linalg.norm(quat)
	matrix = np.eye(4)
	matrix[:3, :3] = [
		[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
		[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
		[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
	]
	matrix[:3, 3] = position
	return matrix


def matrix_pose(matrix: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
	"""4×4 변환 → (위치, 쿼터니언 (w, x, y, z))."""
	r = matrix[:3, :3]
	w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
	x = math.copysign(
		math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2,
		r[2, 1] - r[1, 2]
	)
	y = math.copysign(
		math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2,
		r[0, 2] - r[2, 0]
	)
	z = math.copysign(
		math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2,
		r[1, 0] - r[0, 1]
	)
	return matrix[:3, 3].copy(), np.array([w, x, y, z])


def root_for_footprint(
	goal: np.ndarray, footprint: np.ndarray, root: np.ndarray
) -> np.ndarray:
	"""base_footprint를 goal에 두려면 articulation 루트를 어디에 둘지.

	루트는 base_link처럼 base_footprint 아래에 있다 (임포터가 고른다).
	"""
	return goal @ np.linalg.inv(footprint) @ root


def build_targets(
	dof_names: list[str], stance: dict[str, float]
) -> list[float]:
	"""서 있는 자세를 dof 순서대로 만든다 (공식 URDF 철자는 `tibla`)."""
	target = [0.0] * len(dof_names)
	prefixes = (('coxa', 'coxa'), ('femur', 'femur'), ('tibla', 'tibia'))
	for i, name in enumerate(dof_names):
		for prefix, key in prefixes:
			if name.startswith(prefix):
				target[i] = stance[key]
	return target


def index_map(
	dof_names: list[str], joint_names: list[str]
) -> list[int | None]:
	"""명령 메시지의 관절 순서 → Isaac dof 순서. 못 찾은 이름은 None."""
	lookup = {name: i for i, name in enumerate(dof_names)}
	return [lookup.get(name) for name in joint_names]


def camera_intrinsics() -> tuple[float, float, float, float]:
	"""(fx, fy, cx, cy) — 정사각 화소, 중심은 Gazebo와 같이 가로·세로 절반."""
	width, height = CAMERA_SIZE
	fx = width / 2 / math.tan(CAMERA_HFOV / 2)
	return fx, fx, width / 2, height / 2


def depth_to_ros(depth: np.ndarray) -> np.ndarray:
	"""작동 범위 밖을 REP 117대로: 가까우면 −inf, 멀거나 없으면 +inf."""
	depth = np.nan_to_num(depth.astype(np.float32), nan=np.inf)
	near, far = DEPTH_RANGE
	depth = np.where(depth < near, -np.inf, depth)
	return np.where(depth > far, np.inf, depth).astype(np.float32)


def selftest() -> int:
	"""Isaac 없이 월드 읽기·이름 대응·자세 계산을 본다."""
	dof = ['coxa_LF_joint', 'femur_LF_joint', 'tibla_LF_joint', 'joint1']
	stance = {'coxa': 0.0, 'femur': -0.9, 'tibia': 0.7}
	assert build_targets(dof, stance) == [0.0, -0.9, 0.7, 0.0]
	assert index_map(dof, ['tibla_LF_joint', 'coxa_LF_joint', '없음']) == [
		2, 0, None
	]
	room = SRC / 'rospider_gazebo' / 'worlds' / 'rospider_room.sdf'
	models = {model.name: model for model in read_sdf_models(room)}
	assert not models['jenga_0'].is_static and models['jenga_0'].mass == 0.013
	assert models['jenga_0'].friction == 1.2
	square = models['stack_square']
	assert square.is_static and len(square.boxes) == 4
	assert not any(box.is_collision for box in square.boxes)
	for quat in (rpy_to_quat(0.1, -0.2, 2.5), rpy_to_quat(0, 0, -3.0)):
		position = np.array([0.3, -0.1, 0.05])
		back = matrix_pose(pose_matrix(position, quat))
		assert np.allclose(back[0], position)
		assert np.allclose(abs(back[1] @ quat), 1.0)
	# 루트가 발자국 위 5 cm면, 발자국을 (1, 2, 0)에 두면 루트는 (1, 2, 0.05)
	footprint = pose_matrix(np.zeros(3), rpy_to_quat(0, 0, 0))
	root = pose_matrix(np.array([0, 0, 0.05]), rpy_to_quat(0, 0, 0))
	goal = pose_matrix(np.array([1.0, 2.0, 0.0]), rpy_to_quat(0, 0, 1.0))
	moved = root_for_footprint(goal, footprint, root)
	assert np.allclose(moved[:3, 3], [1.0, 2.0, 0.05])
	fx, _, cx, cy = camera_intrinsics()
	assert abs(fx - 426.6) < 0.5 and (cx, cy) == (320, 200)
	depth = depth_to_ros(np.array([0.1, 1.0, 5.0, np.nan]))
	assert depth[0] == -np.inf and depth[1] == 1.0 and np.isinf(depth[2:]).all()
	print('selftest OK')
	return 0


def main(argv: list[str] | None = None) -> int:
	"""Isaac Sim을 띄우고 백엔드 계약을 낸다. 종료 코드를 돌려준다."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'usd', nargs='?', type=pathlib.Path, default=DEFAULT_USD
	)
	parser.add_argument(
		'--config', type=pathlib.Path, default=HERE.parent / 'config'
	)
	parser.add_argument('--headless', action='store_true')
	parser.add_argument(
		'--seconds', type=float, default=0.0, help='0이면 Ctrl+C까지 계속'
	)
	parser.add_argument('--selftest', action='store_true')
	parser.add_argument(
		'--official', action='store_true',
		help='공식 뼈대 스택용: 라이다·IMU를 /sim/scan·/sim/imu로 낸다 (가상 보드·LD19 대역이 받는 이름)'
	)
	parser.add_argument(
		'--no-sensors', action='store_true', help='IMU·라이다·카메라를 달지 않는다'
	)
	parser.add_argument(
		'--world',
		type=pathlib.Path,
		help='Gazebo 월드(SDF)의 상자 모델들을 함께 넣는다. 두 백엔드가 같은 방을 쓴다'
	)
	parser.add_argument(
		'--spawn', type=float, nargs=3, default=(0.0, 0.0, 0.0),
		metavar=('X', 'Y', 'YAW'), help='스폰 자리 (Gazebo x·y·yaw 인자와 같다)'
	)
	args = parser.parse_args(argv)

	if args.selftest:
		return selftest()

	cfg = yaml.safe_load(
		(args.config / 'isaac.yaml').read_text(encoding='utf-8')
	)['isaac']
	stance = yaml.safe_load(STANCE_FILE.read_text(encoding='utf-8'))['stance']

	# SimulationApp을 먼저 띄워야 isaacsim 모듈을 import 할 수 있다.
	# 순서를 바꾸면 안 된다.
	# Isaac Sim 6.x는 아래 센서 확장을 extsDeprecated로 옮겨 기본으로 켜지 않는다.
	# 실행 중에 enable_extension으로 켜면 늦다 — 먼저 뜬 *.nodes 확장이 같은 이름을
	# 빈 네임스페이스 패키지로 잡아 두어 import가 'unknown location'으로 실패한다.
	# 그래서 앱을 띄울 때 --enable로 켠다 (5.x는 기본으로 켜져 있어 그대로 둬도 된다)
	sensor_exts = [
		'isaacsim.sensors.physics', 'isaacsim.sensors.physx',
		'isaacsim.sensors.camera',
	]
	from isaacsim import SimulationApp
	app = SimulationApp({
		'headless': args.headless,
		'extra_args': [arg for ext in sensor_exts for arg in ('--enable', ext)],
	})

	import omni.usd
	from isaacsim.core.api import World
	from isaacsim.core.api.materials import PhysicsMaterial
	from isaacsim.core.api.objects import (
		DynamicCuboid, FixedCuboid, GroundPlane, VisualCuboid
	)
	from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
	from isaacsim.core.utils.types import ArticulationAction
	from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

	from isaac_check import find_articulation_root, find_stage

	stage_file = find_stage(args.usd)
	print(f'스테이지: {stage_file}', flush=True)
	omni.usd.get_context().open_stage(str(stage_file))
	stage = omni.usd.get_context().get_stage()

	# 물리는 variantSet으로 분리돼 있을 수 있다. 고르지 않으면 껍데기만
	# 열린다. 설정값이 있으면 그걸, 없으면 physx 계열을 고른다
	variant_set = (
		stage.GetDefaultPrim().GetVariantSets().GetVariantSet('Physics')
	)
	if variant_set.IsValid():
		variant_names = variant_set.GetVariantNames()
		wanted = cfg['physics_variant']
		picked = wanted if wanted in variant_names else next(
			(name for name in variant_names if 'physx' in name.lower()), None
		)
		if picked:
			variant_set.SetVariantSelection(picked)
		print(f'Physics 변형 {variant_names} 중 {picked!r}', flush=True)
	stage.Load(Sdf.Path('/'))
	for _ in range(20):
		app.update()

	world = World(physics_dt=cfg['physics']['dt'], stage_units_in_meters=1.0)
	# 바닥 마찰을 기본값(0.5)으로 두면 발이 미끄러져 실제보다 빨리 나간다.
	# Gazebo 기본값과 맞추려고 1.0을 준다. config/isaac.yaml에서 조절한다.
	friction = float(cfg.get('ground_friction', 1.0))
	GroundPlane(
		prim_path='/World/ground',
		name='ground',
		color=np.array(cfg.get('ground_color', [0.5, 0.5, 0.5]), dtype=float),
		physics_material=PhysicsMaterial(
			prim_path='/World/ground_material',
			static_friction=friction,
			dynamic_friction=friction,
			restitution=0.0
		)
	)

	# 조명 — 열어 둔 로봇 스테이지에는 빛이 없어 카메라 영상이 새까맣다.
	# Gazebo 월드의 해(위에서 비스듬히)와 하늘빛을 흉내 낸다. 세기는 isaac.yaml
	light = cfg.get('lighting', {})
	UsdLux.DomeLight.Define(stage, '/World/sky').CreateIntensityAttr(
		float(light.get('dome', 800.0))
	)
	sun = UsdLux.DistantLight.Define(stage, '/World/sun')
	sun.CreateIntensityAttr(float(light.get('sun', 2500.0)))
	UsdGeom.XformCommonAPI(sun.GetPrim()).SetRotate(Gf.Vec3f(30.0, 20.0, 0.0))

	# 월드 모델: 이름 → (Isaac 물체, prim 경로). 동적 상자는 그 자체가 모델이고,
	# 정적 모델은 Xform 아래 상자들이다 (네모를 통째로 옮길 수 있게)
	objects: dict[str, tuple[object, str]] = {}
	materials: dict[float, object] = {}
	for model in read_sdf_models(args.world) if args.world else []:
		path = f'/World/room/{model.name}'
		position = np.array(model.pose[:3])
		orientation = rpy_to_quat(*model.pose[3:])
		if not model.is_static and len(model.boxes) == 1:
			box = model.boxes[0]
			if model.friction not in materials:
				materials[model.friction] = PhysicsMaterial(
					prim_path=f'/World/materials/mu_{len(materials)}',
					static_friction=model.friction,
					dynamic_friction=model.friction, restitution=0.0
				)
			cuboid = world.scene.add(DynamicCuboid(
				prim_path=path, name=model.name, position=position,
				orientation=orientation, scale=np.array(box.size),
				color=np.array(box.rgba[:3]), mass=model.mass,
				physics_material=materials[model.friction]
			))
			objects[model.name] = (cuboid, path)
			continue
		UsdGeom.Xform.Define(stage, path)
		holder = SingleXFormPrim(
			path, name=model.name, position=position, orientation=orientation
		)
		for index, box in enumerate(model.boxes):
			box_class = FixedCuboid if box.is_collision else VisualCuboid
			world.scene.add(box_class(
				prim_path=f'{path}/box_{index}',
				name=f'{model.name}_box_{index}',
				translation=np.array(box.pose[:3]),
				orientation=rpy_to_quat(*box.pose[3:]),
				scale=np.array(box.size), color=np.array(box.rgba[:3])
			))
		objects[model.name] = (holder, path)
	print(f'월드 모델 {len(objects)}개', flush=True)

	robot = SingleArticulation(
		prim_path=find_articulation_root(stage), name=ROBOT_MODEL
	)
	# reset 전에 등록해야 물리 백엔드가 붙는다
	world.scene.add(robot)

	def find_prim(name: str) -> str | None:
		"""이름이 같은 첫 prim의 경로."""
		for prim in stage.Traverse():
			if prim.GetName() == name:
				return prim.GetPath().pathString
		return None

	# 충돌은 정강이(발끝 포함)와 손가락만 남긴다. 시뮬 URDF는 겹친 발 충돌을
	# 지우고 발끝을 tibla_* 메시에 맡겼다 (end_*에는 충돌이 없다 — 남기면
	# 바닥을 뚫고 떨어진다, URDF수정기록). Isaac은 메시를 볼록 껍질로 바꿔서
	# 전 링크를 두면 걸을 때 앞다리 관절이 명령에서 1 rad 넘게 밀리고 직진
	# 명령에 몸이 돌았다 (15초에 125°). 라이다 하우징 껍질도 여기서 꺼진다
	# (광선 원점이 그 안에 있어 전 빔이 0.05 m로 막혔다).
	# 인스턴스 안쪽은 못 고치므로 경로를 먼저 모으고 인스턴스를 푼 뒤 끈다
	keep = (
		'tibla_', 'l_link', 'r_link', 'l_in_link', 'l_out_link', 'r_in_link',
		'r_out_link'
	)
	robot_root = stage.GetDefaultPrim()

	def owner_link(prim: Usd.Prim) -> str:
		"""충돌 prim을 가진 링크(가장 가까운 강체 조상)의 이름.

		5.1 임포터는 링크를 `/rospider/<링크>/...`로 평평하게 두지만 6.1은
		`/rospider/Geometry/base_footprint/base_link/...`로 중첩한다. 경로의
		몇 번째 칸으로 고르면 6.1에서 전부 'Geometry'가 돼 정강이까지 꺼지고
		로봇이 바닥을 뚫고 떨어진다.
		"""
		while prim and not prim.HasAPI(UsdPhysics.RigidBodyAPI):
			prim = prim.GetParent()
		return prim.GetName() if prim else ''

	collision_prims = [
		prim
		for prim in Usd.PrimRange(robot_root, Usd.TraverseInstanceProxies())
		if prim.HasAPI(UsdPhysics.CollisionAPI) and
		not owner_link(prim).startswith(keep)
	]
	disabled_paths = [prim.GetPath() for prim in collision_prims]
	owners = set()
	for prim in collision_prims:
		while prim.IsInstanceProxy():
			prim = prim.GetParent()
		if prim.IsInstance():
			owners.add(prim.GetPath())
	for path in owners:
		stage.GetPrimAtPath(path).SetInstanceable(False)
	for path in disabled_paths:
		UsdPhysics.CollisionAPI(stage.GetPrimAtPath(path)
								).CreateCollisionEnabledAttr(False)
	print(f'충돌 {len(disabled_paths)}개 끔, 정강이·손가락만 남김', flush=True)

	# 센서 — Gazebo 래퍼 xacro와 같은 사양 (실제 제품 우선)
	sensors: dict[str, object] = {}
	if not args.no_sensors:
		imu_prim = find_prim('imu_link')
		lidar_prim = find_prim('lidar_frame')
		lens_prim = find_prim('depth_cam_lens')
		camera_parent = lens_prim or find_prim('depth_cam_link')
		if imu_prim:
			from isaacsim.sensors.physics import IMUSensor
			sensors['imu'] = IMUSensor(
				prim_path=f'{imu_prim}/imu', name='imu', frequency=50
			)
		if lidar_prim:
			from isaacsim.sensors.physx import RotatingLidarPhysX
			# 회전 없이 한 번에 360°를 쏜다 (rotation_frequency=0)
			lidar = RotatingLidarPhysX(
				prim_path=f'{lidar_prim}/lidar',
				name='lidar',
				rotation_frequency=0,
				fov=(360.0, 1.0),
				resolution=(360.0 / LIDAR_BEAMS, 1.0),
				valid_range=LIDAR_RANGE
			)
			lidar.add_linear_depth_data_to_frame()
			# 방위각도 받는다. PhysX 라이다의 0°·회전 방향이 LaserScan
			# 규칙(정면 0°, 반시계)과 다르다 — 가정해서 -π부터 채웠더니
			# 추정이 90° 돌아갔다
			lidar.add_azimuth_data_to_frame()
			sensors['lidar'] = lidar
		if camera_parent:
			from isaacsim.sensors.camera import Camera
			sensors['camera'] = Camera(
				prim_path=f'{camera_parent}/rgbd', name='depth_cam',
				resolution=CAMERA_SIZE
			)
		print(
			f'센서: IMU {"O" if imu_prim else "X"}, '
			f'라이다 {"O" if lidar_prim else "X"}, '
			f'카메라 {camera_parent or "X"}',
			flush=True
		)

	# 질량 없는 링크(base_footprint·lidar_frame·depth_cam_frame·depth_cam_lens·
	# end_effector_link)는 USD에 질량 0으로 들어온다. PhysX는 0을 "충돌로
	# 계산"으로 읽고, 충돌이 없으면 1 kg을 준다 — 팔 끝에 3 kg이 붙어
	# 서보(1.18 N·m)가 못 버티고 joint3이 한계(2.09)까지 접혔다. 임포터가
	# 다른 빈 링크(end_*)에 주는 값으로 채운다
	massless = 0
	for prim in stage.Traverse():
		if prim.HasAPI(UsdPhysics.RigidBodyAPI):
			mass = UsdPhysics.MassAPI.Apply(prim).GetMassAttr()
			if not mass.Get():
				mass.Set(NEGLIGIBLE_MASS)
				massless += 1
	print(f'질량 없는 링크 {massless}개에 {NEGLIGIBLE_MASS} kg', flush=True)

	# 5.1 임포터는 우리 게인을 무시하고 강성 625·감쇠 0의 acceleration
	# 드라이브를 박는다. isaac.yaml 값으로 덮어쓴다. 다리 maxForce는
	# URDF(1 N·m) 대신 실기체 서보 사양을 쓴다
	drives = 0
	for prim in stage.Traverse():
		if (
			prim.IsA(UsdPhysics.RevoluteJoint) and
			prim.HasAPI(UsdPhysics.DriveAPI, 'angular')
		):
			drive = UsdPhysics.DriveAPI.Get(prim, 'angular')
			drive.GetTypeAttr().Set(cfg['drive'].get('type', 'force'))
			# USD 각 드라이브 게인은 °당 값이다. rad 기준 설정값에 π/180
			gains = cfg['drive']
			if prim.GetName().startswith('joint'):
				gains = {**gains, **cfg['drive'].get('arm', {})}
			drive.GetStiffnessAttr().Set(
				float(gains['stiffness']) * math.pi / 180
			)
			drive.GetDampingAttr().Set(float(gains['damping']) * math.pi / 180)
			if prim.GetName().startswith(('coxa_', 'femur_', 'tibla_')):
				drive.GetMaxForceAttr().Set(
					float(cfg['drive']['leg_max_force'])
				)
			drives += 1
	print(f'드라이브 {drives}개: {cfg["drive"]}', flush=True)

	# 그리퍼 mimic 관절 5개가 깨진 채로 들어온다 (기준 관절이 비고 한계가
	# ±무한). Gazebo(gz_ros2_control도 mimic을 안 한다)와 똑같이 mimic을
	# 떼고 손가락 6개를 각자 위치 제어한다 — 제어기가 부호를 붙여 6개를
	# 다 보낸다. 한계는 URDF에서 여섯이 같으므로 r_joint 값을 복사한다
	reference_joint = next(
		(prim for prim in stage.Traverse() if prim.GetName() == 'r_joint'), None
	)
	mimics = 0
	for prim in stage.Traverse():
		if reference_joint and prim.GetRelationship(
			'physxMimicJoint:rotX:referenceJoint'
		):
			prim.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, 'rotX')
			for name in ('physics:lowerLimit', 'physics:upperLimit'):
				prim.GetAttribute(name).Set(
					reference_joint.GetAttribute(name).Get()
				)
			drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
			drive.GetTypeAttr().Set('force')
			reference_drive = UsdPhysics.DriveAPI.Get(
				reference_joint, 'angular'
			)
			for getter_name in (
				'GetStiffnessAttr', 'GetDampingAttr', 'GetMaxForceAttr'
			):
				getattr(drive, getter_name)().Set(
					getattr(reference_drive, getter_name)().Get()
				)
			mimics += 1
	print(f'mimic 관절 {mimics}개를 떼고 각자 위치 제어', flush=True)

	# reset이 물리를 몇 번 굴린다. USD 기본 자리(발자국 z = 0)면 그때 정강이
	# 볼록 껍질이 바닥에 박혀 위로 3 m/s로 튕겨 뒤집힌다. Gazebo처럼 0.20 m
	# 위에서 시작한다 (reset 전이라 USD 자세로 옮긴다)
	SingleXFormPrim(robot_root.GetPath().pathString).set_world_pose(
		position=np.array([args.spawn[0], args.spawn[1], SPAWN_HEIGHT]),
		orientation=rpy_to_quat(0.0, 0.0, args.spawn[2])
	)
	# base_footprint가 강체가 아니면(6.1 임포터: 최상위 껍데기 Xform) 물리가
	# 움직이지 않아 자세가 스폰 자리에 머문다. 그때는 실제로 움직이는
	# articulation 루트(base_link) 자세에 둘 사이 고정 변환을 곱해 구한다.
	# 고정 변환은 물리를 굴리기 전 USD에서 잰다 (5.1은 둘 다 강체라 그대로 읽는다)
	footprint_path = find_prim(ROBOT_FRAME) or robot.prim_path
	footprint_is_body = stage.GetPrimAtPath(footprint_path).HasAPI(
		UsdPhysics.RigidBodyAPI
	)
	xform_cache = UsdGeom.XformCache()

	def usd_world(path: str) -> np.ndarray:
		"""USD world 변환 (열벡터 4×4). USD 행렬은 행벡터 규약이라 전치한다."""
		return np.array(xform_cache.GetLocalToWorldTransform(
			stage.GetPrimAtPath(path)
		)).T

	root_to_footprint = (
		np.linalg.inv(usd_world(robot.prim_path)) @ usd_world(footprint_path)
	)
	world.reset()
	for sensor in sensors.values():
		sensor.initialize()
	fx, fy, cx, cy = camera_intrinsics()
	if 'camera' in sensors:
		camera = sensors['camera']
		# 'world' 축: 렌즈 틀의 +x를 보고 +z가 위 — 블록 찾기가 쓰는 틀
		# (block_finder: 광선 = [1, −(u−cx)/fx, −(v−cy)/fy])
		offset = [0.0, 0.0, 0.0] if lens_prim else [LENS_OFFSET, 0.0, 0.0]
		camera.set_local_pose(
			translation=np.array(offset),
			orientation=np.array([1.0, 0.0, 0.0, 0.0]), camera_axes='world'
		)
		focal = 1.0  # 비율만 뜻이 있다: 가로 조리개 = 2·f·tan(hfov/2)
		camera.set_focal_length(focal)
		camera.set_horizontal_aperture(2 * focal * math.tan(CAMERA_HFOV / 2))
		camera.set_vertical_aperture(
			2 * focal * math.tan(CAMERA_HFOV / 2) * CAMERA_SIZE[1] /
			CAMERA_SIZE[0]
		)
		camera.set_clipping_range(*CAMERA_CLIP)
		camera.add_distance_to_image_plane_to_frame()
		print(f'카메라 내부 행렬 (Isaac):\n{camera.get_intrinsics_matrix()}\n'
				f'계약 fx {fx:.1f}', flush=True)

	dof_names = list(robot.dof_names)
	target = np.array(build_targets(dof_names, stance))
	robot.set_joint_positions(target)
	controller = robot.get_articulation_controller()
	print(f'관절 {len(dof_names)}개. 서 있는 자세로 시작', flush=True)
	footprint_prim = SingleXFormPrim(find_prim(ROBOT_FRAME) or robot.prim_path)

	def footprint_pose() -> tuple[np.ndarray, np.ndarray]:
		"""base_footprint의 월드 자세 (위치, 쿼터니언 (w, x, y, z))."""
		if footprint_is_body:
			return footprint_prim.get_world_pose()
		return matrix_pose(
			pose_matrix(*robot.get_world_pose()) @ root_to_footprint
		)
	grasp_link = find_prim(GRASP_LINK)

	def place_robot(position: np.ndarray, orientation: np.ndarray) -> None:
		"""base_footprint를 월드 자세에 두고 속도를 0으로 (Gazebo set_pose와 같다)."""
		root, root_quat = robot.get_world_pose()
		foot, foot_quat = footprint_pose()
		moved = root_for_footprint(
			pose_matrix(position, orientation),
			pose_matrix(foot, foot_quat), pose_matrix(root, root_quat)
		)
		robot.set_world_pose(*matrix_pose(moved))
		robot.set_linear_velocity(np.zeros(3))
		robot.set_angular_velocity(np.zeros(3))
		robot.set_joint_velocities(np.zeros(len(dof_names)))


	look_at = None
	if not args.headless:
		from isaacsim.core.utils.viewports import set_camera_view

		def look_at(position: object) -> None:
			"""카메라를 로봇 뒤 비스듬히 둔다 (안 따라가면 화면 밖으로 나간다)."""
			set_camera_view(
				eye=[position[0] + 0.7, position[1] + 0.7, position[2] + 0.33],
				target=[position[0], position[1], position[2]]
			)

		look_at(robot.get_world_pose()[0])

	# ROS 2: Isaac 6.x의 venv는 Python 3.12이고 시스템 ROS(Humble)는 3.10이라
	# 시스템 rclpy를 못 쓴다. Isaac이 가져온 **3.12용 Humble rclpy**를 쓴다
	# — 브리지 확장을 켜면 경로가 잡힌다 (LD_LIBRARY_PATH는 isaac_sim.sh)
	from isaacsim.core.utils.extensions import enable_extension
	enable_extension('isaacsim.ros2.bridge')
	app.update()
	import rclpy
	from builtin_interfaces.msg import Time as TimeMsg
	from geometry_msgs.msg import TransformStamped
	from rclpy.node import Node
	from rosgraph_msgs.msg import Clock
	from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
	from std_msgs.msg import String
	from tf2_msgs.msg import TFMessage

	rclpy.init()
	node = Node('rospider_isaac_bridge')
	state = {'commands': 0, 'warned': set()}

	def world_matrix(prim_path: str) -> np.ndarray:
		"""prim의 월드 변환 (4×4, 열 벡터 규약)."""
		matrix = omni.usd.get_world_transform_matrix(
			stage.GetPrimAtPath(prim_path)
		)
		return np.array(matrix).T

	def joint_command_callback(msg: JointState) -> None:
		"""ros2_control이 낸 관절 위치 명령을 목표로 둔다."""
		for name, index, value in zip(
			msg.name, index_map(dof_names, list(msg.name)), msg.position
		):
			if index is not None and math.isfinite(value):
				target[index] = value  # NaN은 버린다 (제어기 시작 전 빈 명령)
			elif index is None and name not in state['warned']:
				state['warned'].add(name)
				node.get_logger().warn(f'Isaac에 없는 관절 {name} — 무시한다')
		state['commands'] += 1

	done_pub = node.create_publisher(String, TOPIC_DONE, 10)

	def set_pose_callback(msg: TFMessage) -> None:
		"""모델을 순간이동한다 (로봇은 base_footprint 기준)."""
		for transform in msg.transforms:
			t, r = transform.transform.translation, transform.transform.rotation
			position = np.array([t.x, t.y, t.z])
			orientation = np.array([r.w, r.x, r.y, r.z])
			name = transform.child_frame_id
			if name == ROBOT_MODEL:
				place_robot(position, orientation)
			elif name in objects:
				handle = objects[name][0]
				handle.set_world_pose(position, orientation)
				if hasattr(handle, 'set_linear_velocity'):
					handle.set_linear_velocity(np.zeros(3))
					handle.set_angular_velocity(np.zeros(3))
			else:
				node.get_logger().warn(f'없는 모델 {name} — 순간이동 안 함')
				continue
			done_pub.publish(String(data=f'set_pose {name}'))

	def grasp_callback(msg: String) -> None:
		"""손목 link5와 블록 사이 고정 관절을 만들거나 지운다."""
		action, _, name = msg.data.partition(' ')
		joint_path = f'/World/grasp/{name}'
		if action == 'detach':
			if stage.GetPrimAtPath(joint_path):
				stage.RemovePrim(joint_path)
		elif action == 'attach' and name in objects and grasp_link:
			if not stage.GetPrimAtPath(joint_path):
				block_path = objects[name][1]
				relative = (
					np.linalg.inv(world_matrix(grasp_link)) @
					world_matrix(block_path)
				)
				position, quat = matrix_pose(relative)
				joint = UsdPhysics.FixedJoint.Define(stage, joint_path)
				joint.CreateBody0Rel().SetTargets([grasp_link])
				joint.CreateBody1Rel().SetTargets([block_path])
				joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, position)))
				joint.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float, quat)))
				joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
				joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
				joint.CreateExcludeFromArticulationAttr().Set(True)
		else:
			node.get_logger().warn(f'파지 보조 요청을 못 했다: {msg.data}')
			return
		done_pub.publish(String(data=msg.data))

	node.create_subscription(
		JointState, TOPIC_JOINT_COMMANDS, joint_command_callback, 10
	)
	node.create_subscription(TFMessage, TOPIC_SET_POSE, set_pose_callback, 10)
	node.create_subscription(String, TOPIC_GRASP, grasp_callback, 10)
	clock_pub = node.create_publisher(Clock, TOPIC_CLOCK, 10)
	joint_pub = node.create_publisher(JointState, TOPIC_JOINT_STATES, 10)
	imu_pub = node.create_publisher(
		Imu, '/sim/imu' if args.official else TOPIC_IMU, 10
	)
	scan_pub = node.create_publisher(
		LaserScan, '/sim/scan' if args.official else TOPIC_SCAN, 10
	)
	rgb_pub = node.create_publisher(Image, TOPIC_RGB, 10)
	info_pub = node.create_publisher(CameraInfo, TOPIC_CAMERA_INFO, 10)
	depth_pub = node.create_publisher(Image, TOPIC_DEPTH, 10)
	poses_pub = node.create_publisher(TFMessage, TOPIC_POSE_INFO, 10)
	last = {
		key: -1.0
		for key in ('clock', 'joint', 'imu', 'scan', 'camera', 'poses')
	}

	def due(key: str, period: float, sim_time: float) -> bool:
		"""주기가 됐으면 시각을 적고 True."""
		if sim_time - last[key] < period:
			return False
		last[key] = sim_time
		return True

	def transform_of(name: str, position: object, quat: object) -> object:
		"""모델 이름 + 월드 자세 → TransformStamped."""
		transform = TransformStamped()
		transform.header.frame_id = 'world'
		transform.child_frame_id = name
		translation = transform.transform.translation
		translation.x, translation.y, translation.z = map(float, position)
		rotation = transform.transform.rotation
		rotation.w, rotation.x, rotation.y, rotation.z = map(float, quat)
		return transform

	def publish_camera(stamp: object) -> None:
		"""컬러·깊이·내부 행렬을 같은 시각으로 낸다 (Gazebo rgbd와 같은 이름)."""
		camera = sensors['camera']
		rgba = camera.get_rgba()
		frame = camera.get_current_frame()
		depth = frame.get('distance_to_image_plane')
		if rgba is None or len(rgba) == 0 or depth is None or len(depth) == 0:
			return
		width, height = CAMERA_SIZE
		rgb = Image()
		rgb.header.stamp, rgb.header.frame_id = stamp, 'depth_cam_lens'
		rgb.width, rgb.height, rgb.encoding = width, height, 'rgb8'
		rgb.step = width * 3
		# array('B')로 넘긴다. bytes·list를 주면 rclpy가 원소 25만 개를
		# 하나씩 검사해 영상 한 장에 0.35 s가 들었다 (실시간 계수 1.0 → 0.17)
		rgb.data = array.array('B', np.ascontiguousarray(
			np.asarray(rgba)[:, :, :3], dtype=np.uint8
		).tobytes())
		rgb_pub.publish(rgb)
		image = Image()
		image.header = rgb.header
		image.width, image.height, image.encoding = width, height, '32FC1'
		image.step = width * 4
		image.data = array.array(
			'B', depth_to_ros(np.asarray(depth)).tobytes()
		)
		depth_pub.publish(image)
		info = CameraInfo()
		info.header = rgb.header
		info.width, info.height = width, height
		info.distortion_model = 'plumb_bob'
		info.d = [0.0] * 5
		info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
		info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
		info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
		info_pub.publish(info)

	def publish_scan(stamp: object) -> None:
		"""라이다 한 바퀴 → LaserScan (정면 0°, 반시계, 안 맞은 빔은 inf)."""
		frame = sensors['lidar'].get_current_frame()
		depth = frame.get('linear_depth')
		if depth is None or len(depth) == 0:
			return
		depth = np.asarray(depth, dtype=float)
		# (수평, 수직 2)로 온다 — 수직 시야 1°라 줄이 둘이다. 한 줄만 쓴다
		ranges = depth[:, 0] if depth.ndim == 2 else depth.reshape(-1)
		azimuth = np.asarray(frame.get('azimuth', []), dtype=float).reshape(-1)
		if len(azimuth) == len(ranges) and len(ranges) > 1:
			if np.nanmax(np.abs(azimuth)) > 2 * math.pi + 0.1:
				azimuth = np.radians(azimuth)  # 도 단위로 올 때
			azimuth = (azimuth + math.pi) % (2 * math.pi) - math.pi
			ranges = ranges[np.argsort(azimuth)]
		low, high = LIDAR_RANGE
		msg = LaserScan()
		msg.header.stamp, msg.header.frame_id = stamp, 'lidar_frame'
		msg.angle_min = -math.pi
		msg.angle_increment = 2 * math.pi / len(ranges)
		msg.angle_max = msg.angle_min + msg.angle_increment * (len(ranges) - 1)
		msg.scan_time = PERIOD_SCAN
		msg.range_min, msg.range_max = low, high
		# 최대 거리로 채운 빔은 실기체 드라이버처럼 무한대로 (스캔매칭이
		# 12 m에 벽이 있다고 본다)
		msg.ranges = [
			float(r) if low <= r < high - 0.01 else float('inf') for r in ranges
		]
		scan_pub.publish(msg)

	def publish(sim_time: float, is_camera_frame: bool) -> None:
		"""시뮬 시각으로 계약 토픽을 주기마다 낸다 (상태 추정이 use_sim_time)."""
		stamp = TimeMsg(sec=int(sim_time), nanosec=int((sim_time % 1.0) * 1e9))
		if due('clock', PERIOD_CLOCK, sim_time):
			clock_pub.publish(Clock(clock=stamp))
		if due('joint', PERIOD_JOINTS, sim_time):
			joint_state = JointState()
			joint_state.header.stamp = stamp
			joint_state.name = list(dof_names)
			joint_state.position = [
				float(v) for v in robot.get_joint_positions()
			]
			joint_state.velocity = [
				float(v) for v in robot.get_joint_velocities()
			]
			joint_state.effort = [0.0] * len(dof_names)  # 쓰는 곳 없음
			joint_pub.publish(joint_state)
		if 'imu' in sensors and due('imu', PERIOD_IMU, sim_time):
			imu_frame = sensors['imu'].get_current_frame()
			msg = Imu()
			msg.header.stamp, msg.header.frame_id = stamp, 'imu_link'
			q = imu_frame['orientation']  # Isaac은 (w, x, y, z)
			o = msg.orientation
			o.w, o.x, o.y, o.z = map(float, q)
			a = msg.angular_velocity
			a.x, a.y, a.z = map(float, imu_frame['ang_vel'])
			v = msg.linear_acceleration
			v.x, v.y, v.z = map(float, imu_frame['lin_acc'])
			imu_pub.publish(msg)
		if 'lidar' in sensors and due('scan', PERIOD_SCAN, sim_time):
			publish_scan(stamp)
		if is_camera_frame:
			publish_camera(stamp)
		if due('poses', PERIOD_POSES, sim_time):
			transforms = [transform_of(
				ROBOT_MODEL, *footprint_pose()
			)]
			for name, (handle, _) in objects.items():
				transforms.append(transform_of(name, *handle.get_world_pose()))
			for t in transforms:  # 시뮬 시각을 싣는다 — 참값 stamp의 근거 (10-18)
				t.header.stamp = stamp
			poses_pub.publish(TFMessage(transforms=transforms))

	print(f'{TOPIC_JOINT_COMMANDS} 대기 중. isaac_control.launch.py를 띄울 것',
			flush=True)

	start, _ = robot.get_world_pose()
	dt = cfg['physics']['dt']
	steps = int(args.seconds / dt) if args.seconds else None
	render_every = max(1, int(cfg['physics'].get('render_every', 4)))
	step = 0
	wall = time.time()
	wall_sim = world.current_time
	try:
		while app.is_running() and (steps is None or step < steps):
			rclpy.spin_once(node, timeout_sec=0.0)
			controller.apply_action(ArticulationAction(joint_positions=target))
			# 카메라는 그린 스텝의 영상만 읽힌다. 화면 없는 판에서도 12 Hz로
			# 그린다. 물리 매 스텝마다 그리면 실시간의 3분의 1로 느려진다
			is_camera_frame = 'camera' in sensors and due(
				'camera', 1.0 / CAMERA_HZ, world.current_time
			)
			is_gui_frame = (not args.headless) and step % render_every == 0
			world.step(render=is_camera_frame or is_gui_frame)
			# 스텝 수 × dt로 세면 안 된다. 그리는 스텝은 물리를 여러 번
			# 진행해서 시계가 실제보다 느리게 간다
			publish(world.current_time, is_camera_frame)
			step += 1
			if step % 400 == 0:  # 2초마다 한 줄
				position, quat = robot.get_world_pose()  # quat = (w, x, y, z)
				w, qx, qy, qz = map(float, quat)
				yaw = math.degrees(math.atan2(
					2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)
				))
				if look_at:
					look_at(position)
				moved = float(np.linalg.norm(position[:2] - start[:2]))
				now = time.time()
				# 스텝 수 × dt가 아니라 시뮬 시계로 잰다 (그리는 스텝은 더 간다)
				rtf = (world.current_time - wall_sim) / (now - wall)
				print(
					f'{world.current_time:6.1f}s  높이 {position[2]:.3f} m  '
					f'이동 {moved:.3f} m (x {position[0]:+.3f}, '
					f'y {position[1]:+.3f}, yaw {yaw:+.0f}°)  '
					f'명령 {state["commands"]}건  '
					f'실시간계수 {rtf:.2f}',
					flush=True
				)
				wall, wall_sim = now, world.current_time
	except KeyboardInterrupt:
		pass
	finally:
		print(f'끝. 받은 명령 {state["commands"]}건', flush=True)
		node.destroy_node()
		rclpy.shutdown()
		app.close()
	return 0


if __name__ == '__main__':
	sys.exit(main())
