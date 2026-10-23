#!/usr/bin/env python3
"""시뮬 URDF를 Isaac Sim용 USD로 바꾼다.

입력은 Gazebo와 같은 시뮬 URDF다 (`ros2 run rospider_sim_description make_sim_urdf
... backend:=isaac`): 렌즈 링크, 겹친 발 충돌 제거, 손가락 상자, 실제 서보 한계·질량이
이미 들어 있다 (docs/2-우리가한것/URDF수정기록.md). 여기서는 변환 문제만 푼다.

1. 메시 경로가 ``file://``로 시작한다 — 임포터가 못 읽는다
2. 고정 조인트를 합치면 몸통·센서 링크가 사라진다
   — merge_fixed_joints를 끈다
3. 관절 드라이브 게인이 기본값이면 팔이 흐느적거린다
   — config/isaac.yaml에서 준다

**Isaac Sim 5.x와 6.x를 둘 다 지원한다.** 둘의 임포터 API가 다르다.

    5.x  omni.kit.commands
         URDFCreateImportConfig → URDFParseAndImportFile   (파일 하나)
    6.x  URDFImporter / URDFImporterConfig 클래스
                                         (폴더, 물리 variantSet)

있는 쪽을 골라 쓴다. 지금 기본 환경(22.04)은 6.1이다 (ADR-0008).
6.1 USD는 링크를 Geometry 아래로 중첩하고 고정 링크를 부모에 합친다 —
isaac_bridge.py가 그 구조를 따로 다룬다.

사용법: `tools/isaac_sim.sh usd` (rospider-isaac 컨테이너 안에서 이렇게 돈다)
    /opt/isaac-venv/bin/python make_usd.py \\
        --urdf /home/dev/ws/build/sim51/rospider_sim.urdf \\
        --out  /home/dev/ws/build/sim51/rospider.usd
"""
import argparse
import pathlib
import re
from typing import Final

import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
DEFAULT_CONFIG: Final[pathlib.Path] = HERE.parent / 'config' / 'isaac.yaml'


def prepare_urdf(
	urdf_path: pathlib.Path,
	out_path: pathlib.Path,
) -> pathlib.Path:
	"""``file://`` 접두를 벗긴 URDF를 새로 쓴다.

	Args:
	    urdf_path: 원본 URDF.
	    out_path: 고친 URDF를 쓸 경로.

	Returns:
	    out_path 그대로.
	"""
	text = urdf_path.read_text(encoding='utf-8')
	text = re.sub(r'filename="file://', 'filename="', text)
	out_path.write_text(text, encoding='utf-8')
	return out_path


def main() -> None:
	"""명령줄 인자대로 URDF를 USD로 변환한다."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--urdf', required=True, type=pathlib.Path)
	parser.add_argument('--out', required=True, type=pathlib.Path)
	parser.add_argument('--config', type=pathlib.Path, default=DEFAULT_CONFIG)
	parser.add_argument(
		'--merge-fixed', action='store_true',
		help='고정 조인트를 부모에 합친다 (RL용: 발끝·다리 뿌리 틀을 몸에 — 센서 틀이 필요 없을 때)')
	args = parser.parse_args()

	cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['isaac']

	# SimulationApp을 먼저 띄워야 isaacsim 모듈을 import 할 수 있다.
	# 순서를 바꾸면 안 된다.
	from isaacsim import SimulationApp
	app = SimulationApp({'headless': True})

	from isaacsim.core.utils.extensions import enable_extension
	enable_extension('isaacsim.asset.importer.urdf')

	clean = prepare_urdf(args.urdf, args.out.with_suffix('.clean.urdf'))
	args.out.parent.mkdir(parents=True, exist_ok=True)

	try:
		from isaacsim.asset.importer.urdf import (  # 6.x
			URDFImporter,
			URDFImporterConfig,
		)
	except ImportError:
		URDFImporter = None

	if URDFImporter is not None:
		config = URDFImporterConfig(
			urdf_path=str(clean),
			usd_path=str(args.out),
			# 고정 조인트를 합치면 몸통·센서 링크가 정적 월드로 빨려 들어간다 (브리지용).
			# RL용은 --merge-fixed로 합친다 (질량 없는 고정 링크를 없앤다)
			merge_fixed_joints=args.merge_fixed,
			fix_base=cfg['fix_base'],
			# 충돌 메시가 시각 메시 그대로라 삼각형이 158만 개다.
			# 볼록 껍질로 단순화한다
			collision_type='Convex Hull',
			allow_self_collision=False,
			joint_drive_type='position',
			override_joint_stiffness=cfg['drive']['stiffness'],
			override_joint_damping=cfg['drive']['damping'],
		)
		result = URDFImporter(config).import_urdf()
	else:
		import omni.kit.commands  # 5.x
		_, config = omni.kit.commands.execute('URDFCreateImportConfig')
		config.merge_fixed_joints = args.merge_fixed
		config.fix_base = cfg['fix_base']
		config.convex_decomp = False  # 볼록 껍질 하나 (분해는 느리다)
		config.import_inertia_tensor = True
		config.self_collision = False
		config.distance_scale = 1.0
		config.make_default_prim = True
		config.create_physics_scene = True
		# 정수 1을 넣으면 TypeError다. 열거형을 줘야 한다
		from isaacsim.asset.importer.urdf._urdf import UrdfJointTargetType
		config.default_drive_type = UrdfJointTargetType.JOINT_DRIVE_POSITION
		config.default_drive_strength = cfg['drive']['stiffness']
		config.default_position_drive_damping = cfg['drive']['damping']
		result = omni.kit.commands.execute(
			'URDFParseAndImportFile',
			urdf_path=str(clean),
			import_config=config,
			dest_path=str(args.out)
		)
	print(f'임포트 결과: {result}')
	print(f'USD 저장: {args.out} (존재: {args.out.exists()})')

	app.close()


if __name__ == '__main__':
	main()
