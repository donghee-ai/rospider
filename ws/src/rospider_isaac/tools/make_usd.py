#!/usr/bin/env python3
"""공식 URDF를 Isaac Sim용 USD로 바꾼다.

MuJoCo 때와 같은 문제가 여기서도 나온다.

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

있는 쪽을 골라 쓴다. 지금 기본 환경(22.04)은 5.1이다.

사용법 (rospider-isaac 컨테이너 안):
    /opt/isaac-venv/bin/python make_usd.py \\
        --urdf /home/dev/ws/build/sim/rospider.urdf \\
        --out  /home/dev/ws/build/sim/rospider.usd
"""
import argparse
import pathlib
import re
import sys
from typing import Final

import yaml

# 시뮬 모델 정의(질량·서보 한계)는 rospider_sim_description 하나에서 온다. Isaac 파이썬(3.11)은
# ROS 설치 공간(3.10)을 못 쓰니 소스 폴더에서 읽는다
SRC: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SRC / 'rospider_sim_description'))
from rospider_sim_description import hardware  # noqa: E402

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
	# 실제 서보 한계·질량 (Gazebo와 같은 정의, rospider_sim_description/hardware.py)
	out_path.write_text(hardware.apply_text(text), encoding='utf-8')
	return out_path


def main() -> None:
	"""명령줄 인자대로 URDF를 USD로 변환한다."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('--urdf', required=True, type=pathlib.Path)
	parser.add_argument('--out', required=True, type=pathlib.Path)
	parser.add_argument('--config', type=pathlib.Path, default=DEFAULT_CONFIG)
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
			# 고정 조인트를 합치면 몸통·센서 링크가 정적 월드로 빨려 들어간다
			merge_fixed_joints=False,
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
		config.merge_fixed_joints = False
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
