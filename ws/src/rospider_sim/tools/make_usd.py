#!/usr/bin/env python3
"""공식 URDF를 Isaac Sim용 USD로 바꾼다.

MuJoCo 때와 같은 문제가 여기서도 나온다.

1. 메시 경로가 ``file://``로 시작한다 — 임포터가 못 읽는다
2. 고정 조인트를 합치면 몸통·센서 링크가 사라진다 — merge_fixed_joints를 끈다
3. 관절 드라이브 게인이 기본값이면 팔이 흐느적거린다 — config/isaac.yaml에서 준다

API는 Isaac Sim 6.1 기준이다. 5.x까지 쓰던 ``URDFParseAndImportFile`` 명령은 없어졌고
``URDFImporter`` / ``URDFImporterConfig`` 클래스로 바뀌었다.

사용법 (rospider-isaac 컨테이너 안):
    /opt/isaac-venv/bin/python make_usd.py \\
        --urdf /home/dev/ws/build/sim/rospider.urdf \\
        --out  /home/dev/ws/build/sim/rospider.usd
"""
import argparse
import pathlib
import re

import yaml


def prepare_urdf(urdf_path, out_path):
    """``file://`` 접두를 벗긴 URDF를 새로 쓴다."""
    text = urdf_path.read_text(encoding='utf-8')
    out_path.write_text(re.sub(r'filename="file://', 'filename="', text), encoding='utf-8')
    return out_path


def main():
    here = pathlib.Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=pathlib.Path)
    parser.add_argument('--out', required=True, type=pathlib.Path)
    parser.add_argument('--config', type=pathlib.Path, default=here.parent / 'config' / 'isaac.yaml')
    args = parser.parse_args()

    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['isaac']

    # SimulationApp을 먼저 띄워야 isaacsim 모듈을 import 할 수 있다. 순서를 바꾸면 안 된다.
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})

    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.urdf')

    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

    clean = prepare_urdf(args.urdf, args.out.with_suffix('.clean.urdf'))
    args.out.parent.mkdir(parents=True, exist_ok=True)

    config = URDFImporterConfig(
        urdf_path=str(clean),
        usd_path=str(args.out),
        # 고정 조인트를 합치면 몸통·센서 링크가 정적 월드로 빨려 들어간다
        merge_fixed_joints=False,
        fix_base=cfg['fix_base'],
        # 충돌 메시가 시각 메시 그대로라 삼각형이 158만 개다. 볼록 껍질로 단순화한다
        collision_type='Convex Hull',
        allow_self_collision=False,
        joint_drive_type='position',
        override_joint_stiffness=cfg['drive']['stiffness'],
        override_joint_damping=cfg['drive']['damping'],
    )

    importer = URDFImporter(config)
    result = importer.import_urdf()
    print(f'임포트 결과: {result}')
    print(f'USD 저장: {args.out} (존재: {args.out.exists()})')

    app.close()


if __name__ == '__main__':
    main()
