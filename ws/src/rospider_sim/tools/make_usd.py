#!/usr/bin/env python3
"""공식 URDF를 Isaac Sim용 USD로 바꾼다.

MuJoCo 때와 같은 문제가 여기서도 나온다.

1. 메시 경로가 ``file://``로 시작한다 — 임포터가 못 읽는다
2. 고정 조인트를 합쳐 버리면 몸통이 사라진다 — merge_fixed_joints를 끈다
3. 관절 드라이브 게인이 기본값이면 팔이 흐느적거린다 — config/isaac.yaml에서 준다

Isaac Sim은 Python 3.12를 요구한다(6.x 기준). 우리 컨테이너가 24.04/3.12라 그대로 쓴다.

사용법 (rospider-isaac 컨테이너 안):
    /opt/isaac-venv/bin/python make_usd.py --urdf /home/dev/ws/build/sim/rospider.urdf \
        --out /home/dev/ws/build/sim/rospider.usd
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

    # SimulationApp을 먼저 띄워야 omni 모듈을 import 할 수 있다. 순서를 바꾸면 안 된다.
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})

    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.asset.importer.urdf')

    import omni.kit.commands
    import omni.usd

    available = [c for c in omni.kit.commands.get_commands() if 'URDF' in c.upper()]
    print('URDF 관련 명령:', available)

    clean = prepare_urdf(args.urdf, args.out.with_suffix('.clean.urdf'))

    _, import_config = omni.kit.commands.execute('URDFCreateImportConfig')
    # 고정 조인트를 합치면 몸통·센서 링크가 사라져 붙잡을 것이 없어진다
    import_config.merge_fixed_joints = False
    import_config.fix_base = cfg['fix_base']
    import_config.make_default_prim = True
    import_config.import_inertia_tensor = True
    import_config.self_collision = False
    import_config.distance_scale = 1.0
    import_config.default_drive_type = 1          # 1 = position
    import_config.default_drive_strength = cfg['drive']['stiffness']
    import_config.default_position_drive_damping = cfg['drive']['damping']

    status, prim_path = omni.kit.commands.execute(
        'URDFParseAndImportFile',
        urdf_path=str(clean),
        import_config=import_config,
        get_articulation_root=True,
    )
    print(f'임포트 결과 status={status}, prim={prim_path}')

    omni.usd.get_context().save_as_stage(str(args.out))
    print(f'USD 저장: {args.out}')

    app.close()


if __name__ == '__main__':
    main()
