#!/usr/bin/env python3
"""Isaac Sim에서 USD가 실제로 굴러가는지 보는 최소 점검.

서 있는 자세를 명령하고 잠깐 굴린 뒤, 몸통이 유한한 높이에 남아 있는지 본다.
MuJoCo 쪽 mj_check.py와 같은 역할이다.

사용법 (rospider-isaac 컨테이너 안):
    /opt/isaac-venv/bin/python isaac_check.py /home/dev/ws/build/sim/rospider.usd
"""
import pathlib
import sys

import yaml

EXPECTED_DOF = 29          # 다리 18 + 팔 5 + 그리퍼 6(따라가는 5 포함)
MIN_STANDING_HEIGHT = 0.03  # m


def main(usd_path, config_dir):
    cfg = yaml.safe_load((config_dir / 'isaac.yaml').read_text(encoding='utf-8'))['isaac']
    stance = yaml.safe_load((config_dir / 'mujoco.yaml').read_text(encoding='utf-8'))['mujoco']['stance']

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})

    import numpy as np
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import GroundPlane
    from isaacsim.core.prims import Articulation
    import omni.usd

    omni.usd.get_context().open_stage(str(usd_path))
    world = World(physics_dt=cfg['physics']['dt'], stage_units_in_meters=1.0)
    GroundPlane(prim_path='/World/ground', name='ground')
    world.reset()

    robot = Articulation('/rospider')
    robot.initialize()
    names = list(robot.dof_names)
    print(f'관절 {len(names)}개')

    target = np.zeros(len(names))
    for i, name in enumerate(names):
        if name.startswith('coxa'):
            target[i] = stance['coxa']
        elif name.startswith('femur'):
            target[i] = stance['femur']
        elif name.startswith('tibla'):     # 공식 URDF 철자가 tibla다
            target[i] = stance['tibia']
    robot.set_joint_position_targets(target[None, :])

    steps = int(cfg['physics']['settle_seconds'] / cfg['physics']['dt'])
    for _ in range(steps):
        world.step(render=False)

    position, _ = robot.get_world_poses()
    height = float(position[0][2])
    print(f"{cfg['physics']['settle_seconds']}초 뒤 몸통 높이 {height:.3f} m")

    ok = len(names) == EXPECTED_DOF and height > MIN_STANDING_HEIGHT
    print('OK' if ok else f'기준 미달 (관절 {len(names)}/{EXPECTED_DOF}, 높이 {height:.3f})')
    app.close()
    return 0 if ok else 1


if __name__ == '__main__':
    here = pathlib.Path(__file__).resolve().parent
    sys.exit(main(pathlib.Path(sys.argv[1]) if len(sys.argv) > 1
                  else pathlib.Path('/home/dev/ws/build/sim/rospider.usd'),
                  here.parent / 'config'))
