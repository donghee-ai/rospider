#!/usr/bin/env python3
"""Isaac Sim에서 USD가 실제로 굴러가는지 보는 최소 점검.

서 있는 자세를 명령하고 잠깐 굴린 뒤, 몸통이 유한한 높이에 남아 있는지 본다.
MuJoCo 쪽 mj_check.py와 같은 역할이고, 자세 값도 같은 파일
(config/mujoco.yaml)에서 읽는다.

순서가 중요하다. **관절 뷰를 월드에 먼저 등록하고 그다음 reset** 해야
물리 백엔드가 붙는다. 거꾸로 하면
`'NoneType' object has no attribute 'is_homogeneous'`로 죽는다.

사용법 (rospider-isaac 컨테이너 안):
    /opt/isaac-venv/bin/python isaac_check.py \\
        /home/dev/ws/build/sim/rospider.usd
"""
import pathlib
import sys
from typing import Final

import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
WS_DIR: Final[pathlib.Path] = HERE.parents[2]
DEFAULT_USD: Final[pathlib.Path] = WS_DIR / 'build' / 'sim' / 'rospider.usd'
# 다리 18 + 팔 5 + 그리퍼 6(따라가는 5 포함)
EXPECTED_DOF: Final[int] = 29
MIN_STANDING_HEIGHT: Final[float] = 0.03  # m


def find_stage(usd_path: pathlib.Path) -> pathlib.Path:
    """6.1 임포터는 USD를 폴더로 낸다. 그 안에서 진짜 스테이지 파일을 고른다.

    Args:
        usd_path: USD 파일 또는 임포터가 낸 폴더.

    Returns:
        열 스테이지 파일 경로.

    Raises:
        SystemExit: 폴더 안에 .usda가 없을 때.
    """
    if usd_path.is_file():
        return usd_path
    candidates = sorted(usd_path.rglob('*.usda'))
    if not candidates:
        raise SystemExit(f'{usd_path} 안에 .usda가 없다')
    return next(
        (path for path in candidates if 'payloads' not in str(path)),
        candidates[0])


def find_articulation_root(stage: object) -> str:
    """PhysicsArticulationRootAPI가 붙은 prim을 찾는다.

    임포터가 루트를 `/rospider`가 아니라
    `/rospider/Geometry/base_footprint/base_link`처럼 깊은 곳에 붙인다.
    경로를 손으로 적으면 버전이 바뀔 때마다 깨진다.

    Args:
        stage: 열린 pxr.Usd.Stage.

    Returns:
        articulation 루트 prim 경로.

    Raises:
        SystemExit: ArticulationRootAPI가 붙은 prim이 없을 때.
    """
    from pxr import UsdPhysics
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return prim.GetPath().pathString
    raise SystemExit(
        'ArticulationRootAPI가 붙은 prim이 없다. 변환이 잘못된 것이다')


def main(
    usd_path: pathlib.Path,
    config_dir: pathlib.Path,
    prim_path: str | None = None,
    is_gui: bool = False,
    hold: float = 120.0,
) -> int:
    """USD를 열어 서 있는 자세로 굴려 보고 관절 수와 몸통 높이를 본다.

    Args:
        usd_path: USD 파일 또는 폴더.
        config_dir: isaac.yaml·mujoco.yaml이 있는 폴더.
        prim_path: articulation 루트. None이면 스테이지에서 찾는다.
        is_gui: 화면을 띄울지.
        hold: GUI일 때 화면을 유지할 시간 [s].

    Returns:
        기준을 통과하면 0, 아니면 1.
    """
    cfg = yaml.safe_load(
        (config_dir / 'isaac.yaml').read_text(encoding='utf-8'))['isaac']
    stance = yaml.safe_load(
        (config_dir / 'mujoco.yaml').read_text(encoding='utf-8')
    )['mujoco']['stance']

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not is_gui})

    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import GroundPlane
    from isaacsim.core.prims import SingleArticulation

    stage_file = find_stage(usd_path)
    print(f'스테이지: {stage_file}')
    omni.usd.get_context().open_stage(str(stage_file))

    # open_stage는 비동기다. 몇 번 돌려 주지 않으면 payload가 안 붙어서
    # 물리 API가 달린 prim이 하나도 안 보인다. 변환이 잘못된 것으로
    # 오해하기 쉽다.
    stage = omni.usd.get_context().get_stage()
    from pxr import Sdf

    # 6.1 변환기는 물리를 variantSet으로 분리한다. 기본값이 "없음"이라
    # 고르지 않으면 조인트도 물리 API도 없는 껍데기만 열린다.
    default_prim = stage.GetDefaultPrim()
    variant_set = default_prim.GetVariantSets().GetVariantSet('Physics')
    if variant_set.IsValid():
        print(f'Physics 변형 {variant_set.GetVariantNames()} 중 '
              f"'{cfg['physics_variant']}' 선택")
        variant_set.SetVariantSelection(cfg['physics_variant'])

    stage.Load(Sdf.Path('/'))
    for _ in range(20):
        app.update()

    prim_path = prim_path or find_articulation_root(stage)
    print(f'articulation 루트: {prim_path}')

    world = World(physics_dt=cfg['physics']['dt'], stage_units_in_meters=1.0)
    GroundPlane(prim_path='/World/ground', name='ground')

    robot = SingleArticulation(prim_path=prim_path, name='rospider')
    world.scene.add(robot)  # reset 전에 등록해야 한다
    world.reset()

    names = list(robot.dof_names)
    print(f'관절 {len(names)}개')

    target = np.zeros(len(names))
    for i, name in enumerate(names):
        if name.startswith('coxa'):
            target[i] = stance['coxa']
        elif name.startswith('femur'):
            target[i] = stance['femur']
        elif name.startswith('tibla'):  # 공식 URDF 철자가 tibla다
            target[i] = stance['tibia']
    robot.set_joint_positions(target)
    # SingleArticulation에는 set_joint_position_targets가 없다.
    # 컨트롤러로 보낸다
    from isaacsim.core.utils.types import ArticulationAction
    robot.get_articulation_controller().apply_action(
        ArticulationAction(joint_positions=target))

    steps = int(cfg['physics']['settle_seconds'] / cfg['physics']['dt'])
    for _ in range(steps):
        world.step(render=is_gui)

    position, _ = robot.get_world_pose()
    height = float(position[2])
    print(f"{cfg['physics']['settle_seconds']}초 뒤 몸통 높이 {height:.3f} m")

    is_ok = len(names) == EXPECTED_DOF and height > MIN_STANDING_HEIGHT
    print('OK' if is_ok else (
        f'기준 미달 (관절 {len(names)}/{EXPECTED_DOF}, '
        f'높이 {height:.3f} m)'))

    if is_gui:
        # 기본 카메라가 멀어서 로봇(가로 약 0.3 m)이 점으로 보인다.
        # 가까이 잡아 준다
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=[0.7, 0.7, 0.45], target=[0.0, 0.0, 0.12])

    if is_gui:  # 화면을 볼 시간을 준다
        import time
        print(f'GUI 유지 {hold:.0f}초')
        end = time.time() + hold
        while time.time() < end:
            world.step(render=True)
    app.close()
    return 0 if is_ok else 1


if __name__ == '__main__':
    positional = [arg for arg in sys.argv[1:] if not arg.startswith('--')]
    hold_seconds = float(next(
        (arg.split('=')[1] for arg in sys.argv if arg.startswith('--hold=')),
        120))
    sys.exit(main(
        pathlib.Path(positional[0]) if positional else DEFAULT_USD,
        HERE.parent / 'config',
        is_gui='--gui' in sys.argv,
        hold=hold_seconds))
