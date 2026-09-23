#!/usr/bin/env python3
"""MJCF가 실제로 굴러가는지 보는 최소 점검.

서 있는 자세를 명령한 뒤 2초를 돌리고, 로봇이 그 높이를 유지하는지 본다.
발산하거나 주저앉으면 여기서 걸린다.

사용법:
    python3 mj_check.py /tmp/rospider.mjcf
"""
import pathlib
import sys
from typing import Final

import mujoco
import numpy as np
import numpy.typing as npt
import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
# make_mjcf.py의 출력 자리. 임시 작업 파일이다
DEFAULT_MJCF: Final[str] = '/tmp/rospider.mjcf'
DEFAULT_CONFIG: Final[pathlib.Path] = HERE.parent / 'config' / 'mujoco.yaml'

EXPECTED_ACTUATORS: Final[int] = 24   # 다리 18 + 팔 5 + 그리퍼 1
EXPECTED_EQUALITY: Final[int] = 5     # mimic 손가락 5개
SETTLE_SECONDS: Final[float] = 2.0
# m. 이보다 낮으면 주저앉은 것이다
MIN_STANDING_HEIGHT: Final[float] = 0.05
# m/s, rad/s. 이보다 크면 아직 흔들리는 것이다
MAX_RESIDUAL_SPEED: Final[float] = 0.05


def stance_ctrl(
    model: mujoco.MjModel,
    stance: dict[str, float],
) -> npt.NDArray[np.float64]:
    """서 있는 자세를 액추에이터 명령으로 만든다.

    Args:
        model: 액추에이터 이름이 관절 이름과 같은 MuJoCo 모델.
        stance: 'coxa', 'femur', 'tibia' 키의 관절 각도 [rad].

    Returns:
        길이 ``model.nu``의 액추에이터 명령. 다리가 아닌 것은 0이다.
    """
    ctrl = np.zeros(model.nu)
    for i in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
        if name.startswith('coxa'):
            ctrl[i] = stance['coxa']
        elif name.startswith('femur'):
            ctrl[i] = stance['femur']
        elif name.startswith('tibla'):     # 공식 URDF의 철자가 tibla다
            ctrl[i] = stance['tibia']
    return ctrl


def check(path: str | pathlib.Path, config: str | pathlib.Path) -> None:
    """MJCF를 서 있는 자세로 돌려 보고 결과를 출력한다.

    Args:
        path: 점검할 MJCF 파일.
        config: ``mujoco`` 항목이 든 설정 YAML.

    Raises:
        AssertionError: 액추에이터·equality 수가 틀리거나, 발산·주저앉음·
            흔들림이 남은 경우.
    """
    cfg = yaml.safe_load(
        pathlib.Path(config).read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)

    assert model.nu == EXPECTED_ACTUATORS, (
        f'액추에이터 {model.nu}개, {EXPECTED_ACTUATORS}개여야 한다')
    assert model.neq == EXPECTED_EQUALITY, (
        f'equality {model.neq}개, {EXPECTED_EQUALITY}개여야 한다')

    data.ctrl[:] = stance_ctrl(model, cfg['stance'])
    for _ in range(int(SETTLE_SECONDS / model.opt.timestep)):
        mujoco.mj_step(model, data)

    # freejoint가 루트에 있으므로 qpos[0:3]이 몸통 위치
    height = float(data.qpos[2])
    speed = float(np.abs(data.qvel[:6]).max())
    assert np.isfinite(height), '몸통 높이가 유한하지 않다. 발산했다'
    assert height > MIN_STANDING_HEIGHT, (
        f'몸통 높이 {height:.3f} m. 주저앉았다')
    assert speed < MAX_RESIDUAL_SPEED, (
        f'잔여 속도 {speed:.3f}. 아직 흔들린다')

    print(f'body {model.nbody}, joint {model.njnt}, '
          f'actuator {model.nu}, equality {model.neq}')
    print(f'질량 합계 {float(model.body_mass.sum()):.3f} kg  '
          '(실측 3.2 kg — 3-사실과출처/하드웨어.md)')
    print(f'{SETTLE_SECONDS}초 뒤 몸통 높이 {height:.3f} m, '
          f'잔여 속도 {speed:.4f}, 접촉 {data.ncon}개')
    print('OK')


def main() -> None:
    """명령줄 인자(MJCF, 설정 YAML)로 점검을 돌린다."""
    check(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MJCF,
          sys.argv[2] if len(sys.argv) > 2 else DEFAULT_CONFIG)


if __name__ == '__main__':
    main()
