#!/usr/bin/env python3
"""MJCF가 실제로 굴러가는지 보는 최소 점검.

서 있는 자세를 명령한 뒤 2초를 돌리고, 로봇이 그 높이를 유지하는지 본다.
발산하거나 주저앉으면 여기서 걸린다.

사용법:
    python3 mj_check.py /tmp/rospider.mjcf
"""
import pathlib
import sys

import mujoco
import numpy as np
import yaml

EXPECTED_ACTUATORS = 24   # 다리 18 + 팔 5 + 그리퍼 1
EXPECTED_EQUALITY = 5     # mimic 손가락 5개
SETTLE_SECONDS = 2.0
MIN_STANDING_HEIGHT = 0.05   # m. 이보다 낮으면 주저앉은 것이다
MAX_RESIDUAL_SPEED = 0.05    # m/s, rad/s. 이보다 크면 아직 흔들리는 것이다


def stance_ctrl(model, stance):
    """서 있는 자세를 액추에이터 명령으로 만든다."""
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


def check(path, config):
    cfg = yaml.safe_load(pathlib.Path(config).read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)

    assert model.nu == EXPECTED_ACTUATORS, f'액추에이터 {model.nu}개, {EXPECTED_ACTUATORS}개여야 한다'
    assert model.neq == EXPECTED_EQUALITY, f'equality {model.neq}개, {EXPECTED_EQUALITY}개여야 한다'

    data.ctrl[:] = stance_ctrl(model, cfg['stance'])
    for _ in range(int(SETTLE_SECONDS / model.opt.timestep)):
        mujoco.mj_step(model, data)

    height = float(data.qpos[2])          # freejoint가 루트에 있으므로 qpos[0:3]이 몸통 위치
    speed = float(np.abs(data.qvel[:6]).max())
    assert np.isfinite(height), '몸통 높이가 유한하지 않다. 발산했다'
    assert height > MIN_STANDING_HEIGHT, f'몸통 높이 {height:.3f} m. 주저앉았다'
    assert speed < MAX_RESIDUAL_SPEED, f'잔여 속도 {speed:.3f}. 아직 흔들린다'

    print(f'body {model.nbody}, joint {model.njnt}, actuator {model.nu}, equality {model.neq}')
    print(f'질량 합계 {float(model.body_mass.sum()):.3f} kg  (실측 3.2 kg — docs/02-hardware.md)')
    print(f'{SETTLE_SECONDS}초 뒤 몸통 높이 {height:.3f} m, 잔여 속도 {speed:.4f}, 접촉 {data.ncon}개')
    print('OK')


if __name__ == '__main__':
    here = pathlib.Path(__file__).resolve().parent
    check(sys.argv[1] if len(sys.argv) > 1 else '/tmp/rospider.mjcf',
          sys.argv[2] if len(sys.argv) > 2 else here.parent / 'config' / 'mujoco.yaml')
