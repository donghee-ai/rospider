#!/usr/bin/env python3
"""MJCF가 실제로 굴러가는지 보는 최소 점검.

바닥 위에 로봇을 떨어뜨리고 2초를 돌린 뒤, 몸통이 유한한 높이에 남아 있는지 본다.
발산하거나 바닥을 뚫으면 여기서 걸린다.

사용법:
    python3 mj_check.py /tmp/rospider.mjcf
"""
import sys

import mujoco

EXPECTED_ACTUATORS = 24  # 다리 18 + 팔 5 + 그리퍼 1
EXPECTED_EQUALITY = 5    # mimic 손가락 5개
SETTLE_SECONDS = 2.0


def check(path):
    model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(model)

    assert model.nu == EXPECTED_ACTUATORS, f'액추에이터 {model.nu}개, {EXPECTED_ACTUATORS}개여야 한다'
    assert model.neq == EXPECTED_EQUALITY, f'equality {model.neq}개, {EXPECTED_EQUALITY}개여야 한다'

    total_mass = float(model.body_mass.sum())
    steps = int(SETTLE_SECONDS / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)

    # freejoint가 루트에 있으므로 qpos[0:3]이 몸통 위치다
    height = float(data.qpos[2])
    assert height == height, '몸통 높이가 NaN이다. 발산했다'          # NaN 검사
    assert -0.5 < height < 5.0, f'몸통 높이 {height:.3f} m. 바닥을 뚫었거나 튕겨 나갔다'

    print(f'body {model.nbody}, joint {model.njnt}, actuator {model.nu}, equality {model.neq}')
    print(f'질량 합계 {total_mass:.3f} kg  (실측 3.2 kg — docs/02-hardware.md)')
    print(f'{SETTLE_SECONDS}초 뒤 몸통 높이 {height:.3f} m, 접촉 {data.ncon}개')
    print('OK')


if __name__ == '__main__':
    check(sys.argv[1] if len(sys.argv) > 1 else '/tmp/rospider.mjcf')
