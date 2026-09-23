#!/usr/bin/env python3
"""공식 IK 각도를 우리 URDF 관절 부호에 맞추는 보정.

공식 `kinematics.so`가 주는 각도는 Hiwonder 서보 기준이다. URDF의 관절 축
방향과 부호가 같다는 보장이 없다(서보 설정 config.py에 `direction: -1`이
즐비하다).

그래서 추측하지 않고 **맞춰 본다**. 부호 조합을 하나씩 넣어 MuJoCo로
정기구학을 돌리고, 발끝이 공식 좌표에 가장 가깝게 떨어지는 조합을 고른다.

사용법 (rospider-dev 컨테이너 안):
    python3 calibrate_signs.py /tmp/rospider.mjcf stance.json
"""
import itertools
import json
import pathlib
import sys
from typing import Final

import mujoco
import numpy as np
import numpy.typing as npt

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
# make_mjcf.py의 출력 자리. 임시 작업 파일이다
DEFAULT_MJCF: Final[str] = '/tmp/rospider.mjcf'
DEFAULT_STANCE: Final[pathlib.Path] = (
    HERE.parents[2] / 'build' / 'sim' / 'stance.json')

# 공식 다리 번호 → URDF 이름. 1이 좌상단, 반시계 방향이다 (공식 docstring).
# 서보 설정(config.py)의 묶음 순서와 일치한다:
# 1-3 LF, 4-6 LM, 7-9 LR, 10-12 RR, 13-15 RM, 16-18 RF
LEG_NAMES: Final[list[str]] = ['LF', 'LM', 'LR', 'RR', 'RM', 'RF']
FOOT_BODY: Final[str] = 'end_{leg}'           # 발끝 링크
# URDF 철자가 tibla다
JOINTS: Final[list[str]] = [
    'coxa_{leg}_joint', 'femur_{leg}_joint', 'tibla_{leg}_joint']
# 평균 오차가 이보다 작으면 성공으로 본다 [m]
MAX_MEAN_ERROR: Final[float] = 0.02


def foot_positions(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    angles: list[list[float]],
    signs: tuple[int, ...],
) -> npt.NDArray[np.float64]:
    """관절 각도를 넣고 정기구학으로 발끝 위치(m)를 얻는다. 몸체 기준이다.

    Args:
        model: MuJoCo 모델.
        data: 계산에 쓸 MuJoCo 데이터. qpos·qvel을 덮어쓴다.
        angles: 다리별 (coxa, femur, tibia) 각도 [rad]. LEG_NAMES 순서.
        signs: (coxa, femur, tibia) 부호.

    Returns:
        (다리 수, 3) 모양의 발끝 위치. base_link 원점 기준 [m].
    """
    data.qpos[:] = 0.0
    data.qvel[:] = 0.0
    for leg_index, leg in enumerate(LEG_NAMES):
        for joint_index, template in enumerate(JOINTS):
            name = template.format(leg=leg)
            joint_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, name)
            qpos_address = model.jnt_qposadr[joint_id]
            data.qpos[qpos_address] = (
                signs[joint_index] * angles[leg_index][joint_index])
    mujoco.mj_forward(model, data)

    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    base_pos = data.xpos[base].copy()
    positions = []
    for leg in LEG_NAMES:
        body_id = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, FOOT_BODY.format(leg=leg))
        positions.append(data.xpos[body_id] - base_pos)
    return np.array(positions)


def main(mjcf_path: str | pathlib.Path, stance_path: str | pathlib.Path) -> int:
    """부호 조합 8가지를 모두 시험해 가장 잘 맞는 것을 출력한다.

    Args:
        mjcf_path: MJCF 파일.
        stance_path: 'angles'(다리별 각도)와 'feet_mm'(공식 발끝 좌표 [mm])
            키가 든 JSON 파일.

    Returns:
        종료 코드. 가장 좋은 조합의 평균 오차가 MAX_MEAN_ERROR 미만이면 0,
        아니면 1.
    """
    stance = json.loads(pathlib.Path(stance_path).read_text(encoding='utf-8'))
    angles = stance['angles']
    target = np.array(stance['feet_mm']) / 1000.0      # mm → m

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)

    print('부호 조합별 발끝 오차 (공식 좌표 대비, m)')
    results = []
    for signs in itertools.product([1, -1], repeat=3):
        got = foot_positions(model, data, angles, signs)
        # 몸체 원점 기준 상대 위치끼리 비교한다. z는 발끝이 아래이므로 부호가
        # 같아야 한다
        error = float(np.linalg.norm(got - target, axis=1).mean())
        results.append((error, signs))
        print(f'  coxa {signs[0]:+d}  femur {signs[1]:+d}  '
              f'tibia {signs[2]:+d}   평균 오차 {error:.4f}')

    results.sort()
    best_error, best = results[0]
    print()
    print(f'가장 잘 맞는 조합: coxa {best[0]:+d}, femur {best[1]:+d}, '
          f'tibia {best[2]:+d}  (평균 오차 {best_error:.4f} m)')

    got = foot_positions(model, data, angles, best)

    # 남은 오차가 좌표계 원점 차이인지 본다. 공식은 "몸체 중심" 기준이고
    # URDF의 base_link 원점이 거기와 같다는 보장이 없다.
    offset = (got - target).mean(axis=0)
    residual = float(np.linalg.norm((got - offset) - target, axis=1).mean())
    print(f'원점 차이로 설명되는 부분: {np.round(offset, 4)} m')
    print(f'그걸 빼고 남는 오차: {residual:.4f} m')
    print()

    print('다리별 확인 (요청 → 실제, m):')
    for leg, want, have in zip(LEG_NAMES, target, got):
        print(f'  {leg}: {np.round(want, 3)} → {np.round(have, 3)}   '
              f'오차 {np.linalg.norm(have - want):.4f}')
    return 0 if best_error < MAX_MEAN_ERROR else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MJCF,
                  sys.argv[2] if len(sys.argv) > 2 else DEFAULT_STANCE))
