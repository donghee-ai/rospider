#!/usr/bin/env python3
"""MuJoCo 뷰어로 서 있는 로봇을 본다.

물리가 도는지 눈으로 확인하는 용도다. 창을 닫거나 Ctrl+C로 끝낸다.

사용법:
    MUJOCO_GL=glx python3 mj_view.py /tmp/rospider.mjcf
"""
import pathlib
import sys
import time
from typing import Final

import mujoco
import mujoco.viewer
import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mj_check import DEFAULT_MJCF, stance_ctrl  # noqa: E402

DEFAULT_CONFIG: Final[pathlib.Path] = HERE.parent / 'config' / 'mujoco.yaml'
DEFAULT_SECONDS: Final[float] = 600.0
# 보기 좋은 기본 시점. 마우스로 돌릴 수 있다
CAMERA: Final[dict[str, float | tuple[float, float, float]]] = {
    'azimuth': 135.0,
    'elevation': -20.0,
    'distance': 0.9,
    'lookat': (0.0, 0.0, 0.06),
}


def main(
    mjcf: str | pathlib.Path,
    config: str | pathlib.Path,
    seconds: float,
) -> None:
    """뷰어를 띄우고 서 있는 자세로 실시간 시뮬을 돌린다.

    Args:
        mjcf: 볼 MJCF 파일.
        config: ``mujoco`` 항목이 든 설정 YAML.
        seconds: 이만큼 돌고 끝낸다 [s]. 창을 닫아도 끝난다.
    """
    cfg = yaml.safe_load(
        pathlib.Path(config).read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    data = mujoco.MjData(model)
    data.ctrl[:] = stance_ctrl(model, cfg['stance'])

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.azimuth = CAMERA['azimuth']
        viewer.cam.elevation = CAMERA['elevation']
        viewer.cam.distance = CAMERA['distance']
        viewer.cam.lookat[:] = CAMERA['lookat']
        started = time.time()
        while viewer.is_running() and time.time() - started < seconds:
            step_started = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()
            # 실시간에 맞춰 늦춘다
            time.sleep(max(
                0.0, model.opt.timestep - (time.time() - step_started)))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else DEFAULT_MJCF,
         DEFAULT_CONFIG,
         float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_SECONDS)
