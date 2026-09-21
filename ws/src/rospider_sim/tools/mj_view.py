#!/usr/bin/env python3
"""MuJoCo 뷰어로 서 있는 로봇을 본다.

물리가 도는지 눈으로 확인하는 용도다. 창을 닫거나 Ctrl+C로 끝낸다.

사용법:
    MUJOCO_GL=glx python3 mj_view.py /tmp/rospider.mjcf
"""
import pathlib
import sys
import time

import mujoco
import mujoco.viewer
import yaml

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from mj_check import stance_ctrl  # noqa: E402

# 보기 좋은 기본 시점. 마우스로 돌릴 수 있다
CAM = dict(azimuth=135.0, elevation=-20.0, distance=0.9, lookat=(0.0, 0.0, 0.06))


def main(mjcf, config, seconds):
    cfg = yaml.safe_load(pathlib.Path(config).read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(str(mjcf))
    data = mujoco.MjData(model)
    data.ctrl[:] = stance_ctrl(model, cfg['stance'])

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.azimuth = CAM['azimuth']
        viewer.cam.elevation = CAM['elevation']
        viewer.cam.distance = CAM['distance']
        viewer.cam.lookat[:] = CAM['lookat']
        started = time.time()
        while viewer.is_running() and time.time() - started < seconds:
            step_started = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()
            # 실시간에 맞춰 늦춘다
            time.sleep(max(0.0, model.opt.timestep - (time.time() - step_started)))


if __name__ == '__main__':
    here = pathlib.Path(__file__).resolve().parent
    main(sys.argv[1] if len(sys.argv) > 1 else '/tmp/rospider.mjcf',
         here.parent / 'config' / 'mujoco.yaml',
         float(sys.argv[2]) if len(sys.argv) > 2 else 600.0)
