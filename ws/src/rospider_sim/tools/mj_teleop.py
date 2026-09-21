#!/usr/bin/env python3
"""MuJoCo에 올린 로봇을 ROS 관절 명령으로 움직인다.

Isaac 쪽 `isaac_teleop.py`와 역할이 같다. MuJoCo도 ROS를 모르기 때문에
`/leg_controller/joint_trajectory`를 받아 액추에이터 명령으로 넣어 주는 다리가 필요하다.
보행 궤적과 역기구학은 Gazebo·Isaac 때 쓰던 것을 그대로 쓴다.

    키보드(teleop_wasd) ─/cmd_vel→ gait_node ─TCP→ ik_server(ARM64, 공식 IK)
                                        └─/leg_controller/joint_trajectory→ 이 스크립트 → MuJoCo

MuJoCo는 액추에이터 이름을 관절 이름 그대로 쓴다 (make_mjcf.py). 그래서 이름으로 바로 찾는다.

사용법 (rospider-dev 컨테이너 안):
    MUJOCO_GL=glx python3 mj_teleop.py /tmp/rospider.mjcf
    python3 mj_teleop.py /tmp/rospider.mjcf --headless --seconds=20
"""
import argparse
import pathlib
import sys
import time

import mujoco
import numpy as np
import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mj_check import stance_ctrl  # noqa: E402

CAM = dict(azimuth=135.0, elevation=-20.0, distance=0.9)


def actuator_index(model, joint_names):
    """궤적 메시지의 관절 순서 → 액추에이터 번호. 없는 이름은 None."""
    out = []
    for name in joint_names:
        index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        out.append(index if index >= 0 else None)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mjcf', nargs='?', default='/tmp/rospider.mjcf')
    parser.add_argument('--config', type=pathlib.Path, default=HERE.parent / 'config' / 'mujoco.yaml')
    parser.add_argument('--topic', default='/leg_controller/joint_trajectory')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.0, help='0이면 창을 닫을 때까지')
    args = parser.parse_args(argv)

    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(args.mjcf)
    data = mujoco.MjData(model)
    data.ctrl[:] = stance_ctrl(model, cfg['stance'])

    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory

    state = {'indices': None, 'positions': None, 'count': 0}

    def on_trajectory(msg):
        if not msg.points:
            return
        if state['indices'] is None:        # 순서는 첫 메시지에서 한 번만 찾는다
            state['indices'] = actuator_index(model, msg.joint_names)
            missing = [n for n, i in zip(msg.joint_names, state['indices']) if i is None]
            if missing:
                node.get_logger().warn(f'MuJoCo에 없는 관절 {missing} — 무시한다')
        state['positions'] = msg.points[-1].positions
        state['count'] += 1

    rclpy.init()
    node = Node('rospider_mujoco_bridge')
    node.create_subscription(JointTrajectory, args.topic, on_trajectory, 10)
    print(f'{args.topic} 대기 중. gait_node를 띄우고 WASD를 누를 것', flush=True)

    viewer = None
    if not args.headless:
        # `import mujoco.viewer`로 쓰면 함수 안에서 mujoco가 지역 이름이 돼 위쪽 호출이 죽는다
        import mujoco.viewer as mj_viewer
        viewer = mj_viewer.launch_passive(model, data)
        viewer.cam.azimuth = CAM['azimuth']
        viewer.cam.elevation = CAM['elevation']
        viewer.cam.distance = CAM['distance']

    # 높이는 몸통(base_link)으로 잰다. 루트(base_footprint)는 발밑 기준 프레임이라
    # 공식 자세처럼 몸을 낮추면 지면 아래 값이 나와 주저앉은 것처럼 보인다.
    body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    height = (lambda: float(data.xpos[body][2])) if body >= 0 else (lambda: float(data.qpos[2]))

    start = data.qpos[:2].copy()
    drawn = 0.0
    wall = time.time()
    mark = wall
    began = wall
    report = 0.0
    try:
        while True:
            if viewer is not None and not viewer.is_running():
                break
            if args.seconds and time.time() - began > args.seconds:
                break

            rclpy.spin_once(node, timeout_sec=0.0)
            if state['positions'] is not None:
                for index, value in zip(state['indices'], state['positions']):
                    if index is not None:
                        data.ctrl[index] = value

            mujoco.mj_step(model, data)
            # 매 스텝 그리면 초당 500번이 된다. 물리보다 그리기가 무거워져 실시간의
            # 5분의 1로 떨어진다. 사람 눈에는 60Hz면 충분하다.
            now = time.time()
            if viewer is not None and now - drawn >= 1.0 / 60.0:   # 60Hz면 충분하다
                drawn = now
                # 카메라가 몸통을 따라간다. 안 따라가면 걷다가 화면 밖으로 나간다
                viewer.cam.lookat[:] = data.qpos[:3]
                viewer.sync()

            # 벽시계에 맞춘다. 보행 노드가 벽시계로 50Hz를 쏘기 때문에,
            # 여기서 늦거나 빠르면 시뮬 안에서 걸음 속도가 그만큼 달라진다.
            behind = data.time - (time.time() - wall)
            if behind > 0:
                time.sleep(behind)

            if data.time - report >= 2.0:
                # 실시간 계수는 구간별로 잰다. 누적으로 재면 창 띄우는 데 걸린 시간이
                # 계속 섞여서, 지금 잘 돌고 있어도 낮은 값이 찍힌다.
                span = now - mark
                mark, report = now, data.time
                moved = float(np.linalg.norm(data.qpos[:2] - start))
                print(f'{data.time:6.1f}s  몸통 높이 {height():.3f} m  이동 {moved:.3f} m  '
                      f'명령 {state["count"]}건  실시간계수 {2.0 / span:.2f}',
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        moved = float(np.linalg.norm(data.qpos[:2] - start))
        print(f'끝. 이동 {moved:.3f} m, 받은 명령 {state["count"]}건', flush=True)
        if viewer is not None:
            viewer.close()
        node.destroy_node()
        if rclpy.ok():          # SIGTERM으로 끝나면 rclpy가 이미 내려가 있다
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
