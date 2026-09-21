#!/usr/bin/env python3
"""Isaac Sim에 올린 로봇을 ROS 관절 명령으로 움직인다.

Gazebo에는 `gz_ros2_control`이 있어서 `/leg_controller/joint_trajectory`를 그대로 먹지만,
Isaac Sim에는 그런 게 없다. 그래서 이 스크립트가 그 자리를 대신한다 — **관절 명령을 받아
articulation에 그대로 넣는 얇은 다리**다. 보행 궤적과 역기구학은 건드리지 않는다.

    키보드(teleop_wasd) ─/cmd_vel→ gait_node ─TCP→ ik_server(ARM64, 공식 IK)
                                        └─/leg_controller/joint_trajectory→ 이 스크립트 → Isaac

즉 Gazebo에서 쓰던 노드 두 개를 그대로 쓰고, 시뮬레이터만 바꿔 끼운다.

사용법 (호스트에서, GUI로):
    docker run -d --name rospider-isaac-gui --gpus all --user root \\
      -e DISPLAY=:0 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \\
      --network host --ipc host \\
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v ~/rospider/ws:/home/dev/ws \\
      rospider-isaac:jazzy bash -lc \\
      '/opt/isaac-venv/bin/python /home/dev/ws/src/rospider_sim/tools/isaac_teleop.py'

Isaac 없이 이름 대응만 확인하려면:
    python3 isaac_teleop.py --selftest
"""
import argparse
import pathlib
import sys

import yaml

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def build_targets(dof_names, stance):
    """서 있는 자세를 dof 순서대로 만든다.

    관절 이름은 Isaac이 URDF에서 그대로 가져온다. 다리만 자세를 주고 팔은 0에 둔다.
    공식 URDF 철자가 `tibla`(tibia 아님)라 여기서도 그대로 쓴다.
    """
    target = [0.0] * len(dof_names)
    for i, name in enumerate(dof_names):
        for prefix, key in (('coxa', 'coxa'), ('femur', 'femur'), ('tibla', 'tibia')):
            if name.startswith(prefix):
                target[i] = stance[key]
    return target


def index_map(dof_names, joint_names):
    """궤적 메시지의 관절 순서 → Isaac dof 순서. 못 찾은 이름은 None으로 남긴다."""
    lookup = {name: i for i, name in enumerate(dof_names)}
    return [lookup.get(name) for name in joint_names]


def selftest():
    dof = ['coxa_LF_joint', 'femur_LF_joint', 'tibla_LF_joint', 'arm_joint1']
    stance = {'coxa': 0.0, 'femur': -0.9, 'tibia': 0.7}
    assert build_targets(dof, stance) == [0.0, -0.9, 0.7, 0.0]
    assert index_map(dof, ['tibla_LF_joint', 'coxa_LF_joint', '없는관절']) == [2, 0, None]
    print('selftest OK')
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('usd', nargs='?', type=pathlib.Path,
                        default=pathlib.Path('/home/dev/ws/build/sim/rospider.usd'))
    parser.add_argument('--config', type=pathlib.Path, default=HERE.parent / 'config')
    parser.add_argument('--topic', default='/leg_controller/joint_trajectory')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.0, help='0이면 Ctrl+C까지 계속')
    parser.add_argument('--selftest', action='store_true')
    args = parser.parse_args(argv)

    if args.selftest:
        return selftest()

    cfg = yaml.safe_load((args.config / 'isaac.yaml').read_text(encoding='utf-8'))['isaac']
    stance = yaml.safe_load((args.config / 'mujoco.yaml').read_text(encoding='utf-8'))['mujoco']['stance']

    # SimulationApp을 먼저 띄워야 isaacsim 모듈을 import 할 수 있다. 순서를 바꾸면 안 된다.
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import GroundPlane
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.types import ArticulationAction
    from pxr import Sdf

    from isaac_check import find_articulation_root, find_stage

    stage_file = find_stage(args.usd)
    print(f'스테이지: {stage_file}', flush=True)
    omni.usd.get_context().open_stage(str(stage_file))
    stage = omni.usd.get_context().get_stage()

    # 물리는 variantSet으로 분리돼 있고 기본값이 "없음"이다. 고르지 않으면 껍데기만 열린다.
    vset = stage.GetDefaultPrim().GetVariantSets().GetVariantSet('Physics')
    if vset.IsValid():
        vset.SetVariantSelection(cfg['physics_variant'])
    stage.Load(Sdf.Path('/'))
    for _ in range(20):
        app.update()

    world = World(physics_dt=cfg['physics']['dt'], stage_units_in_meters=1.0)
    # 바닥 마찰을 기본값(0.5)으로 두면 발이 미끄러져 실제보다 빨리 나간다.
    # Gazebo 기본값과 맞추려고 1.0을 준다. config/isaac.yaml에서 조절한다.
    friction = float(cfg.get('ground_friction', 1.0))
    GroundPlane(prim_path='/World/ground', name='ground',
                physics_material=PhysicsMaterial(
                    prim_path='/World/ground_material',
                    static_friction=friction, dynamic_friction=friction, restitution=0.0))
    robot = SingleArticulation(prim_path=find_articulation_root(stage), name='rospider')
    world.scene.add(robot)          # reset 전에 등록해야 물리 백엔드가 붙는다
    world.reset()

    dof_names = list(robot.dof_names)
    target = np.array(build_targets(dof_names, stance))
    robot.set_joint_positions(target)
    controller = robot.get_articulation_controller()
    print(f'관절 {len(dof_names)}개. 서 있는 자세로 시작', flush=True)

    look_at = None
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view

        def look_at(position):
            """카메라를 로봇 뒤 비스듬히 둔다. 안 따라가면 걷다가 화면 밖으로 나간다."""
            set_camera_view(eye=[position[0] + 0.7, position[1] + 0.7, position[2] + 0.33],
                            target=[position[0], position[1], position[2]])

        look_at(robot.get_world_pose()[0])

    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory

    state = {'indices': None, 'positions': None, 'count': 0}

    def on_trajectory(msg):
        if not msg.points:
            return
        # 관절 순서는 매 메시지마다 다시 안 찾는다. 첫 메시지에서 한 번 만든다.
        if state['indices'] is None:
            state['indices'] = index_map(dof_names, msg.joint_names)
            missing = [n for n, i in zip(msg.joint_names, state['indices']) if i is None]
            if missing:
                node.get_logger().warn(f'Isaac에 없는 관절 {missing} — 무시한다')
        state['positions'] = msg.points[-1].positions
        state['count'] += 1

    rclpy.init()
    node = Node('rospider_isaac_bridge')
    node.create_subscription(JointTrajectory, args.topic, on_trajectory, 10)
    print(f'{args.topic} 대기 중. gait_node를 띄우고 WASD를 누를 것', flush=True)

    start, _ = robot.get_world_pose()
    steps = int(args.seconds / cfg['physics']['dt']) if args.seconds else None
    render_every = max(1, int(cfg['physics'].get('render_every', 4)))
    step = 0
    import time
    wall = time.time()
    try:
        while app.is_running() and (steps is None or step < steps):
            rclpy.spin_once(node, timeout_sec=0.0)
            if state['positions'] is not None:
                for index, value in zip(state['indices'], state['positions']):
                    if index is not None:
                        target[index] = value
            controller.apply_action(ArticulationAction(joint_positions=target))
            # 물리 매 스텝마다 그리면 실시간의 3분의 1로 느려진다. 보행 노드는 벽시계로
            # 50Hz를 쏘므로 시뮬이 느리면 시뮬 안에서는 그만큼 빨리 걷는 셈이 돼 발이 미끄러진다.
            world.step(render=(not args.headless) and step % render_every == 0)
            step += 1
            if step % 400 == 0:       # 2초마다 한 줄
                position, _ = robot.get_world_pose()
                if look_at:
                    look_at(position)
                moved = float(np.linalg.norm(position[:2] - start[:2]))
                now = time.time()
                print(f'{step * cfg["physics"]["dt"]:6.1f}s  높이 {position[2]:.3f} m  '
                      f'이동 {moved:.3f} m  명령 {state["count"]}건  '
                      f'실시간계수 {400 * cfg["physics"]["dt"] / (now - wall):.2f}', flush=True)
                wall = now
    except KeyboardInterrupt:
        pass
    finally:
        position, _ = robot.get_world_pose()
        print(f'끝. 이동 {float(np.linalg.norm(position[:2] - start[:2])):.3f} m, '
              f'받은 명령 {state["count"]}건', flush=True)
        node.destroy_node()
        rclpy.shutdown()
        app.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
