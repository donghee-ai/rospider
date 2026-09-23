#!/usr/bin/env python3
"""Isaac Sim에 올린 로봇을 ROS 관절 명령으로 움직인다.

Gazebo에는 `gz_ros2_control`이 있어서 `/leg_controller/joint_trajectory`를
그대로 먹지만, Isaac Sim에는 그런 게 없다. 그래서 이 스크립트가 그 자리를
대신한다 — **관절 명령을 받아 articulation에 그대로 넣는 얇은 다리**다.
보행 궤적과 역기구학은 건드리지 않는다.

    키보드(teleop_wasd_node)
      ─/cmd_vel→ gait_node ─TCP→ ik_server(ARM64, 공식 IK)
                     └─/leg_controller/joint_trajectory→ 이 스크립트 → Isaac

즉 Gazebo에서 쓰던 노드 두 개를 그대로 쓰고, 시뮬레이터만 바꿔 끼운다.

사용법 (호스트에서, GUI로):
    docker run -d --name rospider-isaac-gui --gpus all --user root \\
      -e DISPLAY=:0 -e OMNI_KIT_ACCEPT_EULA=YES -e ACCEPT_EULA=Y \\
      --network host --ipc host \\
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v ~/rospider/ws:/home/dev/ws \\
      rospider-isaac:jazzy bash -lc \\
      '/opt/isaac-venv/bin/python \\
       /home/dev/ws/src/rospider_sim/tools/isaac_teleop.py'

Isaac 없이 이름 대응만 확인하려면:
    python3 isaac_teleop.py --selftest
"""
import argparse
import math
import pathlib
import sys
import time
import xml.etree.ElementTree as ET
from typing import Final

import yaml

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
WS_DIR: Final[pathlib.Path] = HERE.parents[2]
DEFAULT_USD: Final[pathlib.Path] = WS_DIR / 'build' / 'sim' / 'rospider.usd'

TOPIC_LEG_TRAJECTORY: Final[str] = '/leg_controller/joint_trajectory'
TOPIC_ARM_TRAJECTORY: Final[str] = '/arm_controller/joint_trajectory'
TOPIC_GRIPPER_TRAJECTORY: Final[str] = '/gripper_controller/joint_trajectory'
TOPIC_CLOCK: Final[str] = '/clock'
TOPIC_JOINT_STATES: Final[str] = '/joint_states'
TOPIC_IMU: Final[str] = '/imu_corrected'
TOPIC_SCAN: Final[str] = '/scan_raw'

sys.path.insert(0, str(HERE))


def add_world_from_sdf(world: object, sdf_path: pathlib.Path) -> int:
    """Gazebo 월드(SDF)의 상자를 Isaac에 옮긴다.

    MuJoCo(make_mjcf.py --world)와 같은 방식이다.

    Args:
        world: 상자를 넣을 isaacsim World.
        sdf_path: Gazebo 월드 파일.

    Returns:
        넣은 상자 수.
    """
    import numpy as np
    from isaacsim.core.api.objects import DynamicCuboid, FixedCuboid
    count = 0
    for model in ET.parse(sdf_path).getroot().iter('model'):
        name = model.get('name')
        size = model.find('.//collision/geometry/box/size')
        if name == 'ground_plane' or size is None:
            continue
        pose = [float(v) for v in
                (model.findtext('pose') or '0 0 0 0 0 0').split()]
        scale = np.array([float(v) for v in size.text.split()])
        diffuse = (model.findtext('.//visual/material/diffuse')
                   or '0.6 0.6 0.6 1')
        rgba = [float(v) for v in diffuse.split()]
        is_static = (model.findtext('static') or 'false').strip() == 'true'
        cuboid_class = FixedCuboid if is_static else DynamicCuboid
        extra = {} if is_static else {
            'mass': float(model.findtext('.//inertial/mass') or 0.016)}
        world.scene.add(cuboid_class(
            prim_path=f'/World/room/{name}', name=name,
            position=np.array(pose[:3]), scale=scale,
            color=np.array(rgba[:3]), **extra))
        count += 1
    print(f'월드: {sdf_path.name}에서 상자 {count}개', flush=True)
    return count


def build_targets(
    dof_names: list[str],
    stance: dict[str, float],
) -> list[float]:
    """서 있는 자세를 dof 순서대로 만든다.

    관절 이름은 Isaac이 URDF에서 그대로 가져온다. 다리만 자세를 주고 팔은
    0에 둔다. 공식 URDF 철자가 `tibla`(tibia 아님)라 여기서도 그대로 쓴다.

    Args:
        dof_names: Isaac dof 이름 목록.
        stance: 'coxa'·'femur'·'tibia' 키의 자세 값 [rad].

    Returns:
        dof 순서의 목표 관절 위치.
    """
    target = [0.0] * len(dof_names)
    prefixes = (('coxa', 'coxa'), ('femur', 'femur'), ('tibla', 'tibia'))
    for i, name in enumerate(dof_names):
        for prefix, key in prefixes:
            if name.startswith(prefix):
                target[i] = stance[key]
    return target


def index_map(
    dof_names: list[str],
    joint_names: list[str],
) -> list[int | None]:
    """궤적 메시지의 관절 순서 → Isaac dof 순서.

    Args:
        dof_names: Isaac dof 이름 목록.
        joint_names: 궤적 메시지의 관절 이름 목록.

    Returns:
        joint_names 순서의 dof 번호. 못 찾은 이름은 None으로 남긴다.
    """
    lookup = {name: i for i, name in enumerate(dof_names)}
    return [lookup.get(name) for name in joint_names]


def selftest() -> int:
    """Isaac 없이 이름 대응만 확인한다.

    Returns:
        통과하면 0.
    """
    dof = ['coxa_LF_joint', 'femur_LF_joint', 'tibla_LF_joint', 'arm_joint1']
    stance = {'coxa': 0.0, 'femur': -0.9, 'tibia': 0.7}
    assert build_targets(dof, stance) == [0.0, -0.9, 0.7, 0.0]
    assert index_map(
        dof, ['tibla_LF_joint', 'coxa_LF_joint', '없는관절']) == [2, 0, None]
    print('selftest OK')
    return 0


def main(argv: list[str] | None = None) -> int:
    """Isaac Sim을 띄우고 ROS 관절 명령을 articulation에 넣는다.

    Args:
        argv: 명령줄 인자. None이면 sys.argv를 쓴다.

    Returns:
        종료 코드.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('usd', nargs='?', type=pathlib.Path,
                        default=DEFAULT_USD)
    parser.add_argument('--config', type=pathlib.Path,
                        default=HERE.parent / 'config')
    parser.add_argument('--topic', default=TOPIC_LEG_TRAJECTORY)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.0,
                        help='0이면 Ctrl+C까지 계속')
    parser.add_argument('--selftest', action='store_true')
    parser.add_argument('--no-sensors', action='store_true',
                        help='IMU·라이다를 달지 않는다')
    parser.add_argument('--world', type=pathlib.Path,
                        help='Gazebo 월드(SDF)의 상자들을 함께 넣는다. '
                             '세 시뮬이 같은 방을 쓴다')
    args = parser.parse_args(argv)

    if args.selftest:
        return selftest()

    cfg = yaml.safe_load(
        (args.config / 'isaac.yaml').read_text(encoding='utf-8'))['isaac']
    stance = yaml.safe_load(
        (args.config / 'mujoco.yaml').read_text(encoding='utf-8')
    )['mujoco']['stance']

    # SimulationApp을 먼저 띄워야 isaacsim 모듈을 import 할 수 있다.
    # 순서를 바꾸면 안 된다.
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

    # 물리는 variantSet으로 분리돼 있을 수 있다. 고르지 않으면 껍데기만
    # 열린다. 6.1은 mujoco/none/physics/physx, 5.1은 버전에 따라 다르다
    # — 설정값이 있으면 그걸, 없으면 physx 계열을 고른다
    variant_set = (stage.GetDefaultPrim().GetVariantSets()
                   .GetVariantSet('Physics'))
    if variant_set.IsValid():
        variant_names = variant_set.GetVariantNames()
        wanted = cfg['physics_variant']
        picked = wanted if wanted in variant_names else next(
            (name for name in variant_names if 'physx' in name.lower()),
            None)
        if picked:
            variant_set.SetVariantSelection(picked)
        print(f'Physics 변형 {variant_names} 중 {picked!r}', flush=True)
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
                    static_friction=friction, dynamic_friction=friction,
                    restitution=0.0))
    if args.world:
        add_world_from_sdf(world, args.world)
    robot = SingleArticulation(prim_path=find_articulation_root(stage),
                               name='rospider')
    # reset 전에 등록해야 물리 백엔드가 붙는다
    world.scene.add(robot)

    # 충돌은 발(end_*)과 손가락만 남긴다 — Gazebo·MuJoCo(make_sim_urdf.py)와
    # 같은 구성이다. 전 링크 볼록 껍질을 두면 걸을 때 앞다리 관절이 명령에서
    # 1 rad 넘게 밀리고 직진 명령에 몸이 돌았다 (15초에 125°). 끄고 나니
    # 곧게 걷는다. 라이다 하우징 껍질도 여기서 꺼진다 (광선 원점이 그 안에
    # 있어 전 빔이 0.05 m로 막혔다). 인스턴스 안쪽은 못 고치므로 경로를 먼저
    # 모으고 인스턴스를 푼 뒤 끈다
    from pxr import PhysxSchema, Usd, UsdPhysics
    keep = ('end_', 'l_link', 'r_link', 'l_in_link', 'l_out_link',
            'r_in_link', 'r_out_link')
    robot_root = stage.GetDefaultPrim()
    collision_prims = [
        prim for prim in Usd.PrimRange(robot_root,
                                       Usd.TraverseInstanceProxies())
        if prim.HasAPI(UsdPhysics.CollisionAPI)
        and not prim.GetPath().pathString.split('/')[2].startswith(keep)]
    disabled_paths = [prim.GetPath() for prim in collision_prims]
    owners = set()
    for prim in collision_prims:
        while prim.IsInstanceProxy():
            prim = prim.GetParent()
        if prim.IsInstance():
            owners.add(prim.GetPath())
    for path in owners:
        stage.GetPrimAtPath(path).SetInstanceable(False)
    for path in disabled_paths:
        UsdPhysics.CollisionAPI(
            stage.GetPrimAtPath(path)).CreateCollisionEnabledAttr(False)
    print(f'충돌 {len(disabled_paths)}개 끔, 발·손가락만 남김', flush=True)

    # 센서 — Gazebo·MuJoCo와 같은 사양이다 (실기체 LD19 450점, IMU 50 Hz)
    sensors: dict[str, object] = {}
    if not args.no_sensors:
        def find_prim(name: str) -> str | None:
            """이름이 같은 첫 prim의 경로를 찾는다."""
            for prim in stage.Traverse():
                if prim.GetName() == name:
                    return prim.GetPath().pathString
            return None
        imu_prim = find_prim('imu_link')
        lidar_prim = find_prim('lidar_frame')
        if imu_prim:
            from isaacsim.sensors.physics import IMUSensor
            sensors['imu'] = IMUSensor(prim_path=f'{imu_prim}/imu',
                                       name='imu', frequency=50)
        if lidar_prim:
            from isaacsim.sensors.physx import RotatingLidarPhysX
            # 회전 없이 한 번에 360°를 쏜다 (rotation_frequency=0).
            # 0.8° 간격 = 450빔
            lidar = RotatingLidarPhysX(
                prim_path=f'{lidar_prim}/lidar', name='lidar',
                rotation_frequency=0, fov=(360.0, 1.0),
                resolution=(0.8, 1.0), valid_range=(0.05, 12.0))
            lidar.add_linear_depth_data_to_frame()
            # 방위각도 받는다. PhysX 라이다의 0°·회전 방향이 LaserScan
            # 규칙(정면 0°, 반시계)과 다르다 — 가정해서 -π부터 채웠더니
            # 추정이 90° 돌아갔다
            lidar.add_azimuth_data_to_frame()
            sensors['lidar'] = lidar
        print(f'센서: IMU {"O" if imu_prim else "X"}, '
              f'라이다 {"O" if lidar_prim else "X"}', flush=True)

    # 5.1 임포터는 우리 게인(default_drive_strength 등)을 무시하고
    # 강성 625·감쇠 0의 acceleration 드라이브를 박는다. MuJoCo와 같은 게인이
    # 되도록 isaac.yaml 값으로 덮어쓴다.
    # 다리 maxForce는 URDF(1 N·m) 대신 실기체 서보 사양을 쓴다
    drives = 0
    for prim in stage.Traverse():
        if (prim.IsA(UsdPhysics.RevoluteJoint)
                and prim.HasAPI(UsdPhysics.DriveAPI, 'angular')):
            drive = UsdPhysics.DriveAPI.Get(prim, 'angular')
            drive.GetTypeAttr().Set(cfg['drive'].get('type', 'force'))
            # USD 각 드라이브 게인은 °당 값이다. rad 기준 설정값에 π/180을
            # 곱한다
            gains = cfg['drive']
            if prim.GetName().startswith('joint'):
                gains = {**gains, **cfg['drive'].get('arm', {})}
            drive.GetStiffnessAttr().Set(
                float(gains['stiffness']) * math.pi / 180)
            drive.GetDampingAttr().Set(
                float(gains['damping']) * math.pi / 180)
            if prim.GetName().startswith(('coxa_', 'femur_', 'tibla_')):
                drive.GetMaxForceAttr().Set(
                    float(cfg['drive']['leg_max_force']))
            drives += 1
    print(f'드라이브 {drives}개: {cfg["drive"]}', flush=True)

    # 그리퍼 mimic 관절 5개가 깨진 채로 들어온다. 임포터가 mimic API는
    # 붙이면서 기준 관절(referenceJoint)을 비워 두고 한계를 ±무한으로 둔다
    # → PhysX가 "needs a finite limit"를 내고 mimic을 버려 손가락이 공중에서
    # 헛돈다. 기준·한계를 채우면 mimic이 살아나긴 한다. 그래도
    # Gazebo(gz_ros2_control도 mimic을 안 한다)와 똑같이 mimic을 떼고
    # 손가락 6개를 각자 위치 제어한다 — arm_pick이 부호를 붙여 6개를 다
    # 보내므로 세 시뮬이 같은 명령으로 같은 동작을 한다.
    # 한계는 URDF에서 여섯 관절이 모두 같으므로(−0.66~0.75 rad) r_joint 값을
    # 복사한다
    reference_joint = next(
        (prim for prim in stage.Traverse() if prim.GetName() == 'r_joint'),
        None)
    mimics = 0
    for prim in stage.Traverse():
        if reference_joint and prim.GetRelationship(
                'physxMimicJoint:rotX:referenceJoint'):
            prim.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, 'rotX')
            for name in ('physics:lowerLimit', 'physics:upperLimit'):
                prim.GetAttribute(name).Set(
                    reference_joint.GetAttribute(name).Get())
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            drive.GetTypeAttr().Set('force')
            reference_drive = UsdPhysics.DriveAPI.Get(
                reference_joint, 'angular')
            for getter_name in ('GetStiffnessAttr', 'GetDampingAttr',
                                'GetMaxForceAttr'):
                getattr(drive, getter_name)().Set(
                    getattr(reference_drive, getter_name)().Get())
            mimics += 1
    print(f'mimic 관절 {mimics}개를 떼고 각자 위치 제어', flush=True)

    world.reset()
    for sensor in sensors.values():
        sensor.initialize()

    dof_names = list(robot.dof_names)
    target = np.array(build_targets(dof_names, stance))
    robot.set_joint_positions(target)
    controller = robot.get_articulation_controller()
    print(f'관절 {len(dof_names)}개. 서 있는 자세로 시작', flush=True)

    look_at = None
    if not args.headless:
        from isaacsim.core.utils.viewports import set_camera_view

        def look_at(position: object) -> None:
            """카메라를 로봇 뒤 비스듬히 둔다.

            안 따라가면 걷다가 화면 밖으로 나간다.
            """
            set_camera_view(
                eye=[position[0] + 0.7, position[1] + 0.7,
                     position[2] + 0.33],
                target=[position[0], position[1], position[2]])

        look_at(robot.get_world_pose()[0])

    # ROS 2: Isaac 5.x의 venv는 Python 3.11이고 시스템 ROS(Humble)는 3.10이라
    # 시스템 rclpy를 못 쓴다. Isaac이 가져온 **3.11용 Humble rclpy**를 쓴다
    # — 브리지 확장을 켜면 경로가 잡힌다.
    # (공유 라이브러리 경로 LD_LIBRARY_PATH는 프로세스 시작 전에 잡아 둬야
    # 한다. isaac_sim.sh 참고)
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension('isaacsim.ros2.bridge')
    app.update()
    import rclpy
    from rclpy.node import Node
    from trajectory_msgs.msg import JointTrajectory

    state = {'count': 0, 'warned': set()}
    # 궤적은 마지막 점으로 바로 뛰지 않고 time_from_start 동안 선형으로
    # 따라간다. Gazebo의 joint_trajectory_controller가 하는 일이다. 바로
    # 뛰면 팔을 한 번 접을 때 로봇이 0.24 m 밀려났다 (서보는 순간이동하지
    # 않는다)
    seg_start, seg_goal = target.copy(), target.copy()
    seg_t0 = np.zeros(len(target))
    seg_len = np.zeros(len(target))

    def trajectory_callback(msg: JointTrajectory) -> None:
        """궤적의 마지막 점을 새 보간 구간의 목표로 둔다."""
        if not msg.points:
            return
        point = msg.points[-1]
        duration = (point.time_from_start.sec
                    + point.time_from_start.nanosec * 1e-9)
        indices = index_map(dof_names, msg.joint_names)
        for name, index, value in zip(msg.joint_names, indices,
                                      point.positions):
            if index is not None:
                seg_start[index], seg_goal[index] = target[index], value
                seg_t0[index], seg_len[index] = world.current_time, duration
            elif name not in state['warned']:
                state['warned'].add(name)
                node.get_logger().warn(f'Isaac에 없는 관절 {name} — 무시한다')
        state['count'] += 1

    rclpy.init()
    node = Node('rospider_isaac_bridge')
    from builtin_interfaces.msg import Time as TimeMsg
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, JointState, LaserScan
    clock_pub = node.create_publisher(Clock, TOPIC_CLOCK, 10)
    joint_pub = node.create_publisher(JointState, TOPIC_JOINT_STATES, 10)
    imu_pub = node.create_publisher(Imu, TOPIC_IMU, 10)
    scan_pub = node.create_publisher(LaserScan, TOPIC_SCAN, 10)
    last = {'imu': -1.0, 'scan': -1.0, 'clock': -1.0, 'joint': -1.0}

    def publish_sensors(sim_time: float) -> None:
        """시뮬 시각으로 /clock·관절·IMU·라이다를 주기마다 낸다."""
        # 모든 메시지를 **시뮬 시각**으로 찍고 /clock도 낸다. 상태 추정
        # 노드들이 use_sim_time으로 돌기 때문이다 (MuJoCo와 같다)
        stamp = TimeMsg(sec=int(sim_time),
                        nanosec=int((sim_time % 1.0) * 1e9))
        if sim_time - last['clock'] >= 0.005:
            last['clock'] = sim_time
            clock_pub.publish(Clock(clock=stamp))
        if sim_time - last['joint'] >= 0.02:
            last['joint'] = sim_time
            joint_state = JointState()
            joint_state.header.stamp = stamp
            joint_state.name = list(dof_names)
            joint_state.position = [
                float(v) for v in robot.get_joint_positions()]
            joint_pub.publish(joint_state)
        if 'imu' in sensors and sim_time - last['imu'] >= 0.02:
            last['imu'] = sim_time
            imu_frame = sensors['imu'].get_current_frame()
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = 'imu_link'
            q = imu_frame['orientation']  # Isaac은 (w, x, y, z)
            orientation = msg.orientation
            (orientation.w, orientation.x, orientation.y,
             orientation.z) = map(float, q)
            angular = msg.angular_velocity
            angular.x, angular.y, angular.z = map(
                float, imu_frame['ang_vel'])
            linear = msg.linear_acceleration
            linear.x, linear.y, linear.z = map(float, imu_frame['lin_acc'])
            imu_pub.publish(msg)
        if 'lidar' in sensors and sim_time - last['scan'] >= 0.1:
            last['scan'] = sim_time
            frame = sensors['lidar'].get_current_frame()
            if not state.get('frame_logged'):
                state['frame_logged'] = True
                frame_keys = {
                    key: (getattr(value, 'shape', None)
                          or type(value).__name__)
                    for key, value in frame.items()}
                print('라이다 프레임 키:', frame_keys, flush=True)
            depth = frame.get('linear_depth')
            if depth is None or len(depth) == 0:
                return
            depth = np.asarray(depth, dtype=float)
            # (수평 450, 수직 2)로 온다 — 수직 시야 1°라 줄이 둘이다.
            # 한 줄만 쓴다. 예전엔 펼쳐서 900개로 보냈다
            ranges = depth[:, 0] if depth.ndim == 2 else depth.reshape(-1)
            azimuth = np.asarray(
                frame.get('azimuth', []), dtype=float).reshape(-1)
            if len(azimuth) == len(ranges) and len(ranges) > 1:
                # 도 단위면 라디안으로. 정면 0°, 반시계로 정렬해 LaserScan
                # 규칙에 맞춘다
                if np.nanmax(np.abs(azimuth)) > 2 * math.pi + 0.1:
                    azimuth = np.radians(azimuth)
                azimuth = (azimuth + math.pi) % (2 * math.pi) - math.pi
                order = np.argsort(azimuth)
                ranges = ranges[order]
                if not state.get('azimuth_logged'):
                    state['azimuth_logged'] = True
                    print(f'라이다 방위각 범위 '
                          f'{math.degrees(azimuth.min()):.1f}° ~ '
                          f'{math.degrees(azimuth.max()):.1f}° '
                          f'({len(azimuth)}빔)', flush=True)
            # 안 맞은 빔을 최대 거리(12 m)로 채워 준다. 그대로 두면
            # 스캔매칭이 12 m에 벽이 있다고 본다. 실기체 드라이버처럼
            # 무한대로 바꾼다
            ranges = np.where(ranges >= 11.99, np.inf, ranges)
            msg = LaserScan()
            msg.header.stamp = stamp
            msg.header.frame_id = 'lidar_frame'
            beam_count = len(ranges)
            msg.angle_min = -math.pi
            msg.angle_increment = 2 * math.pi / beam_count
            msg.angle_max = (msg.angle_min
                             + msg.angle_increment * (beam_count - 1))
            msg.scan_time = 0.1
            msg.range_min, msg.range_max = 0.05, 12.0
            msg.ranges = [float(r) if 0.05 <= r < 12.0 else float('inf')
                          for r in ranges]
            scan_pub.publish(msg)
    for topic in (args.topic, TOPIC_ARM_TRAJECTORY,
                  TOPIC_GRIPPER_TRAJECTORY):
        node.create_subscription(
            JointTrajectory, topic, trajectory_callback, 10)
    print(f'{args.topic} 대기 중. gait_node를 띄우고 WASD를 누를 것',
          flush=True)

    start, _ = robot.get_world_pose()
    dt = cfg['physics']['dt']
    steps = int(args.seconds / dt) if args.seconds else None
    render_every = max(1, int(cfg['physics'].get('render_every', 4)))
    step = 0
    wall = time.time()
    try:
        while app.is_running() and (steps is None or step < steps):
            rclpy.spin_once(node, timeout_sec=0.0)
            alpha = np.clip(
                (world.current_time - seg_t0) / np.maximum(seg_len, 1e-9),
                0.0, 1.0)
            target[:] = seg_start + alpha * (seg_goal - seg_start)
            controller.apply_action(
                ArticulationAction(joint_positions=target))
            if sensors:
                # 스텝 수 × dt로 세면 안 된다. 화면을 그리는 스텝은 물리를
                # 여러 번 진행해서 시계가 실제보다 느리게 간다 → 보행이
                # 느려지고 rf2o가 속도를 9배로 잡았다
                publish_sensors(world.current_time)
            # 물리 매 스텝마다 그리면 실시간의 3분의 1로 느려진다. 보행
            # 노드는 벽시계로 50Hz를 쏘므로 시뮬이 느리면 시뮬 안에서는
            # 그만큼 빨리 걷는 셈이 돼 발이 미끄러진다.
            world.step(
                render=(not args.headless) and step % render_every == 0)
            step += 1
            if step % 400 == 0:  # 2초마다 한 줄
                # quat = (w, x, y, z)
                position, quat = robot.get_world_pose()
                w, qx, qy, qz = map(float, quat)
                yaw = math.degrees(math.atan2(
                    2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
                if look_at:
                    look_at(position)
                moved = float(np.linalg.norm(position[:2] - start[:2]))
                now = time.time()
                print(f'{step * dt:6.1f}s  높이 {position[2]:.3f} m  '
                      f'이동 {moved:.3f} m (x {position[0]:+.3f}, '
                      f'y {position[1]:+.3f}, yaw {yaw:+.0f}°)  '
                      f'명령 {state["count"]}건  '
                      f'실시간계수 {400 * dt / (now - wall):.2f}',
                      flush=True)
                wall = now
    except KeyboardInterrupt:
        pass
    finally:
        position, _ = robot.get_world_pose()
        moved = float(np.linalg.norm(position[:2] - start[:2]))
        print(f'끝. 이동 {moved:.3f} m, '
              f'받은 명령 {state["count"]}건', flush=True)
        node.destroy_node()
        rclpy.shutdown()
        app.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
