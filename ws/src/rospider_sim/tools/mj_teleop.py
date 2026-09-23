#!/usr/bin/env python3
"""MuJoCo에 올린 로봇을 ROS 관절 명령으로 움직인다.

Isaac 쪽 `isaac_teleop.py`와 역할이 같다. MuJoCo도 ROS를 모르기 때문에
`/leg_controller/joint_trajectory`를 받아 액추에이터 명령으로 넣어 주는
다리가 필요하다. 보행 궤적과 역기구학은 Gazebo·Isaac 때 쓰던 것을 그대로
쓴다.

    키보드(teleop_wasd_node) ─/cmd_vel→ gait_node
    gait_node ─TCP→ ik_server(ARM64, 공식 IK)
    gait_node ─/leg_controller/joint_trajectory→ 이 스크립트 → MuJoCo

MuJoCo는 액추에이터 이름을 관절 이름 그대로 쓴다 (make_mjcf.py). 그래서
이름으로 바로 찾는다.

사용법 (rospider-dev 컨테이너 안):
    MUJOCO_GL=glx python3 mj_teleop.py /tmp/rospider.mjcf
    python3 mj_teleop.py /tmp/rospider.mjcf --headless --seconds=20
"""
import argparse
import pathlib
import sys
import time
from typing import Any, Final

import mujoco
import numpy as np
import yaml

import rclpy
from builtin_interfaces.msg import Time
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from trajectory_msgs.msg import JointTrajectory

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mj_check import DEFAULT_MJCF, stance_ctrl  # noqa: E402

TOPIC_CLOCK: Final[str] = '/clock'
TOPIC_JOINT_STATES: Final[str] = '/joint_states'
TOPIC_IMU: Final[str] = '/imu_corrected'
TOPIC_SCAN: Final[str] = '/scan_raw'
TOPIC_JOINT_TRAJECTORY: Final[str] = '/leg_controller/joint_trajectory'
NODE_NAME: Final[str] = 'rospider_mujoco_bridge'

DEFAULT_CONFIG: Final[pathlib.Path] = HERE.parent / 'config' / 'mujoco.yaml'
CAMERA: Final[dict[str, float]] = {
    'azimuth': 135.0, 'elevation': -20.0, 'distance': 0.9}


def actuator_index(
    model: mujoco.MjModel,
    joint_names: list[str],
) -> list[int | None]:
    """궤적 메시지의 관절 순서 → 액추에이터 번호. 없는 이름은 None.

    Args:
        model: MuJoCo 모델.
        joint_names: 궤적 메시지의 관절 이름.

    Returns:
        ``joint_names``와 같은 순서의 액추에이터 번호.
    """
    indices = []
    for name in joint_names:
        index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
        indices.append(index if index >= 0 else None)
    return indices


class SensorPublisher:
    """MuJoCo 센서를 실기체와 같은 토픽으로 내보낸다.

    Gazebo 쪽과 이름·주기가 같다.

        /clock           시뮬 시간 (상태 추정 노드들이 use_sim_time으로
                         따라간다)
        /joint_states    관절 29개 (robot_state_publisher가 TF를 만든다)
        /imu_corrected   50 Hz. 실기체의 imu_calib 출력 자리 (madgwick가
                         받는다)
        /scan_raw        10 Hz, 450빔. 실기체 LD19 드라이버 출력 자리
                         (laser_filters가 받는다)

    라이다는 MJCF에 센서로 달지 않고 여기서 10 Hz로만 mj_multiRay를 쏜다.
    레인지파인더 450개를 달면 매 물리 스텝(500 Hz)마다 레이를 쏴서 시뮬이
    멈춘다.

    Attributes:
        model: MuJoCo 모델.
        data: MuJoCo 데이터.
        has_imu: MJCF에 IMU 센서가 있는지.
    """

    def __init__(
        self,
        node: Node,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        cfg: dict[str, Any],
    ) -> None:
        """퍼블리셔를 만들고 관절·라이다 정보를 모델에서 읽는다.

        Args:
            node: 퍼블리셔를 달 ROS 노드.
            model: MuJoCo 모델.
            data: MuJoCo 데이터.
            cfg: 설정 YAML의 ``mujoco`` 항목.
        """
        self.model, self.data = model, data
        lidar = cfg.get('lidar', {})
        self.beams = int(lidar.get('beams', 450))
        self.max_range = float(lidar.get('max_range', 12.0))
        self.scan_period = 1.0 / float(lidar.get('rate_hz', 10.0))
        self.imu_period = 1.0 / float(cfg.get('imu_rate_hz', 50.0))
        self.joint_period = 0.02
        self.last = {'scan': -1.0, 'imu': -1.0, 'joint': -1.0}

        self.clock_pub = node.create_publisher(Clock, TOPIC_CLOCK, 10)
        self.joint_pub = node.create_publisher(
            JointState, TOPIC_JOINT_STATES, 10)
        self.imu_pub = node.create_publisher(Imu, TOPIC_IMU, 10)
        self.scan_pub = node.create_publisher(LaserScan, TOPIC_SCAN, 10)

        # 관절 이름 (freejoint 제외)
        self.joints = []
        for j in range(model.njnt):
            if model.jnt_type[j] in (mujoco.mjtJoint.mjJNT_HINGE,
                                     mujoco.mjtJoint.mjJNT_SLIDE):
                self.joints.append((
                    mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j),
                    model.jnt_qposadr[j], model.jnt_dofadr[j]))

        self.lidar_site = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SITE, 'lidar_site')
        # 제외할 몸은 라이다 **하우징이 달린** lidar_link다. 사이트가 붙은
        # lidar_frame은 빈 몸이라 그걸 빼면 레이가 하우징을 0~2 cm에서 맞고
        # 끝난다 (Gazebo에서 겪은 것과 같은 문제)
        frame = (model.site_bodyid[self.lidar_site]
                 if self.lidar_site >= 0 else -1)
        housing = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, 'lidar_link')
        self.lidar_body = housing if housing >= 0 else frame
        angles = -np.pi + 2 * np.pi * np.arange(self.beams) / self.beams
        self.local_dirs = np.stack(
            [np.cos(angles), np.sin(angles), np.zeros_like(angles)], axis=1)
        self.has_imu = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_SENSOR, 'imu_quat') >= 0

    def stamp(self) -> Time:
        """현재 시뮬 시간을 ROS 시각으로 돌려준다."""
        sim_time = self.data.time
        return Time(sec=int(sim_time),
                    nanosec=int((sim_time % 1.0) * 1e9))

    def tick(self) -> None:
        """물리 한 스텝마다 불러, 주기가 된 토픽만 내보낸다."""
        now = self.data.time
        stamp = self.stamp()
        # 시계를 매 스텝(500 Hz) 내보내면 그것만으로 실시간 계수가
        # 1.00 → 0.78로 떨어진다. 200 Hz면 use_sim_time 노드들에 충분하다
        if now - self.last.get('clock', -1.0) >= 0.005:
            self.last['clock'] = now
            self.clock_pub.publish(Clock(clock=stamp))

        if now - self.last['joint'] >= self.joint_period:
            self.last['joint'] = now
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = [name for name, _, _ in self.joints]
            msg.position = [float(self.data.qpos[qpos_address])
                            for _, qpos_address, _ in self.joints]
            msg.velocity = [float(self.data.qvel[dof_address])
                            for _, _, dof_address in self.joints]
            self.joint_pub.publish(msg)

        if self.has_imu and now - self.last['imu'] >= self.imu_period:
            self.last['imu'] = now
            # MuJoCo는 (w, x, y, z)
            quat = self.data.sensor('imu_quat').data
            gyro = self.data.sensor('imu_gyro').data
            accel = self.data.sensor('imu_accel').data
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = 'imu_link'
            orientation = msg.orientation
            (orientation.w, orientation.x,
             orientation.y, orientation.z) = map(float, quat)
            angular = msg.angular_velocity
            angular.x, angular.y, angular.z = map(float, gyro)
            linear = msg.linear_acceleration
            linear.x, linear.y, linear.z = map(float, accel)
            self.imu_pub.publish(msg)

        if (self.lidar_site >= 0
                and now - self.last['scan'] >= self.scan_period):
            self.last['scan'] = now
            self.scan_pub.publish(self.scan(stamp))

    def scan(self, stamp: Time) -> LaserScan:
        """라이다 사이트에서 레이를 쏴 스캔 메시지를 만든다.

        Args:
            stamp: 메시지에 찍을 시각.

        Returns:
            거리 밖이거나 맞은 것이 없는 빔은 inf인 스캔.
        """
        origin = self.data.site_xpos[self.lidar_site].copy()
        rot = self.data.site_xmat[self.lidar_site].reshape(3, 3)
        dirs = (self.local_dirs @ rot.T).astype(np.float64)
        dist = np.full(self.beams, -1.0)
        geomid = np.full(self.beams, -1, dtype=np.int32)
        # 라이다 자기 몸(하우징)은 뺀다. 다리·팔은 실기체처럼 보인다
        # MuJoCo 3.13부터 normal 인자가 들어갔다 (geomid와 dist 사이).
        # 필요 없으니 None
        mujoco.mj_multiRay(self.model, self.data, origin, dirs.flatten(),
                           None, True, int(self.lidar_body), geomid, dist,
                           None, self.beams, self.max_range)
        msg = LaserScan()
        msg.header.stamp = stamp
        msg.header.frame_id = 'lidar_frame'
        msg.angle_min, msg.angle_max = (
            -np.pi, np.pi * (1 - 2.0 / self.beams))
        msg.angle_increment = 2 * np.pi / self.beams
        msg.scan_time = self.scan_period
        msg.range_min, msg.range_max = 0.02, self.max_range
        msg.ranges = [float(r) if 0.0 <= r <= self.max_range
                      else float('inf') for r in dist]
        return msg


def main(argv: list[str] | None = None) -> int:
    """관절 궤적을 받아 MuJoCo를 실시간으로 돌린다.

    Args:
        argv: 명령줄 인자. None이면 ``sys.argv``를 쓴다.

    Returns:
        종료 코드. 항상 0.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mjcf', nargs='?', default=DEFAULT_MJCF)
    parser.add_argument('--config', type=pathlib.Path, default=DEFAULT_CONFIG)
    parser.add_argument('--topic', default=TOPIC_JOINT_TRAJECTORY)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--seconds', type=float, default=0.0,
                        help='0이면 창을 닫을 때까지')
    parser.add_argument('--no-sensors', action='store_true',
                        help='센서·시계·관절 상태를 내보내지 않는다')
    args = parser.parse_args(argv)

    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['mujoco']
    model = mujoco.MjModel.from_xml_path(args.mjcf)
    data = mujoco.MjData(model)
    data.ctrl[:] = stance_ctrl(model, cfg['stance'])

    state = {'indices': None, 'positions': None, 'count': 0}

    def joint_trajectory_callback(msg: JointTrajectory) -> None:
        """마지막 궤적 점을 액추에이터 목표로 저장한다."""
        if not msg.points:
            return
        # 순서는 첫 메시지에서 한 번만 찾는다
        if state['indices'] is None:
            state['indices'] = actuator_index(model, msg.joint_names)
            missing = [name for name, index
                       in zip(msg.joint_names, state['indices'])
                       if index is None]
            if missing:
                node.get_logger().warn(
                    f'MuJoCo에 없는 관절 {missing} — 무시한다')
        state['positions'] = msg.points[-1].positions
        state['count'] += 1

    rclpy.init()
    node = Node(NODE_NAME)
    viewer = None
    start = data.qpos[:2].copy()
    try:
        node.create_subscription(
            JointTrajectory, args.topic, joint_trajectory_callback, 10)
        sensors = (None if args.no_sensors
                   else SensorPublisher(node, model, data, cfg))
        print(f'{args.topic} 대기 중. gait_node를 띄우고 WASD를 누를 것',
              flush=True)

        if not args.headless:
            # `import mujoco.viewer`로 쓰면 함수 안에서 mujoco가 지역 이름이
            # 돼 위쪽 호출이 죽는다
            import mujoco.viewer as mj_viewer
            viewer = mj_viewer.launch_passive(model, data)
            viewer.cam.azimuth = CAMERA['azimuth']
            viewer.cam.elevation = CAMERA['elevation']
            viewer.cam.distance = CAMERA['distance']

        # 높이는 몸통(base_link)으로 잰다. 루트(base_footprint)는 발밑 기준
        # 프레임이라 공식 자세처럼 몸을 낮추면 지면 아래 값이 나와 주저앉은
        # 것처럼 보인다.
        base_body = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')

        def body_height() -> float:
            """몸통 높이 [m]. base_link가 없으면 루트 높이."""
            if base_body >= 0:
                return float(data.xpos[base_body][2])
            return float(data.qpos[2])

        last_draw = 0.0
        wall_start = time.time()
        last_report_wall = wall_start
        began = wall_start
        last_report_sim = 0.0
        while True:
            if viewer is not None and not viewer.is_running():
                break
            if args.seconds and time.time() - began > args.seconds:
                break

            rclpy.spin_once(node, timeout_sec=0.0)
            if state['positions'] is not None:
                for index, value in zip(state['indices'],
                                        state['positions']):
                    if index is not None:
                        data.ctrl[index] = value

            mujoco.mj_step(model, data)
            if sensors is not None:
                sensors.tick()
            # 매 스텝 그리면 초당 500번이 된다. 물리보다 그리기가 무거워져
            # 실시간의 5분의 1로 떨어진다. 사람 눈에는 60Hz면 충분하다.
            now = time.time()
            # 60Hz면 충분하다
            if viewer is not None and now - last_draw >= 1.0 / 60.0:
                last_draw = now
                # 카메라가 몸통을 따라간다. 안 따라가면 걷다가 화면 밖으로
                # 나간다
                viewer.cam.lookat[:] = data.qpos[:3]
                viewer.sync()

            # 벽시계에 맞춘다. 보행 노드가 벽시계로 50Hz를 쏘기 때문에,
            # 여기서 늦거나 빠르면 시뮬 안에서 걸음 속도가 그만큼 달라진다.
            behind = data.time - (time.time() - wall_start)
            if behind > 0:
                time.sleep(behind)

            if data.time - last_report_sim >= 2.0:
                # 실시간 계수는 구간별로 잰다. 누적으로 재면 창 띄우는 데
                # 걸린 시간이 계속 섞여서, 지금 잘 돌고 있어도 낮은 값이
                # 찍힌다.
                span = now - last_report_wall
                last_report_wall, last_report_sim = now, data.time
                moved = float(np.linalg.norm(data.qpos[:2] - start))
                print(f'{data.time:6.1f}s  몸통 높이 {body_height():.3f} m  '
                      f'이동 {moved:.3f} m  '
                      f'명령 {state["count"]}건  '
                      f'실시간계수 {2.0 / span:.2f}',
                      flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        moved = float(np.linalg.norm(data.qpos[:2] - start))
        print(f'끝. 이동 {moved:.3f} m, 받은 명령 {state["count"]}건',
              flush=True)
        if viewer is not None:
            viewer.close()
        node.destroy_node()
        # SIGTERM으로 끝나면 rclpy가 이미 내려가 있다
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
