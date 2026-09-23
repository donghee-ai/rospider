#!/usr/bin/env python3
"""팔로 블록을 집어 옮긴다. 역기구학은 **`arm_ik.py`(URDF 기준)**를 쓴다.

    목표 좌표(월드) ─→ 이 노드 ─→ /arm_controller/joint_trajectory
                          └→ /gripper_controller/joint_trajectory

공식 `inverse_kinematics.so`는 쓰지 않는다. 공식 모델과 URDF는 영점 자세부터
달라 부호를 어떻게 맞춰도 오차가 134 mm 밑으로 안 내려갔다
(`tools/calibrate_arm.py` 실측). URDF 치수로 직접 푼 `arm_ik.py`는 같은
조건에서 **4.5 mm**다.

좌표는 어깨(joint2) 기준이다. 어깨는 몸통 기준 (0.065, 0, 0.2416)에 있다.
로봇이 +x를 향한다고 본다 — 방향까지 다루려면 TF로 바꿔야 한다.

    ros2 run rospider_sim arm_pick_node --ros-args \\
        -p target:="[1.42, 0.0, 0.2275]"
"""
import math
import sys
import time
from collections.abc import Callable, Sequence
from typing import Final

import rclpy
from builtin_interfaces.msg import Duration
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rospider_sim.arm_ik import SHOULDER_IN_BASE, Point, solve

NODE_NAME: Final[str] = 'arm_pick_node'
# ros2_control·EKF 표준 이름 그대로 (규칙.md 3부 예외)
TOPIC_ARM_TRAJECTORY: Final[str] = '/arm_controller/joint_trajectory'
TOPIC_GRIPPER_TRAJECTORY: Final[str] = '/gripper_controller/joint_trajectory'
TOPIC_ODOM: Final[str] = '/odom'
# 파지 보조 (Gazebo DetachableJoint). 우리가 만든 토픽이라 /rospider/ 아래
TOPIC_ATTACH: Final[str] = '/rospider/{model}/attach'
TOPIC_DETACH: Final[str] = '/rospider/{model}/detach'

ARM_JOINTS: Final[list[str]] = [
    'joint1', 'joint2', 'joint3', 'joint4', 'joint5'
]
# URDF의 <mimic> 배율 그대로. Fortress에서는 mimic이 안 걸려 직접 명령한다
GRIPPER_JOINTS: Final[list[str]] = [
    'r_joint', 'l_joint', 'l_in_joint', 'l_out_joint', 'r_in_joint',
    'r_out_joint'
]
GRIPPER_SIGNS: Final[list[float]] = [1.0, -1.0, -1.0, -1.0, -1.0, 1.0]
# 손끝이 아래를 볼 때 그리퍼의 월드 yaw = joint1 + WRIST_SIGN·joint5.
# 손목 축이 손끝 방향(아래)을 향해서 joint5를 +로 돌리면 위에서 볼 때
# 시계 방향이다
WRIST_SIGN: Final[float] = -1.0


def wrist_for(yaw: float, joint1: float) -> float:
    """그리퍼 yaw를 블록 yaw에 맞추는 joint5를 구한다.

    블록은 180° 돌려도 같으니 ±90° 안으로 접는다.

    Args:
        yaw: 맞출 블록 긴 축의 월드 yaw [rad].
        joint1: 어깨 회전 [rad].

    Returns:
        joint5 [rad], [−π/2, π/2).
    """
    wrist = (yaw - joint1) / WRIST_SIGN
    return (wrist + math.pi / 2) % math.pi - math.pi / 2


def seconds_to_duration(seconds: float) -> Duration:
    """초를 ROS Duration으로 바꾼다."""
    return Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))


def rounded(values: Sequence[float], digits: int = 3) -> list[float]:
    """로그용으로 반올림한다."""
    return [round(v, digits) for v in values]


class ArmPickNode(Node):
    """블록 하나를 집어 정한 자리에 놓는 노드.

    `run()`이 9단계(접근 → 열기 → 하강 → 잡기 → 들기 → 이동 → 하강 →
    놓기 → 후퇴)를 차례로 실행한다.
    """

    def __init__(self) -> None:
        super().__init__(NODE_NAME)

        # ── 1) 파라미터 ──
        self.declare_parameters('', [
            ('target', [1.42, 0.0, 0.2275]),  # 집을 것 (월드)
            ('place', [1.42, 0.12, 0.2275]),  # 놓을 곳 (월드)
            # 블록 긴 축의 yaw (rad, 월드). 손목을 돌려 그리퍼를 여기에
            # 맞춘다. 안 맞추면 어깨가 옆으로 돈 만큼(y 0.08이면 47°) 블록이
            # 돌아간 채 놓인다
            ('target_yaw', 0.0),
            ('place_yaw', 0.0),
            ('approach_height', 0.03),  # 목표 위에서 접근하는 높이
            # 놓을 때 이만큼 띄워서 푼다. 딱 맞추면 아래 블록을 누른다
            ('place_clearance', 0.003),
            # IK가 맞추는 건 손바닥(gripper_link)이다. 손가락 패드는 그보다
            # 82 mm 아래에서 닫힌다 (TF 실측: 손바닥 z 0.2723, 닫힌 패드
            # z 0.190). 그만큼 올려 잡는다.
            ('tool_offset', 0.082),
            # 열림값. +0.7이면 패드 간격 68 mm로 너무 벌어져 옆 블록을 친다
            # (바닥 블록이 23 mm 밀렸다). 0.0이면 약 41 mm — 25 mm 블록에
            # 충분하다
            ('grip_open', 0.0),
            # 닫힘값. 패드 간격이 +0.7에서 68 mm, -0.5에서 22 mm다 (TF 실측).
            # 젠가 블록 폭이 25 mm다. 위치 제어라 쥐는 힘을 못 주므로 더 깊이
            # 명령해 계속 밀어붙이게 한다 (-0.62). 마찰은 xacro에서 올렸다.
            ('grip_close', -0.62),
            ('tip_pitch', math.pi),  # 손끝 방향. π면 똑바로 아래
            ('move_seconds', 2.5),
            # /odom이 없거나 믿기 어려울 때 로봇 위치를 직접 준다
            ('robot_xy', [0.0, 0.0]),
            # 서 있을 때 base_footprint가 바닥에서 뜬 높이 (m). 어깨는
            # base_footprint 기준 0.2416 위라 월드 높이는 이 값을 더해야 한다.
            # Gazebo 참값으로 잰 0.065 (공식 기본 자세, 발끝 z −70 mm).
            # 빼먹으면 손이 블록 6.5 cm 위에서 닫히고, 파지 보조가 그 간격
            # 그대로 블록을 붙여 들고 다닌다 — 높이는 우연히 맞지만 손끝
            # 각도가 바뀔 때마다 그 6.5 cm 지렛대가 돌아 놓는 자리가 2~3 cm
            # 밀렸다
            ('base_height', 0.065),
            ('use_odom', True),
            # 파지 보조: 잡는 순간 손목과 이 모델을 고정한다
            # (DetachableJoint). 빈 값이면 안 쓴다
            ('grasp_model', 'jenga_1'),
            ('all_models', ['jenga_0', 'jenga_1', 'jenga_2']),
        ])
        param = self.get_parameter
        self._approach = param('approach_height').value
        self._tool = param('tool_offset').value
        self._clearance = param('place_clearance').value
        self._open = param('grip_open').value
        self._close = param('grip_close').value
        self._pitch = param('tip_pitch').value
        self._seconds = param('move_seconds').value
        self._base_height = param('base_height').value
        self._yaw_in = param('target_yaw').value
        self._yaw_out = param('place_yaw').value
        self._grasp_model = param('grasp_model').value
        self._fixed_xy = list(param('robot_xy').value)
        is_odom_used = param('use_odom').value

        # ── 2) 상태 ──
        self._robot_xy: tuple[float, float] | None = None

        # ── 3) Pub / Sub ──
        self._arm_pub = self.create_publisher(
            JointTrajectory, TOPIC_ARM_TRAJECTORY, 10)
        self._grip_pub = self.create_publisher(
            JointTrajectory, TOPIC_GRIPPER_TRAJECTORY, 10)
        self._assist = {}
        for model in param('all_models').value:
            self._assist[model] = (
                self.create_publisher(
                    Empty, TOPIC_ATTACH.format(model=model), 10),
                self.create_publisher(
                    Empty, TOPIC_DETACH.format(model=model), 10))
        if is_odom_used:
            self._odom_sub = self.create_subscription(
                Odometry, TOPIC_ODOM, self.odom_callback, 10)

    def odom_callback(self, msg: Odometry) -> None:
        """로봇 위치(x, y)를 저장한다."""
        position = msg.pose.pose.position
        self._robot_xy = (position.x, position.y)

    def to_arm_frame(
        self, world: Sequence[float], robot_xy: Sequence[float]
    ) -> Point:
        """월드 좌표를 어깨 기준으로 바꾼다. 로봇이 +x를 향한다고 본다."""
        return (world[0] - robot_xy[0] - SHOULDER_IN_BASE[0],
                world[1] - robot_xy[1] - SHOULDER_IN_BASE[1],
                world[2] - self._base_height - SHOULDER_IN_BASE[2])

    def move_arm(
        self,
        target_world: Sequence[float],
        robot_xy: Sequence[float],
        yaw: float = 0.0,
    ) -> bool:
        """손가락 패드를 월드 목표로 보낸다.

        공구 길이는 IK 안에서 마지막 링크에 붙인다. 손목(joint5)은 공구
        축으로 돌아 패드 위치를 안 바꾸므로 나중에 따로 정한다.

        Args:
            target_world: 패드가 갈 월드 좌표 [m].
            robot_xy: 로봇 월드 위치 [m].
            yaw: 맞출 블록 긴 축의 월드 yaw [rad].

        Returns:
            해를 찾아 명령했으면 True.
        """
        local = self.to_arm_frame(target_world, robot_xy)
        joints, pitch = solve(local, self._pitch, tool=self._tool)
        if not joints:
            self.get_logger().warn(f'해 없음: 월드 {rounded(target_world)} '
                                   f'→ 팔 기준 {rounded(local)}')
            return False
        joints = list(joints[:4]) + [wrist_for(yaw, joints[0])]
        message = JointTrajectory()
        message.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints]
        point.time_from_start = seconds_to_duration(self._seconds)
        message.points = [point]
        self._arm_pub.publish(message)
        self.get_logger().info(
            f'팔 → {rounded(local)} 손끝각 {math.degrees(pitch):.0f}° '
            f'(관절 {rounded(joints, 2)})')
        return True

    def grip(self, value: float) -> None:
        """그리퍼를 연다(+)·닫는다(−). 손가락 6개에 부호를 붙여 보낸다."""
        message = JointTrajectory()
        message.joint_names = GRIPPER_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(value) * sign for sign in GRIPPER_SIGNS]
        point.time_from_start = Duration(sec=1)
        message.points = [point]
        self._grip_pub.publish(message)

    def attach(self, is_on: bool) -> None:
        """파지 보조를 붙이거나(True) 푼다(False)."""
        if not self._grasp_model or self._grasp_model not in self._assist:
            return
        pub = self._assist[self._grasp_model][0 if is_on else 1]
        for _ in range(3):  # 브리지가 늦게 붙어도 받도록 몇 번 보낸다
            pub.publish(Empty())
            self.wait(0.1)

    def release_all(self) -> None:
        """파지 보조를 전부 푼다. 플러그인은 붙은 채로 시작한다."""
        for _, detach in self._assist.values():
            for _ in range(3):
                detach.publish(Empty())
                self.wait(0.1)

    def wait(self, seconds: float) -> None:
        """콜백을 돌리면서 기다린다."""
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self, target: Sequence[float], place: Sequence[float]) -> bool:
        """블록 하나를 집어 옮긴다.

        Args:
            target: 집을 블록 중심 월드 좌표 [m].
            place: 놓을 자리 블록 중심 월드 좌표 [m].

        Returns:
            9단계를 모두 마쳤으면 True.
        """
        # 로봇 위치를 알아야 팔 기준 좌표를 만든다. /odom이 없으면 고정값
        self.wait(2.0)
        self.release_all()
        robot_xy = self._robot_xy or self._fixed_xy
        self.get_logger().info(f'로봇 위치 {rounded(robot_xy)}')

        above = [target[0], target[1], target[2] + self._approach]
        place = [place[0], place[1], place[2] + self._clearance]
        above_place = [place[0], place[1], place[2] + self._approach]

        yaw_in, yaw_out = self._yaw_in, self._yaw_out

        def grasp() -> bool:
            # 먼저 손가락을 닫아 블록을 가운데로 모은 뒤에 고정한다.
            # 동시에 하면 치우친 채로 붙어 놓을 때 수 cm 어긋난다 (48 mm 실측)
            self.grip(self._close)
            self.wait(1.5)
            self.attach(True)
            return True

        def release() -> bool:
            self.attach(False)
            self.grip(self._open)
            return True

        def open_gripper() -> bool:
            self.grip(self._open)
            return True

        steps: list[tuple[str, Callable[[], bool]]] = [
            ('블록 위로', lambda: self.move_arm(above, robot_xy, yaw_in)),
            ('그리퍼 열기', open_gripper),
            ('내려가기', lambda: self.move_arm(target, robot_xy, yaw_in)),
            ('잡기', grasp),
            ('들어올리기', lambda: self.move_arm(above, robot_xy, yaw_in)),
            ('옮길 곳 위로',
             lambda: self.move_arm(above_place, robot_xy, yaw_out)),
            ('내려놓기', lambda: self.move_arm(place, robot_xy, yaw_out)),
            ('놓기', release),
            ('물러나기', lambda: self.move_arm(above_place, robot_xy, yaw_out)),
        ]
        for name, action in steps:
            self.get_logger().info(f'— {name}')
            if not action():
                self.get_logger().error(f'{name}에서 실패. 중단')
                return False
            self.wait(self._seconds + 0.5)
        self.get_logger().info('완료')
        return True


def selftest() -> None:
    """손목 계산이 맞는지 본다."""
    # 어깨가 안 돌았으면 손목도 0
    assert abs(wrist_for(0.0, 0.0)) < 1e-9
    # 어깨가 돈 만큼 손목이 되돌린다
    assert abs(wrist_for(0.0, -0.8) - 0.8 / WRIST_SIGN) < 1e-9
    # 90° 층은 ±90°로 접힌다
    assert abs(abs(wrist_for(math.pi / 2, 0.0)) - math.pi / 2) < 1e-9
    # 180° 돌린 블록은 같은 블록
    assert abs(wrist_for(math.pi, 0.0)) < 1e-9
    print('selftest OK')


def main(args: list[str] | None = None) -> int:
    """노드 진입점. 9단계를 다 마치면 0, 실패하면 1을 돌려준다."""
    if '--selftest' in sys.argv:
        selftest()
        return 0
    rclpy.init(args=args)
    node = ArmPickNode()
    is_done = False
    try:
        target = list(node.get_parameter('target').value)
        place = list(node.get_parameter('place').value)
        is_done = node.run(target, place)
    except KeyboardInterrupt:
        node.get_logger().info('중단')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if is_done else 1


if __name__ == '__main__':
    sys.exit(main())
