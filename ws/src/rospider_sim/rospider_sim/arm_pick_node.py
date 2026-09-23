#!/usr/bin/env python3
"""팔로 블록을 집어 옮긴다. 역기구학은 **`arm_ik.py`(URDF 기준)**를 쓴다.

    목표 좌표(월드) ─→ 이 노드 ─→ /arm_controller/joint_trajectory
                          └→ /gripper_controller/joint_trajectory

공식 `inverse_kinematics.so`는 쓰지 않는다. 공식 모델과 URDF는 영점 자세부터 달라
부호를 어떻게 맞춰도 오차가 134 mm 밑으로 안 내려갔다 (`tools/calibrate_arm.py` 실측).
URDF 치수로 직접 푼 `arm_ik.py`는 같은 조건에서 **4.5 mm**다.

좌표는 어깨(joint2) 기준이다. 어깨는 몸통 기준 (0.065, 0, 0.2416)에 있다.
로봇이 +x를 향한다고 본다 — 방향까지 다루려면 TF로 바꿔야 한다.

    ros2 run rospider_sim arm_pick_node --ros-args -p target:="[1.42, 0.0, 0.2275]"
"""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
# URDF의 <mimic> 배율 그대로. Fortress에서는 mimic이 안 걸려 직접 명령한다
GRIPPER_JOINTS = ['r_joint', 'l_joint', 'l_in_joint', 'l_out_joint', 'r_in_joint', 'r_out_joint']
GRIPPER_SIGNS = [1.0, -1.0, -1.0, -1.0, -1.0, 1.0]
# 손끝이 아래를 볼 때 그리퍼의 월드 yaw = joint1 + WRIST_SIGN·joint5.
# 손목 축이 손끝 방향(아래)을 향해서 joint5를 +로 돌리면 위에서 볼 때 시계 방향이다
WRIST_SIGN = -1.0


def wrist_for(yaw, joint1):
    """그리퍼 yaw를 블록 yaw에 맞추는 joint5. 블록은 180° 돌려도 같으니 ±90° 안으로 접는다."""
    wrist = (yaw - joint1) / WRIST_SIGN
    return (wrist + math.pi / 2) % math.pi - math.pi / 2


from rospider_sim.arm_ik import SHOULDER_IN_BASE, solve


class ArmPick(Node):
    def __init__(self):
        super().__init__('rospider_arm_pick')
        self.declare_parameters('', [
            ('target', [1.42, 0.0, 0.2275]),     # 집을 것 (월드)
            ('place', [1.42, 0.12, 0.2275]),     # 놓을 곳 (월드)
            # 블록 긴 축의 yaw (rad, 월드). 손목을 돌려 그리퍼를 여기에 맞춘다.
            # 안 맞추면 어깨가 옆으로 돈 만큼(y 0.08이면 47°) 블록이 돌아간 채 놓인다
            ('target_yaw', 0.0),
            ('place_yaw', 0.0),
            ('approach_height', 0.03),           # 목표 위에서 접근하는 높이
            ('place_clearance', 0.003),          # 놓을 때 이만큼 띄워서 푼다. 딱 맞추면 아래 블록을 누른다
            # IK가 맞추는 건 손바닥(gripper_link)이다. 손가락 패드는 그보다 82 mm 아래에서
            # 닫힌다 (TF 실측: 손바닥 z 0.2723, 닫힌 패드 z 0.190). 그만큼 올려 잡는다.
            ('tool_offset', 0.082),
            # 열림값. +0.7이면 패드 간격 68 mm로 너무 벌어져 옆 블록을 친다 (바닥 블록이 23 mm 밀렸다).
            # 0.0이면 약 41 mm — 25 mm 블록에 충분하다
            ('grip_open', 0.0),
            # 닫힘값. 패드 간격이 +0.7에서 68 mm, -0.5에서 22 mm다 (TF 실측).
            # 젠가 블록 폭이 25 mm다. 위치 제어라 쥐는 힘을 못 주므로 더 깊이 명령해
            # 계속 밀어붙이게 한다 (-0.62). 마찰은 xacro에서 올렸다.
            ('grip_close', -0.62),
            ('tip_pitch', math.pi),              # 손끝 방향. π면 똑바로 아래
            ('move_seconds', 2.5),
            # /odom이 없거나 믿기 어려울 때 로봇 위치를 직접 준다. 빈 값이면 /odom을 쓴다
            ('robot_xy', [0.0, 0.0]),
            # 서 있을 때 base_footprint가 바닥에서 뜬 높이 (m). 어깨는 base_footprint 기준
            # 0.2416 위라 월드 높이는 이 값을 더해야 한다. Gazebo 참값으로 잰 0.065
            # (공식 기본 자세, 발끝 z −70 mm). 빼먹으면 손이 블록 6.5 cm 위에서 닫히고,
            # 파지 보조가 그 간격 그대로 블록을 붙여 들고 다닌다 — 높이는 우연히 맞지만
            # 손끝 각도가 바뀔 때마다 그 6.5 cm 지렛대가 돌아 놓는 자리가 2~3 cm 밀렸다
            ('base_height', 0.065),
            ('use_odom', True),
            # 파지 보조: 잡는 순간 손목과 이 모델을 고정한다 (DetachableJoint). 빈 값이면 안 쓴다
            ('grasp_model', 'jenga_1'),
            ('all_models', ['jenga_0', 'jenga_1', 'jenga_2']),
        ])
        p = self.get_parameter
        self._approach = p('approach_height').value
        self._tool = p('tool_offset').value
        self._clearance = p('place_clearance').value
        self._open = p('grip_open').value
        self._close = p('grip_close').value
        self._pitch = p('tip_pitch').value
        self._seconds = p('move_seconds').value
        self._base_height = p('base_height').value
        self._yaw_in = p('target_yaw').value
        self._yaw_out = p('place_yaw').value

        self._arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._grip_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self._grasp_model = p('grasp_model').value
        self._assist = {}
        for model in p('all_models').value:
            self._assist[model] = (
                self.create_publisher(Empty, f'/rospider/{model}/attach', 10),
                self.create_publisher(Empty, f'/rospider/{model}/detach', 10))
        self._robot_xy = None
        self._fixed_xy = list(p('robot_xy').value)
        if p('use_odom').value:
            self.create_subscription(Odometry, '/odom', self._on_odom, 10)

    def _on_odom(self, msg):
        self._robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def to_arm_frame(self, world, robot_xy):
        """월드 좌표를 어깨 기준으로. 로봇이 +x를 향한다고 본다."""
        return (world[0] - robot_xy[0] - SHOULDER_IN_BASE[0],
                world[1] - robot_xy[1] - SHOULDER_IN_BASE[1],
                world[2] - self._base_height - SHOULDER_IN_BASE[2])

    def move_arm(self, target_world, robot_xy, yaw=0.0):
        # 손가락 패드를 목표에 보낸다. 공구 길이는 IK 안에서 마지막 링크에 붙인다.
        # 손목(joint5)은 공구 축으로 돌아 패드 위치를 안 바꾸므로 나중에 따로 정한다
        local = self.to_arm_frame(target_world, robot_xy)
        joints, pitch = solve(local, self._pitch, tool=self._tool)
        if joints:
            joints = list(joints[:4]) + [wrist_for(yaw, joints[0])]
        if not joints:
            self.get_logger().warn(
                f'해 없음: 월드 {[round(v,3) for v in target_world]} → 팔 기준 {[round(v,3) for v in local]}')
            return False
        message = JointTrajectory()
        message.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints]
        point.time_from_start = Duration(sec=int(self._seconds),
                                         nanosec=int((self._seconds % 1) * 1e9))
        message.points = [point]
        self._arm_pub.publish(message)
        self.get_logger().info(
            f'팔 → {[round(v,3) for v in local]} 손끝각 {math.degrees(pitch):.0f}° '
            f'(관절 {[round(v,2) for v in joints]})')
        return True

    def grip(self, value):
        message = JointTrajectory()
        message.joint_names = GRIPPER_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(value) * sign for sign in GRIPPER_SIGNS]
        point.time_from_start = Duration(sec=1)
        message.points = [point]
        self._grip_pub.publish(message)

    def attach(self, on):
        if not self._grasp_model or self._grasp_model not in self._assist:
            return
        pub = self._assist[self._grasp_model][0 if on else 1]
        for _ in range(3):              # 브리지가 늦게 붙어도 받도록 몇 번 보낸다
            pub.publish(Empty())
            self.wait(0.1)

    def release_all(self):
        """플러그인은 붙은 채로 시작한다. 시작할 때 전부 푼다."""
        for _, detach in self._assist.values():
            for _ in range(3):
                detach.publish(Empty())
                self.wait(0.1)

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self, target, place):
        # 로봇 위치를 알아야 팔 기준 좌표를 만든다. /odom이 없으면 원점으로 본다
        self.wait(2.0)
        self.release_all()
        robot_xy = self._robot_xy or self._fixed_xy
        self.get_logger().info(f'로봇 위치 {[round(v,3) for v in robot_xy]}')

        above = [target[0], target[1], target[2] + self._approach]
        place = [place[0], place[1], place[2] + self._clearance]
        above_place = [place[0], place[1], place[2] + self._approach]

        yaw_in, yaw_out = self._yaw_in, self._yaw_out
        steps = [
            ('블록 위로', lambda: self.move_arm(above, robot_xy, yaw_in)),
            ('그리퍼 열기', lambda: self.grip(self._open) or True),
            ('내려가기', lambda: self.move_arm(target, robot_xy, yaw_in)),
            # 먼저 손가락을 닫아 블록을 가운데로 모은 뒤에 고정한다.
            # 동시에 하면 치우친 채로 붙어 놓을 때 수 cm 어긋난다 (48 mm 실측)
            ('잡기', lambda: (self.grip(self._close), self.wait(1.5), self.attach(True)) and True),
            ('들어올리기', lambda: self.move_arm(above, robot_xy, yaw_in)),
            ('옮길 곳 위로', lambda: self.move_arm(above_place, robot_xy, yaw_out)),
            ('내려놓기', lambda: self.move_arm(place, robot_xy, yaw_out)),
            ('놓기', lambda: (self.attach(False), self.grip(self._open)) and True),
            ('물러나기', lambda: self.move_arm(above_place, robot_xy, yaw_out)),
        ]
        for name, action in steps:
            self.get_logger().info(f'— {name}')
            if action() is False:
                self.get_logger().error(f'{name}에서 실패. 중단')
                return False
            self.wait(self._seconds + 0.5)
        self.get_logger().info('완료')
        return True


def selftest():
    # 어깨가 안 돌았으면 손목도 0, 어깨가 돈 만큼 손목이 되돌린다, 90° 층은 ±90°로 접힌다
    assert abs(wrist_for(0.0, 0.0)) < 1e-9
    assert abs(wrist_for(0.0, -0.8) - 0.8 / WRIST_SIGN) < 1e-9
    assert abs(abs(wrist_for(math.pi / 2, 0.0)) - math.pi / 2) < 1e-9
    assert abs(wrist_for(math.pi, 0.0)) < 1e-9          # 180° 돌린 블록은 같은 블록
    print('selftest OK')


def main():
    if '--selftest' in __import__('sys').argv:
        return selftest()
    rclpy.init()
    node = ArmPick()
    target = list(node.get_parameter('target').value)
    place = list(node.get_parameter('place').value)
    ok = node.run(target, place)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
