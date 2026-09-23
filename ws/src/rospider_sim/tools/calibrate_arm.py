#!/usr/bin/env python3
"""공식 팔 IK 각도를 URDF 관절에 넣을 때의 부호를 실측으로 찾는다.

다리에서 했던 것과 같다 (`calibrate_signs.py`). 공식
`inverse_kinematics.so`가 낸 각도를 그대로 넣으면 그리퍼가 목표에서
15cm 어긋났다. 링크 길이는 맞으므로(공식 0.195·0.08·0.08·0.052·0.115 ↔
URDF 0.199·0.080·0.081·0.050) 부호나 기준각 문제다.

**시뮬 자체를 자로 쓴다.** 조합마다 IK → 명령 → TF로 실제 그리퍼 위치를
읽어 오차를 잰다.

    python3 calibrate_arm.py            # 부호 8조합
    python3 calibrate_arm.py --check 1 -1 1   # 한 조합만 확인
"""
import argparse
import itertools
import json
import socket
import sys
import time
from collections.abc import Sequence
from typing import Final

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

Point3 = tuple[float, float, float]

TOPIC_ARM_TRAJECTORY: Final[str] = '/arm_controller/joint_trajectory'
IK_HOST: Final[str] = '127.0.0.1'
IK_PORT: Final[int] = 5599
IK_TIMEOUT_SEC: Final[float] = 20

TARGETS: Final[list[Point3]] = [
    (0.16, 0.0, 0.05), (0.18, 0.0, 0.10), (0.14, 0.05, 0.08),
]
ARM_BASE: Final[Point3] = (0.065, 0.0, 0.199)
ARM_JOINTS: Final[list[str]] = [
    'joint1', 'joint2', 'joint3', 'joint4', 'joint5',
]


def ask_ik(target: Point3, pitch: float = -90.0) -> list[float] | None:
    """IK 서버에 팔 끝 목표를 물어 관절 각도를 받는다.

    Args:
        target: 팔 베이스 기준 목표 (x, y, z) [m].
        pitch: 손끝 피치 [도].

    Returns:
        관절 5개 각도 [rad]. 해가 없으면 None.
    """
    sock = socket.create_connection((IK_HOST, IK_PORT),
                                    timeout=IK_TIMEOUT_SEC)
    with sock, sock.makefile('rw') as stream:
        stream.write(json.dumps({'arm': list(target), 'pitch': pitch}) + '\n')
        stream.flush()
        return json.loads(stream.readline()).get('joints')


class ArmCalibratorNode(Node):
    """팔에 각도를 명령하고 TF로 그리퍼 위치를 읽는 노드."""

    def __init__(self) -> None:
        super().__init__('arm_calibrator')
        self._pub = self.create_publisher(
            JointTrajectory, TOPIC_ARM_TRAJECTORY, 10)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)

    def spin(self, seconds: float) -> None:
        """주어진 시간 동안 콜백을 돌린다.

        Args:
            seconds: 돌릴 시간 [s].
        """
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def command(self, joints: Sequence[float], seconds: float = 2.0) -> None:
        """팔 관절 목표 각도를 궤적 한 점으로 보낸다.

        Args:
            joints: 관절 5개 목표 각도 [rad].
            seconds: 도달 시간 [s] (정수 초로 잘린다).
        """
        message = JointTrajectory()
        message.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints]
        point.time_from_start = Duration(sec=int(seconds))
        message.points = [point]
        self._pub.publish(message)

    def tip(self) -> Point3 | None:
        """base_footprint 기준 그리퍼 위치를 읽는다.

        Returns:
            (x, y, z) [m]. TF를 아직 못 받았으면 None.
        """
        try:
            translation = self._buffer.lookup_transform(
                'base_footprint', 'gripper_link', Time(),
            ).transform.translation
            return (translation.x, translation.y, translation.z)
        except Exception:
            return None

    def measure(
        self,
        signs: Sequence[int],
    ) -> tuple[float | None, list[tuple[Point3, Point3, float]]]:
        """부호 조합 하나로 모든 목표를 재서 평균 오차를 낸다.

        Args:
            signs: 관절 5개에 곱할 부호.

        Returns:
            (평균 오차 [m], [(목표, 실제 위치, 오차)...]). 측정이 실패하면
            (None, []).
        """
        total, rows = 0.0, []
        for target in TARGETS:
            joints = ask_ik(target)
            if not joints:
                return None, []
            self.command([s * j for s, j in zip(signs, joints)])
            self.spin(3.0)
            tip = self.tip()
            if tip is None:
                return None, []
            goal = tuple(a + b for a, b in zip(ARM_BASE, target))
            distance = sum((a - b) ** 2 for a, b in zip(tip, goal)) ** 0.5
            rows.append((target, tip, distance))
            total += distance
        return total / len(TARGETS), rows


def main() -> int:
    """부호 조합을 차례로 재고 가장 좋은 조합을 출력한다.

    Returns:
        종료 코드 (항상 0).
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', nargs=3, type=int,
                        help='joint2,3,4 부호만 확인')
    args = parser.parse_args()

    rclpy.init()
    node = ArmCalibratorNode()
    try:
        node.spin(2.0)        # TF가 차기를 기다린다

        if args.check:
            combos = [(1, *args.check, 1)]
        else:
            combos = [(1, *middle, 1)
                      for middle in itertools.product((1, -1), repeat=3)]
        best = None
        for signs in combos:
            mean, rows = node.measure(signs)
            if mean is None:
                print(f'부호 {signs[1:4]} → 측정 실패')
                continue
            print(f'부호 {signs[1:4]} → 평균 오차 {mean * 1000:6.1f} mm',
                  flush=True)
            if best is None or mean < best[0]:
                best = (mean, signs, rows)

        if best:
            print(f'\n가장 좋은 조합: joint2..4 부호 {best[1][1:4]}, '
                  f'평균 오차 {best[0] * 1000:.1f} mm')
            for target, tip, distance in best[2]:
                rounded = tuple(round(v, 3) for v in tip)
                print(f'  목표 {target} → 실제 {rounded}  '
                      f'오차 {distance * 1000:.0f} mm')
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
