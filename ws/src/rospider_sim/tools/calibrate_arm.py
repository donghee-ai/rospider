#!/usr/bin/env python3
"""공식 팔 IK 각도를 URDF 관절에 넣을 때의 부호를 실측으로 찾는다.

다리에서 했던 것과 같다 (`calibrate_signs.py`). 공식 `inverse_kinematics.so`가 낸 각도를
그대로 넣으면 그리퍼가 목표에서 15cm 어긋났다. 링크 길이는 맞으므로(공식 0.195·0.08·0.08·
0.052·0.115 ↔ URDF 0.199·0.080·0.081·0.050) 부호나 기준각 문제다.

**시뮬 자체를 자로 쓴다.** 조합마다 IK → 명령 → TF로 실제 그리퍼 위치를 읽어 오차를 잰다.

    python3 calibrate_arm.py            # 부호 8조합
    python3 calibrate_arm.py --check 1 -1 1   # 한 조합만 확인
"""
import argparse
import itertools
import json
import socket
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

TARGETS = [(0.16, 0.0, 0.05), (0.18, 0.0, 0.10), (0.14, 0.05, 0.08)]
ARM_BASE = (0.065, 0.0, 0.199)
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def ask_ik(target, pitch=-90.0):
    sock = socket.create_connection(('127.0.0.1', 5599), timeout=20)
    with sock, sock.makefile('rw') as stream:
        stream.write(json.dumps({'arm': list(target), 'pitch': pitch}) + '\n')
        stream.flush()
        return json.loads(stream.readline()).get('joints')


class Prober(Node):
    def __init__(self):
        super().__init__('arm_calibrator')
        self._pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def command(self, joints, seconds=2.0):
        message = JointTrajectory()
        message.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in joints]
        point.time_from_start = Duration(sec=int(seconds))
        message.points = [point]
        self._pub.publish(message)

    def tip(self):
        try:
            t = self._buffer.lookup_transform('base_footprint', 'gripper_link',
                                              rclpy.time.Time()).transform.translation
            return (t.x, t.y, t.z)
        except Exception:
            return None

    def measure(self, signs):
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
            want = tuple(a + b for a, b in zip(ARM_BASE, target))
            dist = sum((a - b) ** 2 for a, b in zip(tip, want)) ** 0.5
            rows.append((target, tip, dist))
            total += dist
        return total / len(TARGETS), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', nargs=3, type=int, help='joint2,3,4 부호만 확인')
    args = parser.parse_args()

    rclpy.init()
    node = Prober()
    node.spin(2.0)        # TF가 차기를 기다린다

    combos = ([(1, *args.check, 1)] if args.check else
              [(1, a, b, c, 1) for a, b, c in itertools.product((1, -1), repeat=3)])
    best = None
    for signs in combos:
        mean, rows = node.measure(signs)
        if mean is None:
            print(f'부호 {signs[1:4]} → 측정 실패')
            continue
        print(f'부호 {signs[1:4]} → 평균 오차 {mean * 1000:6.1f} mm', flush=True)
        if best is None or mean < best[0]:
            best = (mean, signs, rows)

    if best:
        print(f'\n가장 좋은 조합: joint2..4 부호 {best[1][1:4]}, 평균 오차 {best[0]*1000:.1f} mm')
        for target, tip, dist in best[2]:
            print(f'  목표 {target} → 실제 {tuple(round(v,3) for v in tip)}  오차 {dist*1000:.0f} mm')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
