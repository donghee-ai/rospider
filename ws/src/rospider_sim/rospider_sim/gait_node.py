#!/usr/bin/env python3
"""삼각보행으로 다리 18축을 움직이는 노드.

역기구학은 **공식 `kinematics.so`를 그대로 쓴다.** 그 바이너리가 aarch64 전용이라
ARM64 컨테이너에서 `ik_server.py`를 띄워 두고 TCP로 물어본다 (tools/ik_server.py 참고).
보행 궤적(어느 발을 언제 들고 어디로 옮길지)만 여기서 만든다.

    /cmd_vel (Twist) ─→ 이 노드 ─→ /leg_controller/joint_trajectory

값은 전부 config/gait.yaml에 있다. 코드에 좌표나 임계값을 박지 않는다.
"""
import json
import math
import socket

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class IKClient:
    """ARM64 컨테이너에서 도는 공식 IK 서버와 이야기한다."""

    def __init__(self, host, port, timeout=1.0):
        self._address = (host, port)
        self._timeout = timeout
        self._stream = None

    def _connect(self):
        sock = socket.create_connection(self._address, timeout=self._timeout)
        sock.settimeout(self._timeout)
        self._stream = sock.makefile('rw')

    def solve(self, feet_mm):
        """발끝 좌표 6개(mm) → 관절 각도 6묶음(rad). 실패하면 None."""
        for attempt in (1, 2):          # 끊겼으면 한 번 다시 잇는다
            try:
                if self._stream is None:
                    self._connect()
                self._stream.write(json.dumps({'legs': feet_mm}) + '\n')
                self._stream.flush()
                reply = json.loads(self._stream.readline())
                return reply.get('angles')
            except Exception:
                self._stream = None
                if attempt == 2:
                    return None
        return None


class GaitNode(Node):
    def __init__(self):
        super().__init__('rospider_gait')

        self.declare_parameters('', [
            ('ik_host', '127.0.0.1'),
            ('ik_port', 5599),
            ('rate_hz', 50.0),
            ('cycle_seconds', 1.6),
            ('step_length_mm_per_mps', 700.0),
            ('step_height_mm', 25.0),
            ('max_step_mm', 45.0),
            ('turn_gain', 1.0),
            ('joint_signs', [1.0, 1.0, 1.0]),
            ('stance_feet_mm', [
                163.6, 140.805, -70.0,      # 1 LF
                0.0, 183.535, -70.0,        # 2 LM
                -163.6, 140.805, -70.0,     # 3 LR
                -163.6, -140.805, -70.0,    # 4 RR
                0.0, -183.535, -70.0,       # 5 RM
                163.6, -140.805, -70.0,     # 6 RF
            ]),
            ('leg_names', ['LF', 'LM', 'LR', 'RR', 'RM', 'RF']),
            ('tripod_a', [0, 2, 4]),        # 공식 번호 1,3,5 → LF, LR, RM
        ])

        p = self.get_parameter
        self._rate = p('rate_hz').value
        self._cycle = p('cycle_seconds').value
        self._step_scale = p('step_length_mm_per_mps').value
        self._lift = p('step_height_mm').value
        self._max_step = p('max_step_mm').value
        self._turn_gain = p('turn_gain').value
        self._signs = list(p('joint_signs').value)
        flat = list(p('stance_feet_mm').value)
        self._stance = [flat[i:i + 3] for i in range(0, 18, 3)]
        self._leg_names = list(p('leg_names').value)
        self._tripod_a = set(p('tripod_a').value)

        self._ik = IKClient(p('ik_host').value, int(p('ik_port').value))
        self._cmd = Twist()
        self._phase = 0.0
        self._warned = False

        self._joint_names = []
        for leg in self._leg_names:
            self._joint_names += [f'coxa_{leg}_joint', f'femur_{leg}_joint', f'tibla_{leg}_joint']

        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self._pub = self.create_publisher(JointTrajectory, '/leg_controller/joint_trajectory', 10)
        self.create_timer(1.0 / self._rate, self._tick)
        self.get_logger().info('보행 노드 시작. /cmd_vel 대기')

    def _on_cmd(self, msg):
        self._cmd = msg

    def _foot_targets(self):
        """지금 위상에서 각 다리의 발끝 목표를 만든다.

        멈춰 있으면 기본 자세 그대로다. 명령이 있으면 삼각보행으로 절반씩 번갈아 든다.
        """
        vx, vy, wz = self._cmd.linear.x, self._cmd.linear.y, self._cmd.angular.z
        moving = abs(vx) > 1e-3 or abs(vy) > 1e-3 or abs(wz) > 1e-3
        feet = []
        for index, (x0, y0, z0) in enumerate(self._stance):
            if not moving:
                feet.append([x0, y0, z0])
                continue

            # A조와 B조는 위상이 반 바퀴 어긋난다
            phase = self._phase if index in self._tripod_a else (self._phase + 0.5) % 1.0
            swing = phase < 0.5
            # 스윙이면 뒤→앞, 스탠스면 앞→뒤로 천천히 민다
            travel = (phase / 0.5) - 0.5 if swing else 0.5 - ((phase - 0.5) / 0.5)

            # 보폭을 다리가 닿는 범위로 자른다. 안 자르면 큰 명령에서 IK가 도달 불가를
            # 내고 그 주기를 통째로 건너뛰어, 빠르게 걷기는커녕 제자리에 선다.
            step_x = max(-self._max_step, min(self._max_step, vx * self._step_scale))
            step_y = max(-self._max_step, min(self._max_step, vy * self._step_scale))
            dx = step_x * travel
            dy = step_y * travel
            # 제자리 회전은 발끝을 몸체 중심 둘레로 접선 방향으로 민다.
            # 한 주기에 몸이 wz × 주기 만큼 돌려면 발끝은 **자기 반경 × 그 각도**만큼 움직여야 한다.
            # 예전엔 반경을 안 곱하고 고정 배율(60 mm/rad/s)을 썼다 — 필요한 양의 1/5이라
            # 회전이 명령의 5%밖에 안 됐다 (Nav2가 목표에 못 간 원인). turn_gain은 미세 조정용이다
            radius = math.hypot(x0, y0)
            if radius > 1e-6:
                tangent = (-y0 / radius, x0 / radius)
                arc = wz * self._cycle * radius * self._turn_gain      # mm
                dx += tangent[0] * arc * travel
                dy += tangent[1] * arc * travel

            dz = self._lift * math.sin(math.pi * phase / 0.5) if swing else 0.0
            feet.append([x0 + dx, y0 + dy, z0 + dz])
        return feet, moving

    def _tick(self):
        feet, moving = self._foot_targets()
        angles = self._ik.solve(feet)
        if angles is None:
            if not self._warned:
                self.get_logger().warn('IK 서버에 연결할 수 없다. tools/ik_server.py가 떠 있는지 볼 것')
                self._warned = True
            return
        self._warned = False

        positions = []
        for leg_angles in angles:
            if leg_angles is None:       # 도달 불가. 이번 주기는 건너뛴다
                return
            positions += [s * a for s, a in zip(self._signs, leg_angles)]

        message = JointTrajectory()
        message.joint_names = self._joint_names
        point = JointTrajectoryPoint()
        point.positions = positions
        step = 1.0 / self._rate
        point.time_from_start = Duration(sec=0, nanosec=int(step * 2e9))   # 여유 2배
        message.points = [point]
        self._pub.publish(message)

        if moving:
            self._phase = (self._phase + (1.0 / self._rate) / self._cycle) % 1.0


def main():
    rclpy.init()
    node = GaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
