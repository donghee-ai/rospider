#!/usr/bin/env python3
"""삼각보행으로 다리 18축을 움직이는 노드.

역기구학은 **공식 `kinematics.so`를 그대로 쓴다.** 그 바이너리가 aarch64
전용이라 ARM64 컨테이너에서 `ik_server.py`를 띄워 두고 TCP로 물어본다
(tools/ik_server.py 참고). 보행 궤적(어느 발을 언제 들고 어디로 옮길지)만
여기서 만든다.

    /cmd_vel (Twist) ─→ 이 노드 ─→ /leg_controller/joint_trajectory

값은 전부 config/gait.yaml에 있다. 코드에 좌표나 임계값을 박지 않는다.
"""
import json
import math
import socket
from typing import Final

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

NODE_NAME: Final[str] = 'gait_node'
# ROS 표준·ros2_control 이름 그대로 (규칙.md 3부 예외)
TOPIC_CMD_VEL: Final[str] = 'cmd_vel'
TOPIC_LEG_TRAJECTORY: Final[str] = '/leg_controller/joint_trajectory'
# 이보다 작은 속도 명령은 멈춤으로 본다 (m/s, rad/s)
MOVING_THRESHOLD: Final[float] = 1e-3


class IkClient:
    """ARM64 컨테이너에서 도는 공식 IK 서버와 이야기한다.

    Attributes:
        _address: 서버 (호스트, 포트).
        _timeout: 연결·응답 제한 시간 [s].
    """

    def __init__(self, host: str, port: int, timeout: float = 1.0) -> None:
        self._address = (host, port)
        self._timeout = timeout
        self._stream = None

    def _connect(self) -> None:
        sock = socket.create_connection(self._address, timeout=self._timeout)
        sock.settimeout(self._timeout)
        self._stream = sock.makefile('rw')

    def solve(
        self, feet_mm: list[list[float]]
    ) -> list[list[float] | None] | None:
        """발끝 좌표 6개로 관절 각도 6묶음을 구한다.

        Args:
            feet_mm: 다리별 발끝 (x, y, z) [mm].

        Returns:
            다리별 (coxa, femur, tibia) [rad]. 도달 불가인 다리는 None,
            서버에 닿지 못하면 전체가 None.
        """
        for attempt in (1, 2):  # 끊겼으면 한 번 다시 잇는다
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
    """`/cmd_vel`을 받아 삼각보행 관절 궤적을 내는 노드."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)

        # ── 1) 파라미터 ──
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
                163.6, 140.805, -70.0,  # 1 LF
                0.0, 183.535, -70.0,  # 2 LM
                -163.6, 140.805, -70.0,  # 3 LR
                -163.6, -140.805, -70.0,  # 4 RR
                0.0, -183.535, -70.0,  # 5 RM
                163.6, -140.805, -70.0,  # 6 RF
            ]),
            ('leg_names', ['LF', 'LM', 'LR', 'RR', 'RM', 'RF']),
            ('tripod_a', [0, 2, 4]),  # 공식 번호 1,3,5 → LF, LR, RM
        ])
        param = self.get_parameter
        self._rate = param('rate_hz').value
        self._cycle = param('cycle_seconds').value
        self._step_scale = param('step_length_mm_per_mps').value
        self._lift = param('step_height_mm').value
        self._max_step = param('max_step_mm').value
        self._turn_gain = param('turn_gain').value
        self._signs = list(param('joint_signs').value)
        flat = list(param('stance_feet_mm').value)
        self._stance = [flat[i:i + 3] for i in range(0, 18, 3)]
        self._leg_names = list(param('leg_names').value)
        self._tripod_a = set(param('tripod_a').value)

        # ── 2) 상태 ──
        self._ik = IkClient(param('ik_host').value, int(param('ik_port').value))
        self._cmd = Twist()
        self._phase = 0.0
        self._is_warned = False
        self._joint_names = []
        for leg in self._leg_names:
            self._joint_names += [
                f'coxa_{leg}_joint', f'femur_{leg}_joint', f'tibla_{leg}_joint'
            ]

        # ── 3) Sub / Pub ──
        self._cmd_sub = self.create_subscription(
            Twist, TOPIC_CMD_VEL, self.cmd_vel_callback, 10)
        self._trajectory_pub = self.create_publisher(
            JointTrajectory, TOPIC_LEG_TRAJECTORY, 10)

        # ── 4) Timer ──
        self._timer = self.create_timer(1.0 / self._rate, self.timer_callback)
        self.get_logger().info('보행 노드 시작. /cmd_vel 대기')

    def cmd_vel_callback(self, msg: Twist) -> None:
        """속도 명령을 저장한다. 다음 주기에 반영된다."""
        self._cmd = msg

    def _foot_targets(self) -> tuple[list[list[float]], bool]:
        """지금 위상에서 각 다리의 발끝 목표를 만든다.

        멈춰 있으면 기본 자세 그대로다. 명령이 있으면 삼각보행으로 절반씩
        번갈아 든다.

        Returns:
            (다리별 발끝 [mm], 움직이는 중인가).
        """
        vx, vy, wz = self._cmd.linear.x, self._cmd.linear.y, self._cmd.angular.z
        is_moving = max(abs(vx), abs(vy), abs(wz)) > MOVING_THRESHOLD
        feet = []
        for index, (x0, y0, z0) in enumerate(self._stance):
            if not is_moving:
                feet.append([x0, y0, z0])
                continue

            # A조와 B조는 위상이 반 바퀴 어긋난다
            phase = self._phase
            if index not in self._tripod_a:
                phase = (self._phase + 0.5) % 1.0
            is_swing = phase < 0.5
            # 스윙이면 뒤→앞, 스탠스면 앞→뒤로 천천히 민다
            if is_swing:
                travel = (phase / 0.5) - 0.5
            else:
                travel = 0.5 - ((phase - 0.5) / 0.5)

            # 보폭을 다리가 닿는 범위로 자른다. 안 자르면 큰 명령에서 IK가
            # 도달 불가를 내고 그 주기를 통째로 건너뛰어, 빠르게 걷기는커녕
            # 제자리에 선다.
            limit = self._max_step
            step_x = max(-limit, min(limit, vx * self._step_scale))
            step_y = max(-limit, min(limit, vy * self._step_scale))
            dx = step_x * travel
            dy = step_y * travel
            # 제자리 회전은 발끝을 몸체 중심 둘레로 접선 방향으로 민다.
            # 한 주기에 몸이 wz × 주기만큼 돌려면 발끝은 **자기 반경 × 그
            # 각도**만큼 움직여야 한다. 예전엔 반경을 안 곱하고 고정
            # 배율(60 mm/rad/s)을 썼다 — 필요한 양의 1/5이라 회전이 명령의
            # 5%밖에 안 됐다 (Nav2가 목표에 못 간 원인). turn_gain은 미세 조정용
            radius = math.hypot(x0, y0)
            if radius > 1e-6:
                tangent = (-y0 / radius, x0 / radius)
                arc = wz * self._cycle * radius * self._turn_gain  # mm
                dx += tangent[0] * arc * travel
                dy += tangent[1] * arc * travel

            dz = 0.0
            if is_swing:
                dz = self._lift * math.sin(math.pi * phase / 0.5)
            feet.append([x0 + dx, y0 + dy, z0 + dz])
        return feet, is_moving

    def timer_callback(self) -> None:
        """한 주기: 발끝 목표 → IK → 관절 궤적 발행."""
        feet, is_moving = self._foot_targets()
        angles = self._ik.solve(feet)
        if angles is None:
            if not self._is_warned:
                self.get_logger().warn(
                    'IK 서버에 연결할 수 없다. tools/ik_server.py가 떠 있는지 볼 것')
                self._is_warned = True
            return
        self._is_warned = False

        positions = []
        for leg_angles in angles:
            if leg_angles is None:  # 도달 불가. 이번 주기는 건너뛴다
                return
            positions += [
                sign * angle for sign, angle in zip(self._signs, leg_angles)
            ]

        message = JointTrajectory()
        message.joint_names = self._joint_names
        point = JointTrajectoryPoint()
        point.positions = positions
        step = 1.0 / self._rate
        # 여유 2배
        point.time_from_start = Duration(sec=0, nanosec=int(step * 2e9))
        message.points = [point]
        self._trajectory_pub.publish(message)

        if is_moving:
            self._phase = (self._phase + step / self._cycle) % 1.0


def main(args: list[str] | None = None) -> None:
    """노드 진입점."""
    rclpy.init(args=args)
    node = GaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('종료')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
