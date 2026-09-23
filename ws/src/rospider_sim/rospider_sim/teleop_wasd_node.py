#!/usr/bin/env python3
"""WASD로 ROSpider를 몬다.

ROS가 기본으로 주는 `teleop_twist_keyboard`는 키가 i/j/k/l이라 처음 보는
사람이 헷갈린다. 수업에서 쓰기엔 WASD가 낫다.

    W 앞으로    S 뒤로    A 좌회전    D 우회전
    Q 좌로 게걸음   E 우로 게걸음
    스페이스 정지   +/- 속도 조절   Ctrl+C 종료

키를 누르고 있는 동안만 가는 게 아니라, 누르면 그 명령이 유지된다.
멈추려면 스페이스를 누른다. 터미널이 필요하므로 `docker compose exec -it`로
들어와서 쓴다.
"""
import sys
import termios
import tty
from typing import Final, TextIO

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

NODE_NAME: Final[str] = 'teleop_wasd_node'
TOPIC_CMD_VEL: Final[str] = 'cmd_vel'  # ROS 표준 이름 (규칙.md 3부 예외)
HELP: Final[str] = __doc__
KEY_CTRL_C: Final[str] = '\x03'

# 키 → (전후, 좌우 게걸음, 회전) 배율
KEYS: Final[dict[str, tuple[float, float, float]]] = {
    'w': (1.0, 0.0, 0.0),
    's': (-1.0, 0.0, 0.0),
    'a': (0.0, 0.0, 1.0),
    'd': (0.0, 0.0, -1.0),
    'q': (0.0, 1.0, 0.0),
    'e': (0.0, -1.0, 0.0),
    ' ': (0.0, 0.0, 0.0),
}


class TeleopWasdNode(Node):
    """키 입력을 `/cmd_vel`로 바꾸는 노드."""

    def __init__(self) -> None:
        super().__init__(NODE_NAME)
        self.declare_parameter('linear_speed', 0.2)  # m/s
        self.declare_parameter('angular_speed', 0.5)  # rad/s
        self._linear = self.get_parameter('linear_speed').value
        self._angular = self.get_parameter('angular_speed').value
        self._cmd_pub = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)

    def send(self, forward: float, strafe: float, turn: float) -> Twist:
        """배율로 속도 명령을 만들어 발행한다.

        Args:
            forward: 전후 배율 (−1~1).
            strafe: 좌우 게걸음 배율 (−1~1).
            turn: 회전 배율 (−1~1).

        Returns:
            발행한 메시지.
        """
        msg = Twist()
        msg.linear.x = forward * self._linear
        msg.linear.y = strafe * self._linear
        msg.angular.z = turn * self._angular
        self._cmd_pub.publish(msg)
        return msg

    def scale(self, factor: float) -> tuple[float, float]:
        """속도를 factor배로 바꾼다. 범위를 넘지 않게 자른다.

        Returns:
            (직선 속도 [m/s], 회전 속도 [rad/s]).
        """
        self._linear = max(0.01, min(1.0, self._linear * factor))
        self._angular = max(0.05, min(3.0, self._angular * factor))
        return self._linear, self._angular


def read_key(stdin: TextIO) -> str:
    """키 하나를 엔터 없이 읽는다."""
    # TCSANOW가 중요하다. 기본값(TCSAFLUSH)은 아직 안 읽은 입력을 버려서
    # 시작 직후 누른 키가 씹힌다.
    tty.setraw(stdin.fileno(), termios.TCSANOW)
    return stdin.read(1)


def main(args: list[str] | None = None) -> int:
    """노드 진입점. 터미널이 아니면 1을 돌려준다."""
    rclpy.init(args=args)
    node = TeleopWasdNode()
    print(HELP)

    if not sys.stdin.isatty():
        node.get_logger().error(
            '터미널이 아니다. docker compose exec -it 로 들어와서 실행할 것')
        node.destroy_node()
        rclpy.shutdown()
        return 1

    settings = termios.tcgetattr(sys.stdin)
    try:
        while True:
            key = read_key(sys.stdin).lower()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            if key == KEY_CTRL_C:
                break
            if key in ('+', '='):
                print('속도 {:.2f} m/s, {:.2f} rad/s'.format(*node.scale(1.25)))
            elif key == '-':
                print('속도 {:.2f} m/s, {:.2f} rad/s'.format(*node.scale(0.8)))
            elif key in KEYS:
                msg = node.send(*KEYS[key])
                label = key if key != ' ' else '정지'
                print(f'[{label}] x {msg.linear.x:+.2f}  '
                      f'y {msg.linear.y:+.2f}  yaw {msg.angular.z:+.2f}')
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.send(0.0, 0.0, 0.0)  # 나갈 때는 세워 둔다
        rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
