#!/usr/bin/env python3
"""Gazebo에 띄운 ROSpider가 제대로 도는지 한 번에 확인한다.

토픽 네 개를 한 노드에서 동시에 세어 초당 수신량을 낸다.
`ros2 topic hz`를 여러 번 돌리면 매번 노드를 새로 띄우느라 디스커버리 시간이 섞여
숫자가 들쭉날쭉해진다. 그래서 세는 노드를 하나만 쓴다.

사용법:
    python3 gz_check.py [측정초]
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, LaserScan

# (토픽, 타입, 최소 기대 Hz). 최소값은 실측을 보고 낮게 잡은 하한이다
TOPICS = [
    ('/joint_states', JointState, 20.0),
    ('/imu', Imu, 3.0),
    ('/scan', LaserScan, 0.2),
    ('/depth_cam/rgb/image_raw', Image, 3.0),
]


class Counter(Node):
    def __init__(self):
        super().__init__('rospider_sim_check')
        self.counts = {}
        for topic, msg_type, _ in TOPICS:
            self.counts[topic] = 0
            self.create_subscription(
                msg_type, topic,
                lambda _msg, t=topic: self.counts.__setitem__(t, self.counts[t] + 1),
                qos_profile_sensor_data)


def main(seconds):
    rclpy.init()
    node = Counter()
    # 디스커버리와 첫 연결에 시간이 걸린다. 2초는 버린다
    end_warmup = node.get_clock().now().nanoseconds * 1e-9 + 2.0
    while node.get_clock().now().nanoseconds * 1e-9 < end_warmup:
        rclpy.spin_once(node, timeout_sec=0.1)
    for topic in node.counts:
        node.counts[topic] = 0

    import time
    started = time.time()
    while time.time() - started < seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    elapsed = time.time() - started

    failed = []
    print(f'{elapsed:.1f}초 측정')
    for topic, _, minimum in TOPICS:
        rate = node.counts[topic] / elapsed
        mark = 'OK ' if rate >= minimum else '낮음'
        print(f'  {mark} {topic:28} {rate:7.2f} Hz  (최소 {minimum} Hz)')
        if rate < minimum:
            failed.append(topic)

    node.destroy_node()
    rclpy.shutdown()
    if failed:
        print(f'기준 미달: {", ".join(failed)}')
        return 1
    print('OK')
    return 0


if __name__ == '__main__':
    sys.exit(main(float(sys.argv[1]) if len(sys.argv) > 1 else 10.0))
