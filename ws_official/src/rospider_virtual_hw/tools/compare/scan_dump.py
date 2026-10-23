#!/usr/bin/env python3
"""/scan을 한 번 받아 30° 구간별 최소 거리를 찍는다 (라이다 각도 0이 어디인지 보려고)."""
import math
import sys
import rclpy
from rospider_virtual_hw import topics
from sensor_msgs.msg import LaserScan
rclpy.init()
node = rclpy.create_node('scan_dump')
got = []
TOPIC = sys.argv[1] if len(sys.argv) > 1 else topics.TOPIC_SCAN
node.create_subscription(LaserScan, TOPIC, lambda m: got.append(m), 10)
while not got:
	rclpy.spin_once(node, timeout_sec=0.2)
s = got[0]
print(f'frame={s.header.frame_id} n={len(s.ranges)} amin={s.angle_min:.2f} '
	f'amax={s.angle_max:.2f} rmin={s.range_min} rmax={s.range_max}')
for deg0 in range(0, 360, 30):
	seg = [r for i, r in enumerate(s.ranges)
		if deg0 <= math.degrees(s.angle_min + i * s.angle_increment) % 360
		< deg0 + 30 and s.range_min < r < s.range_max]
	print(f'{deg0:3d}~{deg0 + 30:3d}°: {min(seg):.2f}' if seg
		else f'{deg0:3d}~: -')
node.destroy_node(); rclpy.shutdown()
