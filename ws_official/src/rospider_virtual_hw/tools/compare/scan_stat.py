#!/usr/bin/env python3
"""/scan_raw 여러 장: 유효 빔 수와 10° 간격 거리 (라이다가 뭘 보는지)."""
import math
import rclpy
from sensor_msgs.msg import LaserScan
rclpy.init()
node = rclpy.create_node('scan_stat')
got = []
node.create_subscription(LaserScan, '/scan_raw', lambda m: got.append(m), 10)
while len(got) < 6:
	rclpy.spin_once(node, timeout_sec=0.2)
for s in got:
	ok = [r for r in s.ranges if s.range_min < r < s.range_max]
	print(f'유효 {len(ok):3d}/{len(s.ranges)}  '
		f'<0.1m {sum(r < 0.1 for r in ok):3d}  >1m {sum(r > 1 for r in ok):3d}')
s = got[-1]
row = []
for deg in range(0, 360, 10):
	i = int(round(math.radians(deg) / s.angle_increment)) % len(s.ranges)
	r = s.ranges[i]
	row.append(
		f'{deg}:{r:.2f}' if s.range_min < r < s.range_max else f'{deg}:-')
print(' '.join(row))
node.destroy_node(); rclpy.shutdown()
