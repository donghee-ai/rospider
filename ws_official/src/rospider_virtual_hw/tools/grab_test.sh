#!/usr/bin/env bash
# 공식 example track_and_grab (색 블록 추적 → 깊이로 3D 위치 → 공식 팔 IK로 집기) 점검 (시험용).
# 먼저: 색 시험 월드 + stack.sh robot, 시뮬판 LAB 값 (color_test.sh). 블록 높이는 시뮬 참값으로 본다
source /home/dev/ws/install/setup.bash
source /home/dev/ws_official/install/setup.bash
T=/home/dev/ws_official/src/rospider_virtual_hw/tools
DIST="${1:-0.30}"
python3 $T/reset_pose.py "$(python3 -c "print(1.2 - $DIST)")" 0 0 >/dev/null; sleep 3
block_z() {
  python3 - <<'PY'
import rclpy
from rospider_interfaces.msg import ModelPoses
rclpy.init(); n = rclpy.create_node('block_z'); got = {}
n.create_subscription(ModelPoses, '/sim/model_poses', lambda m: got.setdefault('m', m), 1)
while 'm' not in got:
    rclpy.spin_once(n, timeout_sec=0.1)
m = got['m']
for name, pose in zip(m.names, m.poses):
    if name == 'color_red':
        print(f'빨간 블록 ({pose.position.x:.3f}, {pose.position.y:.3f}, {pose.position.z:.3f})')
PY
}
block_z
nohup xvfb-run -a ros2 run example track_and_grab --ros-args -p start:=true -p color:=red \
  > /tmp/track_and_grab.log 2>&1 &
for t in 15 30 45 60 75 90; do sleep 15; echo -n "$t s: "; block_z; done
grep -iE "error|exception|Traceback" /tmp/track_and_grab.log | head -5
pkill -f "[e]xample/track_and_grab"
