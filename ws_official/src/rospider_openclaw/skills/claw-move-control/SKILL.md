---
name: claw-move-control
description: "Walk the ROSpider hexapod for a given time: forward/backward/left/right/stop, single or comma-separated sequences, via ROS 2 topic /claw_move_control/chassis_command. Use for 'walk forward 2 seconds', 'turn left', 'go back then turn right'. 로봇을 시간 기준으로 걷게 한다."
metadata: {"openclaw": {"requires": {"bins": ["ros2"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Move control (time based)

The robot is a six-legged walker. It is slow: speeds are fixed in
`rospider_openclaw/config/openclaw.yaml` (a few cm/s). Keep durations short
(1–10 s). Turning is on the spot.

## Interface

- Command topic: `/claw_move_control/chassis_command` (`std_msgs/msg/String`)
- Status service: `/claw_move_control/move_status` (`std_srvs/srv/Trigger`)
  → `stop` (idle, may send) / `moving` (busy, wait)

## Command format

`<direction> <seconds>`, several separated by commas. Directions:
`forward`, `backward`, `left`, `right`, `stop`. Missing seconds → default
move 2 s / stop 0.5 s. A 0.5 s stop is inserted between actions automatically.

## Procedure — ONE call does everything

```bash
python3 {baseDir}/scripts/move.py "forward 3"            # sends, waits until the robot stops, prints JSON
python3 {baseDir}/scripts/move.py "forward 3, left 2"
```

The script checks nothing else is needed: it publishes once, polls the
status itself and returns `{"sent", "done", "seconds", "front_before_m",
"front_after_m"}` (front LiDAR distance before/after, so you can confirm the
robot really moved). Do NOT poll `move_status` yourself and do NOT publish
with `ros2 topic pub` unless the script is missing.

## Natural language → command

| Said | Command |
| --- | --- |
| walk forward 2 seconds / 앞으로 2초 | `forward 2` |
| back up a bit / 조금 뒤로 | `backward 1` |
| turn left / 왼쪽으로 돌아 | `left 2` |
| forward then turn right / 앞으로 갔다가 오른쪽 | `forward 3, right 2` |
| stop / 멈춰 | `stop 0` (publishes zero velocity) |

Emergency stop at any time: `ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}"`.
