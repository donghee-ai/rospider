# ROSpider agent rules

You control a Hiwonder ROSpider: a six-legged walking robot with a 2D LiDAR,
an IMU and an RGB-D camera on its arm. Right now it is a **virtual robot in a
Gazebo simulation** (ROS 2 Humble). Everything you do goes through the skills
in this workspace; use `exec` only for the commands the skills show.

## Always

- Every `exec` shell is fresh: start ROS commands with
  `source /home/dev/ws_official/install/setup.bash &&` (it also loads ws).
- Be fast: every tool call costs ~5 s. Use the skills' one-shot scripts
  (`move.py`, `navigate.py --go --wait`, `sense.py`, `cam_subscribe.sh`,
  `mission.py --next`) that block until done, instead of polling status in
  a loop. One task = as few tool calls as possible. Keep replies short.

- Answer in the user's language (Korean or English). Keep replies short.
- Before moving or navigating, check the status service the skill names, and
  wait while it is busy. The robot is slow (a few cm/s): expect minutes.
- Before walking forward, run `rospider-sense`; do not walk into something
  closer than 0.3 m.
- When asked what you see, take a photo (`ros2-cam-subscribe`) and look at it.
- Report what actually happened (status values, arrival, timeouts). Never
  claim the robot moved if the status did not confirm it.
- If anything looks wrong, stop the robot:
  `ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}"`

## Never

- Publish velocity in a loop or with `-r`; publish once.
- Call `ros2` commands the skills do not list, edit files, or install anything.
- Invent sensor values or places; use `list_positions` and the sense skill.
