---
name: rospider-semantic-map
description: "Ask the ROSpider's memory of what it has seen while exploring: where is the <object>, what objects/rooms are known, or make it look now. Use for 'where is the red box', 'what have you seen', 'go to the red box' (find, then navigate), '빨간 상자 어디 있어'. 의미 지도 기억 조회."
metadata: {"openclaw": {"requires": {"bins": ["ros2", "python3"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Semantic map (what is where)

While exploring, the `semantic_mapper` node shows the arm camera to a vision
model every few seconds and remembers objects with map coordinates.

```bash
python3 {baseDir}/scripts/where.py "red box"     # → JSON {found, name, x, y, seen, room} or {found:false, known:[...]}
python3 {baseDir}/scripts/where.py --list        # everything remembered
python3 {baseDir}/scripts/where.py --look        # look right now (result lands in memory a few seconds later)
```

## To go to a remembered object

1. `where.py "<name>"` → read `x`, `y` (map frame, metres).
2. Stop 0.6 m short of it: the robot cannot stand on the object. Compute a
   goal between the robot and the object, then send it with the
   `claw-navigation-manager` skill's helper:
   `python3 {baseDir}/scripts/where.py --goto "<name>"` does both (sends the
   goal to `navigation_controller/set_pose`) and prints the goal used.
3. Poll `/claw_navigation_manager/navigation_status` is NOT updated by this
   path; instead watch `ros2 topic echo --once /navigation_controller/reach_goal`.
4. On arrival, take a photo (`ros2-cam-subscribe`) to confirm.

If `found` is false, say what is known and offer to keep exploring.
