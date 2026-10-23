---
name: rospider-mission
description: "Run the ROSpider's scripted missions (scenarios) step by step or all at once through the mission_director node: start a scenario, advance to the next step, read status/results, abort. Use for '시나리오 시작해', '다음 단계 진행해', '지금 어디까지 했어', '임무 멈춰', 'start the house tour'. 임무 시나리오 진행."
metadata: {"openclaw": {"requires": {"bins": ["ros2", "python3"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Missions (scripted scenarios)

A mission is a yaml of steps (sense, walk, goto place, look with the camera,
find a remembered object, report). The `mission_director` node runs it; you
drive it from this skill.

```bash
python3 {baseDir}/scripts/mission.py --list                 # scenarios available
python3 {baseDir}/scripts/mission.py --start house_tour     # start (auto or paused depending on the node's `auto` parameter)
python3 {baseDir}/scripts/mission.py --status               # JSON: state, step i/n, current step, last results
python3 {baseDir}/scripts/mission.py --next                 # when state is "paused": run the next step and wait for it to finish
python3 {baseDir}/scripts/mission.py --abort
```

## How to use it in conversation

- "시나리오 시작해 / start the tour" → `--start house_tour`, then report the
  outline it returns.
- "다음 단계" → `--next`; it blocks until the step ends and prints the result.
  Relay the summary in Korean (e.g. what the camera saw, where it arrived).
- "어디까지 했어?" → `--status` and summarize: step i of n, current step,
  how many ok.
- A `goto` step takes 1–4 minutes; `find` may fail if nothing matching was
  remembered — say so and offer `--status` or the semantic-map skill.
- Never run the robot's low-level skills while a mission step is running.
