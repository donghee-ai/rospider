---
name: claw-navigation-manager
description: "Send the ROSpider to a named place on its map with Nav2 (list places, go, wait for arrival) via /claw_navigation_manager services. Use for 'go to the kitchen', 'return to origin', '북동쪽 방으로 가'. 이름 붙인 장소로 길찾기."
metadata: {"openclaw": {"requires": {"bins": ["ros2"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Navigation by place name

Place names and map coordinates live in one yaml
(`rospider_sim_overlay/config/places_tb3_house.yaml`, incl. Korean aliases).
Nav2 must be running (overlay `nav:=legged map:=…`). The robot walks at a few
cm/s: a room-to-room trip takes **1–4 minutes**. Be patient.

## Services

| Service | Type | Returns |
| --- | --- | --- |
| `/claw_navigation_manager/list_positions` | `std_srvs/srv/Trigger` | comma-separated names |
| `/claw_navigation_manager/navigation_status` | `std_srvs/srv/Trigger` | `ready` (idle) / `moving to X` / `finish` (arrived) |
| `/claw_navigation_manager/set_pose` | `interfaces/srv/SetString` | `success: true` or `can't find the navigation goal` |

## Procedure — ONE call does everything

```bash
python3 {baseDir}/scripts/navigate.py --list                       # place names (incl. Korean aliases)
python3 {baseDir}/scripts/navigate.py --go "northeast room" --wait   # sends and blocks until arrival (prints status every 5 s, up to 6 min)
```

Do NOT poll `navigation_status` yourself; the `--wait` call returns when the
status is `finish` (exit 0) or prints 시간 초과 (exit 1). If the name is
unknown it prints `can't find the navigation goal`.

Helper (same calls, one line): `python3 {baseDir}/scripts/navigate.py --list | --status | --go "northeast room" [--wait]`
