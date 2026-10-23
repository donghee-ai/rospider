---
name: rospider-sense
description: "Read the ROSpider's LiDAR and IMU in one call: nearest obstacle per sector (front/left/right/back) and body roll/pitch. Use before walking, or for 'is there something in front', 'am I tilted', '앞에 뭐 있어', '기울었어?'. 라이다·IMU 한눈에."
metadata: {"openclaw": {"requires": {"bins": ["ros2", "python3"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Sensors at a glance (LiDAR + IMU)

```bash
python3 {baseDir}/scripts/sense.py          # one JSON line
```

Output fields: `front_m`, `left_m`, `right_m` = nearest range in that 60°
sector (the LiDAR's rear 120° is blanked, so there is no `back_m`);
`roll_deg`, `pitch_deg` = body tilt from the IMU orientation (positive pitch =
nose down); `yaw_rate_dps` = turning rate.

Use it to decide: if `front_m` < 0.3, do not walk forward (turn instead).
If |roll| or |pitch| > 10°, the robot is on a slope or step — mention it.
