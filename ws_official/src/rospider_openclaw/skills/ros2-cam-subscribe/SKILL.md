---
name: ros2-cam-subscribe
description: "Take a photo with the ROSpider's arm camera (ROS 2 topic /depth_cam/rgb/image_raw) and save it as a JPEG so you can look at it. Use for 'what do you see', 'take a picture', 'look around', 'is there a red block', '뭐가 보여'. 사진 찍어 보기."
metadata: {"openclaw": {"requires": {"bins": ["ros2", "python3"]}}}
---

First in every shell: `source /home/dev/ws_official/install/setup.bash`

# Camera snapshot

The RGB-D camera sits on the arm, looking forward-down. One frame is saved
and its path printed; then **view the image** (you have vision) and describe
or locate what was asked. Resolution is 640×400.

```bash
{baseDir}/scripts/cam_subscribe.sh                        # → prints SAVED:<path>
{baseDir}/scripts/cam_subscribe.sh --xyxy "0.2,0.3,0.5,0.8"   # also save a copy with a green box (normalized xmin,ymin,xmax,ymax)
```

Options: `--topic` (default `/depth_cam/rgb/image_raw`), `--output-dir`
(default `~/.openclaw/workspace/images`), `--timeout` (s, default 5).

Procedure: take the photo → look at it → answer in the user's language.
If asked where something is, give its normalized box and re-save with
`--xyxy` so the marked image can be shown.
