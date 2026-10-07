#!/usr/bin/env bash
# AWS RoboMaker Small House 모델(83 MB, MIT-0)을 ws/.gz_cache로 받는다. git에는 넣지 않는다.
# 월드(worlds/rospider_aws_small_house.sdf)는 model:// 경로만 담고, gazebo.launch.py가 이 폴더를 찾는다.
set -euo pipefail
CACHE="$(cd "$(dirname "$0")/../../.." && pwd)/.gz_cache"   # .../ws/.gz_cache
mkdir -p "$CACHE"
if [ ! -d "$CACHE/aws-robomaker-small-house-world/models" ]; then
  git clone --depth 1 -b ros2 https://github.com/aws-robotics/aws-robomaker-small-house-world.git \
    "$CACHE/aws-robomaker-small-house-world"
fi
# 관성 대각 값이 0인 모델 둘(Dumbbell iyy, ShoeRack izz)을 Fortress가 "invalid inertia"로 거부해
# 월드가 안 뜬다. 0을 다른 두 값의 차보다 큰 작은 양수로 고친다 (정적 모델이라 물리엔 영향 없음)
python3 - "$CACHE/aws-robomaker-small-house-world/models" <<'PY'
import pathlib, sys, xml.etree.ElementTree as ET
for path in pathlib.Path(sys.argv[1]).glob('*/model.sdf'):
	text = path.read_text()
	root = ET.fromstring(text)
	changed = False
	for inertia in root.iter('inertia'):
		values = {k: float(inertia.findtext(k) or 0) for k in ('ixx', 'iyy', 'izz')}
		for key, value in values.items():
			if value <= 0:
				others = [v for k, v in values.items() if k != key]
				fixed = max(abs(others[0] - others[1]) * 1.01, 1e-4)
				element = inertia.find(key)
				if element is None:  # 태그가 아예 없는 모델도 있다
					element = ET.SubElement(inertia, key)
				element.text = f'{fixed:.6g}'
				changed = True
	if changed:
		path.write_text(ET.tostring(root, encoding='unicode'))
		print(f'관성 고침: {path.parent.name}')
PY
echo "모델: $CACHE/aws-robomaker-small-house-world/models"
