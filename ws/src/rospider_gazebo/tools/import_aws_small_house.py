#!/usr/bin/env python3
"""AWS RoboMaker Small House(Gazebo Classic, MIT-0)를 우리 Fortress 월드로 옮긴다.

    ./fetch_aws_small_house.sh            # 모델 83 MB를 ws/.gz_cache로 (git에 안 넣는다)
    AWS=<ws>/.gz_cache/aws-robomaker-small-house-world
    python3 import_aws_small_house.py $AWS/worlds/small_house.world \\
        ../worlds/rospider_aws_small_house.sdf

모델은 `model://aws_robomaker_residential_*`로 남긴다 — gazebo.launch.py가
`ws/.gz_cache/aws-robomaker-small-house-world/models`를 리소스 경로에 더한다.

바꾸는 것: 머리(물리·플러그인·해·바닥)는 rospider_room.sdf 것, 천장(해를 가린다)과
바닥 메시(우리 바닥 평면과 겹친다)는 뺀다. 지도 정답은 원본 maps/turtlebot3_waffle_pi
(지도 틀 = 월드 틀) → rospider_navigation/maps/aws_small_house.yaml.

출처·라이선스: worlds/LICENSES.md
"""
import pathlib
import sys
import xml.etree.ElementTree as ET
from typing import Final

from import_tb3_house import header

SOURCE_URL: Final[str] = (
	'https://github.com/aws-robotics/aws-robomaker-small-house-world'
	' (ros2, MIT-0)'
)
DROP: Final[tuple[str, ...]] = ('RoomCeiling', 'FloorB')


def convert(world_file: pathlib.Path) -> str:
	"""small_house.world → 우리 월드 SDF 문자열."""
	world = ET.parse(world_file).getroot().find('world')
	text = header().replace(
		'TurtleBot3 House를 Fortress로 옮긴 SLAM 시험 월드 (15 × 10.5 m, 방 여러 개)',
		'AWS RoboMaker Small House를 Fortress로 옮긴 SLAM 시험 월드 (약 19 × 11.5 m)'
	).replace('import_tb3_house.py', 'import_aws_small_house.py')
	text = text.replace(
		'https://github.com/ROBOTIS-GIT/turtlebot3_simulations (humble, Apache-2.0)',
		SOURCE_URL
	).replace(
		'메시 가구 넷은 상자로 바꿨다', '천장·바닥 메시는 뺐다'
	)
	models = [
		model for model in world.findall('model')
		if not model.get('name', '').startswith(DROP)
	]
	for model in models:
		ET.indent(model, space='  ', level=2)
		text += '    ' + ET.tostring(model, encoding='unicode').strip() + '\n'
	return text + '  </world>\n</sdf>\n'


def main(argv: list[str]) -> int:
	"""명령줄 진입점."""
	if len(argv) != 2:
		print(__doc__)
		return 1
	text = convert(pathlib.Path(argv[0]))
	pathlib.Path(argv[1]).write_text(text, encoding='utf-8')
	print(f'{argv[1]}: 모델 {text.count("<model ") - 1}개')
	return 0


if __name__ == '__main__':
	sys.exit(main(sys.argv[1:]))
