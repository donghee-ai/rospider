#!/usr/bin/env python3
"""TurtleBot3 House(Gazebo Classic)를 우리 Fortress 월드로 옮긴다.

    git clone --depth 1 -b humble https://github.com/ROBOTIS-GIT/turtlebot3_simulations
    python3 import_tb3_house.py \\
        <tb3>/turtlebot3_gazebo/models/turtlebot3_house/model.sdf \\
        ../worlds/rospider_tb3_house.sdf

원본(Apache-2.0)은 벽·가구가 대부분 상자다. 바꾸는 것:

- 모든 링크·안쪽 모델을 정적 상자·원기둥으로 풀어 쓴다 (Classic 재질 스크립트는 색으로)
- 충돌이 메시인 모델 넷(Mailbox, first_2015_trash_can ×2, table_marble)은 Gazebo Fuel 모델이라
  라이선스가 따로다 — 비슷한 크기의 상자로 바꾼다 (MESH_STANDINS, 크기는 눈대중)
- 머리(물리 250 Hz, 시스템 플러그인, ogre2, 해, 바닥)는 rospider_room.sdf에서 그대로 가져온다

출처·라이선스: worlds/README.md
"""
import math
import pathlib
import sys
import xml.etree.ElementTree as ET
from typing import Final

import numpy as np

SOURCE_URL: Final[str] = (
	'https://github.com/ROBOTIS-GIT/turtlebot3_simulations'
	' (humble, Apache-2.0)'
)
DEFAULT_COLOR: Final[str] = '0.7 0.7 0.7 1'
# 메시 충돌 모델 → (상자 크기 xyz, 모델 틀 기준 중심 xyz, 색). 눈대중 크기
MESH_STANDINS: Final[dict] = {
	'Mailbox': ((0.45, 0.4, 1.1), (0.0, 0.0, 0.55), '0.2 0.3 0.6 1'),
	'first_2015_trash_can': (
		(0.55, 0.55, 0.74), (0.0, 0.0, 0.37), '0.3 0.3 0.3 1'
	),
	# 대리석 탁자: 상판 + 가운데 받침 (모델 원점이 상판 높이 0.648 m)
	'table_marble': ((1.2, 0.8, 0.05), (0.0, 0.0, 0.0), '0.9 0.9 0.85 1'),
}
TABLE_PEDESTAL: Final = ((0.12, 0.12, 0.62), (0.0, 0.0, -0.335))
# 장애물 회피 시험용 상자 — 평소엔 집 밖(20, 20)에 두고 rospider_navigation nav_check가 길 위로
# 옮긴다 (/sim/set_model_pose)
OBSTACLE: Final[str] = """    <model name="obstacle_box">
      <static>true</static>
      <pose>20 20 0.2 0 0 0</pose>
      <link name="link">
        <collision name="c">
          <geometry><box><size>0.3 0.3 0.4</size></box></geometry>
        </collision>
        <visual name="v">
          <geometry><box><size>0.3 0.3 0.4</size></box></geometry>
          <material><ambient>0.9 0.5 0.1 1</ambient>
            <diffuse>0.9 0.5 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>
"""
ROOM_WORLD: Final[pathlib.Path] = (
	pathlib.Path(__file__).resolve().parents[1] / 'worlds' / 'rospider_room.sdf'
)
COMMENT: Final[str] = """<?xml version="1.0"?>
<!--
  TurtleBot3 House를 Fortress로 옮긴 SLAM 시험 월드 (15 × 10.5 m, 방 여러 개).
  만든 도구: rospider_gazebo/tools/import_tb3_house.py — 손으로 고치지 말고
  다시 만든다. 원본: {source}.
  메시 가구 넷은 상자로 바꿨다 (worlds/README.md). 머리(물리·플러그인·해·바닥)는
  rospider_room.sdf와 같다. 로봇은 원점에서 +x를 본다.
-->
"""


def header() -> str:
	"""rospider_room.sdf의 `<sdf`부터 바닥 모델 끝까지 (물리·플러그인·해·바닥)."""
	room = ROOM_WORLD.read_text(encoding='utf-8')
	start = room.index('<sdf')
	ground = room.index('<model name="ground_plane">')
	end = room.index('</model>', ground) + len('</model>\n')
	return COMMENT.format(source=SOURCE_URL) + room[start:end]


def pose_matrix(text: str | None) -> np.ndarray:
	"""SDF `x y z roll pitch yaw` → 4×4."""
	x, y, z, roll, pitch, yaw = (
		[float(v) for v in text.split()] if text else [0.0] * 6
	)
	cr, sr = math.cos(roll), math.sin(roll)
	cp, sp = math.cos(pitch), math.sin(pitch)
	cy, sy = math.cos(yaw), math.sin(yaw)
	matrix = np.eye(4)
	matrix[:3, :3] = [
		[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
		[sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
		[-sp, cp * sr, cp * cr],
	]
	matrix[:3, 3] = (x, y, z)
	return matrix


def pose_text(matrix: np.ndarray) -> str:
	"""4×4 → SDF `x y z roll pitch yaw`."""
	r = matrix[:3, :3]
	pitch = -math.asin(max(-1.0, min(1.0, r[2, 0])))
	roll = math.atan2(r[2, 1], r[2, 2])
	yaw = math.atan2(r[1, 0], r[0, 0])
	values = (*matrix[:3, 3], roll, pitch, yaw)
	return ' '.join(f'{v:.4f}' for v in values)


def color_of(element: ET.Element | None) -> str:
	"""visual 재질의 diffuse(없으면 ambient, 그것도 없으면 회색)."""
	if element is None:
		return DEFAULT_COLOR
	material = element.find('material')
	if material is None:
		return DEFAULT_COLOR
	return (
		material.findtext('diffuse') or material.findtext('ambient') or
		DEFAULT_COLOR
	).strip()


def shape_xml(geometry: ET.Element) -> str | None:
	"""box·cylinder만 옮긴다. 다른 것은 None."""
	shape = geometry[0]
	if shape.tag == 'box':
		return f'<box><size>{shape.findtext("size").strip()}</size></box>'
	if shape.tag == 'cylinder':
		return (
			f'<cylinder><radius>{shape.findtext("radius").strip()}</radius>'
			f'<length>{shape.findtext("length").strip()}</length></cylinder>'
		)
	return None


def piece_xml(index: int, pose: np.ndarray, shape: str, color: str) -> str:
	"""충돌 + 같은 모양 visual 하나."""
	return (
		f'      <collision name="c{index}"><pose>{pose_text(pose)}</pose>'
		f'<geometry>{shape}</geometry></collision>\n'
		f'      <visual name="v{index}"><pose>{pose_text(pose)}</pose>'
		f'<geometry>{shape}</geometry><material><ambient>{color}</ambient>'
		f'<diffuse>{color}</diffuse></material></visual>\n'
	)


def model_pieces(model: ET.Element, frame: np.ndarray) -> list[str]:
	"""모델 하나(링크들)의 충돌 조각을 월드 틀 기준 xml 조각으로."""
	pieces = []
	name = model.get('name')
	base = name.rstrip('_0123456789') if name else ''
	if base in MESH_STANDINS:
		size, center, color = MESH_STANDINS[base]
		shape = '<box><size>{} {} {}</size></box>'.format(*size)
		offset = np.eye(4)
		offset[:3, 3] = center
		pieces.append((frame @ offset, shape, color))
		if base == 'table_marble':
			size, center = TABLE_PEDESTAL
			offset = np.eye(4)
			offset[:3, 3] = center
			shape = '<box><size>{} {} {}</size></box>'.format(*size)
			pieces.append((frame @ offset, shape, color))
		return pieces
	for link in model.findall('link'):
		link_frame = frame @ pose_matrix(link.findtext('pose'))
		visual_color = color_of(link.find('visual'))
		for collision in link.findall('collision'):
			shape = shape_xml(collision.find('geometry'))
			if shape is None:
				continue
			pose = link_frame @ pose_matrix(collision.findtext('pose'))
			pieces.append((pose, shape, visual_color))
	return pieces


def convert(model_sdf: pathlib.Path) -> str:
	"""TB3 house model.sdf → 우리 월드 SDF 문자열."""
	house = ET.parse(model_sdf).getroot().find('model')
	out = [header()]
	groups = [('tb3_house_walls', house, np.eye(4))]
	for sub in house.findall('model'):
		groups.append((sub.get('name'), sub, pose_matrix(sub.findtext('pose'))))
	for name, model, frame in groups:
		pieces = model_pieces(model, frame)
		if not pieces:
			continue
		body = ''.join(
			piece_xml(i, pose, shape, color)
			for i, (pose, shape, color) in enumerate(pieces)
		)
		out.append(
			f'    <model name="{name}">\n      <static>true</static>\n'
			f'      <link name="link">\n{body}      </link>\n    </model>\n'
		)
	out.append(OBSTACLE)
	out.append('  </world>\n</sdf>\n')
	return ''.join(out)


def selftest() -> None:
	"""자세 왕복과 메시 대체."""
	for text in ('1 2 3 0.1 -0.2 0.3', '0 0 0 0 0 -1.5708'):
		back = pose_text(pose_matrix(text))
		assert np.allclose(pose_matrix(back), pose_matrix(text), atol=1e-4)
	model = ET.fromstring('<model name="first_2015_trash_can_0"/>')
	pieces = model_pieces(model, pose_matrix('1 0 0 0 0 0'))
	assert len(pieces) == 1 and np.allclose(pieces[0][0][:3, 3], (1, 0, 0.37))
	print('selftest OK')


def main(argv: list[str]) -> int:
	"""명령줄 진입점."""
	if argv == ['--selftest']:
		selftest()
		return 0
	if len(argv) != 2:
		print(__doc__)
		return 1
	text = convert(pathlib.Path(argv[0]))
	pathlib.Path(argv[1]).write_text(text, encoding='utf-8')
	print(f'{argv[1]}: 모델 {text.count("<model ") - 1}개')
	return 0


if __name__ == '__main__':
	sys.exit(main(sys.argv[1:]))
