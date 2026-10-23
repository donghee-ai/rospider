#!/usr/bin/env python3
"""공식 11.3.5 `vllm_navigation`을 우리 지도의 장소 이름으로 띄운다.

공식 파일은 안 고친다. 공식 모듈을 import한 뒤 모듈 변수 `position_dict`
(Hiwonder 데모 지도 좌표가 코드에 박혀 있음)와 `LLM_PROMPT`의 장소 목록만
장소 yaml로 바꿔 끼우고 공식 `main()`을 부른다.

	python3 vllm_navigation_sim.py            # 기본: 아래 DEFAULT_PLACES
	python3 vllm_navigation_sim.py <장소.yaml>

yaml 형식은 OpenClaw `claw_navigation_manager`와 같다 (navigation_positions:
이름: {x, y, roll, pitch, yaw[도]}). 공식 노드는 yaw를 도로 받아
navigation_controller가 라디안으로 바꾼다.
"""
import pathlib
import sys

import yaml
from ament_index_python.packages import get_package_share_directory

import large_models_examples.vllm_navigation as official

DEFAULT_PLACES: str = 'places_tb3_house.yaml'


def load_places(path: pathlib.Path) -> tuple[dict[str, list[float]], str]:
	"""yaml → 공식 `position_dict` 모양과 프롬프트에 넣을 장소 설명."""
	with open(path, encoding='utf-8') as file:
		data = yaml.safe_load(file)
	places: dict[str, list[float]] = {}
	for name, pose in data['navigation_positions'].items():
		places[str(name)] = [
			float(pose['x']), float(pose['y']), float(pose.get('roll', 0.0)),
			float(pose.get('pitch', 0.0)), float(pose.get('yaw', 0.0))]
	aliases = data.get('aliases', {}) or {}
	lines = []
	for name in places:
		extra = aliases.get(name)
		lines.append(f"  move('{name}')"
			+ (f'  (also called: {", ".join(extra)})' if extra else ''))
	return places, '\n'.join(lines)


def main() -> None:
	"""장소를 바꿔 끼우고 공식 노드를 돈다."""
	if len(sys.argv) > 1:
		path = pathlib.Path(sys.argv[1])
	else:
		share = get_package_share_directory('rospider_sim_overlay')
		path = pathlib.Path(share) / 'config' / DEFAULT_PLACES
	places, listing = load_places(path)
	official.position_dict = places
	marker = '**Action Function Library'
	prompt = official.LLM_PROMPT
	if marker in prompt:
		head, tail = prompt.split(marker, 1)
		prompt = (f'{head}{marker}\n'
			f'Known places (use exactly these names in move()):\n{listing}\n'
			f'{tail}')
	official.LLM_PROMPT = prompt
	print(f'[vllm_navigation_sim] 장소 {len(places)}곳 ← {path}', flush=True)
	official.main()


if __name__ == '__main__':
	main()
