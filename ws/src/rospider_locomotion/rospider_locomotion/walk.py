"""걷기 기본 속도를 `config/walk.yaml` 한 곳에서 읽는다 (노드·도구 공용).

    from rospider_locomotion.walk import walk_speeds
    speed, turn_speed = walk_speeds()
"""
from functools import cache
from pathlib import Path

import yaml


@cache
def walk_speeds() -> tuple[float, float]:
	"""(직진 m/s, 회전 rad/s) 명령값."""
	from ament_index_python.packages import get_package_share_directory
	path = Path(
		get_package_share_directory('rospider_locomotion')
	) / 'config' / 'walk.yaml'
	walk = yaml.safe_load(path.read_text(encoding='utf-8'))['walk']
	return float(walk['speed']), float(walk['turn_speed'])
