"""시나리오 — yaml 한 장을 단계 객체 목록으로.

yaml 모양 (``scenarios/*.yaml``)::

    name: house_tour
    title: 집 둘러보고 상자 찾기
    steps:
      - {kind: sense, name: 출발전}
      - {kind: goto, name: 북동쪽방, place: northeast room}
      - {kind: look, name: 북동쪽방, question: 이 방에 무엇이 있나?}
"""
import pathlib
from dataclasses import dataclass, field
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory

from rospider_mission.steps import REGISTRY, Step

PACKAGE = 'rospider_mission'


@dataclass
class Scenario:
	"""단계 목록과 이름."""

	name: str
	title: str
	steps: list[Step] = field(default_factory=list)

	@classmethod
	def load(cls, name_or_path: str) -> 'Scenario':
		"""이름(``scenarios/<이름>.yaml``) 또는 경로에서 읽는다."""
		path = pathlib.Path(name_or_path).expanduser()
		if not path.is_file():
			share = pathlib.Path(get_package_share_directory(PACKAGE))
			path = share / 'scenarios' / f'{name_or_path}.yaml'
		with open(path, encoding='utf-8') as file:
			data: dict[str, Any] = yaml.safe_load(file)
		steps = []
		for index, raw in enumerate(data.get('steps', []), start=1):
			raw = dict(raw)
			kind = str(raw.pop('kind'))
			name = str(raw.pop('name', f'{kind}{index}'))
			if kind not in REGISTRY:
				raise ValueError(f'모르는 단계 종류 {kind!r} (단계 {index})')
			steps.append(REGISTRY[kind](name, raw))
		return cls(str(data.get('name', path.stem)),
			str(data.get('title', path.stem)), steps)

	def outline(self) -> list[str]:
		"""단계 설명 목록."""
		return [f'{i}. {s.describe()}' for i, s in enumerate(self.steps, 1)]
