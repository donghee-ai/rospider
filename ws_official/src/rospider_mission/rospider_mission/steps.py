"""임무 단계 — 추상 ``Step``과 구체 단계들. 단계는 ``MissionContext``로만 로봇과 말한다.

yaml 한 줄이 단계 하나다 (``scenario.py``). 새 단계는 ``Step``을 상속해
``run``을 구현하고 ``REGISTRY``에 이름을 올린다.
"""
import abc
import time
from dataclasses import dataclass, field
from typing import Any, Final

from rospider_mission.context import MissionContext


@dataclass
class StepResult:
	"""단계 하나의 결과 — 상태 토픽과 보고서에 그대로 실린다."""

	ok: bool
	summary: str
	data: dict[str, Any] = field(default_factory=dict)
	seconds: float = 0.0


class Step(abc.ABC):
	"""단계 하나. ``params``는 yaml에서 온다."""

	kind: str = ''

	def __init__(self, name: str, params: dict[str, Any]) -> None:
		self.name = name
		self.params = params

	def describe(self) -> str:
		"""사람에게 보이는 한 줄."""
		return f'{self.kind} {self.name}'

	@abc.abstractmethod
	def run(self, ctx: MissionContext) -> StepResult:
		"""단계를 실행하고 결과를 돌려준다. 예외는 director가 잡는다."""


class SenseStep(Step):
	"""라이다·IMU 한 번 읽어 앞이 비었는지 본다."""

	kind = 'sense'

	def run(self, ctx: MissionContext) -> StepResult:
		"""앞 거리 < min_front_m 이면 실패로 친다 (걷기 전에 쓴다)."""
		data = ctx.sense()
		front = data.get('front_m')
		limit = float(self.params.get('min_front_m', 0.3))
		clear = front is None or front >= limit
		text = (f'앞 {front} m, 왼 {data.get("left_m")} m, 오른 '
			f'{data.get("right_m")} m, 롤 {data.get("roll_deg")}°, '
			f'피치 {data.get("pitch_deg")}°')
		return StepResult(clear, text, data)


class WalkStep(Step):
	"""시간 기반 걷기 (`forward 3, left 2`)."""

	kind = 'walk'

	def run(self, ctx: MissionContext) -> StepResult:
		"""끝날 때까지 기다린다."""
		command = str(self.params['command'])
		ok = ctx.walk(command, float(self.params.get('timeout', 60)))
		return StepResult(ok, f'걷기 {command!r} {"끝" if ok else "시간 초과"}')


class GoToStep(Step):
	"""이름 붙인 장소로 (Nav2, claw_navigation_manager)."""

	kind = 'goto'

	def run(self, ctx: MissionContext) -> StepResult:
		"""도착(finish)까지 기다린다."""
		place = str(self.params['place'])
		ok = ctx.go_to_place(place, float(self.params.get('timeout', 420)))
		xy = ctx.robot_xy()
		return StepResult(
			ok, f'{place} {"도착" if ok else "못 감"}',
			{'place': place, 'robot_xy': xy})


class LookStep(Step):
	"""사진 한 장 찍어 VLM에 묻고(한국어 답), 의미 지도에도 보라고 한다."""

	kind = 'look'

	def run(self, ctx: MissionContext) -> StepResult:
		"""답이 없으면 실패."""
		question = str(self.params.get('question', '무엇이 보이나?'))
		path, bgr = ctx.snapshot(self.name)
		if bgr is None:
			return StepResult(False, '카메라 영상 없음')
		if self.params.get('remember', True):
			ctx.remember()
		answer = ctx.describe(bgr, question)
		return StepResult(
			bool(answer), answer or '답 없음',
			{'image': str(path), 'question': question})


class FindStep(Step):
	"""기억에서 물건을 찾아 그 앞으로 간다."""

	kind = 'find'

	def run(self, ctx: MissionContext) -> StepResult:
		"""없으면 기억 목록을 돌려주고 실패."""
		name = str(self.params['object'])
		found = ctx.find(name)
		if not found.get('found'):
			known = ', '.join(found.get('known', [])) or '없음'
			return StepResult(False, f'{name!r} 기억 없음 (아는 것: {known})', found)
		stand_off = float(self.params.get('stand_off_m', 0.6))
		ok = ctx.go_near(
			float(found['x']), float(found['y']), stand_off,
			float(self.params.get('timeout', 420)))
		return StepResult(
			ok, f'{found["name"]} ({found["x"]:.2f}, {found["y"]:.2f}) 앞 '
			f'{stand_off} m {"도착" if ok else "못 감"}', found)


class WaitStep(Step):
	"""잠깐 선다 (화면·설명용)."""

	kind = 'wait'

	def run(self, ctx: MissionContext) -> StepResult:
		"""초만큼."""
		seconds = float(self.params.get('seconds', 3))
		time.sleep(seconds)
		return StepResult(True, f'{seconds:.0f}초 대기')


class ReportStep(Step):
	"""지금까지의 단계 결과와 기억을 글로 모은다 (director가 채운다)."""

	kind = 'report'

	def run(self, ctx: MissionContext) -> StepResult:
		"""기억 요약만 만든다. 단계 요약은 director가 붙인다."""
		memory = ctx.memory()
		objects = memory.get('objects', [])
		names = sorted({o['name'] for o in objects})
		text = (f'기억한 물건 {len(objects)}개: ' + ', '.join(names)
			if objects else '기억한 물건 없음')
		return StepResult(True, text, {'objects': objects})


REGISTRY: Final[dict[str, type[Step]]] = {
	cls.kind: cls for cls in (
		SenseStep, WalkStep, GoToStep, LookStep, FindStep, WaitStep,
		ReportStep)
}
