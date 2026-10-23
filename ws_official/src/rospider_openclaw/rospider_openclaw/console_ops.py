"""콘솔의 운영 동작 — 지도 세션(스택 올리고 내리기·순간이동·저장)과 OpenClaw 에이전트.

둘 다 바깥 프로그램(``stack.sh``·``reset_pose.py``·``map_saver_cli``·``openclaw``)을
subprocess로 부른다. ROS 노드(console.py)는 여기에 위임만 한다. 경로는 파라미터로
받고, 기본값은 설치 공간(ament index)에서 찾는다 — 절대 경로를 적지 않는다.
"""
import json
import pathlib
import subprocess
import time
from typing import Any, Callable, Final

AGENT_TIMEOUT_S: Final[float] = 600.0
SLAM_RESTART_GUARD_S: Final[float] = 90.0  # 두 번 올리면 Cartographer가 죽는다


def default_tools_dir() -> pathlib.Path:
	"""rospider_virtual_hw/tools (소스 트리). 없으면 설치 공간의 tools."""
	from ament_index_python.packages import get_package_share_directory
	share = pathlib.Path(get_package_share_directory('rospider_virtual_hw'))
	# <ws>/install/<pkg>/share/<pkg> → <ws>/src/rospider_virtual_hw/tools
	source = share.parents[3] / 'src' / 'rospider_virtual_hw' / 'tools'
	return source if source.exists() else share / 'tools'


def default_world_sdf() -> str:
	"""집 월드(tb3_house) SDF — 설치 공간. 없으면 '' (채점 없이 돈다)."""
	try:
		from ament_index_python.packages import get_package_share_directory
		path = pathlib.Path(get_package_share_directory('rospider_gazebo')) \
			/ 'worlds' / 'rospider_tb3_house.sdf'
		return str(path) if path.exists() else ''
	except Exception:  # noqa: BLE001 — 패키지가 없으면 채점 없이
		return ''


class SlamSession:
	"""지도 세션 — start: 덧씌우기 SLAM(다리 오도메트리·기본 Cartographer), save, stop."""

	def __init__(
		self, tools: pathlib.Path, maps: pathlib.Path,
		start: tuple[float, float, float], on_start: Callable[[], None],
	):
		self.tools, self.maps, self.start = tools, maps, start
		self._on_start = on_start  # 노드가 옛 지도·점수를 비우는 자리
		self._started = 0.0

	def control(self, action: str) -> str:
		"""동작 하나를 실행하고 화면에 보일 한 줄을 돌려준다."""
		if action == 'start':
			return self._start_session()
		if action == 'save':
			return self._save()
		if action == 'stop':
			self._stack('stop-overlay')
			return '지도 세션 끝'
		return '모르는 동작'

	def _stack(self, *args: str, is_blocking: bool = True) -> None:
		cmd = [str(self.tools / 'stack.sh'), *args]
		if is_blocking:
			subprocess.run(cmd, timeout=60)
		else:
			subprocess.Popen(cmd)

	def _start_session(self) -> str:
		if time.time() - self._started < SLAM_RESTART_GUARD_S:
			return '지도 세션이 방금 시작됐다 — 두 번 올리면 Cartographer가 죽는다'
		self._started = time.time()
		self._on_start()
		# 길 따라가기·비교 판이 남아 있으면 같이 내린다 (사용자가 확인함)
		subprocess.run(['pkill', '-9', '-f', 'tools/compare.sh slam'])
		subprocess.run(['pkill', '-9', '-f', '[r]oute_drive'])
		self._stack('stop-overlay')
		subprocess.run(
			['python3', str(self.tools / 'reset_pose.py')]
			+ [str(v) for v in self.start], timeout=30
		)
		# 점유 가중 20은 느린 보행 기록에서 나빠져 기본 설정으로
		self._stack(
			'overlay', 'odom:=leg', 'slam:=cartographer', is_blocking=False)
		return '지도 시작 (덧씌우기 SLAM 올리는 중, 30 s)'

	def _save(self) -> str:
		self.maps.mkdir(parents=True, exist_ok=True)
		name = self.maps / time.strftime('console_%m%d_%H%M%S')
		subprocess.run([
			'ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(name),
			'--ros-args', '-p', 'use_sim_time:=true'
		], timeout=60)
		return f'저장: {name}.pgm/.yaml'


class AgentChat:
	"""OpenClaw 에이전트와의 대화 (CLI ``openclaw agent``, 세션이 이어진다)."""

	def __init__(self, agent: str, timeout_s: float = AGENT_TIMEOUT_S):
		self.agent, self.timeout_s = agent, timeout_s
		self.log: list[dict[str, Any]] = []

	def ask(self, text: str) -> dict[str, Any]:
		"""한 마디 보내고 답과 활동 요약을 기록 항목으로."""
		started = time.time()
		info: dict[str, Any] = {}
		try:
			run = subprocess.run(
				['openclaw', 'agent', '--agent', self.agent, '--message', text,
					'--json'],
				capture_output=True, text=True, timeout=self.timeout_s
			)
			reply, info = parse_agent_json(run.stdout or '')
			if not reply:
				reply = (run.stdout or '').strip() or (run.stderr or '').strip()
		except subprocess.TimeoutExpired:
			reply = f'(에이전트가 {self.timeout_s:.0f}초 안에 답하지 않음)'
			info = {'status': 'timeout'}
		except FileNotFoundError:
			reply = '(openclaw 명령이 없음 — 컨테이너 안에서 돌려야 한다)'
			info = {'status': 'missing'}
		entry = {
			'time': started, 'seconds': round(time.time() - started, 1),
			'user': text, 'reply': reply, **info,
		}
		self.log.append(entry)
		return entry


def parse_agent_json(raw: str) -> tuple[str, dict]:
	"""`openclaw agent --json` 결과 → (답 글, 활동 요약).

	활동 요약은 Control UI의 '도구 활동 줄'과 같은 정보다: 도구 호출 수·이름,
	실패 수, 모델, 걸린 시간, 끝난 이유. 없는 항목은 빼고 돌려준다.
	"""
	try:
		data = json.loads(raw)
	except ValueError:
		return '', {}
	result = data.get('result') or {}
	meta = result.get('meta') or {}
	text = ''
	for payload in result.get('payloads') or []:
		text += str(payload.get('text') or '')
	text = text.strip() or str(meta.get('finalAssistantVisibleText') or '')
	tools = meta.get('toolSummary') or {}
	execution = meta.get('executionTrace') or {}
	completion = meta.get('completion') or {}
	info = {
		'status': data.get('status'),
		'summary': data.get('summary'),
		'model': execution.get('winnerModel'),
		'duration_ms': meta.get('durationMs'),
		'tool_calls': tools.get('calls'),
		'tool_failures': tools.get('failures'),
		'tools': tools.get('tools') or [],
		'finish': (
			completion.get('stopReason') or completion.get('finishReason')
		),
		'refusal': completion.get('refusal'),
	}
	return text, {k: v for k, v in info.items() if v not in (None, '')}


def dashboard_url() -> str | None:
	"""OpenClaw Control UI 주소 (토큰 포함). 게이트웨이가 없으면 None."""
	try:
		run = subprocess.run(
			['openclaw', 'dashboard', '--no-open', '--json'],
			capture_output=True, text=True, timeout=10
		)
		info = json.loads(run.stdout)
		return str(info.get('url') or info.get('dashboardUrl') or '') or None
	except Exception:  # noqa: BLE001 — 없으면 링크만 빠진다
		return None
