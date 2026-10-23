"""임무 감독 노드 — 시나리오를 자동으로, 또는 대화로 한 단계씩 돌린다.

서비스 (``~/``)
- ``start`` (interfaces/SetString): 시나리오 이름 또는 경로. ``auto`` 파라미터가
  참이면 끝까지, 아니면 첫 단계 앞에서 멈춘다
- ``next`` (Trigger): 멈춰 있을 때 한 단계 실행
- ``status`` (Trigger): JSON — 시나리오·현재 단계·지난 결과
- ``abort`` (Trigger): 멈춤

토픽 ``/rospider/mission/status`` (String JSON, latched) — RViz·OpenClaw·
녹화가 같이 본다. 보고서는 ``log_dir/<시나리오>_<시각>.md``.
"""
import json
import pathlib
import threading
import time
from typing import Any, Final

import rclpy
from interfaces.srv import SetString
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rospider_mission.context import MissionContext
from rospider_mission.scenario import Scenario
from rospider_mission.steps import StepResult

TOPIC_STATUS: Final[str] = '/rospider/mission/status'


class MissionDirector(Node):
	"""시나리오 실행기."""

	def __init__(self) -> None:
		super().__init__('mission_director')
		self.declare_parameter('auto', True)
		self.declare_parameter('log_dir', '~/rospider_voice/mission')
		self.declare_parameter('scenario', '')
		self._auto = bool(self.get_parameter('auto').value)
		log_dir = pathlib.Path(
			str(self.get_parameter('log_dir').value)).expanduser()

		self._ctx = MissionContext(self, log_dir)
		self._scenario: Scenario | None = None
		self._index = 0
		self._results: list[dict[str, Any]] = []
		self._state = 'idle'  # idle | paused | running | done | aborted
		self._abort = threading.Event()
		self._go = threading.Event()
		self._thread: threading.Thread | None = None

		group = ReentrantCallbackGroup()
		latched = QoSProfile(
			depth=1, reliability=ReliabilityPolicy.RELIABLE,
			durability=DurabilityPolicy.TRANSIENT_LOCAL)
		self._status_pub = self.create_publisher(String, TOPIC_STATUS, latched)
		self.create_service(
			SetString, '~/start', self.start_callback, callback_group=group)
		self.create_service(
			Trigger, '~/next', self.next_callback, callback_group=group)
		self.create_service(
			Trigger, '~/status', self.status_callback, callback_group=group)
		self.create_service(
			Trigger, '~/abort', self.abort_callback, callback_group=group)
		self._publish()
		initial = str(self.get_parameter('scenario').value)
		self._initial_timer = None
		if initial:
			# 한 번만 — 주기 타이머로 두면 끝난 뒤 또 시작한다 (10-15 첫 판이 두 번 돌았다)
			self._initial_timer = self.create_timer(
				3.0, lambda: self._kick_once(initial))
		self.get_logger().info(
			f'준비 — auto={self._auto}, 기록 {log_dir}')

	# --- 서비스 -------------------------------------------------------------

	def start_callback(
		self, request: SetString.Request, response: SetString.Response,
	) -> SetString.Response:
		"""시나리오를 읽고 시작한다."""
		try:
			message = self._kick(request.data.strip())
		except Exception as error:  # noqa: BLE001
			response.success = False
			response.message = f'시나리오 못 읽음: {error}'
			return response
		response.success = True
		response.message = message
		return response

	def next_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""멈춰 있으면 한 단계 더."""
		if self._scenario is None or self._state not in ('paused',):
			response.success = False
			response.message = f'지금 상태 {self._state} — next 불가'
			return response
		self._go.set()
		response.success = True
		response.message = f'단계 {self._index + 1} 시작'
		return response

	def status_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""JSON 상태."""
		response.success = True
		response.message = json.dumps(self._status(), ensure_ascii=False)
		return response

	def abort_callback(
		self, request: Trigger.Request, response: Trigger.Response,
	) -> Trigger.Response:
		"""멈춘다 (지금 단계는 끝나야 멈춤)."""
		self._abort.set()
		self._go.set()
		response.success = True
		response.message = '중단 요청'
		return response

	# --- 실행 ---------------------------------------------------------------

	def _kick_once(self, name: str) -> None:
		if self._initial_timer is not None:
			self._initial_timer.cancel()
			self._initial_timer = None
		self.get_logger().info(self._kick(name))

	def _kick(self, name: str) -> str:
		if self._thread is not None and self._thread.is_alive():
			if self._state in ('running', 'paused'):
				return f'이미 {self._scenario.name} 진행 중 (상태 {self._state})'
		self._scenario = Scenario.load(name)
		self._index = 0
		self._results = []
		self._abort.clear()
		self._go.clear()
		self._state = 'running' if self._auto else 'paused'
		self._thread = threading.Thread(target=self._loop, daemon=True)
		self._thread.start()
		self._publish()
		outline = ' / '.join(self._scenario.outline())
		return f'{self._scenario.title}: {outline}'

	def _loop(self) -> None:
		assert self._scenario is not None
		for index, step in enumerate(self._scenario.steps):
			self._index = index
			if not self._auto:
				self._state = 'paused'
				self._publish()
				self._go.wait()
				self._go.clear()
			if self._abort.is_set():
				self._state = 'aborted'
				self._publish()
				return
			self._state = 'running'
			self._publish()
			started = time.monotonic()
			try:
				result = step.run(self._ctx)
			except Exception as error:  # noqa: BLE001 — 한 단계 실패가 임무를 안 죽이게
				result = StepResult(False, f'오류: {error}')
			result.seconds = round(time.monotonic() - started, 1)
			self._results.append({
				'step': index + 1, 'kind': step.kind, 'name': step.name,
				'ok': result.ok, 'summary': result.summary,
				'seconds': result.seconds, 'data': result.data,
			})
			total = len(self._scenario.steps)
			self.get_logger().info(
				f'[{index + 1}/{total}] {step.describe()} → '
				f'{"OK" if result.ok else "실패"} {result.summary} '
				f'({result.seconds}s)')
			if step.kind == 'report':
				self._write_report()
			self._publish()
		self._index = len(self._scenario.steps)
		self._state = 'done'
		self._publish()

	# --- 상태·보고 ----------------------------------------------------------

	def _status(self) -> dict[str, Any]:
		scenario = self._scenario
		return {
			'state': self._state,
			'scenario': scenario.name if scenario else None,
			'title': scenario.title if scenario else None,
			'step': self._index + 1 if scenario else 0,
			'total': len(scenario.steps) if scenario else 0,
			'current': (scenario.steps[self._index].describe()
				if scenario and self._index < len(scenario.steps) else None),
			'results': self._results[-3:],
			'ok_count': sum(1 for r in self._results if r['ok']),
		}

	def _publish(self) -> None:
		msg = String()
		msg.data = json.dumps(self._status(), ensure_ascii=False)
		self._status_pub.publish(msg)

	def _write_report(self) -> None:
		assert self._scenario is not None
		path = self._ctx.log_dir / (
			f'{self._scenario.name}_{time.strftime("%Y%m%d_%H%M%S")}.md')
		lines = [f'# {self._scenario.title}', '']
		for r in self._results:
			mark = '✓' if r['ok'] else '✗'
			lines.append(
				f'{r["step"]}. {mark} {r["kind"]} {r["name"]} — {r["summary"]} '
				f'({r["seconds"]} s)')
		path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
		self.get_logger().info(f'보고서 {path}')


def main() -> None:
	"""노드 실행."""
	rclpy.init()
	node = MissionDirector()
	executor = MultiThreadedExecutor(num_threads=4)
	executor.add_node(node)
	try:
		executor.spin()
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.try_shutdown()


if __name__ == '__main__':
	main()
