"""띄워 둔 팔 노드 — `arm_pick_node`를 한 번 띄워 두고 여러 번 부른다.

단계마다 `ros2 run`으로 새로 띄우면 프로세스 시작·발견·연결 대기·1초 대기가 매번 들었다.
노드는 따로 만든 context와 실행기로 돈다 (부르는 쪽의 rclpy와 섞이지 않게) — 그래서
액션 서버 콜백 안에서도 부를 수 있다 (`pick_server`). `rospider_task scatter_task`도 쓴다.

    from rospider_manipulation.arm_runner import run_arm
    is_ok, log = run_arm({'stage': 'pick', 'target': '[0.2, 0.0, 0.0075]', ...})
"""
from typing import Final

ARM_LOG: Final[str] = '/tmp/rospider_arm_{stage}.log'  # 마지막 팔 노드 출력


class _ArmLog:
	"""띄워 둔 팔 노드의 로그를 모은다 (단계별 파일로 남긴다)."""

	def __init__(self) -> None:
		self.lines: list[str] = []

	def _add(self, level: str, message: str) -> None:
		self.lines.append(f'[{level}] {message}')

	def debug(self, message: str, **_) -> None:
		"""DEBUG 한 줄."""
		self._add('DEBUG', message)

	def info(self, message: str, **_) -> None:
		"""INFO 한 줄."""
		self._add('INFO', message)

	def warning(self, message: str, **_) -> None:
		"""WARN 한 줄."""
		self._add('WARN', message)

	warn = warning

	def error(self, message: str, **_) -> None:
		"""ERROR 한 줄."""
		self._add('ERROR', message)


_ARM: dict = {}  # 띄워 둔 팔 노드 (node, executor, context, 기본값)


def arm_node():  # noqa: ANN201 — ArmPickNode
	"""팔 노드를 한 번 띄워 둔다."""
	if _ARM:
		return _ARM['node']
	import rclpy
	from rclpy.context import Context
	from rclpy.executors import SingleThreadedExecutor
	from rclpy.parameter import Parameter

	from rospider_manipulation.arm_pick_node import ArmPickNode

	class ArmServer(ArmPickNode):
		log = _ArmLog()

		def get_logger(self):  # noqa: ANN201 — rclpy 로거 자리
			"""rclpy 로거 대신 모으는 로그."""
			return self.log

	context = Context()
	rclpy.init(context=context)
	node = ArmServer(
		context=context,
		parameter_overrides=[
			Parameter('use_sim_time', value=True),
			Parameter('use_odom', value=False),
		],
	)
	executor = SingleThreadedExecutor(context=context)
	executor.add_node(node)
	defaults = {
		name: node.get_parameter(name).value
		for name in node._parameters  # noqa: SLF001 — 선언된 전부
	}
	_ARM.update(node=node, executor=executor, context=context,
				defaults=defaults)
	return node


def close_arm() -> None:
	"""띄워 둔 팔 노드를 내린다."""
	if not _ARM:
		return
	_ARM['executor'].shutdown()
	_ARM['node'].destroy_node()
	_ARM['context'].try_shutdown()
	_ARM.clear()


def parameter_value(value, default):  # noqa: ANN001, ANN201
	"""`-p key:=value` 문자열을 선언된 기본값의 형으로 (ros2 run과 같게 YAML)."""
	import yaml

	value = yaml.safe_load(str(value)) if isinstance(value, str) else value
	if isinstance(default, float):
		return float(value)
	if isinstance(default, list) and default and isinstance(default[0], float):
		return [float(v) for v in value]
	return value


def run_arm(arguments: dict, log_file: str = ARM_LOG) -> tuple[bool, str]:
	"""팔 노드로 한 번 → (성공, 로그). 파라미터는 매번 기본값 + 이번 인자 —
	새로 띄우던 때와 같게 이전 호출 값이 남지 않는다. 로그는 단계별 파일에도 남긴다.
	"""
	from rclpy.parameter import Parameter

	node = arm_node()
	values = dict(_ARM['defaults'])
	for key, value in arguments.items():
		if key in values and key not in ('use_sim_time', 'use_odom'):
			values[key] = parameter_value(value, values[key])
	node.set_parameters([Parameter(k, value=v) for k, v in values.items()])
	node.load_parameters()
	node.log.lines.clear()
	try:
		ok = node.run(list(values['target']), list(values['place']))
	except Exception as error:  # noqa: BLE001 — 로그에 남기고 실패로
		node.log.error(repr(error))
		ok = False
	text = '\n'.join(node.log.lines)
	with open(log_file.format(stage=values['stage']), 'w',
				encoding='utf-8') as file:
		file.write(text + '\n')
	return ok, text


def selftest() -> None:
	"""`-p` 문자열 → 선언된 형."""
	assert parameter_value('[0.1, 2]', [0.0]) == [0.1, 2.0]
	assert parameter_value('true', False) is True
	assert parameter_value(3, 0.0) == 3.0
	assert parameter_value('pick', '') == 'pick'
	assert parameter_value('[jenga_1]', ['a']) == ['jenga_1']
	print('selftest OK')


if __name__ == '__main__':
	selftest()
