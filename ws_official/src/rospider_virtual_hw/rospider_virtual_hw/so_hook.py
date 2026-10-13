"""x86에서 공식 노드를 고치지 않고 돌리기 위한 import 가로채기.

공식 파이썬 코드는 그대로 두고, **하드웨어에 묶인 모듈 넷만** 바꿔 끼운다.

공식 모듈 → 왜 못 쓰나 → 대신

- ``kinematics.kinematics`` → aarch64 `.so`
  → ARM64 서버에 함수 호출을 보냄 (``so_server.py``)
- ``arm_kinematics.forward_kinematics`` → aarch64 `.so` → 같음
- ``arm_kinematics.inverse_kinematics`` → aarch64 `.so` → 같음
- ``ros_robot_controller.ros_robot_controller_sdk`` → STM32 보드 시리얼
  → 시뮬 보드 (``sim_board``)

켜는 법 (환경변수, ``sitecustomize``가 읽는다):
    ROSPIDER_SO_SERVER=127.0.0.1:5601   앞의 셋
    ROSPIDER_SIM_BOARD=1                보드
aarch64(실기체)에서는 ``.so`` 쪽을 켜지 않는다 — 진짜를 그대로 쓴다.
"""
import importlib.abc
import importlib.machinery
import os
import platform
import socket
import sys
import threading
import types
from typing import Any, Final

from rospider_virtual_hw import so_wire

REMOTE_MODULES: Final[tuple[str, ...]] = (
	'kinematics.kinematics',
	'arm_kinematics.forward_kinematics',
	'arm_kinematics.inverse_kinematics',
)
# 순수 함수만 있는 모듈: 같은 입력이면 같은 출력이라 결과를 기억해 다시
# 쓴다 (값이 정확히 같다).
# 보행은 한 주기 궤적이 되풀이되므로 첫 주기 뒤로는 거의 다 기억에서 나온다
PURE_MODULES: Final[tuple[str, ...]] = ('kinematics.kinematics',)
MEMO_LIMIT: Final[int] = 200_000
BOARD_MODULE: Final[str] = 'ros_robot_controller.ros_robot_controller_sdk'
ENV_SERVER: Final[str] = 'ROSPIDER_SO_SERVER'
ENV_BOARD: Final[str] = 'ROSPIDER_SIM_BOARD'


class Connection:
	"""프로세스당 하나인 서버 연결. 여러 스레드가 같이 쓴다."""

	_instance: 'Connection | None' = None

	def __init__(self, address: str) -> None:
		host, port = address.rsplit(':', 1)
		self._address = (host, int(port))
		self._lock = threading.Lock()
		self._sock: socket.socket | None = None
		self._pid = os.getpid()

	@classmethod
	def get(cls) -> 'Connection':
		"""이 프로세스의 연결."""
		if cls._instance is None or cls._instance._pid != os.getpid():
			cls._instance = cls(os.environ[ENV_SERVER])
		return cls._instance

	def request(self, *message: Any) -> Any:
		"""요청 하나를 보내고 답을 받는다.

		서버 쪽 예외는 같은 이름으로 다시 던진다.
		"""
		with self._lock:
			if self._sock is None:
				self._sock = socket.create_connection(self._address, timeout=30)
				self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
			so_wire.send(self._sock, message)
			reply = so_wire.recv(self._sock)
		if reply[0] == 'ok':
			return so_wire.decode(reply[1], make_geometry, RemoteObject)
		_, name, text, trace = reply
		error_type = {
			'ValueError': ValueError, 'TypeError': TypeError,
			'IndexError': IndexError, 'KeyError': KeyError,
			'ZeroDivisionError': ZeroDivisionError,
		}.get(name, RuntimeError)
		raise error_type(f'[원격 {name}] {text}\n{trace}')


def make_geometry(name: str, fields: dict) -> Any:
	"""서버가 보낸 geometry 값을 진짜 ROS 메시지로."""
	from geometry_msgs import msg
	value = getattr(msg, name)()
	for key, field in fields.items():
		setattr(value, key, field)
	return value


class RemoteObject:
	"""서버가 보관한 객체 (예: ForwardKinematics)의 대리."""

	def __init__(self, number: int) -> None:
		object.__setattr__(self, '_number', number)

	def __getattr__(self, name: str) -> Any:
		if name.startswith('__'):
			raise AttributeError(name)
		number = self._number

		def method(*args: Any, **kwargs: Any) -> Any:
			return Connection.get().request(
				'method', number, name, so_wire.encode(args),
				so_wire.encode(kwargs)
			)

		return method

	def __del__(self) -> None:
		try:
			Connection.get().request('drop', self._number)
		except Exception:  # noqa: BLE001 — 끝날 때는 조용히
			pass


def remote_module(name: str) -> types.ModuleType:
	"""원격 모듈 대리를 만든다 (공개 이름마다 함수 하나)."""
	module = types.ModuleType(name)
	module.__file__ = f'<remote {os.environ[ENV_SERVER]}>'
	names = Connection.get().request('import', name)
	pure = name in PURE_MODULES
	memo: dict[Any, Any] = {}
	for attr, is_callable in names.items():
		if not is_callable:
			continue

		def call(*args: Any, _attr: str = attr, **kwargs: Any) -> Any:
			if pure:
				key = (_attr, _freeze(args), _freeze(kwargs))
				if key in memo:
					return memo[key]
				result = Connection.get().request(
					'call', name, _attr, _plain(args), _plain(kwargs)
				)
				if len(memo) >= MEMO_LIMIT:
					memo.clear()
				memo[key] = result
				return result
			return Connection.get().request(
				'call', name, _attr, so_wire.encode(args),
				so_wire.encode(kwargs)
			)

		call.__name__ = call.__qualname__ = attr
		setattr(module, attr, call)
	return module


def _freeze(value: Any) -> Any:
	"""기억 열쇠 (리스트·딕셔너리·numpy 배열을 튜플로).

	공식 MovingGenerator·PoseTransformer는 numpy 배열을 넘긴다 — 그대로는
	열쇠가 못 된다.
	"""
	if isinstance(value, (list, tuple)):
		return tuple(_freeze(v) for v in value)
	if isinstance(value, dict):
		return tuple(sorted((k, _freeze(v)) for k, v in value.items()))
	if type(value).__module__ == 'numpy':
		return _freeze(value.tolist()) if hasattr(value, 'tolist') else value
	return value


def _plain(value: Any) -> Any:
	"""numpy 숫자를 파이썬 숫자로 (서버 빠른 길은 변환을 안 한다)."""
	if isinstance(value, (list, tuple)):
		items = [_plain(v) for v in value]
		return items if isinstance(value, list) else tuple(items)
	if isinstance(value, dict):
		return {k: _plain(v) for k, v in value.items()}
	if type(value).__module__ == 'numpy':
		# 배열은 리스트로 (.so 인자는 시퀀스를 받는다), 스칼라는 파이썬 숫자로
		if getattr(value, 'ndim', 0):
			return value.tolist()
		return value.item() if hasattr(value, 'item') else value
	return value


class _Loader(importlib.abc.Loader):
	"""모듈 이름에 따라 원격 대리나 시뮬 보드를 돌려준다."""

	def create_module(
		self, spec: importlib.machinery.ModuleSpec
	) -> types.ModuleType:
		"""시뮬 보드 모듈이나 원격 모듈 대리를 만든다."""
		if spec.name == BOARD_MODULE:
			from rospider_virtual_hw import sim_board
			module = types.ModuleType(spec.name)
			module.__dict__.update({
				k: v for k, v in vars(sim_board).items()
				if not k.startswith('__')
			})
			module.__file__ = sim_board.__file__
			return module
		return remote_module(spec.name)

	def exec_module(self, module: types.ModuleType) -> None:
		"""할 일 없음 (create_module에서 다 채웠다)."""
		pass


class _Finder(importlib.abc.MetaPathFinder):
	"""가로챌 모듈만 찾는다. 나머지는 원래 경로로."""

	def __init__(self, names: tuple[str, ...]) -> None:
		self._names = names

	def find_spec(self, fullname: str, path: Any, target: Any = None) -> Any:
		"""가로챌 이름이면 우리 로더로 된 spec, 아니면 None."""
		if fullname not in self._names:
			return None
		return importlib.machinery.ModuleSpec(fullname, _Loader())


def install() -> None:
	"""환경변수에 따라 가로채기를 건다 (sitecustomize가 부른다)."""
	names: list[str] = []
	if os.environ.get(ENV_SERVER) and platform.machine() != 'aarch64':
		names.extend(REMOTE_MODULES)
	if os.environ.get(ENV_BOARD) == '1':
		names.append(BOARD_MODULE)
	if names and not any(isinstance(f, _Finder) for f in sys.meta_path):
		sys.meta_path.insert(0, _Finder(tuple(names)))
