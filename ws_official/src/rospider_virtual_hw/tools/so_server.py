#!/usr/bin/env python3
"""공식 aarch64 확장 모듈을 대신 실행해 주는 서버 (ARM64 컨테이너, qemu).

공식 `kinematics.so`(다리 IK·보행 궤적)와 `arm_kinematics/*_kinematics.so`(팔 IK·FK)는
aarch64 바이너리라 x86 PC의 파이썬이 import하지 못한다. x86 쪽 공식 노드는 그대로 두고
(`sitecustomize`가 이 세 모듈의 import만 가로챈다 — ``rospider_virtual_hw.so_hook``),
**모듈 안의 함수 호출만** 여기로 보낸다.

연결 하나 = 공식 프로세스 하나 = 이 서버의 자식 프로세스 하나 (fork). 실기체에서 노드마다
`.so`를 따로 불러 상태(set_link 등)를 따로 갖는 것과 같다.

띄우기 (docker compose `official-so`):
    python so_server.py --driver /drv --port 5601

``/drv``는 공식 `driver/` 폴더 (그 안의 kinematics/, arm_kinematics/).
ARM64 컨테이너에는 ROS가 없어 geometry_msgs는 같은 모양의 빈 클래스로 대신한다.
"""
import argparse
import importlib
import itertools
import pathlib
import socketserver
import sys
import traceback
import types
from typing import Any, Final

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
# so_wire는 패키지 안에 있다 (설치 공간·소스 어느 쪽에서 띄워도 찾게)
for candidate in (HERE.parent / 'rospider_virtual_hw', HERE):
	if (candidate / 'so_wire.py').exists():
		sys.path.insert(0, str(candidate))
		break
import so_wire  # noqa: E402

# 원격으로 열어 주는 모듈 (그 밖은 거절)
MODULES: Final[tuple[str, ...]] = (
	'kinematics.kinematics',
	'arm_kinematics.forward_kinematics',
	'arm_kinematics.inverse_kinematics',
)
DEFAULT_PORT: Final[int] = 5601
# 입력·출력이 숫자와 튜플·리스트뿐인 모듈 (geometry·객체가 오가지 않는다)
PURE: Final[tuple[str, ...]] = ('kinematics.kinematics',)


class Plain:
	"""변환 없이 그대로 보낼 결과."""

	__slots__ = ('value',)

	def __init__(self, value: Any) -> None:
		self.value = value


def stub_geometry_msgs() -> None:
	"""geometry_msgs.msg의 최소 대체물 (공식 transform.py가 import한다)."""

	class _Fields:

		_names: tuple[str, ...] = ()

		def __init__(self, **kw: Any) -> None:
			for name in self._names:
				setattr(self, name, kw.get(name, 1.0 if name == 'w' else 0.0))

	class Point(_Fields):
		_names = ('x', 'y', 'z')

	class Vector3(_Fields):
		_names = ('x', 'y', 'z')

	class Quaternion(_Fields):
		_names = ('x', 'y', 'z', 'w')

	class Pose:

		def __init__(self, **kw: Any) -> None:
			self.position = kw.get('position', Point())
			self.orientation = kw.get('orientation', Quaternion())

	msg = types.ModuleType('geometry_msgs.msg')
	msg.Pose, msg.Point = Pose, Point
	msg.Quaternion, msg.Vector3 = Quaternion, Vector3
	pkg = types.ModuleType('geometry_msgs')
	pkg.msg = msg
	sys.modules.setdefault('geometry_msgs', pkg)
	sys.modules.setdefault('geometry_msgs.msg', msg)


def make_geometry(name: str, fields: dict) -> Any:
	"""클라이언트가 보낸 geometry 값을 스텁 객체로."""
	return getattr(sys.modules['geometry_msgs.msg'], name)(**fields)


class Handler(socketserver.BaseRequestHandler):
	"""연결 하나 (자식 프로세스 하나)를 처리한다."""

	def handle(self) -> None:
		"""요청을 끊길 때까지 받는다."""
		objects: dict[int, Any] = {}
		numbers = itertools.count(1)

		def keep(obj: Any) -> int:
			key = next(numbers)
			objects[key] = obj
			return key

		def ref(key: int) -> Any:
			return objects[key]

		while True:
			try:
				request = so_wire.recv(self.request)
			except ConnectionError:
				return
			try:
				result = self.run(request, objects, ref)
				reply = ('ok', result.value if isinstance(result, Plain)
					else so_wire.encode(result, keep))
			except Exception as error:  # noqa: BLE001 — 그대로 클라이언트에 돌려준다
				reply = (
					'error', type(error).__name__, str(error),
					traceback.format_exc()
				)
			so_wire.send(self.request, reply)

	@staticmethod
	def run(request: tuple, objects: dict[int, Any], ref: Any) -> Any:
		"""요청 하나를 실행한다.

		요청 모양:
		    ('import', 모듈)                         → 공개 이름 목록 {이름: 호출 가능?}
		    ('call', 모듈, 이름, args, kwargs)       → 모듈 함수·클래스 호출
		    ('method', 번호, 이름, args, kwargs)     → 보관한 객체의 메서드
		    ('getattr', 번호, 이름)                  → 보관한 객체의 속성
		    ('drop', 번호)                           → 보관한 객체 버리기
		"""
		kind = request[0]
		if kind == 'import':
			module = load(request[1])
			return {
				name: callable(getattr(module, name))
				for name in dir(module) if not name.startswith('__')
			}
		if kind == 'drop':
			objects.pop(request[1], None)
			return None
		if kind == 'call' and request[1] in PURE:
			# 빠른 길: 숫자·튜플만 오가는 다리 IK. 변환을 건너뛴다
			# (qemu 위 파이썬이 느리다)
			function = getattr(load(request[1]), request[2])
			return Plain(function(*request[3], **request[4]))
		args = (
			so_wire.decode(request[3], make_geometry, ref)
			if kind != 'getattr' else ()
		)
		kwargs = (
			so_wire.decode(request[4], make_geometry, ref)
			if kind != 'getattr' else {}
		)
		if kind == 'call':
			return getattr(load(request[1]), request[2])(*args, **kwargs)
		target = objects[request[1]]
		if kind == 'method':
			return getattr(target, request[2])(*args, **kwargs)
		if kind == 'getattr':
			return getattr(target, request[2])
		raise ValueError(f'모르는 요청 {kind!r}')


_LOADED: dict[str, types.ModuleType] = {}


def load(name: str) -> types.ModuleType:
	"""허용한 모듈만 import한다.

	한 번 읽은 모듈은 들고 있는다 — qemu 위에서는 import_module 조회만으로 0.9 ms가
	들어 호출(0.04 ms)보다 20배 느렸다.
	"""
	module = _LOADED.get(name)
	if module is None:
		if name not in MODULES:
			raise ImportError(f'{name}은(는) 원격으로 열지 않는다')
		module = _LOADED[name] = importlib.import_module(name)
	return module


class Server(socketserver.ForkingMixIn, socketserver.TCPServer):
	"""연결마다 자식 프로세스 (모듈 상태를 프로세스마다 따로)."""

	allow_reuse_address = True
	daemon_threads = True


def main() -> None:
	"""서버를 띄운다."""
	parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	parser.add_argument('--driver', required=True, help='공식 driver/ 폴더')
	parser.add_argument('--host', default='127.0.0.1')
	parser.add_argument('--port', type=int, default=DEFAULT_PORT)
	parser.add_argument(
		'--check', action='store_true', help='모듈을 다 불러 보고 끝낸다'
	)
	args = parser.parse_args()
	driver = pathlib.Path(args.driver)
	sys.path.insert(0, str(driver / 'kinematics'))
	sys.path.insert(0, str(driver / 'arm_kinematics'))
	stub_geometry_msgs()
	if args.check:
		for name in MODULES:
			print(name, sorted(Handler.run(('import', name), {}, None)))
		return
	with Server((args.host, args.port), Handler) as server:
		print(f'so_server: {args.host}:{args.port} ({", ".join(MODULES)})',
			flush=True)
		server.serve_forever()


if __name__ == '__main__':
	main()
