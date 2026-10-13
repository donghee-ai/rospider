"""공식 aarch64 확장 모듈을 원격으로 부르는 통신 형식 (서버·클라이언트 공통).

메시지 한 개 = 4바이트 길이(big-endian) + pickle. 양쪽 다 Python 3.10이다.
pickle을 쓰므로 **같은 PC 안(127.0.0.1)에서만** 연다.

값은 그대로 보내되, 두 가지만 바꿔 싣는다.
- geometry_msgs 모양 객체 (Pose·Point·Quaternion·Vector3): 서버에는 ROS가 없어 같은
  모양의 빈 클래스(스텁)로 돌고, 클라이언트에는 진짜 ROS 메시지가 있다.
  ``('__geom__', 이름, {필드})``로 실어 받는 쪽 클래스로 다시 만든다
- 그 밖에 보낼 수 없는 객체 (예: ForwardKinematics 인스턴스): 서버가 보관하고
  ``('__ref__', 번호)``만 보낸다. 클라이언트는 그 번호로 메서드를 부른다
"""
import pickle
import socket
import struct
from collections.abc import Callable
from typing import Any, Final

HEADER: Final[struct.Struct] = struct.Struct('>I')
PLAIN: Final[tuple[type, ...]] = (
	type(None), bool, int, float, str, bytes, complex
)
GEOMETRY: Final[tuple[str, ...]] = ('Pose', 'Point', 'Quaternion', 'Vector3')
FIELDS: Final[dict[str, tuple[str, ...]]] = {
	'Pose': ('position', 'orientation'),
	'Point': ('x', 'y', 'z'),
	'Vector3': ('x', 'y', 'z'),
	'Quaternion': ('x', 'y', 'z', 'w'),
}


def send(sock: socket.socket, obj: Any) -> None:
	"""객체 하나를 보낸다."""
	data = pickle.dumps(obj, protocol=4)
	sock.sendall(HEADER.pack(len(data)) + data)


def recv(sock: socket.socket) -> Any:
	"""객체 하나를 받는다. 연결이 끊기면 ConnectionError."""
	head = _read(sock, HEADER.size)
	return pickle.loads(_read(sock, HEADER.unpack(head)[0]))


def _read(sock: socket.socket, size: int) -> bytes:
	"""정확히 size 바이트를 읽는다."""
	chunks, left = [], size
	while left:
		chunk = sock.recv(min(left, 1 << 16))
		if not chunk:
			raise ConnectionError('so_wire: 연결이 끊겼다')
		chunks.append(chunk)
		left -= len(chunk)
	return b''.join(chunks)


def encode(value: Any, keep: Callable[[Any], int] | None = None) -> Any:
	"""보낼 수 있는 모양으로 바꾼다.

	Args:
	    value: 보낼 값.
	    keep: 보낼 수 없는 객체를 맡기고 번호를 돌려주는 함수 (서버만).
	        없으면 그런 객체를 만나면 TypeError.

	Returns:
	    pickle로 보낼 수 있는 값.
	"""
	if isinstance(value, PLAIN):
		return value
	if isinstance(value, (list, tuple)):
		items = [encode(v, keep) for v in value]
		return items if isinstance(value, list) else tuple(items)
	if isinstance(value, dict):
		return {k: encode(v, keep) for k, v in value.items()}
	if type(value).__module__ == 'numpy':
		# 배열·스칼라: 받는 쪽이 numpy로 다시 만든다 (서버·클라이언트 모두 numpy 있음)
		if hasattr(value, 'tolist') and hasattr(value, 'dtype'):
			return ('__nd__', value.tolist(), str(value.dtype), value.ndim)
	name = type(value).__name__
	if name in GEOMETRY:
		return (
			'__geom__', name,
			{f: encode(getattr(value, f), keep) for f in FIELDS[name]}
		)
	if keep is None:
		raise TypeError(f'so_wire: 보낼 수 없는 값 {type(value)!r}')
	return ('__ref__', keep(value))


def decode(value: Any, make: Callable[[str, dict], Any],
	ref: Callable[[int], Any] | None = None) -> Any:
	"""encode의 반대.

	Args:
	    value: 받은 값.
	    make: (이름, 필드) → geometry 객체를 만드는 함수.
	    ref: 번호 → 객체 (서버는 보관한 객체, 클라이언트는 원격 객체 대리).

	Returns:
	    받는 쪽에서 쓸 값.
	"""
	if isinstance(value, list):
		return [decode(v, make, ref) for v in value]
	if isinstance(value, tuple):
		if len(value) == 3 and value[0] == '__geom__':
			fields = {k: decode(v, make, ref) for k, v in value[2].items()}
			return make(value[1], fields)
		if len(value) == 4 and value[0] == '__nd__':
			import numpy
			array = numpy.array(value[1], dtype=value[2])
			return array if value[3] else array[()]
		if len(value) == 2 and value[0] == '__ref__':
			if ref is None:
				raise TypeError('so_wire: 원격 객체 번호를 받을 수 없다')
			return ref(value[1])
		return tuple(decode(v, make, ref) for v in value)
	if isinstance(value, dict):
		return {k: decode(v, make, ref) for k, v in value.items()}
	return value
