#!/usr/bin/env python3
"""공식 다리 역기구학(`kinematics.so`)을 TCP로 빌려 주는 서버.

`kinematics.so`는 Hiwonder가 소스 없이 넣어 둔 aarch64 바이너리다.
x86 PC에서 직접은 못 부른다. 그래서 **이 서버만 ARM64 컨테이너(qemu
에뮬레이션)에서 돌리고**, 시뮬레이터와 ROS 노드는 x86 그대로 둔 채 TCP로
물어본다. 계산량이 가벼워서 에뮬레이션으로도 남는다 (실측 초당 18,000회
이상, 보행 제어에 필요한 양의 60배).

프로토콜은 JSON 한 줄씩이다.
    요청  {"legs": [[x,y,z], ... 6개 ...]}      좌표는 mm, 몸체 중심 기준
    응답  {"angles": [[coxa,femur,tibia], ...]}  라디안, 공식 부호 규칙
    요청  {"arm": [x, y, z], "pitch": -90}       **팔**. 좌표는 m, 팔 베이스
                                                 기준
    응답  {"joints": [j1..j5], "rpy": [r,p,y]}   라디안. 해가 없으면
                                                 {"joints": null}
    요청  {"cmd_vel": [vx, vy, wz], "pose": [[x,y,z]×6], "period": 1.0,
           "height": 20, "gait": 2}         **공식 보행 궤적** (mm/s, rad/s)
    응답  {"steps": [[[x,y,z]×6] × 50]}      20 ms마다 한 칸 (공식 CmdVelGenerator)
    요청  {"ping": 1}  →  응답 {"pong": 1}

팔 역기구학도 같은 방식이다 (`inverse_kinematics.so`, aarch64 ·
CPython 3.10). 팔 폴더를 `/arm`으로 함께 마운트하면 켜진다.

띄우기 (호스트에서):
    docker run --rm -i --platform linux/arm64 --network host \\
      -v <kinematics 폴더>:/k:ro -v <tools 폴더>:/tools:ro \\
      python:3.10-slim python /tools/ik_server.py --kinematics /k

자세 계산만 한 번 하고 싶으면:
    python3 ik_server.py --kinematics /k --stance
"""
import argparse
import json
import math
import pathlib
import socket
import sys
import threading
import types
from collections.abc import Sequence
from typing import Any, Final

# 공식 build_in_pose.py의 DEFAULT_POSE. 발끝 좌표(mm), 몸체 중심 기준.
# 다리 번호는 공식 규칙을 따른다. 1번이 머리 기준 좌상단이고 반시계로
# 1~6이다. 서보 설정(config.py) 순서와 맞추면 1=LF, 2=LM, 3=LR, 4=RR,
# 5=RM, 6=RF다.
X1: Final[float] = 93.60
Y1: Final[float] = 50.805
Y2: Final[float] = 73.535
INITIAL_X: Final[float] = 70.0
INITIAL_Y: Final[float] = 110.0
INITIAL_HEIGHT: Final[float] = 70.0
DEFAULT_POSE: Final[tuple[tuple[float, float, float], ...]] = (
	(INITIAL_X + X1, INITIAL_Y + Y1 - 20, -INITIAL_HEIGHT),  # 1 LF
	(0.0, INITIAL_Y + Y2, -INITIAL_HEIGHT),  # 2 LM
	(-INITIAL_X - X1, INITIAL_Y + Y1 - 20, -INITIAL_HEIGHT),  # 3 LR
	(-INITIAL_X - X1, -INITIAL_Y - Y1 + 20, -INITIAL_HEIGHT),  # 4 RR
	(0.0, -INITIAL_Y - Y2, -INITIAL_HEIGHT),  # 5 RM
	(INITIAL_X + X1, -INITIAL_Y - Y1 + 20, -INITIAL_HEIGHT),  # 6 RF
)

DEFAULT_HOST: Final[str] = '127.0.0.1'
DEFAULT_PORT: Final[int] = 5599
# 연결을 여러 개 받는다. 다리(보행 노드)와 팔(파지 노드)이 동시에 물어보기
# 때문이다. listen(1) + 한 번에 하나였을 때는 두 번째 클라이언트가 연결
# 거부로 튕겼다.
LISTEN_BACKLOG: Final[int] = 8


def load_kinematics(path: str) -> types.ModuleType:
	"""공식 다리 역기구학 모듈(`kinematics.so`)을 읽어 온다.

	Args:
	    path: kinematics.so가 있는 폴더.

	Returns:
	    불러온 `kinematics` 모듈.
	"""
	sys.path.insert(0, path)
	import kinematics  # noqa: E402  aarch64 바이너리
	return kinematics


def _stub_geometry_msgs() -> None:
	"""`geometry_msgs.msg`의 최소 대체물을 만든다.

	공식 `arm_kinematics/transform.py`가 `Pose`·`Quaternion`을 import한다.
	ARM64 컨테이너에는 ROS가 없다 — ROS를 넣으면 qemu 위에서 수 GB를
	끌어와야 한다. 실제로 쓰는 건 필드 몇 개뿐이라 같은 모양의 빈 클래스면
	충분하다.
	"""

	class _Vector:

		def __init__(
			self,
			x: float = 0.0,
			y: float = 0.0,
			z: float = 0.0,
			w: float = 1.0,
		) -> None:
			self.x, self.y, self.z, self.w = x, y, z, w

	class Pose:

		def __init__(self) -> None:
			self.position = _Vector()
			self.orientation = _Vector()

	msg = types.ModuleType('geometry_msgs.msg')
	msg.Pose = Pose
	msg.Point = msg.Vector3 = msg.Quaternion = _Vector
	pkg = types.ModuleType('geometry_msgs')
	pkg.msg = msg
	sys.modules.setdefault('geometry_msgs', pkg)
	sys.modules.setdefault('geometry_msgs.msg', msg)


def load_arm(path: str | None) -> dict[str, Any] | None:
	"""공식 팔 역기구학을 읽어 온다.

	공식 IK는 **자기 링크 길이 모델**로 푼다. URDF 치수와 다르면 결과가
	크게 어긋나므로 set_link로 맞춰 줄 수 있게 열어 둔다.

	Args:
	    path: arm_kinematics 폴더. 비어 있으면 팔을 쓰지 않는다.

	Returns:
	    함수 묶음 {get_ik, set_link, get_link, fk}. 경로가 없으면 None
	    (다리만 쓰는 경우).
	"""
	if not path:
		return None
	try:
		import geometry_msgs.msg  # noqa: F401
	except ImportError:
		_stub_geometry_msgs()
	parent = str(pathlib.Path(path).resolve().parent)
	sys.path.insert(0, parent)  # `import arm_kinematics.transform`이 되도록
	sys.path.insert(0, path)
	from arm_kinematics.inverse_kinematics import (  # noqa: E402
		get_ik,
		get_link,
		set_link,
	)
	from arm_kinematics.forward_kinematics import (  # noqa: E402
		ForwardKinematics,
	)
	return {
		'get_ik': get_ik,
		'set_link': set_link,
		'get_link': get_link,
		'fk': ForwardKinematics(debug=False)
	}


def solve_arm(
	arm: dict[str, Any],
	position: list[float],
	pitch: float,
	pitch_range: list[float],
) -> dict[str, Any] | None:
	"""팔 끝 목표(m)를 관절 5개 각도로 바꾼다.

	공식 `get_ik(position, pitch, pitch_range)`는 가능한 해를 여러 개
	돌려준다. 첫 번째(공식이 정렬해 둔 우선순위)를 쓴다.

	Args:
	    arm: `load_arm`이 돌려준 함수 묶음.
	    position: 팔 베이스 기준 목표 [x, y, z] (m).
	    pitch: 손끝 피치 (도).
	    pitch_range: 허용 피치 범위 [최소, 최대] (도).

	Returns:
	    {'joints', 'rpy', 'count'}. 해가 없으면 None.
	"""
	get_ik = arm['get_ik']
	try:
		solutions = get_ik(list(position), pitch, list(pitch_range))
	except Exception:
		return None
	if not solutions:
		return None
	angles, rpy = solutions[0][0], solutions[0][1]
	# 공식 get_ik는 해를 한 겹 더 싸서 준다: [[j1..j5]]. 벗겨서 돌려준다
	while (
		isinstance(angles, (list, tuple)) and len(angles) == 1 and
		isinstance(angles[0], (list, tuple))
	):
		angles = angles[0]
	return {'joints': list(angles), 'rpy': list(rpy), 'count': len(solutions)}


def solve(
	kinematics: types.ModuleType,
	legs: Sequence[Sequence[float]],
) -> list[list[float] | None]:
	"""발끝 좌표 6개를 관절 각도 6묶음으로 바꾼다.

	Args:
	    kinematics: `load_kinematics`가 돌려준 모듈.
	    legs: 다리 1~6의 발끝 좌표 [x, y, z] (mm).

	Returns:
	    다리마다 [coxa, femur, tibia] (라디안). 못 닿는 다리는 None.
	"""
	out = []
	for index, foot in enumerate(legs, start=1):
		try:
			out.append(list(kinematics.set_leg_position(index, tuple(foot))))
		except ValueError:
			out.append(None)  # 도달 불가. 공식 IK가 직접 걸러 준다
	return out


def serve(
	kinematics: types.ModuleType,
	arm: dict[str, Any] | None,
	host: str,
	port: int,
) -> None:
	"""TCP로 요청을 받아 클라이언트마다 스레드 하나로 응답한다.

	Args:
	    kinematics: `load_kinematics`가 돌려준 모듈.
	    arm: `load_arm`이 돌려준 함수 묶음. 팔을 안 쓰면 None.
	    host: 바인드할 주소.
	    port: 바인드할 포트.
	"""
	server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
	server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
	server.bind((host, port))
	server.listen(LISTEN_BACKLOG)
	print(f'IK 서버 대기 {host}:{port}', flush=True)

	while True:
		connection, _ = server.accept()
		threading.Thread(
			target=handle, args=(connection, kinematics, arm), daemon=True
		).start()


def gait_cycle(
	kinematics: types.ModuleType,
	velocity: Sequence[float],
	pose: Sequence[Sequence[float]],
	period: float = 1.0,
	height: float = 20.0,
	gait: int = 2,
) -> list[list[list[float]]]:
	"""공식 `CmdVelGenerator`(controller/move.py)와 같은 순서로 한 주기 발끝 궤적을 낸다.

	속도는 mm/s·rad/s, 발끝은 mm(몸체 중심 기준, 공식 다리 번호 1~6). 20 ms마다 한 칸이라
	주기 1.0 s면 50칸이다. 공식은 `gait`를 뒤집어 넘긴다 (`2 if gait == 1 else 1`).

	Returns:
	    [칸][다리 6][x, y, z].
	"""
	vx, vy, wz = velocity
	inner_gait = 2 if gait == 1 else 1
	phases = math.ceil(round(period * 1000.0 / 20.0, 1))
	offset_x, offset_y, frac_sin, frac_cos = kinematics.cmd_vel_basic_data(
		vx, vy, wz, period
	)
	aep, pep = kinematics.cmd_vel_aep_pep(
		[list(foot) for foot in pose], offset_x, offset_y, frac_sin, frac_cos
	)
	steps = []
	for index in range(phases):
		phase = index / phases * 2.0 * math.pi
		points = kinematics.cmd_vel_new_point(
			inner_gait, height, phase, aep, pep
		)
		steps.append([_to_list(point) for point in points])
	return steps


def _to_list(value: Any) -> list[float]:
	"""Pose/Quaternion 모양이면 [x, y, z]로, 아니면 그대로 목록으로 푼다."""
	if hasattr(value, 'x'):
		return [value.x, value.y, value.z]
	return list(value)


def handle(
	connection: socket.socket,
	kinematics: types.ModuleType,
	arm: dict[str, Any] | None,
) -> None:
	"""한 클라이언트를 끝까지 상대한다. JSON 한 줄 요청 → 한 줄 응답.

	Args:
	    connection: accept로 받은 소켓.
	    kinematics: `load_kinematics`가 돌려준 모듈.
	    arm: `load_arm`이 돌려준 함수 묶음. 팔을 안 쓰면 None.
	"""
	with connection, connection.makefile('rw') as stream:
		for line in stream:
			line = line.strip()
			if not line:
				continue
			try:
				request = json.loads(line)
				if 'ping' in request:
					reply = {'pong': 1}
				elif 'fk' in request:
					# 공식 모델이 이 각도에서 손끝을 어디로 보는가
					pos, quat = arm['fk'].get_fk(list(request['fk']))
					# 대체 geometry_msgs를 쓰므로 Pose/Quaternion 모양으로
					# 온다. 풀어서 담는다
					if hasattr(quat, 'x'):
						quaternion = (
							_to_list(quat) + [getattr(quat, 'w', 1.0)]
						)
					else:
						quaternion = list(quat)
					reply = {
						'position': _to_list(pos),
						'quaternion': quaternion
					}
				elif 'get_links' in request:
					if arm:
						reply = {'links': list(arm['get_link']())}
					else:
						reply = {'error': '팔 없음'}
				elif 'set_links' in request:
					arm['set_link'](*request['set_links'])
					reply = {'links': list(arm['get_link']())}
				elif 'cmd_vel' in request:
					reply = {'steps': gait_cycle(
						kinematics, request['cmd_vel'], request['pose'],
						request.get('period', 1.0), request.get('height', 20.0),
						request.get('gait', 2)
					)}
				elif 'arm' in request:
					if arm is None:
						reply = {
							'error': '팔 역기구학이 안 올라왔다 '
										'(--arm 필요)'
						}
					else:
						reply = (
							solve_arm(
								arm,
								request['arm'],
								request.get('pitch', -90),
								request.get('pitch_range', [-180, 180]),
							) or {
								'joints': None
							}
						)
				else:
					reply = {'angles': solve(kinematics, request['legs'])}
			except Exception as exc:  # 죽지 않고 알려 준다
				reply = {'error': f'{type(exc).__name__}: {exc}'}
			stream.write(json.dumps(reply) + '\n')
			stream.flush()


def main() -> None:
	"""인자를 읽고 기본 자세를 찍거나 서버를 띄운다."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument(
		'--kinematics', required=True, help='kinematics.so가 있는 폴더'
	)
	parser.add_argument('--arm', help='arm_kinematics 폴더 (팔 IK를 쓸 때)')
	parser.add_argument('--host', default=DEFAULT_HOST)
	parser.add_argument('--port', type=int, default=DEFAULT_PORT)
	parser.add_argument(
		'--stance', action='store_true', help='기본 자세 각도만 찍고 끝낸다'
	)
	args = parser.parse_args()

	kinematics = load_kinematics(args.kinematics)
	arm = load_arm(args.arm)

	if args.stance:
		print(
			json.dumps(
				{
					'feet_mm': [list(foot) for foot in DEFAULT_POSE],
					'angles': solve(kinematics, DEFAULT_POSE),
				}
			)
		)
		return

	serve(kinematics, arm, args.host, args.port)


if __name__ == '__main__':
	main()
