#!/usr/bin/env python3
"""공식 다리 역기구학(`kinematics.so`)을 TCP로 빌려 주는 서버.

`kinematics.so`는 Hiwonder가 소스 없이 넣어 둔 aarch64 바이너리다. x86 PC에서 직접은 못 부른다.
그래서 **이 서버만 ARM64 컨테이너(qemu 에뮬레이션)에서 돌리고**, 시뮬레이터와 ROS 노드는
x86 그대로 둔 채 TCP로 물어본다. 계산량이 가벼워서 에뮬레이션으로도 남는다
(실측 초당 18,000회 이상, 보행 제어에 필요한 양의 60배).

프로토콜은 JSON 한 줄씩이다.
    요청  {"legs": [[x,y,z], ... 6개 ...]}      좌표는 mm, 몸체 중심 기준
    응답  {"angles": [[coxa,femur,tibia], ...]}  라디안, 공식 부호 규칙
    요청  {"ping": 1}  →  응답 {"pong": 1}

띄우기 (호스트에서):
    docker run --rm -i --platform linux/arm64 --network host \\
      -v <kinematics 폴더>:/k:ro -v <tools 폴더>:/tools:ro \\
      python:3.10-slim python /tools/ik_server.py --kinematics /k

자세 계산만 한 번 하고 싶으면:
    python3 ik_server.py --kinematics /k --stance
"""
import argparse
import json
import socket
import sys

# 공식 build_in_pose.py의 DEFAULT_POSE. 발끝 좌표(mm), 몸체 중심 기준.
# 다리 번호는 공식 규칙을 따른다. 1번이 머리 기준 좌상단이고 반시계로 1~6이다.
# 서보 설정(config.py) 순서와 맞추면 1=LF, 2=LM, 3=LR, 4=RR, 5=RM, 6=RF다.
X1, Y1, Y2 = 93.60, 50.805, 73.535
INITIAL_X, INITIAL_Y, INITIAL_HEIGHT = 70.0, 110.0, 70.0
DEFAULT_POSE = (
    (INITIAL_X + X1, INITIAL_Y + Y1 - 20, -INITIAL_HEIGHT),   # 1 LF
    (0.0, INITIAL_Y + Y2, -INITIAL_HEIGHT),                   # 2 LM
    (-INITIAL_X - X1, INITIAL_Y + Y1 - 20, -INITIAL_HEIGHT),  # 3 LR
    (-INITIAL_X - X1, -INITIAL_Y - Y1 + 20, -INITIAL_HEIGHT), # 4 RR
    (0.0, -INITIAL_Y - Y2, -INITIAL_HEIGHT),                  # 5 RM
    (INITIAL_X + X1, -INITIAL_Y - Y1 + 20, -INITIAL_HEIGHT),  # 6 RF
)


def load_kinematics(path):
    sys.path.insert(0, path)
    import kinematics  # noqa: E402  aarch64 바이너리
    return kinematics


def solve(kin, legs):
    """발끝 좌표 6개를 관절 각도 6묶음으로 바꾼다. 못 닿으면 None."""
    out = []
    for index, foot in enumerate(legs, start=1):
        try:
            out.append(list(kin.set_leg_position(index, tuple(foot))))
        except ValueError:
            out.append(None)       # 도달 불가. 공식 IK가 직접 걸러 준다
    return out


def serve(kin, host, port):
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((host, port))
    server.listen(1)
    print(f'IK 서버 대기 {host}:{port}', flush=True)

    while True:
        conn, _ = server.accept()
        with conn, conn.makefile('rw') as stream:
            for line in stream:
                line = line.strip()
                if not line:
                    continue
                try:
                    request = json.loads(line)
                    if 'ping' in request:
                        reply = {'pong': 1}
                    else:
                        reply = {'angles': solve(kin, request['legs'])}
                except Exception as exc:                      # 죽지 않고 알려 준다
                    reply = {'error': f'{type(exc).__name__}: {exc}'}
                stream.write(json.dumps(reply) + '\n')
                stream.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kinematics', required=True, help='kinematics.so가 있는 폴더')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=5599)
    parser.add_argument('--stance', action='store_true', help='기본 자세 각도만 찍고 끝낸다')
    args = parser.parse_args()

    kin = load_kinematics(args.kinematics)

    if args.stance:
        print(json.dumps({
            'feet_mm': [list(p) for p in DEFAULT_POSE],
            'angles': solve(kin, DEFAULT_POSE),
        }))
        return

    serve(kin, args.host, args.port)


if __name__ == '__main__':
    main()
