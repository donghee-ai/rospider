#!/usr/bin/env python3
"""공식 cmd_vel 보행의 기본값(발 들기·주기·보행 종류)을 공식 API로 바꾼다.

	python3 foot_lift.py --height 45   # 발 들기 45 mm (기본 20), 주기 1 s, 삼각
	python3 foot_lift.py --height 20            # 공식 기본값으로 되돌림

공식 ``step_controller.set_step_mode``는 ``gait``가 11·12·13이면 걷지 않고
cmd_vel 길의 ``cmd_gait = gait − 10``, ``cmd_height``, ``cmd_period``만 바꾼다
(``driver/controller/controller/step_controller.py`` 436행). 그 뒤 Nav2·
OpenClaw·키보드가 보내는 ``/controller/cmd_vel``은 모두 이 값으로 걷는다.
실물에서도 같은 공식 기능이다 (서보 토크에서 45 mm가 무리 없는지는 미확인).
"""
import argparse
import sys
import time

import rclpy
from controller.controller_client import ControllerClient


def main() -> int:
	"""명령행."""
	parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	parser.add_argument('--height', type=float, default=45.0, help='발 들기 mm')
	parser.add_argument('--period', type=float, default=1.0, help='한 걸음 s')
	parser.add_argument('--gait', type=int, default=2, help='1 물결, 2 삼각')
	args = parser.parse_args()
	rclpy.init()
	client = ControllerClient()
	time.sleep(1.5)  # 퍼블리셔가 붙을 때까지
	client.traveling(
		gait=args.gait + 10, stride=0.0, height=args.height, direction=0.0,
		rotation=0.0, time=args.period, steps=0, interrupt=True,
		relative_height=False)
	time.sleep(0.5)
	print(f'cmd_vel 보행 기본값: 발 들기 {args.height} mm, 주기 {args.period} s, '
		f'보행 {args.gait}')
	client.destroy_node()
	rclpy.try_shutdown()
	return 0


if __name__ == '__main__':
	sys.exit(main())
