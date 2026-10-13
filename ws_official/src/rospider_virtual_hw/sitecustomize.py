"""파이썬이 뜰 때마다 읽힌다 (PYTHONPATH에 이 패키지가 있을 때).

ROSPIDER_SO_SERVER·ROSPIDER_SIM_BOARD가 있을 때만 공식 하드웨어 모듈의 import를 가로챈다
(``rospider_virtual_hw.so_hook``). 둘 다 없으면 아무것도 하지 않는다.
"""
import os

if os.environ.get('ROSPIDER_SO_SERVER') or os.environ.get('ROSPIDER_SIM_BOARD'):
	try:
		import sys
		# symlink 설치에서는 이 파일만 build/에 있고 패키지 폴더는 PYTHONPATH에 늦게 잡힌다.
		# 이 파일의 실제 위치(소스 폴더) 옆의 패키지를 쓴다
		_here = os.path.dirname(os.path.realpath(__file__))
		if (
			os.path.isdir(os.path.join(_here, 'rospider_virtual_hw'))
			and _here not in sys.path
		):
			sys.path.append(_here)
		from rospider_virtual_hw import so_hook
		so_hook.install()
	except Exception as error:  # noqa: BLE001 — 시작을 막지 않는다
		import sys
		print(f'[rospider_virtual_hw] 가로채기 실패: {error}', file=sys.stderr)
