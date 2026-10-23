"""공식 스택 토픽 이름 — 여러 노드·도구가 쓰는 값은 여기 한 곳 (AGENTS.md 5절).

공식 노드가 정한 이름이라 바꿀 수 없다. 출처: ``controller/move_controller.py``
(``/controller/cmd_vel``·``/controller/traveling``), ``servo_controller``
(``/servo_controller``), ``peripherals`` 카메라·LiDAR·IMU launch.
시뮬 전용 토픽(``/sim/*``)은 ws의 ``rospider_sim_client.contract``가 한 곳이라
여기서 다시 적지 않고 가져온다.
"""
from typing import Final

from rospider_sim_client.contract import (  # noqa: F401 — 한 곳에서 다시 내보냄
	TOPIC_GROUND_TRUTH,
)

TOPIC_CMD_VEL_STD: Final[str] = '/cmd_vel'  # 표준 Nav2·예전 스택 도구가 내는 곳
TOPIC_CMD_VEL: Final[str] = '/controller/cmd_vel'  # 공식 move_controller 입력
TOPIC_TRAVELING: Final[str] = '/controller/traveling'  # 공식 보행 모드 (gait 0 = 멈춤)
TOPIC_SERVO: Final[str] = '/servo_controller'  # 공식 서보 위치 명령 (ServosPosition)
TOPIC_RGB: Final[str] = '/depth_cam/rgb/image_raw'  # 깊이 카메라 RGB
TOPIC_SCAN: Final[str] = '/scan'  # 필터 지난 LiDAR
TOPIC_IMU: Final[str] = '/imu'  # madgwick 자세 포함 IMU
# 우리 이동 노드 (claw_move_control)의 문자열 명령 — 스킬·임무가 같이 쓴다
TOPIC_CHASSIS_COMMAND: Final[str] = '/claw_move_control/chassis_command'
