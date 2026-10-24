"""삼각보행 사전의 상수 — torch 없이 읽는다 (배포 노드도 같은 값을 쓴다).

값의 뜻과 근거는 ``gait.py`` 머리글. 부호 둘은 ``scripts/calib_gait.py``로 정한다.
"""
import math
from typing import Final

LEGS: Final[tuple[str, ...]] = ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
PARTS: Final[tuple[str, ...]] = ('coxa', 'femur', 'tibla')
# 삼각 A = LF·RM·LR (위상 0), 삼각 B = RF·LM·RR (위상 π)
TRIPOD_PHASE: Final[dict[str, float]] = {
	'LF': 0.0, 'RM': 0.0, 'LR': 0.0,
	'RF': math.pi, 'LM': math.pi, 'RR': math.pi}
LEFT: Final[dict[str, float]] = {
	'LF': 1.0, 'LM': 1.0, 'LR': 1.0, 'RF': -1.0, 'RM': -1.0, 'RR': -1.0}
FREQ_HZ: Final[float] = 1.0  # 보행 주파수 (공식 0.4~0.6 Hz보다 빠르게 — 목표 0.3 m/s)
# 발 들 때 femur·tibia (rad). 0.25(발 약 3 cm)로는 단 5 cm 위를 못 넘었다 (r9~r15)
LIFT_FEMUR: Final[float] = 0.35
LIFT_TIBIA: Final[float] = 0.35  # rad, 발 들 때 tibia
SWING_MAX: Final[float] = 0.30  # rad, coxa 최대 진폭
SWING_PER_MPS: Final[float] = 1.0  # rad per (m/s) — 속도 명령 → coxa 진폭
TURN_HALF_WIDTH: Final[float] = 0.25  # m, 회전 명령을 좌우 속도 차로 바꾸는 반폭
MOVE_THRESHOLD: Final[float] = 0.03  # 이보다 작은 명령이면 선다 (위상 멈춤)
LIFT_SIGN: Final[float] = -1.0  # calib_gait.py 결과로 정한다
SWING_SIGN: Final[float] = 1.0  # calib_gait.py 결과로 정한다
# 정책 출력 1.0 = 몇 rad. 0.25로는 발을 10 cm 단 위로 못 든다 → 0.5 (r17)
ACTION_SCALE: Final[float] = 0.5
