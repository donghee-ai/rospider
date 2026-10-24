"""앞 높이 지도(actor 관측) 상수 — torch 없음, 배포 노드·체크포인트 변환기와 공유.

높은 단(≥10 cm)은 발이 걸린 뒤 반응하기엔 늦어 미리 봐야 한다(ADR-0016). 실물은 공식 깊이
카메라가 앞을 보므로 몸 앞쪽으로 치우친 격자를 쓴다: x −0.1~0.5 m, y ±0.2 m, 5 cm 간격.
"""
from typing import Final

FRONT_SCAN_SIZE: Final[tuple[float, float]] = (0.6, 0.4)  # m, (x, y)
FRONT_SCAN_RESOLUTION: Final[float] = 0.05  # m
FRONT_SCAN_OFFSET_X: Final[float] = 0.2  # m, 격자 중심을 몸 앞으로
FRONT_SCAN_CLIP: Final[tuple[float, float]] = (-1.0, 1.0)  # m, Isaac Lab Go2 험지와 같다


def front_scan_points() -> int:
	"""격자 점 수 — Isaac Lab GridPattern: (size/res + 1)씩."""
	nx = round(FRONT_SCAN_SIZE[0] / FRONT_SCAN_RESOLUTION) + 1
	ny = round(FRONT_SCAN_SIZE[1] / FRONT_SCAN_RESOLUTION) + 1
	return nx * ny
