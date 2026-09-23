#!/usr/bin/env python3
"""ROSpider 팔(5축) 역기구학. **URDF 치수로 직접 푼다.**

왜 공식 `inverse_kinematics.so`를 안 쓰나: 공식 모델과 URDF는 **영점
자세부터 다르다.** 관절을 전부 0으로 두면 URDF는 팔이 위를 보고(팔 기준
z +0.256), 공식 모델은 앞을 본다 (x +0.16, z +0.028). 부호 8조합을 실측으로
돌려 봐도 평균 오차가 134 mm 밑으로 안 내려갔다 (`tools/calibrate_arm.py`).
링크 길이는 맞으므로 기준각·부호 규칙이 다른 것이다.

URDF 기하는 단순하다 — 회전축이 전부 축 정렬이고 링크가 z축을 따라 이어진다.

    joint1  yaw   (z축)      어깨 회전
    joint2  pitch (-y축)     ┐
    joint3  pitch (-y축)     ├ 평면 3링크
    joint4  pitch (-y축)     ┘
    joint5  yaw   (z축)      손목 회전 (파지 방향)

그래서 평면 2링크 해석해 + 손목 보정으로 닫힌 해가 나온다. 수치해가 필요
없다.

좌표는 **어깨(joint2) 기준 m**이다. 어깨는 base_footprint 기준
(0.065, 0, 0.2416)에 있다.
"""
import math
from collections.abc import Sequence
from typing import Final

Point = tuple[float, float, float]

# URDF에서 읽은 값 (xacro 전개 결과)
SHOULDER_IN_BASE: Final[Point] = (0.065, 0.0, 0.2416)  # base_footprint 기준
L1: Final[float] = 0.08000  # joint2 → joint3
L2: Final[float] = 0.08056  # joint3 → joint4
L3: Final[float] = 0.05305  # joint4 → gripper_link (0.04955 + 0.0035)
LIMIT: Final[float] = 2.09  # joint2~4 가동 범위 (rad)


def forward(joints: Sequence[float], tool: float = 0.0) -> tuple[Point, float]:
    """관절 5개로 어깨 기준 손끝 위치와 손끝 피치를 구한다.

    피치는 +z에서 +x 쪽으로 잰 각이다. 아래를 향하면 π.

    Args:
        joints: joint1~5 [rad]. 앞의 넷만 쓴다.
        tool: 손바닥(gripper_link)에서 손가락 패드까지 거리 [m].
            0이면 손바닥 위치를 돌려준다.

    Returns:
        (어깨 기준 위치 [m], 손끝 피치 [rad]).
    """
    j1, j2, j3, j4 = joints[0], joints[1], joints[2], joints[3]
    last = L3 + tool
    # 회전축이 -y다. +x 쪽으로 도는 방향을 양으로 보려면 부호를 뒤집는다
    a1, a2, a3 = -j2, -j2 - j3, -j2 - j3 - j4
    r = L1 * math.sin(a1) + L2 * math.sin(a2) + last * math.sin(a3)
    z = L1 * math.cos(a1) + L2 * math.cos(a2) + last * math.cos(a3)
    return (r * math.cos(j1), r * math.sin(j1), z), a3


def inverse(
    target: Point,
    tip_pitch: float = math.pi,
    wrist: float = 0.0,
    tool: float = 0.0,
) -> list[float] | None:
    """어깨 기준 목표로 관절 5개를 구한다.

    Args:
        target: 어깨 기준 목표 [m].
        tip_pitch: 손끝이 향하는 각 [rad]. π면 똑바로 아래(집는 자세),
            π/2면 정면.
        wrist: joint5 (손목 회전) [rad].
        tool: 손바닥에서 손가락 패드까지 거리 [m]. 주면 **패드가** 목표에
            간다. 손끝이 기울어진 자세에서도 맞는다 — 수직 오프셋으로 따로
            더하면 기울기만큼 옆으로 밀린다 (55 mm 실측).

    Returns:
        joint1~5 [rad]. 닿지 않거나 가동 범위 밖이면 None.
    """
    x, y, z = target
    j1 = math.atan2(y, x)
    r = math.hypot(x, y)
    last = L3 + tool

    # 손목 중심 = 손끝에서 마지막 링크(+공구)만큼 뒤로
    wr = r - last * math.sin(tip_pitch)
    wz = z - last * math.cos(tip_pitch)

    d2 = wr * wr + wz * wz
    d = math.sqrt(d2)
    if d > L1 + L2 or d < abs(L1 - L2) or d < 1e-9:
        return None  # 닿지 않는다

    # 평면 2링크 해석해 (팔꿈치는 위로 굽히는 해를 쓴다)
    cos_elbow = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    cos_elbow = max(-1.0, min(1.0, cos_elbow))
    elbow = math.acos(cos_elbow)  # a2 - a1
    base = math.atan2(wr, wz) - math.atan2(
        L2 * math.sin(elbow), L1 + L2 * math.cos(elbow))

    a1 = base
    a2 = base + elbow
    a3 = tip_pitch

    j2, j3, j4 = -a1, -(a2 - a1), -(a3 - a2)
    if any(abs(v) > LIMIT for v in (j2, j3, j4)):
        return None  # 가동 범위 밖
    return [j1, j2, j3, j4, wrist]


def solve(
    target: Point,
    preferred_pitch: float = math.pi,
    wrist: float = 0.0,
    span: float = 1.2,
    step: float = 0.05,
    tool: float = 0.0,
) -> tuple[list[float] | None, float | None]:
    """닿는 자세를 찾는다. 원하는 손끝 각도부터 조금씩 눕혀 가며 본다.

    똑바로 아래로 집으려면 손목이 많이 꺾여야 하는데, joint4 가동범위가
    ±2.09라 팔을 뻗은 자세에서는 π(수직)를 못 맞추는 경우가 있다. 그럴 때
    조금 눕히면 잡힌다. 평행 그리퍼라 30° 정도 기울어도 블록은 잡힌다.

    Args:
        target: 어깨 기준 목표 [m].
        preferred_pitch: 먼저 시도할 손끝 각 [rad].
        wrist: joint5 [rad].
        span: 원하는 각에서 최대 이만큼까지 벗어나 본다 [rad].
        step: 탐색 간격 [rad].
        tool: 손바닥에서 손가락 패드까지 거리 [m].

    Returns:
        (관절 5개, 실제로 쓴 손끝 각도). 못 닿으면 (None, None).
    """
    tried = [preferred_pitch]
    offset = step
    while offset <= span:
        tried += [preferred_pitch - offset, preferred_pitch + offset]
        offset += step
    for pitch in tried:
        joints = inverse(target, pitch, wrist, tool)
        if joints is not None:
            return joints, pitch
    return None, None


def to_shoulder(point_in_base: Point) -> Point:
    """base_footprint 기준 좌표를 어깨 기준으로 바꾼다."""
    return tuple(p - s for p, s in zip(point_in_base, SHOULDER_IN_BASE))


def demo() -> None:
    """IK → FK 왕복이 맞는지 본다. 수치가 틀리면 여기서 걸린다."""
    checked = 0
    for x in (0.08, 0.12, 0.15):
        for z in (-0.05, 0.0, 0.05):
            for pitch in (math.pi, math.pi * 0.75):
                joints = inverse((x, 0.0, z), pitch)
                if joints is None:
                    continue
                got, got_pitch = forward(joints)
                error = math.dist(got, (x, 0.0, z))
                assert error < 1e-6, f'{(x, z, pitch)} → 오차 {error:.6f} m'
                assert abs(got_pitch - pitch) < 1e-6
                checked += 1
    assert checked >= 8, f'검사한 자세가 {checked}개뿐이다'
    # 닿지 않는 곳은 None
    assert inverse((0.5, 0.0, 0.0)) is None

    # 손끝 각도를 눕혀서라도 찾아내는지
    joints, pitch = solve((0.105, 0.0, 0.061))
    assert joints is not None, '탐색해도 해를 못 찾았다'
    assert abs(pitch - math.pi) < 1.2
    got, _ = forward(joints)
    assert math.dist(got, (0.105, 0.0, 0.061)) < 1e-6
    # 공구 길이를 넣어도 왕복이 맞는지 (손끝을 기울인 자세 포함)
    for pitch in (math.pi, math.pi * 0.8):
        joints = inverse((0.10, 0.03, -0.01), pitch, tool=0.082)
        if joints:
            got, _ = forward(joints, tool=0.082)
            assert math.dist(got, (0.10, 0.03, -0.01)) < 1e-6
    print(f'IK↔FK 왕복 {checked}개 자세 통과, '
          f'탐색 해 손끝각 {math.degrees(pitch):.0f}°')


if __name__ == '__main__':
    demo()
