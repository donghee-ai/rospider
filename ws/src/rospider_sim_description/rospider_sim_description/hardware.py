#!/usr/bin/env python3
"""ROSpider 하드웨어 정의: 관절마다 어떤 서보인지, 부품 질량이 어디 있는지.

make_sim_urdf.py가 공식 URDF를 펼친 뒤 ``apply(root)``로 덮어쓴다. MuJoCo·Isaac
모델도 그 URDF에서 만들어지므로 한 곳만 고치면 된다.

근거 (docs/3-사실과출처/하드웨어.md '서보' 절):

- 서보 사양: Hiwonder 상품 페이지 사양표 (11.1 V). 한계 토크는 **정지 최대 토크**
  (위치 제어가 막혔을 때 내는 힘), 속도는 무부하 속도
- 관절별 서보: rospider_sim_description/servo_locate.py가 공식 CAD 메시에서 서보 케이스를 찾은 결과.
  출력축이 관절 원점과 겹치는 것까지 확인했다
- 공식 URDF의 질량 오류 두 가지: ``leg_center_*``(보이지 않는 링크)가 다리 셋
  (coxa + femur + tibla = 70.7 g)을, ``end_*``(발끝)가 정강이(32.3 g)를 같은
  자리에 **한 번 더** 담고 있다. 합 0.62 kg. 그리고 CAD 링크 질량에는 **서보가
  빠져 있다** (femur 30.4 g 안에 52 g 서보가 있다)
- 총질량 3.2 kg: 상품 사양 "3.2 KG (Ultimate Kit)". 컨트롤러 포함인지는 미확인.
  알려진 부품(서보·배터리·Jetson)을 뺀 나머지 ≈0.57 kg(STM32·배선·판·나사 등)은
  몸통 CAD 무게중심에 둔다
  (**추정**. 실기체가 오면 부품별로 달아 바꾼다)

    ros2 run rospider_sim_description hardware --selftest
    ros2 run rospider_sim_description hardware <sim.urdf>     # 링크 질량·관절 한계 요약
"""
import math
import sys
import xml.etree.ElementTree as ET
from typing import Final, NamedTuple

import numpy as np


class Servo(NamedTuple):
	"""버스 서보 사양 (11.1 V)."""

	mass: float  # kg
	effort: float  # N·m, 정지 최대 토크
	velocity: float  # rad/s, 무부하
	size: tuple[float, float, float]  # m, 축 포함 외곽 (관성 근사용)


SERVOS: Final = {
	# 25 kg·cm 회전, 35 kg·cm 정지, 0.18 s/60°, 52 g, 정지 전류 3 A
	'HX-35H': Servo(0.052, 3.43, 5.82, (0.0452, 0.0357, 0.0247)),
	# 20 kg·cm (회전·정지 같음), 0.18 s/60°, 58 g
	'HTS-20H': Servo(0.058, 1.96, 5.82, (0.0544, 0.0455, 0.0200)),
	# 12 kg·cm 잠김, 0.20 s/60°, 36.3 g
	'HX-12H': Servo(0.0363, 1.18, 5.24, (0.0352, 0.0310, 0.0262)),
}
# 명령 0~1000 = 0~240° → 중립 500에서 ±120°
SERVO_HALF_RANGE: Final[float] = math.radians(120.0)
# 팔 관절 한계 — 공식 IK(arm_kinematics/transform.py)의 관절 범위를 URDF 각(펄스 500 = 0)으로
# 옮긴 값. 공식은 joint2 [-180°, 0°](500 = -90°), joint4 [-200°, 20°](500 = -90°),
# 나머지 ±120°. 서보가 도는 240°보다 좁은 건 충돌을 피하려는 공식 선택이다 (ADR-0013)
ARM_LIMITS_DEG: Final[dict[str, tuple[float, float]]] = {
	'joint1': (-120.0, 120.0), 'joint2': (-90.0, 90.0),
	'joint3': (-120.0, 120.0), 'joint4': (-110.0, 110.0),
	'joint5': (-120.0, 120.0),
}
# 손끝: 공식 IK는 joint4 축에서 손끝까지 link3 0.05186 + tool_link 0.115 = 0.16686 m.
# 공식 URDF의 end_effector_link는 joint5 위 0.080(그리퍼 뿌리쯤)이라 3 cm 짧다 —
# 실물로 맞춘 IK 값을 따르고(ADR-0013), joint5 원점은 URDF 값을 빼 맞춘다
OFFICIAL_JOINT4_TO_TIP: Final[float] = 0.05186 + 0.115
LEGS: Final = ('LF', 'LM', 'LR', 'RF', 'RM', 'RR')
GRIPPER_JOINTS: Final = (
	'r_joint', 'l_joint', 'l_in_joint', 'l_out_joint', 'r_in_joint',
	'r_out_joint'
)
# 서보 ID (PC 소프트웨어): 다리 1~18, 팔 19 joint1 · 20 joint2 · 21 joint3 ·
# 22 joint4 · 23 joint5 · 24 그리퍼
JOINT_SERVO: Final = {
	**{f'{part}_{leg}_joint': 'HX-35H' for leg in LEGS
		for part in ('coxa', 'femur', 'tibla')},
	'joint1': 'HTS-20H',
	'joint2': 'HX-35H',
	'joint3': 'HX-12H',
	'joint4': 'HX-12H',
	'joint5': 'HX-12H',
	**{name: 'HX-12H' for name in GRIPPER_JOINTS},
}
# 그리퍼는 서보 하나(r_joint 톱니)가 링크 여섯을 움직인다. 실물은 손가락(*_out)이
# 톱니 크랭크(r/l_link)와 평행 링크(*_in)에 함께 핀으로 물린 **평행사변형**이라 손가락이
# 늘 곧게 선다. URDF는 닫힌 고리를 못 적어 손가락을 평행 링크에만 달고 mimic으로
# 흉내 낸다. Fortress gz_ros2_control은 mimic을 안 걸어 여섯 관절을 따로 구동한다.
# - 쥐는 힘: 서보 토크를 두 손가락이 반씩 (평행사변형이면 크랭크와 평행 링크가 같이
#   돈다 — 평행 링크 관절에 반을 준다)
# - 손가락 관절(*_out): 서보가 아니라 **구조(평행사변형)**다. 서보 몫(0.59)만 주면 블록에
#   막혔을 때 손가락이 기울어 쐐기처럼 팔을 16 mm 눌러 내렸다 (실험-0013). 큰 값으로 둔다
GRIPPER_SHARE: Final[float] = 0.5
LINKAGE_JOINTS: Final = ('l_out_joint', 'r_out_joint')
LINKAGE_EFFORT: Final[float] = 5.0  # N·m, 서보 몫의 약 8배 — 구조가 버티는 것
# 서보 몸체 위치 (링크 좌표, m). servo_locate.py 결과를 링크 좌표로 옮긴 것.
# base_link: 다리 coxa 서보 6 + 팔 joint1 서보. link3는 visual rpy (π 0 0)이라
# 메시 (0.5, -0.5, -70.8) mm → 링크 (0.5, 0.5, 70.8) mm
SERVO_BODIES: Final = (
	('base_link', 'HX-35H', (-0.0740, -0.0433, 0.0175)),
	('base_link', 'HX-35H', (-0.0741, 0.0434, 0.0176)),
	('base_link', 'HX-35H', (0.0117, -0.0626, 0.0172)),
	('base_link', 'HX-35H', (0.0116, 0.0626, 0.0172)),
	('base_link', 'HX-35H', (0.0969, -0.0425, 0.0175)),
	('base_link', 'HX-35H', (0.0971, 0.0426, 0.0176)),
	('base_link', 'HTS-20H', (0.0549, 0.0, 0.0475)),
	*((f'femur_{leg}', 'HX-35H', (0.0110, 0.0, 0.0)) for leg in LEGS),
	*((f'tibla_{leg}', 'HX-35H', (0.0108, 0.0, 0.0)) for leg in LEGS),
	('link1', 'HX-35H', (-0.0004, -0.0003, 0.0321)),
	('link2', 'HX-12H', (0.0005, -0.0007, 0.0708)),
	('link3', 'HX-12H', (0.0005, 0.0005, 0.0708)),
	('link4', 'HX-12H', (0.0081, 0.0016, 0.0408)),
	('gripper_link', 'HX-12H', (0.0086, 0.0053, 0.0346)),
)
# 공식 URDF가 두 번 센 질량 → 거의 0으로 (DART는 0 질량을 못 받는다)
DUPLICATE_LINKS: Final = tuple(
	f'{kind}_{leg}' for leg in LEGS for kind in ('leg_center', 'end')
)
NEGLIGIBLE_MASS: Final[float] = 1e-4
# 11.1 V 6000 mAh 3S, 214 g, 86×60×21 mm (판매처 사양, 하드웨어.md 10-16 재조사).
# 위치: 공식 설명서 1.3.1.2 "로봇 바닥" — 바닥판(z≈0~3 mm)과 윗판(≈31 mm)
# 사이 칸에 긴 변이 앞뒤로 눕는다(바닥 사진 image153). x는 가운데다리 축
# (0.011)에 두되 사진상 앞뒤 한쪽 ≈35 mm 치우침은 방향 미확정 → 하드웨어.md
BATTERY: Final = (
	'base_link', 0.214, (0.011, 0.0, 0.014), (0.086, 0.060, 0.021),
)
# 메인 컴퓨터: Jetson Orin Nano 개발자 키트 176 g, 103×90.5×34.8 mm (JetsonHacks,
# 하드웨어.md). 어느 컴퓨터인지는 미확인 — 설명서(Orin Nano판) 기준. 자리는
# 설명서 사진 image164·154: 팔 반대쪽(−x) 탑 아래, 윗판(36 mm)과 덮개(93 mm)
# 사이 위층. STM32 보드는 무게를 몰라 아직 '나머지'에 든다
JETSON: Final = (
	'base_link', 0.176, (-0.040, 0.0, 0.065), (0.103, 0.0905, 0.0348),
)
TOTAL_MASS: Final[float] = 3.2
# 나머지 질량을 퍼뜨릴 몸통 크기 (base_link 메시 외곽 222.8×134.2×92.8 mm)
BODY_SIZE: Final = (0.2228, 0.1342, 0.0928)


def box_inertia(mass: float, size: tuple[float, ...]) -> np.ndarray:
	"""균일 상자 관성 (축 정렬)."""
	a, b, c = size
	return mass / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])


def servo_inertia(mass: float, size: tuple[float, ...]) -> np.ndarray:
	"""서보 방향은 링크마다 달라 세 축 평균인 등방 관성으로 둔다.

	ponytail: 방향 무시 — 서보 자체 관성은 평행축 항보다 한 자리 작다.
	서보 방향까지 넣으려면 servo_locate가 축도 내게 한다.
	"""
	return np.eye(3) * np.trace(box_inertia(mass, size)) / 3.0


def read_inertial(link: ET.Element) -> tuple[float, np.ndarray, np.ndarray]:
	"""(질량, 무게중심, 관성 3×3). 관성 좌표 rpy는 공식 URDF에서 모두 0이다."""
	inertial = link.find('inertial')
	origin = inertial.find('origin')
	assert origin is None or origin.get('rpy', '0 0 0').split() == ['0'] * 3
	xyz = origin.get('xyz') if origin is not None else '0 0 0'
	center = np.array([float(v) for v in xyz.split()])
	i = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
	tensor = np.array([
		[i['ixx'], i['ixy'], i['ixz']],
		[i['ixy'], i['iyy'], i['iyz']],
		[i['ixz'], i['iyz'], i['izz']],
	])
	return float(inertial.find('mass').get('value')), center, tensor


def write_inertial(
	link: ET.Element, mass: float, center: np.ndarray, tensor: np.ndarray
) -> None:
	"""링크 inertial을 바꾼다."""
	inertial = link.find('inertial')
	origin = inertial.find('origin')
	if origin is None:
		origin = ET.SubElement(inertial, 'origin')
	origin.set('xyz', ' '.join(f'{v:.6g}' for v in center))
	origin.set('rpy', '0 0 0')
	inertial.find('mass').set('value', f'{mass:.6g}')
	names = (('ixx', 0, 0), ('ixy', 0, 1), ('ixz', 0, 2), ('iyy', 1, 1),
		('iyz', 1, 2), ('izz', 2, 2))
	for name, r, c in names:
		inertial.find('inertia').set(name, f'{tensor[r, c]:.6g}')


def combine(
	parts: list[tuple[float, np.ndarray, np.ndarray]]
) -> tuple[float, np.ndarray, np.ndarray]:
	"""(질량, 무게중심, 자기 중심 관성)들을 하나로 (평행축 정리)."""
	mass = sum(m for m, _, _ in parts)
	center = sum(m * c for m, c, _ in parts) / mass
	tensor = np.zeros((3, 3))
	for m, c, inertia in parts:
		d = c - center
		tensor += inertia + m * (d @ d * np.eye(3) - np.outer(d, d))
	return mass, center, tensor


def add_mass(
	link: ET.Element,
	mass: float,
	center: tuple[float, ...],
	inertia: np.ndarray,
) -> None:
	"""링크에 질량 하나를 더한다."""
	m0, c0, i0 = read_inertial(link)
	write_inertial(link, *combine([
		(m0, c0, i0), (mass, np.array(center, float), inertia)
	]))


def total_mass(root: ET.Element) -> float:
	"""모든 링크 질량 합."""
	return sum(
		float(m.get('value')) for m in root.iter('mass')
	)


def apply(root: ET.Element) -> None:
	"""관절 한계와 질량을 실기체 하드웨어에 맞춘다."""
	links = {link.get('name'): link for link in root.iter('link')}
	for name in DUPLICATE_LINKS:
		if name in links:
			_, center, _ = read_inertial(links[name])
			tiny = np.eye(3) * 1e-9
			write_inertial(links[name], NEGLIGIBLE_MASS, center, tiny)
	for link, model, center in SERVO_BODIES:
		servo = SERVOS[model]
		inertia = servo_inertia(servo.mass, servo.size)
		add_mass(links[link], servo.mass, center, inertia)
	for link, mass, center, size in (BATTERY, JETSON):
		add_mass(links[link], mass, center, box_inertia(mass, size))
	rest = TOTAL_MASS - total_mass(root)
	assert rest > 0, rest
	_, body_center, _ = read_inertial(links['base_link'])
	add_mass(
		links['base_link'], rest, tuple(body_center),
		box_inertia(rest, BODY_SIZE)
	)
	for joint in root.iter('joint'):
		model = JOINT_SERVO.get(joint.get('name'))
		limit = joint.find('limit')
		if model is None or limit is None:
			continue
		servo = SERVOS[model]
		share = GRIPPER_SHARE if joint.get('name') in GRIPPER_JOINTS else 1.0
		effort = servo.effort * share
		if joint.get('name') in LINKAGE_JOINTS:
			effort = LINKAGE_EFFORT
		limit.set('effort', f'{effort:.4g}')
		limit.set('velocity', f'{servo.velocity:.4g}')
		lower = max(float(limit.get('lower')), -SERVO_HALF_RANGE)
		upper = min(float(limit.get('upper')), SERVO_HALF_RANGE)
		if joint.get('name') in ARM_LIMITS_DEG:  # 공식 IK 범위로 더 좁힌다
			lo_deg, hi_deg = ARM_LIMITS_DEG[joint.get('name')]
			lower = max(lower, math.radians(lo_deg))
			upper = min(upper, math.radians(hi_deg))
		limit.set('lower', f'{lower:.6g}')
		limit.set('upper', f'{upper:.6g}')
	set_end_effector(root)


def set_end_effector(root: ET.Element) -> float | None:
	"""end_effector_link를 공식 IK의 손끝 자리(joint4 축에서 0.16686 m)로 옮긴다.

	Returns:
	    joint5 원점에서 손끝까지 z (m). 관절이 없으면 None.
	"""
	joints = joints_of(root)
	if 'joint5' not in joints or 'end_effector_joint' not in joints:
		return None
	joint5_z = float(joints['joint5'].find('origin').get('xyz').split()[2])
	tip_z = OFFICIAL_JOINT4_TO_TIP - joint5_z
	origin = joints['end_effector_joint'].find('origin')
	x, y, _ = origin.get('xyz').split()
	origin.set('xyz', f'{x} {y} {tip_z:.5f}')
	return tip_z


def apply_text(urdf: str) -> str:
	"""URDF 문자열에 apply()를 한 결과 (MuJoCo·Isaac 변환기용)."""
	root = ET.fromstring(urdf)
	apply(root)
	return ET.tostring(root, encoding='unicode')


def joints_of(root: ET.Element) -> dict[str, ET.Element]:
	"""이름 → 로봇 관절 요소 (ros2_control 안의 같은 이름 항목은 뺀다)."""
	return {j.get('name'): j for j in root.findall('joint')}


def selftest() -> None:
	"""질량 합치기와 한계 덮어쓰기."""
	# 1 kg 둘이 x = ±1이면 중심 0, Iyy = Izz = 2
	mass, center, tensor = combine([
		(1.0, np.array([1.0, 0, 0]), np.zeros((3, 3))),
		(1.0, np.array([-1.0, 0, 0]), np.zeros((3, 3))),
	])
	assert mass == 2.0 and np.allclose(center, 0)
	assert np.allclose(np.diag(tensor), [0, 2, 2])
	# 서보 24개: HX-35H 19, HTS-20H 1, HX-12H 4 (그리퍼 관절 여섯은 한 서보)
	models = [m for j, m in JOINT_SERVO.items() if j not in GRIPPER_JOINTS]
	assert models.count('HX-35H') == 19 and models.count('HTS-20H') == 1
	assert models.count('HX-12H') + 1 == 4
	assert len(SERVO_BODIES) == 24
	inertial = (
		'<inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="{}"/>'
		'<inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/>'
		'</inertial>'
	)
	names = {link for link, _, _ in SERVO_BODIES} | set(DUPLICATE_LINKS)
	xml = '<robot name="t">' + ''.join(
		f'<link name="{n}">{inertial.format(0.01)}</link>' for n in names
	) + (
		'<joint name="joint1" type="revolute"><limit effort="1000" '
		'velocity="10" lower="-3.14" upper="3.14"/></joint>'
		'<joint name="r_joint" type="revolute"><limit effort="1000" '
		'velocity="10" lower="-0.66" upper="0.75"/></joint>'
		'<joint name="joint2" type="revolute"><limit effort="1000" '
		'velocity="10" lower="-2.09" upper="2.09"/></joint>'
		'<joint name="joint5" type="revolute">'
		'<origin xyz="0 0 0.0495" rpy="0 0 0"/></joint>'
		'<joint name="end_effector_joint" type="fixed">'
		'<origin xyz="0 0 0.08" rpy="0 0 0"/></joint></robot>'
	)
	root = ET.fromstring(xml)
	apply(root)
	assert abs(total_mass(root) - TOTAL_MASS) < 1e-6
	limits = {j.get('name'): j.find('limit') for j in root.iter('joint')}
	assert limits['joint1'].get('effort') == '1.96'
	assert abs(float(limits['joint1'].get('upper')) - SERVO_HALF_RANGE) < 1e-5
	assert float(limits['r_joint'].get('effort')) == 0.59
	assert limits['r_joint'].get('upper') == '0.75'
	assert abs(float(limits['joint2'].get('upper')) - math.radians(90)) < 1e-5
	tip = joints_of(root)['end_effector_joint'].find('origin').get('xyz')
	assert tip.split()[2] == '0.11736', tip  # 0.16686 − 0.0495
	assert 'effort="1.96"' in apply_text(xml)
	print('selftest OK')


def summary(path: str) -> None:
	"""URDF의 링크 질량과 관절 한계."""
	root = ET.parse(path).getroot()
	for link in root.iter('link'):
		mass = link.find('inertial/mass')
		if mass is not None and float(mass.get('value')) > 0.005:
			grams = float(mass.get('value')) * 1000
			print(f'{link.get("name"):16s} {grams:7.1f} g')
	print(f'합 {total_mass(root):.3f} kg')
	for joint in root.iter('joint'):
		limit = joint.find('limit')
		if limit is not None and joint.get('type') == 'revolute':
			model = JOINT_SERVO.get(joint.get('name'), '-')
			print(f'{joint.get("name"):16s} {model:8s} '
				f'{limit.get("effort")} N·m {limit.get("velocity")} rad/s '
				f'[{limit.get("lower")}, {limit.get("upper")}]')


def main() -> int:
	"""`--selftest`, 또는 시뮬 URDF 하나의 질량·관절 한계 요약."""
	if sys.argv[1:] == ['--selftest']:
		selftest()
	elif len(sys.argv) == 2:
		summary(sys.argv[1])
	else:
		print(__doc__)
	return 0


if __name__ == '__main__':
	sys.exit(main())
