#!/usr/bin/env python3
"""공식 URDF를 MuJoCo가 쓸 수 있는 MJCF로 바꾼다.

URDF를 그대로 주면 MuJoCo에서 로봇이 공중에 매달린 채 아무것도 안 한다.
네 가지가 빠져 있어서다.

1. 메시 경로가 ``file://``로 시작한다 — MuJoCo는 이 접두를 모른다
2. 액추에이터가 없다 — URDF에는 액추에이터라는 개념 자체가 없다
3. 루트 바디가 월드에 붙어 있다 — freejoint가 없으면 중력을 받지 않는다
4. mimic 조인트 — MuJoCo 3.13은 URDF의 mimic을 equality로 알아서 옮긴다.
   그래서 여기서는 빠진 것만 채운다 (옛 버전 대비)

바닥과 조명도 URDF에는 없으므로 여기서 넣는다.

사용법:
    python3 make_mjcf.py --urdf /tmp/rospider.urdf --out /tmp/rospider.mjcf
"""
import argparse
import pathlib
import re
import xml.etree.ElementTree as ET
from typing import TYPE_CHECKING, Any, Final

import yaml

if TYPE_CHECKING:
    import mujoco

HERE: Final[pathlib.Path] = pathlib.Path(__file__).resolve().parent
DEFAULT_CONFIG: Final[pathlib.Path] = HERE.parent / 'config' / 'mujoco.yaml'

# URDF에 적힌 mimic 관계. (따라가는 조인트, 기준 조인트, 배율)
MIMIC: Final[list[tuple[str, str, float]]] = [
    ('l_joint', 'r_joint', -1.0),
    ('l_in_joint', 'r_joint', -1.0),
    ('l_out_joint', 'r_joint', -1.0),
    ('r_in_joint', 'r_joint', -1.0),
    ('r_out_joint', 'r_joint', 1.0),
]

LEG_PREFIXES: Final[tuple[str, ...]] = ('coxa_', 'femur_', 'tibla_')
ARM_JOINTS: Final[tuple[str, ...]] = (
    'joint1', 'joint2', 'joint3', 'joint4', 'joint5')
GRIPPER_JOINT: Final[str] = 'r_joint'
DEFAULT_FLOOR_SIZE: Final[float] = 25.0
DEFAULT_LIDAR_BEAMS: Final[int] = 450

# MuJoCo는 URDF 안의 <mujoco><compiler> 를 읽는다.
# fusestatic="false"가 핵심이다. 이게 없으면 고정 조인트로 붙은 링크(몸통,
# 다리 베이스, 센서)를 전부 월드에 융합해 버려서, 붙잡을 몸통 바디 자체가
# 사라진다.
MUJOCO_COMPILER: Final[str] = (
    '  <mujoco>\n'
    '    <compiler fusestatic="false" discardvisual="false"'
    ' balanceinertia="true"'
    ' strippath="false" meshdir=""/>\n'
    '  </mujoco>\n'
)


def group_of(joint_name: str) -> str:
    """조인트 이름으로 게인 그룹을 고른다.

    Args:
        joint_name: 조인트 이름.

    Returns:
        'leg', 'arm', 'gripper' 중 하나.
    """
    if joint_name.startswith(LEG_PREFIXES):
        return 'leg'
    if joint_name in ARM_JOINTS:
        return 'arm'
    return 'gripper'


def prepare_urdf(
    urdf_path: pathlib.Path,
    out_path: pathlib.Path,
) -> pathlib.Path:
    """``file://``를 벗기고 MuJoCo 컴파일러 설정을 심은 URDF를 새로 쓴다.

    Args:
        urdf_path: 원본 URDF.
        out_path: 새로 쓸 URDF.

    Returns:
        ``out_path``.
    """
    text = urdf_path.read_text(encoding='utf-8')
    text = re.sub(r'filename="file://', 'filename="', text)
    # <robot ...> 바로 다음에 넣는다
    text = re.sub(r'(<robot\b[^>]*>\n)', r'\1' + MUJOCO_COMPILER, text,
                  count=1)
    out_path.write_text(text, encoding='utf-8')
    return out_path


def urdf_to_mjcf(
    urdf_path: pathlib.Path,
    mjcf_path: pathlib.Path,
) -> 'mujoco.MjModel':
    """MuJoCo에게 URDF를 읽히고 MJCF로 저장하게 한다.

    Args:
        urdf_path: MuJoCo용으로 손본 URDF.
        mjcf_path: 저장할 MJCF.

    Returns:
        URDF에서 읽은 MuJoCo 모델.
    """
    import mujoco  # 컨테이너 안에서만 필요하므로 늦게 import 한다

    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    mujoco.mj_saveLastXML(str(mjcf_path), model)
    return model


def add_option(root: ET.Element, cfg: dict[str, Any]) -> None:
    """시뮬 시간 간격과 중력을 ``<option>``으로 넣는다.

    Args:
        root: MJCF 루트 요소.
        cfg: 설정 YAML의 ``mujoco`` 항목.
    """
    option = ET.SubElement(root, 'option')
    option.set('timestep', str(cfg['timestep']))
    option.set('gravity', f'0 0 {cfg["gravity"]}')


def add_floor_and_light(root: ET.Element, cfg: dict[str, Any]) -> None:
    """바닥 평면과 조명을 worldbody 맨 앞에 넣는다.

    Args:
        root: MJCF 루트 요소.
        cfg: 설정 YAML의 ``mujoco`` 항목.
    """
    world = root.find('worldbody')
    light = ET.Element('light')
    light.set('pos', '0 0 3')
    light.set('dir', '0 0 -1')
    light.set('directional', 'true')
    floor = ET.Element('geom')
    floor.set('name', 'floor')
    floor.set('type', 'plane')
    # 충돌은 무한 평면이지만 그려지는 것은 이 크기까지다. 작게 두면 조금
    # 걷다가 로봇이 그려진 바닥 밖으로 나가 허공에 떠 있는 것처럼 보인다.
    contact = cfg['contact']
    floor_size = contact.get('floor_size', DEFAULT_FLOOR_SIZE)
    floor.set('size', f'{floor_size} {floor_size} 0.1')
    floor.set('friction',
              ' '.join(str(value) for value in contact['floor_friction']))
    floor.set('solref', ' '.join(str(value) for value in contact['solref']))
    # 바닥과 조명은 로봇보다 먼저 와야 보기 좋다
    world.insert(0, floor)
    world.insert(0, light)


def add_freejoint(root: ET.Element) -> str | None:
    """루트 바디에 freejoint를 넣어 로봇이 중력을 받게 한다.

    Args:
        root: MJCF 루트 요소.

    Returns:
        freejoint를 붙인 루트 바디 이름.

    Raises:
        SystemExit: worldbody 안에 body가 없는 경우.
    """
    world = root.find('worldbody')
    bodies = world.findall('body')
    if not bodies:
        raise SystemExit(
            'worldbody 안에 body가 없다. URDF 변환이 실패한 것이다')
    root_body = bodies[0]
    if root_body.find('freejoint') is None:
        root_body.insert(0, ET.Element('freejoint'))
    return root_body.get('name')


def actuated_joints(root: ET.Element) -> list[str]:
    """mimic으로 따라가는 조인트를 뺀 실제 구동 조인트 이름을 돌려준다.

    Args:
        root: MJCF 루트 요소.

    Returns:
        문서 순서대로의 구동 조인트 이름.
    """
    followers = {follower for follower, _, _ in MIMIC}
    names = []
    for joint in root.iter('joint'):
        name = joint.get('name')
        if not name or name in followers:
            continue
        if joint.get('type') in ('free', 'ball'):
            continue
        names.append(name)
    return names


def add_actuators_and_damping(root: ET.Element, cfg: dict[str, Any]) -> int:
    """position 액추에이터를 붙이고 조인트 감쇠를 채운다.

    버스 서보는 위치 제어만 된다 (3-사실과출처/하드웨어.md). 그래서
    position이다.

    Args:
        root: MJCF 루트 요소.
        cfg: 설정 YAML의 ``mujoco`` 항목.

    Returns:
        붙인 액추에이터 수.
    """
    joints = {joint.get('name'): joint for joint in root.iter('joint')
              if joint.get('name')}
    actuator = ET.SubElement(root, 'actuator')
    count = 0
    for name in actuated_joints(root):
        gains = cfg['actuator'][group_of(name)]
        joints[name].set('damping', str(gains['damping']))
        motor = ET.SubElement(actuator, 'position')
        motor.set('name', name)
        motor.set('joint', name)
        motor.set('kp', str(gains['kp']))
        joint_range = joints[name].get('range')
        if joint_range:
            motor.set('ctrlrange', joint_range)
        count += 1
    # 따라가는 조인트에도 감쇠는 넣어 준다. 안 그러면 손가락이 떤다
    for follower, _, _ in MIMIC:
        if follower in joints:
            joints[follower].set(
                'damping', str(cfg['actuator']['gripper']['damping']))
    return count


def _find_body(root: ET.Element, name: str) -> ET.Element | None:
    """이름이 ``name``인 body 요소를 찾는다. 없으면 None."""
    for body in root.iter('body'):
        if body.get('name') == name:
            return body
    return None


def add_sensors(root: ET.Element, cfg: dict[str, Any]) -> tuple[int, bool]:
    """실기체와 같은 센서를 단다. Gazebo와 같은 사양이다.

    - IMU: imu_link에 사이트를 두고 자세(framequat)·각속도(gyro)·
      가속도(accelerometer)
    - 라이다: lidar_frame에 사이트 하나만 둔다. 스캔은 mj_teleop.py가
      10 Hz로 쏜다

    Args:
        root: MJCF 루트 요소.
        cfg: 설정 YAML의 ``mujoco`` 항목.

    Returns:
        (라이다 빔 수, IMU 유무). 라이다 링크가 없으면 빔 수는 0이다.
    """
    sensor = root.find('sensor')
    if sensor is None:
        sensor = ET.SubElement(root, 'sensor')

    imu = _find_body(root, 'imu_link')
    if imu is not None:
        ET.SubElement(imu, 'site', {'name': 'imu_site', 'size': '0.005'})
        ET.SubElement(sensor, 'framequat', {
            'name': 'imu_quat', 'objtype': 'site', 'objname': 'imu_site'})
        ET.SubElement(sensor, 'gyro', {'name': 'imu_gyro', 'site': 'imu_site'})
        ET.SubElement(sensor, 'accelerometer',
                      {'name': 'imu_accel', 'site': 'imu_site'})

    # 라이다는 센서로 달지 않는다. 레인지파인더 450개를 달면 매 물리
    # 스텝(500 Hz)마다 450번 레이를 쏴서 시뮬이 멈춘 것처럼 느려진다. 위치만
    # 사이트로 두고, mj_teleop.py가 10 Hz로만 mj_multiRay를 쏜다 (실기체
    # LD19도 10 Hz다)
    lidar = _find_body(root, 'lidar_frame')
    if lidar is not None:
        ET.SubElement(lidar, 'site', {'name': 'lidar_site', 'size': '0.005'})
    beams = int(cfg.get('lidar', {}).get('beams', DEFAULT_LIDAR_BEAMS))
    return beams if lidar is not None else 0, imu is not None


def add_world_from_sdf(root: ET.Element, sdf_path: pathlib.Path) -> int:
    """Gazebo 월드(SDF)의 상자들을 MuJoCo로 옮긴다.

    **두 시뮬이 같은 공간을 쓰게.** 벽·기둥·작업대처럼 static인 것은 worldbody의 geom으로, 젠가처럼 움직이는
    것은 freejoint 바디로. 상자(box)만 옮긴다 — 우리 방 월드는 전부 상자다.

    Args:
        root: MJCF 루트 요소.
        sdf_path: Gazebo 월드 SDF 파일.

    Returns:
        옮긴 상자 수.
    """
    sdf = ET.parse(sdf_path).getroot()
    world = root.find('worldbody')
    moved = 0
    for sdf_model in sdf.iter('model'):
        name = sdf_model.get('name')
        if name == 'ground_plane':
            continue
        pose_text = sdf_model.findtext('pose') or '0 0 0 0 0 0'
        pose = [float(value) for value in pose_text.split()]
        is_static = (
            (sdf_model.findtext('static') or 'false').strip() == 'true')
        box = sdf_model.find('.//collision/geometry/box/size')
        if box is None:
            continue
        # MuJoCo는 반치수
        half = ' '.join(str(float(value) / 2) for value in box.text.split())
        rgba = (sdf_model.findtext('.//visual/material/diffuse')
                or '0.6 0.6 0.6 1')
        attrs = {'type': 'box', 'size': half, 'rgba': rgba}
        position = ' '.join(str(value) for value in pose[:3])
        if is_static:
            ET.SubElement(world, 'geom', dict(attrs, name=name, pos=position))
        else:
            mass = sdf_model.findtext('.//inertial/mass') or '0.016'
            body = ET.SubElement(world, 'body',
                                 {'name': name, 'pos': position})
            ET.SubElement(body, 'freejoint')
            ET.SubElement(body, 'geom', dict(
                attrs, name=f'{name}_geom', mass=mass,
                friction='1.2 0.005 0.0001'))
        moved += 1
    return moved


def add_mimic_equality(root: ET.Element) -> tuple[int, int]:
    """mimic 구속을 확인하고, 빠진 것만 채운다.

    MuJoCo 3.13은 URDF의 ``<mimic>``을 equality로 알아서 옮긴다. 그걸 모르고
    또 넣으면 같은 구속이 두 벌이 되어 그리퍼가 뻣뻣해진다. 그래서 있는 것은
    건드리지 않는다.

    Args:
        root: MJCF 루트 요소.

    Returns:
        (전체 joint equality 수, 이번에 추가한 수).
    """
    names = {joint.get('name') for joint in root.iter('joint')}
    equality = root.find('equality')
    if equality is None:
        equality = ET.SubElement(root, 'equality')
    existing = {joint.get('joint1') for joint in equality.findall('joint')}
    added = 0
    for follower, leader, multiplier in MIMIC:
        if (follower in existing or follower not in names
                or leader not in names):
            continue
        joint = ET.SubElement(equality, 'joint')
        joint.set('joint1', follower)
        joint.set('joint2', leader)
        # follower = multiplier * leader. polycoef는 상수항부터 차례로다
        joint.set('polycoef', f'0 {multiplier} 0 0 0')
        added += 1
    return len(equality.findall('joint')), added


def main() -> None:
    """명령줄 인자대로 URDF를 MJCF로 바꿔 저장한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=pathlib.Path)
    parser.add_argument('--out', required=True, type=pathlib.Path)
    parser.add_argument('--config', type=pathlib.Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        '--world', type=pathlib.Path,
        help='Gazebo 월드(SDF)의 상자들을 함께 넣는다 '
             '(예: worlds/rospider_room.sdf)')
    args = parser.parse_args()

    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['mujoco']

    clean_urdf = args.out.with_suffix('.clean.urdf')
    prepare_urdf(args.urdf, clean_urdf)
    model = urdf_to_mjcf(clean_urdf, args.out)
    print(f'MuJoCo 로드 성공: body {model.nbody}, joint {model.njnt}, '
          f'actuator {model.nu}')
    print('  (여기서 actuator 0은 정상이다. URDF에 액추에이터가 없다)')

    tree = ET.parse(args.out)
    root = tree.getroot()
    add_option(root, cfg)
    add_floor_and_light(root, cfg)
    root_body = add_freejoint(root)
    actuator_count = add_actuators_and_damping(root, cfg)
    equality_count, equality_added = add_mimic_equality(root)
    beam_count, has_imu = add_sensors(root, cfg)
    box_count = add_world_from_sdf(root, args.world) if args.world else 0
    ET.indent(tree, space='  ')
    tree.write(args.out, encoding='utf-8', xml_declaration=True)

    print(f'MJCF 저장: {args.out}')
    print(f'  freejoint를 붙인 루트 바디: {root_body}')
    print(f'  액추에이터 {actuator_count}개, mimic equality '
          f'{equality_count}개 (이번에 추가 {equality_added}개)')
    print(f'  센서: IMU {"O" if has_imu else "X"}, 라이다 {beam_count}빔')
    if args.world:
        print(f'  월드: {args.world.name}에서 상자 {box_count}개')


if __name__ == '__main__':
    main()
