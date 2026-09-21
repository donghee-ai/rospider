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

import yaml

# URDF에 적힌 mimic 관계. (따라가는 조인트, 기준 조인트, 배율)
MIMIC = [
    ('l_joint', 'r_joint', -1.0),
    ('l_in_joint', 'r_joint', -1.0),
    ('l_out_joint', 'r_joint', -1.0),
    ('r_in_joint', 'r_joint', -1.0),
    ('r_out_joint', 'r_joint', 1.0),
]

LEG_PREFIXES = ('coxa_', 'femur_', 'tibla_')
ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5')
GRIPPER_JOINT = 'r_joint'


def group_of(joint_name):
    """조인트 이름으로 게인 그룹을 고른다."""
    if joint_name.startswith(LEG_PREFIXES):
        return 'leg'
    if joint_name in ARM_JOINTS:
        return 'arm'
    return 'gripper'


# MuJoCo는 URDF 안의 <mujoco><compiler> 를 읽는다.
# fusestatic="false"가 핵심이다. 이게 없으면 고정 조인트로 붙은 링크(몸통, 다리 베이스, 센서)를
# 전부 월드에 융합해 버려서, 붙잡을 몸통 바디 자체가 사라진다.
MUJOCO_COMPILER = (
    '  <mujoco>\n'
    '    <compiler fusestatic="false" discardvisual="false" balanceinertia="true"'
    ' strippath="false" meshdir=""/>\n'
    '  </mujoco>\n'
)


def prepare_urdf(urdf_path, out_path):
    """``file://``를 벗기고 MuJoCo 컴파일러 설정을 심은 URDF를 새로 쓴다."""
    text = urdf_path.read_text(encoding='utf-8')
    text = re.sub(r'filename="file://', 'filename="', text)
    # <robot ...> 바로 다음에 넣는다
    text = re.sub(r'(<robot\b[^>]*>\n)', r'\1' + MUJOCO_COMPILER, text, count=1)
    out_path.write_text(text, encoding='utf-8')
    return out_path


def urdf_to_mjcf(urdf_path, mjcf_path):
    """MuJoCo에게 URDF를 읽히고 MJCF로 저장하게 한다."""
    import mujoco  # 컨테이너 안에서만 필요하므로 늦게 import 한다

    model = mujoco.MjModel.from_xml_path(str(urdf_path))
    mujoco.mj_saveLastXML(str(mjcf_path), model)
    return model


def add_option(root, cfg):
    opt = ET.SubElement(root, 'option')
    opt.set('timestep', str(cfg['timestep']))
    opt.set('gravity', f"0 0 {cfg['gravity']}")


def add_floor_and_light(root, cfg):
    world = root.find('worldbody')
    light = ET.Element('light')
    light.set('pos', '0 0 3')
    light.set('dir', '0 0 -1')
    light.set('directional', 'true')
    floor = ET.Element('geom')
    floor.set('name', 'floor')
    floor.set('type', 'plane')
    # 충돌은 무한 평면이지만 그려지는 것은 이 크기까지다. 작게 두면 조금 걷다가
    # 로봇이 그려진 바닥 밖으로 나가 허공에 떠 있는 것처럼 보인다.
    floor.set('size', f"{cfg['contact'].get('floor_size', 25.0)} {cfg['contact'].get('floor_size', 25.0)} 0.1")
    floor.set('friction', ' '.join(str(v) for v in cfg['contact']['floor_friction']))
    floor.set('solref', ' '.join(str(v) for v in cfg['contact']['solref']))
    # 바닥과 조명은 로봇보다 먼저 와야 보기 좋다
    world.insert(0, floor)
    world.insert(0, light)


def add_freejoint(root):
    """루트 바디에 freejoint를 넣어 로봇이 중력을 받게 한다."""
    world = root.find('worldbody')
    bodies = world.findall('body')
    if not bodies:
        raise SystemExit('worldbody 안에 body가 없다. URDF 변환이 실패한 것이다')
    root_body = bodies[0]
    if root_body.find('freejoint') is None:
        root_body.insert(0, ET.Element('freejoint'))
    return root_body.get('name')


def actuated_joints(root):
    """mimic으로 따라가는 조인트를 뺀 실제 구동 조인트 이름을 순서대로 돌려준다."""
    followers = {f for f, _, _ in MIMIC}
    names = []
    for joint in root.iter('joint'):
        name = joint.get('name')
        if not name or name in followers:
            continue
        if joint.get('type') in ('free', 'ball'):
            continue
        names.append(name)
    return names


def add_actuators_and_damping(root, cfg):
    """position 액추에이터를 붙이고 조인트 감쇠를 채운다.

    버스 서보는 위치 제어만 된다 (docs/02-hardware.md). 그래서 position이다.
    """
    joints = {j.get('name'): j for j in root.iter('joint') if j.get('name')}
    actuator = ET.SubElement(root, 'actuator')
    count = 0
    for name in actuated_joints(root):
        gains = cfg['actuator'][group_of(name)]
        joints[name].set('damping', str(gains['damping']))
        motor = ET.SubElement(actuator, 'position')
        motor.set('name', name)
        motor.set('joint', name)
        motor.set('kp', str(gains['kp']))
        limited = joints[name].get('range')
        if limited:
            motor.set('ctrlrange', limited)
        count += 1
    # 따라가는 조인트에도 감쇠는 넣어 준다. 안 그러면 손가락이 떤다
    for follower, _, _ in MIMIC:
        if follower in joints:
            joints[follower].set('damping', str(cfg['actuator']['gripper']['damping']))
    return count


def add_mimic_equality(root):
    """mimic 구속을 확인하고, 빠진 것만 채운다.

    MuJoCo 3.13은 URDF의 ``<mimic>``을 equality로 알아서 옮긴다. 그걸 모르고 또 넣으면
    같은 구속이 두 벌이 되어 그리퍼가 뻣뻣해진다. 그래서 있는 것은 건드리지 않는다.
    """
    names = {j.get('name') for j in root.iter('joint')}
    equality = root.find('equality')
    if equality is None:
        equality = ET.SubElement(root, 'equality')
    existing = {j.get('joint1') for j in equality.findall('joint')}
    added = 0
    for follower, leader, multiplier in MIMIC:
        if follower in existing or follower not in names or leader not in names:
            continue
        joint = ET.SubElement(equality, 'joint')
        joint.set('joint1', follower)
        joint.set('joint2', leader)
        # follower = multiplier * leader. polycoef는 상수항부터 차례로다
        joint.set('polycoef', f'0 {multiplier} 0 0 0')
        added += 1
    return len(equality.findall('joint')), added


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    here = pathlib.Path(__file__).resolve().parent
    parser.add_argument('--urdf', required=True, type=pathlib.Path)
    parser.add_argument('--out', required=True, type=pathlib.Path)
    parser.add_argument('--config', type=pathlib.Path, default=here.parent / 'config' / 'mujoco.yaml')
    args = parser.parse_args()

    cfg = yaml.safe_load(args.config.read_text(encoding='utf-8'))['mujoco']

    clean_urdf = args.out.with_suffix('.clean.urdf')
    prepare_urdf(args.urdf, clean_urdf)
    model = urdf_to_mjcf(clean_urdf, args.out)
    print(f'MuJoCo 로드 성공: body {model.nbody}, joint {model.njnt}, actuator {model.nu}')
    print('  (여기서 actuator 0은 정상이다. URDF에 액추에이터가 없다)')

    tree = ET.parse(args.out)
    root = tree.getroot()
    add_option(root, cfg)
    add_floor_and_light(root, cfg)
    root_body = add_freejoint(root)
    n_act = add_actuators_and_damping(root, cfg)
    n_eq, n_eq_added = add_mimic_equality(root)
    ET.indent(tree, space='  ')
    tree.write(args.out, encoding='utf-8', xml_declaration=True)

    print(f'MJCF 저장: {args.out}')
    print(f'  freejoint를 붙인 루트 바디: {root_body}')
    print(f'  액추에이터 {n_act}개, mimic equality {n_eq}개 (이번에 추가 {n_eq_added}개)')


if __name__ == '__main__':
    main()
