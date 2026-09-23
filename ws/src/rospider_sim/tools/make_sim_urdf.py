#!/usr/bin/env python3
"""xacro를 펼치고 **충돌 형상을 단순 도형으로 바꾼다.**

왜 필요한가: 공식 URDF는 충돌 형상에 시각 메시를 그대로 쓴다. 삼각형이
158만 개다. 여섯 다리가 바닥에 닿으면 물리 솔버(DART의 LCP)가 그
삼각형들로 접촉을 풀다가 실시간의 0.03%까지 떨어진다. 멈춘 것처럼 보이지만
실제로는 돌고 있다 (5-막힌것/이슈-0001 참고).

무엇으로 바꾸나:
  - 발끝(end_*)   : 작은 구. 실제로 바닥에 닿는 곳은 여기뿐이다
  - 그리퍼 손가락 : **원본 그대로 둔다.** 물건을 잡으려면 충돌이 있어야 한다.
                    지웠더니 팔이 블록을 통과했다 (자세는 맞는데 안 잡힘)
  - 그 밖 링크    : 충돌 제거. 몸통끼리 부딪히는 상황은 이 시뮬 범위 밖이다

정확도를 버리고 속도를 얻는 맞바꿈이다. 험지·자기충돌을 볼 때는 되돌려야
한다.

    python3 make_sim_urdf.py <xacro 경로> [--foot-radius 0.012]
"""
import argparse
import subprocess
import sys
import xml.etree.ElementTree as ET
from typing import Final

DEFAULT_FOOT_RADIUS: Final[float] = 0.012
# 충돌을 그대로 둘 링크. 그리퍼 손가락이다
DEFAULT_KEEP_LINKS: Final[str] = (
    'l_link,r_link,l_in_link,l_out_link,r_in_link,r_out_link')


def main() -> int:
    """xacro를 펼쳐 충돌을 단순화한 URDF를 stdout으로 쓴다.

    launch의 ``Command()``가 stdout을 그대로 URDF로 쓰므로 stdout에는 URDF만
    나간다.

    Returns:
        종료 코드. 성공하면 0.

    Raises:
        subprocess.CalledProcessError: xacro가 실패한 경우.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('xacro_file')
    parser.add_argument('--foot-radius', type=float,
                        default=DEFAULT_FOOT_RADIUS, help='발끝 구 반지름(m)')
    parser.add_argument(
        '--keep', default=DEFAULT_KEEP_LINKS,
        help='충돌을 그대로 둘 링크 (쉼표 구분). 기본은 그리퍼 손가락')
    parser.add_argument('--keep-all', action='store_true',
                        help='충돌을 그대로 둔다(느리다)')
    # launch의 Command()는 stderr가 한 줄만 있어도 실패로 본다. 기본은
    # 조용히 간다
    parser.add_argument('--verbose', action='store_true',
                        help='무엇을 바꿨는지 stderr로 알린다')
    args, extra = parser.parse_known_args()

    urdf = subprocess.run(['xacro', args.xacro_file] + extra,
                          capture_output=True, text=True, check=True).stdout
    if args.keep_all:
        sys.stdout.write(urdf)
        return 0

    root = ET.fromstring(urdf)
    keep_links = {name.strip() for name in args.keep.split(',')
                  if name.strip()}
    feet = replaced = kept = 0
    for link in root.iter('link'):
        name = link.get('name') or ''
        if name in keep_links:
            kept += len(link.findall('collision'))
            continue
        for collision in list(link.findall('collision')):
            link.remove(collision)
            replaced += 1
        if name.startswith('end_'):
            collision = ET.SubElement(link, 'collision')
            collision.set('name', f'{name}_contact')
            geometry = ET.SubElement(collision, 'geometry')
            sphere = ET.SubElement(geometry, 'sphere')
            sphere.set('radius', str(args.foot_radius))
            feet += 1

    if args.verbose:
        print(f'충돌 {replaced}개 제거, 발끝 구 {feet}개 추가, '
              f'손가락 {kept}개 유지', file=sys.stderr)
    sys.stdout.write(ET.tostring(root, encoding='unicode'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
