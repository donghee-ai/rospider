#!/usr/bin/env python3
"""변환된 로봇 USD에 링크 메시 충돌(볼록 껍질)을 붙인다.

Isaac Sim 6.1 URDF 임포터는 `<collision>` 메시를 빈 Xform(purpose guide)으로만 남기고 충돌
API를 안 붙인다. 그래서 다리끼리·다리와 단 옆면이 통과하고 발끝 구만 닿았다(실험-0028,
2026-10-25). 시각 메시의 프로토타입(payloads/instances.usda)에 ``UsdPhysics.CollisionAPI``
+ 볼록 껍질 근사를 붙이면 링크마다 충돌 껍질이 생긴다. Kit 없이 pxr만 쓴다.

    /opt/isaac-venv/bin/python fix_colliders.py <robot.clean.usda> \\
        [--links 'coxa_|femur_|tibla_|base_link']
"""
import argparse
import pathlib
import re
import sys
from typing import Final

DEFAULT_LINKS: Final[str] = \
	r'^(coxa_|femur_|tibla_|base_link$|link[1-5]$|gripper_link$)'
APPROXIMATION: Final[str] = 'convexHull'


def fix(usda: pathlib.Path, pattern: str) -> int:
	"""instances.usda의 링크 프로토타입 메시에 충돌 API를 붙인다. 붙인 메시 수를 돌려준다."""
	from pxr import Usd, UsdGeom, UsdPhysics

	instances = usda.parent / 'payloads' / 'instances.usda'
	if not instances.exists():
		raise SystemExit(f'instances.usda가 없다: {instances}')
	stage = Usd.Stage.Open(str(instances))
	link_re = re.compile(pattern)
	count = 0
	for prim in stage.Traverse():
		if prim.GetTypeName() != 'Mesh':
			continue
		link = prim.GetParent().GetName()
		if not link_re.search(link):
			continue
		UsdPhysics.CollisionAPI.Apply(prim)
		mesh_api = UsdPhysics.MeshCollisionAPI.Apply(prim)
		mesh_api.CreateApproximationAttr().Set(APPROXIMATION)
		count += 1
		print(f'충돌 붙임: {prim.GetPath()} ({APPROXIMATION})')
	stage.GetRootLayer().Save()
	return count


def main() -> None:
	"""명령줄."""
	parser = argparse.ArgumentParser(description=__doc__)
	parser.add_argument('usda', type=pathlib.Path)
	parser.add_argument('--links', default=DEFAULT_LINKS, help='링크 이름 정규식')
	args = parser.parse_args()
	count = fix(args.usda, args.links)
	target = args.usda.parent / 'payloads' / 'instances.usda'
	print(f'메시 {count}개에 충돌 껍질을 붙였다 → {target}')
	sys.exit(0 if count else 1)


if __name__ == '__main__':
	main()
