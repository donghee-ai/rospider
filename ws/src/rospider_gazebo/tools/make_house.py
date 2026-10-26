#!/usr/bin/env python3
"""계단 있는 2층 집 월드를 만든다 — Gazebo(SDF)와 Isaac(USD) 같은 기하.

    python3 make_house.py ../worlds/rospider_stairs_house.sdf
    python3 make_house.py --riser 0.17 --steps 9 house17.sdf
    python3 make_house.py --usd house.usd      # Isaac 컨테이너(pxr) 안에서
    python3 make_house.py --json house.json    # 상자 목록 (시험·다른 도구용)

공개 집 월드(TB3 house, AWS small house)에는 계단이 없다(2026-10-26 조사). 그래서 집을
직접 만든다: 거실 → 문 → 복도 → 직선 계단(참 하나) → 2층. 치수는 ``House`` 기본값
한 곳에만 둔다 — 문서는 이 파일을 가리킨다. 계단 단 높이는 인자로 바꾼다
(실험 기준: 건축물 피난·방화 규칙 단높이 ≤ 18 cm, 단너비 ≥ 28 cm).

모든 부품은 축에 나란한 상자다: 벽·바닥판·단·참·가구. 머리(물리·플러그인·해·바닥)는
rospider_room.sdf에서 그대로 가져온다 (worlds/README.md).
"""
import argparse
import json
import pathlib
import sys
from dataclasses import asdict, dataclass, field
from typing import Final

HERE: Final = pathlib.Path(__file__).resolve().parent
ROOM_WORLD: Final = HERE.parent / 'worlds' / 'rospider_room.sdf'
WALL_COLOR: Final = '0.85 0.82 0.75 1'
FLOOR_COLOR: Final = '0.55 0.45 0.35 1'
STAIR_COLOR: Final = '0.6 0.5 0.4 1'
FURNITURE_COLOR: Final = '0.3 0.35 0.5 1'


@dataclass
class Box:
	"""축에 나란한 상자: 가운데와 크기 (m)."""

	name: str
	center: tuple[float, float, float]
	size: tuple[float, float, float]
	color: str = WALL_COLOR


@dataclass
class House:
	"""집 치수 (m). 원점은 집의 남서쪽 모서리 바닥."""

	length: float = 11.5  # x
	width: float = 7.0  # y
	wall_h: float = 2.4
	wall_t: float = 0.1
	riser: float = 0.15  # 단 높이
	tread: float = 0.28  # 디딤판 깊이
	steps: int = 10
	stair_w: float = 1.0
	stair_x0: float = 6.4  # 첫 단 앞면 (복도 문 뒤 1.3 m 도움닫기)
	stair_y: tuple[float, float] = (0.5, 1.5)
	landing_after: int = 5  # 이 단 뒤에 참
	landing_d: float = 0.8
	hall_y: float = 3.5  # 복도·계단실과 방 B의 경계
	door_w: float = 1.0
	slab_t: float = 0.1
	furniture: bool = True
	# 로봇 출발: 거실 가운데, +x(문·복도 쪽)를 본다
	start: tuple[float, float, float] = field(
		default=(2.0, 3.5, 0.0))

	@property
	def floor2_z(self) -> float:
		"""2층 바닥 높이 = 단 높이 × 단 수."""
		return self.riser * self.steps

	@property
	def stair_top_x(self) -> float:
		"""마지막 단 뒷면 x."""
		return self.stair_x0 + self.tread * self.steps + self.landing_d


def wall(name: str, x0: float, x1: float, y0: float, y1: float,
		z0: float, z1: float, color: str = WALL_COLOR) -> Box:
	"""모서리 좌표로 상자를 만든다."""
	return Box(name, ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
		(x1 - x0, y1 - y0, z1 - z0), color)


def wall_with_door(name: str, x0: float, x1: float, y0: float, y1: float,
		h: float, door: tuple[float, float], is_along_x: bool) -> list[Box]:
	"""문(door = 문 구간 시작·끝) 하나 뚫린 벽. 문 높이 2.0 m."""
	lo, hi = door
	if is_along_x:
		return [
			wall(name + '_a', x0, lo, y0, y1, 0, h),
			wall(name + '_b', hi, x1, y0, y1, 0, h),
			wall(name + '_top', lo, hi, y0, y1, 2.0, h)]
	return [
		wall(name + '_a', x0, x1, y0, lo, 0, h),
		wall(name + '_b', x0, x1, hi, y1, 0, h),
		wall(name + '_top', x0, x1, lo, hi, 2.0, h)]


def build(h: House) -> list[Box]:
	"""집 전체를 상자 목록으로."""
	t, H, L, W = h.wall_t, h.wall_h, h.length, h.width
	top = h.floor2_z + H  # 2층 천장 높이까지 바깥벽
	boxes = [
		# 1층 바닥판: Gazebo는 바닥 평면이 따로 있지만 Isaac(USD)은 이 상자가 바닥이다
		wall('floor', -1.0, L + 1.0, -1.0, W + 1.0, -0.1, 0.0, FLOOR_COLOR),
		wall('wall_s', 0, L, -t, 0, 0, top),
		wall('wall_n', 0, L, W, W + t, 0, top),
		wall('wall_w', -t, 0, 0, W, 0, top),
		wall('wall_e', L, L + t, 0, W, 0, top),
	]
	# 거실(x 0~5) | 복도·계단실(x 5~10, y 0~hall_y) + 방 B(x 5~10, y hall_y~W)
	boxes += wall_with_door('wall_living', 5.0, 5.0 + t, 0, W, H,
		(2.0, 2.0 + h.door_w), is_along_x=False)
	boxes += wall_with_door('wall_roomb', 5.0 + t, L, h.hall_y,
		h.hall_y + t, H, (L - 0.3 - h.door_w, L - 0.3), is_along_x=True)
	# 계단: 단마다 바닥부터 윗면까지 꽉 찬 블록 (Isaac 지형과 같은 꼴)
	y0, y1 = h.stair_y
	x = h.stair_x0
	for k in range(h.steps):
		boxes.append(wall(f'step_{k + 1}', x, x + h.tread, y0, y1, 0,
			h.riser * (k + 1), STAIR_COLOR))
		x += h.tread
		if k + 1 == h.landing_after:
			boxes.append(wall('landing', x, x + h.landing_d, y0, y1, 0,
				h.riser * (k + 1), STAIR_COLOR))
			x += h.landing_d
	# 2층 바닥판: 계단실 위(x 5~L, y 0~hall_y)에서 계단 구멍을 뺀 부분
	z0, z1 = h.floor2_z - h.slab_t, h.floor2_z
	boxes += [
		wall('slab_side', 5.0 + t, L, y1, h.hall_y, z0, z1, FLOOR_COLOR),
		wall('slab_edge', 5.0 + t, L, 0, y0, z0, z1, FLOOR_COLOR),
		wall('slab_top', h.stair_top_x, L, y0, y1, z0, z1, FLOOR_COLOR),
		wall('slab_back', 5.0 + t, h.stair_x0, y0, y1, z0, z1, FLOOR_COLOR),
	]
	# 2층 난간(계단 구멍 가장자리)과 방 B 위 천장은 두지 않는다 — 라이다가 보는 건 벽뿐
	boxes.append(wall('rail', h.stair_x0, h.stair_top_x, y1, y1 + 0.05,
		h.floor2_z, h.floor2_z + 0.9))
	if h.furniture:
		boxes += [
			wall('sofa', 0.3, 2.3, 0.3, 1.2, 0, 0.8, FURNITURE_COLOR),
			wall('table', 1.5, 2.5, 5.0, 6.0, 0, 0.7, FURNITURE_COLOR),
			wall('shelf', 4.5, 4.9, 4.5, 6.5, 0, 1.8, FURNITURE_COLOR),
			wall('bed', 7.5, 9.5, 5.0, 6.8, 0, 0.5, FURNITURE_COLOR),
			wall('cabinet', 5.2, 5.8, 0.1, 0.4, 0, 1.2, FURNITURE_COLOR),
		]
	return boxes


def header() -> str:
	"""rospider_room.sdf의 `<sdf`부터 바닥 모델 끝까지 (물리·플러그인·해·바닥)."""
	room = ROOM_WORLD.read_text(encoding='utf-8')
	start = room.index('<sdf')
	ground = room.index('<model name="ground_plane">')
	end = room.index('</model>', ground) + len('</model>\n')
	return room[start:end]


def to_sdf(h: House, boxes: list[Box]) -> str:
	"""정적 모델 하나에 모든 상자를 충돌 + visual로."""
	pieces = []
	for i, b in enumerate(boxes):
		pose = f'{b.center[0]:.4f} {b.center[1]:.4f} {b.center[2]:.4f} 0 0 0'
		shape = (f'<box><size>{b.size[0]:.4f} {b.size[1]:.4f} '
			f'{b.size[2]:.4f}</size></box>')
		pieces.append(
			f'      <collision name="c{i}_{b.name}"><pose>{pose}</pose>'
			f'<geometry>{shape}</geometry></collision>\n'
			f'      <visual name="v{i}_{b.name}"><pose>{pose}</pose>'
			f'<geometry>{shape}</geometry><material><ambient>{b.color}'
			f'</ambient><diffuse>{b.color}</diffuse></material></visual>\n')
	comment = (
		'<?xml version="1.0"?>\n<!--\n  계단 있는 2층 집 — tools/make_house.py가'
		' 만든다. 손으로 고치지 말 것.\n'
		f'  단 {h.steps}개 × 높이 {h.riser * 100:.0f} cm × 디딤 '
		f'{h.tread * 100:.0f} cm, {h.landing_after}단 뒤 참 {h.landing_d} m,'
		f' 2층 바닥 {h.floor2_z:.2f} m.\n'
		f'  로봇 출발 {h.start} (+x를 본다). 계단은 x {h.stair_x0} m부터 +x,'
		f' y {h.stair_y[0]}~{h.stair_y[1]} m.\n-->\n')
	return (comment + header()
		+ '\n    <model name="house">\n      <static>true</static>\n'
		+ '      <link name="link">\n' + ''.join(pieces)
		+ '      </link>\n    </model>\n  </world>\n</sdf>\n')


def to_usd(h: House, boxes: list[Box], path: pathlib.Path) -> None:
	"""Isaac용 USD: 상자 전부를 메시 하나(/World/House/mesh)로, 충돌 포함. pxr가 있어야 한다.

	Isaac Lab 지형 임포터(``terrain_type='usd'``)와 높이 스캐너(RayCaster)는 경로 아래
	첫 Mesh 하나만 보므로 상자를 하나의 Mesh로 합친다. 면마다 색(displayColor uniform).
	"""
	from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt  # noqa: PLC0415

	points: list[Gf.Vec3f] = []
	counts: list[int] = []
	indices: list[int] = []
	colors: list[Gf.Vec3f] = []
	# 면은 바깥에서 봤을 때 반시계(법선이 바깥) — 거꾸로면 PhysX 삼각 메시가 발을
	# 안쪽으로 밀어 로봇이 바닥을 뚫고 가라앉는다 (2026-10-27 집 영상 1판)
	faces = ((3, 2, 1, 0), (5, 6, 7, 4), (1, 5, 4, 0),
		(2, 6, 5, 1), (3, 7, 6, 2), (0, 4, 7, 3))
	for b in boxes:
		cx, cy, cz = b.center
		sx, sy, sz = (s / 2 for s in b.size)
		base = len(points)
		for dz in (-sz, sz):
			for dx, dy in ((-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy)):
				points.append(Gf.Vec3f(cx + dx, cy + dy, cz + dz))
		r, g, bl, _ = (float(c) for c in b.color.split())
		for f in faces:
			counts.append(4)
			indices += [base + i for i in f]
			colors.append(Gf.Vec3f(r, g, bl))
	stage = Usd.Stage.CreateNew(str(path))
	UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
	UsdGeom.SetStageMetersPerUnit(stage, 1.0)
	# 기본 prim은 Xform, 메시는 그 아래 — Isaac Lab이 UsdFileCfg로 참조하면 기본 prim이
	# 참조하는 Xform에 합쳐져 형이 Xform이 되므로, 메시가 기본 prim이면 RayCaster가 못 찾는다
	root = UsdGeom.Xform.Define(stage, '/World/House')
	stage.SetDefaultPrim(root.GetPrim())
	mesh = UsdGeom.Mesh.Define(stage, '/World/House/mesh')
	mesh.GetPointsAttr().Set(Vt.Vec3fArray(points))
	mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray(counts))
	mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(indices))
	mesh.GetSubdivisionSchemeAttr().Set('none')
	color = mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform)
	color.Set(Vt.Vec3fArray(colors))
	UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
	UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()) \
		.GetApproximationAttr().Set('none')
	root.GetPrim().SetCustomDataByKey('house', json.dumps(asdict(h)))
	stage.Save()


def selftest(h: House, boxes: list[Box]) -> None:
	"""계단 꼭대기가 2층 바닥과 같은 높이고, 집 밖으로 나가는 상자가 없는지."""
	tops = [b.center[2] + b.size[2] / 2 for b in boxes
		if b.name.startswith('step_')]
	assert abs(max(tops) - h.floor2_z) < 1e-9, (max(tops), h.floor2_z)
	for b in boxes:
		if b.name == 'floor':
			continue
		assert -h.wall_t - 1e-9 <= b.center[0] - b.size[0] / 2, b
		assert b.center[0] + b.size[0] / 2 <= h.length + h.wall_t + 1e-9, b
		assert all(s > 0 for s in b.size), b
	assert h.stair_top_x < h.length - 0.5, '계단 뒤 2층 받침이 너무 좁다'


def main(argv: list[str]) -> int:
	"""명령줄."""
	ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
	ap.add_argument('out', nargs='?', help='SDF 출력 경로')
	ap.add_argument('--riser', type=float, default=House.riser)
	ap.add_argument('--tread', type=float, default=House.tread)
	ap.add_argument('--steps', type=int, default=House.steps)
	ap.add_argument('--no-furniture', action='store_true')
	ap.add_argument('--usd', help='USD 출력 경로 (pxr 필요)')
	ap.add_argument('--json', help='상자 목록 JSON 출력 경로')
	a = ap.parse_args(argv)
	h = House(riser=a.riser, tread=a.tread, steps=a.steps,
		furniture=not a.no_furniture)
	boxes = build(h)
	selftest(h, boxes)
	if a.out:
		pathlib.Path(a.out).write_text(to_sdf(h, boxes), encoding='utf-8')
	if a.usd:
		to_usd(h, boxes, pathlib.Path(a.usd))
	if a.json:
		pathlib.Path(a.json).write_text(json.dumps(
			{'house': asdict(h), 'boxes': [asdict(b) for b in boxes]},
			ensure_ascii=False, indent=1), encoding='utf-8')
	print(f'상자 {len(boxes)}개, 단 {h.steps} × {h.riser:.3f} m, '
		f'2층 {h.floor2_z:.2f} m, 계단 x {h.stair_x0}~{h.stair_top_x:.2f} m')
	return 0


if __name__ == '__main__':
	sys.exit(main(sys.argv[1:]))
