"""무너진 2층 건물 맵을 만든다 (Isaac Sim 4.5.0용 USD).

출력: isaac/worlds/collapsed_building.usda   건물, 잔해, 요구조자, 조명
      isaac/worlds/collapsed_building.json   요구조자 정답 위치, 시작 위치, 자동 보행 경로

완성된 맵이 이미 들어 있으므로 모양을 바꿀 때만 다시 실행하면 된다.
      ~/isaac-sim/python.sh build_collapsed_building.py [--seed 7]

좌표(m): 원점은 건물 입구 앞 4m, +x가 건물 안쪽, 1층 바닥 z=0, 2층 바닥 z=2.8.
"""

import argparse
import json
import math
import random
from pathlib import Path

try:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
except ImportError:  # Isaac Sim은 앱을 먼저 켜야 pxr을 불러올 수 있다.
    from isaacsim import SimulationApp

    simulation_app = SimulationApp({"headless": True})
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

ROOT = "/CollapsedBuilding"
X0, X1, Y0, Y1 = 4.0, 22.0, -6.0, 6.0  # 건물 외곽
F2 = 2.8  # 2층 바닥 높이
SLAB = 0.2
CEIL = F2 - SLAB  # 1층 천장 높이
T_OUT, T_IN = 0.2, 0.15  # 벽 두께
COLUMN = 0.34  # 기둥 굵기

# 무너진 1층 내벽: (시작, 끝, 구멍 아래 높이, 구멍 위 높이).
# 시작과 끝을 바꾸면 rescue_hazard/hazard_model.py의 is_wall()도 같이 바꾼다.
HOLE_Y = [(11.5, 11.8, 0, 1.3), (11.8, 12.3, 0, 1.95), (12.3, 12.7, 0, 1.75), (12.7, 13.0, 0.3, 1.45)]  # y = 1.5 벽
HOLE_X = [(3.0, 3.3, 0.9, CEIL), (3.3, 3.8, 0.45, CEIL), (3.8, 4.2, 0.7, CEIL)]  # x = 14 벽

# 동쪽 붕괴: 2층 바닥이 x = CRACK_X에서 부러져 동쪽으로 기울어 내려앉았다.
CRACK_X, TILT = 14.5, 15.0  # 부러진 위치, 기울기[도]
# 계단 (16단, 한 단 0.175m)
STAIR_X0, STAIR_X1, STAIR_Y0, STAIR_Y1, RISERS = 9.0, 13.5, 4.1, 5.9, 16

STARTS = {"entrance": [0.0, 0.0, 0.8], "floor2": [11.0, -0.3, F2 + 0.8]}
ROUTES = {
    "floor1": [(5.5, 0), (6.7, 0.3), (6.7, 2.9), (11.5, 2.8), (6.7, 2.9), (6.7, -0.3), (13, -0.4), (17.7, -0.4),
               (17.7, 3.4), (17.7, -0.4), (16, -0.4), (16, -2.4), (7.0, -2.4), (6.1, -1.5), (5.5, 0), (0.5, 0)],
    "floor2": [(14.6, -0.3), (14.6, 4.7), (18.3, 4.7), (14.6, 4.7), (14.6, -0.3), (6.3, 0), (6.2, 2.6),
               (6.3, 0), (16.6, -0.4), (17.4, -2.2), (20.0, -2.3), (20.0, -4.2)],
}
STAIRS = {"bottom": [8.3, 5.0, 0.0], "top": [13.9, 5.0, F2]}
# 이름, 층, x, y, 누운 방향[도]. V1과 V3은 평면 좌표가 같고 층만 다르다.
VICTIMS = [
    ("V1", 1, 19.8, 4.4, 80, "1층 북동쪽 방"),
    ("V2", 1, 14.6, -4.6, 15, "1층, 기울어진 2층 바닥이 시작되는 곳 아래"),
    ("V3", 2, 19.8, 4.4, 80, "2층 북동쪽 방 (V1 바로 위)"),
    ("V4", 2, 5.6, 4.2, -60, "2층 서쪽 방"),
]
COLORS = {
    "concrete": (0.48, 0.47, 0.45), "slab": (0.40, 0.40, 0.39), "plaster": (0.66, 0.63, 0.57),
    "brick": (0.42, 0.21, 0.15), "ground": (0.27, 0.26, 0.23), "wood": (0.36, 0.23, 0.12),
    "steel": (0.25, 0.12, 0.07), "shirt": (0.95, 0.32, 0.03), "pants": (0.06, 0.12, 0.35),
    "skin": (0.72, 0.47, 0.35),
}


class Builder:
    def __init__(self, path, seed):
        self.rng = random.Random(seed)
        self.stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.stage.SetDefaultPrim(UsdGeom.Xform.Define(self.stage, ROOT).GetPrim())
        self.count = {}
        self.materials = {name: self.make_material(name, color) for name, color in COLORS.items()}
        friction = UsdShade.Material.Define(self.stage, f"{ROOT}/Looks/friction")
        api = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
        api.CreateStaticFrictionAttr(1.0)
        api.CreateDynamicFrictionAttr(0.8)
        api.CreateRestitutionAttr(0.0)
        UsdShade.MaterialBindingAPI.Apply(self.stage.GetPrimAtPath(ROOT)).Bind(
            friction, UsdShade.Tokens.weakerThanDescendants, "physics")

    def make_material(self, name, color):
        material = UsdShade.Material.Define(self.stage, f"{ROOT}/Looks/{name}")
        shader = UsdShade.Shader.Define(self.stage, f"{ROOT}/Looks/{name}/shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return material

    def path(self, group):
        parent = f"{ROOT}/{group}"
        if not self.stage.GetPrimAtPath(parent):
            UsdGeom.Xform.Define(self.stage, parent)
        self.count[group] = self.count.get(group, 0) + 1
        return f"{parent}/p{self.count[group]:03d}"

    def finish(self, geom, material, pos=None, rot=None, scale=None, collide=True):
        """rot은 월드 축 기준으로 x, y, z 순서로 도는 각도[도]."""
        if pos is not None:
            geom.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if rot is not None:
            geom.AddRotateXYZOp().Set(Gf.Vec3f(*rot))
        if scale is not None:
            geom.AddScaleOp().Set(Gf.Vec3f(*scale))
        geom.CreateDisplayColorAttr([Gf.Vec3f(*COLORS[material])])
        prim = geom.GetPrim()
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.materials[material])
        if collide:
            UsdPhysics.CollisionAPI.Apply(prim)
        return prim

    def box(self, group, lo, hi, material):
        self.solid(group, [(a + b) / 2 for a, b in zip(lo, hi)], [b - a for a, b in zip(lo, hi)], (0, 0, 0), material)

    def solid(self, group, center, size, rot, material):
        cube = UsdGeom.Cube.Define(self.stage, self.path(group))
        cube.CreateSizeAttr(1.0)
        cube.CreateExtentAttr([(-0.5,) * 3, (0.5,) * 3])
        self.finish(cube, material, center, rot, size)

    def mesh(self, group, points, faces, material, approximation, pos=None, rot=None):
        mesh = UsdGeom.Mesh.Define(self.stage, self.path(group))
        mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
        mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
        mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateExtentAttr([tuple(map(min, zip(*points))), tuple(map(max, zip(*points)))])
        normals = []
        for face in faces:
            a, b, c = (Gf.Vec3f(*points[i]) for i in face[:3])
            normals += [Gf.Cross(b - a, c - a).GetNormalized()] * len(face)
        mesh.CreateNormalsAttr(normals)
        mesh.SetNormalsInterpolation("faceVarying")
        prim = self.finish(mesh, material, pos, rot)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)

    def chunk(self, group, center, size, material="concrete"):
        """모서리가 불규칙한 콘크리트 조각."""
        r = self.rng
        points = [[(i - 0.5) * size[0], (j - 0.5) * size[1], (k - 0.5) * size[2]]
                  for i in (0, 1) for j in (0, 1) for k in (0, 1)]
        points = [[v * r.uniform(0.6, 1.0) for v in p] for p in points]
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        faces = [f for a, b, c, d in quads for f in ((a, b, c), (a, c, d))]
        rot = (r.uniform(-20, 20), r.uniform(-20, 20), r.uniform(0, 360))
        self.mesh(group, points, faces, material, "convexHull", center, rot)

    def wall(self, group, start, end, z, height, thick, material, openings=(), broken=None, limit=None):
        """축에 나란한 벽. openings=(시작, 끝, 아래, 위), broken=(최저, 최고)이면 윗부분이 부서진 벽.

        limit는 위치를 받아 벽이 남을 수 있는 최고 높이(z)를 돌려주는 함수다. 무너진 바닥에 눌린 벽에 쓴다.
        """
        axis = 0 if start[1] == end[1] else 1
        base, length, fixed = start[axis], end[axis] - start[axis], start[1 - axis]

        def piece(a, b, z0, z1, jag):
            n = max(1, round((b - a) / 0.35)) if jag or limit else 1
            tops = [z1] * (n + 1)
            if jag:
                h = self.rng.uniform(*broken)
                for i in range(n + 1):
                    h = min(broken[1], max(broken[0], h + self.rng.uniform(-0.45, 0.45)))
                    tops[i] = z + h
            if limit:
                tops = [min(top, limit(a + (b - a) * i / n)) for i, top in enumerate(tops)]
                if min(tops) < z0 + 0.05:  # 눌려서 남은 것이 없다.
                    return
            points, faces = [], []
            for i, top in enumerate(tops):
                along = a + (b - a) * i / n
                for side in (-thick / 2, thick / 2):
                    for zz in (z0, top):
                        points.append((along, fixed + side, zz) if axis == 0 else (fixed - side, along, zz))
            for i in range(n):
                p, q = 4 * i, 4 * (i + 1)
                faces += [(p, q, q + 1, p + 1), (p + 2, p + 3, q + 3, q + 2), (p + 1, q + 1, q + 3), (p + 1, q + 3, p + 3),
                          (p, p + 2, q + 2, q)]
            e = 4 * n
            faces += [(0, 1, 3, 2), (e, e + 2, e + 3, e + 1)]
            self.mesh(group, points, faces, material, "none")

        cursor = base
        for a, b, low, high in sorted(openings):
            if a > cursor:
                piece(cursor, a, z, z + height, broken)
            if low > 0:
                piece(a, b, z, z + low, None)
            if high < height and not broken:
                piece(a, b, z + high, z + height, None)
            cursor = b
        if base + length > cursor:
            piece(cursor, base + length, z, z + height, broken)

    def capsule(self, group, a, b, radius, material):
        a, b = Gf.Vec3d(*a), Gf.Vec3d(*b)
        cap = UsdGeom.Capsule.Define(self.stage, self.path(group))
        half = (b - a).GetLength() / 2
        cap.CreateAxisAttr("Z")
        cap.CreateRadiusAttr(radius)
        cap.CreateHeightAttr(2 * half)
        cap.CreateExtentAttr([(-radius, -radius, -half - radius), (radius, radius, half + radius)])
        cap.AddTranslateOp().Set((a + b) / 2)
        q = Gf.Rotation(Gf.Vec3d(0, 0, 1), b - a).GetQuat()
        cap.AddOrientOp().Set(Gf.Quatf(q))
        self.finish(cap, material)

    def light(self, pos, intensity):
        light = UsdLux.SphereLight.Define(self.stage, self.path("Lights"))
        light.CreateRadiusAttr(0.08)
        light.CreateIntensityAttr(intensity)
        light.CreateColorAttr(Gf.Vec3f(1.0, 0.86, 0.68))
        UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(*pos))


def floor2_height(x):
    """2층 바닥 윗면의 높이. 동쪽은 기울어 있다."""
    return F2 - max(0.0, x - CRACK_X) * math.tan(math.radians(TILT))


def crushed(x):
    """1층 내벽이 남을 수 있는 높이: 기울어진 2층 바닥의 바로 아래."""
    return min(CEIL, floor2_height(x) - SLAB / math.cos(math.radians(TILT)) - 0.02)


def torn(x):
    """1층 남쪽, 북쪽 외벽이 남은 높이. 동쪽으로 갈수록 들쭉날쭉하게 낮아진다."""
    if x <= CRACK_X:
        return CEIL
    return min(CEIL, max(0.4, CEIL - 0.27 * (x - CRACK_X) + 0.22 * math.sin(4.7 * x) + 0.13 * math.sin(11.3 * x)))


def structure(b):
    b.box("Ground", (-10, -16, -0.3), (34, 16, 0), "ground")

    # 1층 외벽: 입구와 창문
    win = lambda *xs: [(x, x + 1.3, 0.9, 2.0) for x in xs]
    b.wall("Floor1", (X0, Y0), (X0, Y1), 0, CEIL, T_OUT, "brick", [(-1.1, 1.1, 0, 2.3)] + win(-4.6, 3.0))
    b.wall("Floor1", (X1, Y0), (X1, Y1), 0, CEIL, T_OUT, "brick", broken=(0.2, 0.8))  # 동쪽 벽은 밑동만 남았다.
    b.wall("Floor1", (X0, Y0), (X1, Y0), 0, CEIL, T_OUT, "brick", win(5.2, 10.5, 19.5), limit=torn)
    b.wall("Floor1", (X0, Y1), (X1, Y1), 0, CEIL, T_OUT, "brick", win(5.6, 15.4, 19.0), limit=torn)
    # 1층 내벽
    b.wall("Floor1", (X0, 1.5), (X1, 1.5), 0, CEIL, T_IN, "plaster",
           [(5.9, 7.5, 0, 2.2), (16.9, 18.5, 0, 2.2)] + HOLE_Y, limit=crushed)
    b.wall("Floor1", (14.0, 1.5), (14.0, Y1), 0, CEIL, T_IN, "plaster", HOLE_X)
    b.wall("Floor1", (X0, -1.5), (X1, -1.5), 0, CEIL, T_IN, "plaster",
           [(X0 + 0.3, 7.6, 0, CEIL), (14.8, 17.2, 0, CEIL)], broken=(0.7, 2.4), limit=crushed)
    # 멀쩡한 기둥은 하나뿐이다. 나머지는 damaged_columns()에서 만든다.
    b.box("Floor1", (10.0 - COLUMN / 2, 1.5 - COLUMN / 2, 0), (10.0 + COLUMN / 2, 1.5 + COLUMN / 2, CEIL), "concrete")

    # 2층 바닥판: 서쪽만 제자리에 남았고 계단 자리가 뚫려 있다. 동쪽은 tilted_floor()에서 만든다.
    for x0, x1, y0, y1 in [(X0, CRACK_X, Y0, STAIR_Y0), (X0, STAIR_X0, STAIR_Y0, Y1), (STAIR_X1, CRACK_X, STAIR_Y0, Y1)]:
        b.box("Slab2", (x0, y0, CEIL), (x1, y1, F2), "slab")
    # 계단 자리의 외벽 띠
    b.box("Floor1", (STAIR_X0, Y1 - T_OUT / 2, CEIL), (STAIR_X1, Y1 + T_OUT / 2, F2), "brick")

    # 계단
    tread, rise = (STAIR_X1 - STAIR_X0) / (RISERS - 1), F2 / RISERS
    for i in range(RISERS - 1):
        x = STAIR_X0 + i * tread
        b.box("Stairs", (x, STAIR_Y0, 0), (x + tread, STAIR_Y1, (i + 1) * rise), "concrete")

    # 2층 외벽: 서쪽만 남았다. 동쪽은 바닥과 함께 무너졌다.
    b.wall("Floor2", (X0, Y0), (X0, Y1), F2, 2.6, T_OUT, "brick", win(-1.0, 3.0), broken=(1.1, 2.5))
    b.wall("Floor2", (X0, Y0), (CRACK_X, Y0), F2, 2.6, T_OUT, "brick", broken=(0.6, 1.6))
    b.wall("Floor2", (X0, Y1), (CRACK_X, Y1), F2, 2.6, T_OUT, "brick", win(6.0), broken=(1.4, 2.6))
    # 2층 내벽. 뚫린 바닥 둘레는 벽이나 난간으로 막아 추락을 막는다.
    b.wall("Floor2", (7.92, Y0), (7.92, Y1), F2, 2.6, T_IN, "plaster", [(-0.8, 0.8, 0, 2.6)], broken=(1.0, 2.4))
    b.wall("Floor2", (15.5, 1.5), (15.5, Y1), F2, 2.6, T_IN, "plaster", [(3.95, 5.45, 0, 2.6)], broken=(1.4, 2.5))
    b.wall("Floor2", (15.5, 1.5), (X1, 1.5), F2, 2.6, T_IN, "plaster", broken=(1.0, 2.4))
    b.box("Floor2", (STAIR_X0 - 0.1, STAIR_Y0 - 0.1, F2), (STAIR_X1, STAIR_Y0, F2 + 0.9), "concrete")
    b.box("Floor2", (STAIR_X0 - 0.1, STAIR_Y0, F2), (STAIR_X0, STAIR_Y1, F2 + 0.9), "concrete")
    # 지붕은 서쪽 방 위에만 남았다.
    for x, y in [(4.3, 1.8), (4.3, 5.7), (7.7, 1.8), (7.7, 5.7)]:
        b.box("Roof", (x - 0.15, y - 0.15, F2), (x + 0.15, y + 0.15, F2 + 2.6), "concrete")
    b.box("Roof", (3.9, 1.5, F2 + 2.6), (8.1, 6.1, F2 + 2.8), "slab")


def segment_distance(px, py, a, c):
    dx, dy = c[0] - a[0], c[1] - a[1]
    t = max(0.0, min(1.0, ((px - a[0]) * dx + (py - a[1]) * dy) / (dx * dx + dy * dy or 1)))
    return math.hypot(px - a[0] - t * dx, py - a[1] - t * dy)


def is_clear(x, y, radius, floor):
    """잔해를 놓아도 통로, 계단, 요구조자를 막지 않는지 확인한다."""
    name = f"floor{floor}"
    points = [tuple(STARTS["entrance" if floor == 1 else "floor2"][:2])] + ROUTES[name]
    for a, c in zip(points, points[1:]):
        if segment_distance(x, y, a, c) < radius + 0.75:
            return False
    if any(v[1] == floor and math.hypot(x - v[2], y - v[3]) < radius + 1.1 for v in VICTIMS):
        return False
    boxes = [(6.6, 14.0, 3.6, 6.0)] if floor == 1 else [(8.0, 15.5, 3.3, 6.0)]
    return not any(x0 - radius < x < x1 + radius and y0 - radius < y < y1 + radius for x0, x1, y0, y1 in boxes)


def rubble(b):
    r = b.rng
    # 중심 x, y, 층, 퍼진 반경, 개수, 최대 크기
    piles = [
        (2.6, 4.2, 1, 1.4, 16, 0.7), (2.4, -4.4, 1, 1.5, 16, 0.8), (14.0, 8.0, 1, 2.0, 18, 0.9),
        (12.0, -8.0, 1, 3.0, 26, 0.9), (20.0, -8.0, 1, 2.0, 12, 0.8),
        (4.9, 5.0, 1, 0.8, 9, 0.5), (12.8, 2.0, 1, 0.9, 8, 0.45), (21.0, -0.3, 1, 1.0, 12, 0.7),
        (10.2, 1.0, 1, 0.7, 6, 0.4), (15.2, 5.0, 1, 1.0, 10, 0.6), (21.2, 2.4, 1, 0.8, 8, 0.5),
        (20.4, -4.4, 1, 1.4, 18, 0.8), (17.6, -5.0, 1, 0.8, 8, 0.6),
        (9.0, 1.1, 1, 0.8, 16, 0.4), (14.8, 1.1, 1, 0.9, 16, 0.45), (20.0, 0.9, 1, 1.0, 14, 0.6),
        (4.6, -5.0, 1, 0.8, 14, 0.45), (18.2, 5.3, 1, 0.8, 10, 0.5), (20.6, -3.0, 1, 1.0, 14, 0.6),
        (15.0, 3.6, 1, 0.7, 10, 0.5), (12.3, -1.1, 1, 0.8, 10, 0.3), (4.6, 2.3, 1, 0.5, 8, 0.4),
        (18.6, 1.0, 2, 1.0, 12, 0.5), (21.4, 0.8, 2, 0.6, 8, 0.45), (12.3, -2.0, 2, 1.2, 14, 0.6), (17.5, 0.6, 2, 1.0, 10, 0.5), (21.0, 2.4, 2, 0.8, 8, 0.5),
        (17.0, 2.4, 2, 0.9, 9, 0.5), (10.6, 2.0, 2, 1.0, 10, 0.5), (4.9, -3.5, 2, 1.3, 16, 0.7),
        (7.2, 5.2, 2, 0.6, 5, 0.4), (17.0, -2.2, 2, 0.8, 8, 0.45),
    ]
    for cx, cy, floor, spread, n, biggest in piles:
        for i in range(n):
            size = [r.uniform(0.35, 1.0) * biggest for _ in range(3)]
            size[2] *= 0.6
            radius = math.hypot(size[0], size[1]) / 2
            for _ in range(30):
                x, y = cx + r.gauss(0, spread / 2), cy + r.gauss(0, spread / 2)
                outside = not (X0 < x < X1 and Y0 < y < Y1)
                on_wall = min(abs(x - X0), abs(x - X1), abs(y - Y0), abs(y - Y1)) < 0.3
                was_outside = not (X0 < cx < X1 and Y0 < cy < Y1)
                if outside == was_outside and not on_wall and is_clear(x, y, radius, floor):
                    near = math.hypot(x - cx, y - cy) / spread
                    ground = 0 if floor == 1 else floor2_height(x)
                    lift = max(0.0, 0.5 - near) * biggest * r.uniform(0, 1.2)
                    b.chunk(f"Rubble{floor}", (x, y, ground + size[2] * 0.35 + lift), size, r.choice(["concrete", "concrete", "slab", "brick"]))
                    break
    # 기울어진 판과 쓰러진 보
    b.solid("Rubble1", (19.9, -2.2, 0.5), (1.6, 0.12, 1.0), (32, 0, 0), "slab")
    b.solid("Rubble1", (15.6, 1.15, 0.8), (1.8, 0.1, 1.7), (-20, 0, 0), "plaster")
    b.solid("Rubble2", (10.6, -2.25, F2 + 0.65), (2.4, 0.15, 1.7), (38, 0, 0), "slab")
    b.solid("Rubble2", (18.3, 1.95, F2 + 0.7), (2.0, 0.12, 1.5), (-25, 0, 0), "plaster")
    b.solid("Rubble1", (15.2, 2.6, 0.6), (2.2, 0.22, 0.22), (0, 24, 35), "wood")


def tilted_column(b, x, y, lean_x, lean_y):
    """바닥의 (x, y)에서 천장까지 기울어진 기둥. lean_x, lean_y는 +x, +y 쪽으로 기운 각도[도]."""
    ax, ay = math.radians(lean_x), math.radians(lean_y)
    # 기둥이 뻗은 방향. 높이가 CEIL이 되도록 길이를 늘린다.
    direction = (math.cos(ay) * math.sin(ax), math.sin(ay), math.cos(ay) * math.cos(ax))
    length = CEIL / direction[2]
    center = (x + direction[0] * length / 2, y + direction[1] * length / 2, CEIL / 2)
    b.solid("Columns", center, (COLUMN, COLUMN, length), (-lean_y, lean_x, 0), "concrete")


def broken_column(b, x, y, stump, yaw):
    """부러진 기둥: 밑동만 남고, 윗부분은 밑동에 걸쳐 yaw[도] 방향으로 쓰러졌다."""
    r = b.rng
    b.box("Columns", (x - COLUMN / 2, y - COLUMN / 2, 0), (x + COLUMN / 2, y + COLUMN / 2, stump), "concrete")
    b.chunk("Columns", (x, y, stump), (0.36, 0.36, 0.3))
    length, pitch = 1.9, 20
    p, w = math.radians(pitch), math.radians(yaw)
    along = (math.cos(p) * math.cos(w), math.cos(p) * math.sin(w), -math.sin(p))
    top = (x + 0.22 * math.cos(w), y + 0.22 * math.sin(w), stump + 0.2)  # 쓰러진 기둥의 위쪽 끝
    b.solid("Columns", [t + a * length / 2 for t, a in zip(top, along)], (length, COLUMN, COLUMN), (0, pitch, yaw), "concrete")
    # 부러진 자리에서 튀어나온 철근
    for dx in (-0.11, 0.11):
        for dy in (-0.11, 0.11):
            end = (x + dx + r.uniform(-0.12, 0.12), y + dy + r.uniform(-0.12, 0.12), stump + r.uniform(0.3, 0.5))
            b.capsule("Columns", (x + dx, y + dy, stump - 0.1), end, 0.012, "steel")


def damaged_columns(b):
    """1층 기둥. 동쪽(x = 18.6) 기둥이 부러지면서 2층을 받치지 못해 동쪽이 무너졌다."""
    r = b.rng
    # 부러진 자리(CRACK_X) 옆의 기둥은 동쪽으로 끌려 기울어진 채 버틴다.
    tilted_column(b, 10.0, -1.5, -5, 12)
    tilted_column(b, 14.0, -1.5, 16, 4)
    tilted_column(b, 14.0, 1.5, 13, -3)
    broken_column(b, 18.6, -1.5, 0.7, 14)
    broken_column(b, 18.6, 1.5, 0.6, 52)
    # 기둥에서 떨어진 조각
    for cx, cy in [(10.0, -1.5), (14.0, -1.5), (18.9, -1.8), (14.2, 1.3), (18.9, 1.9)]:
        for _ in range(4):
            size = [r.uniform(0.1, 0.25) for _ in range(3)]
            b.chunk("Columns", (cx + r.uniform(-0.35, 0.35), cy + r.uniform(-0.3, 0.3), size[2] * 0.35), size)


def fallen_walls(b):
    """건물 밖으로 넘어진 동쪽 외벽과 벽돌 더미."""
    r = b.rng
    # 바깥으로 넘어진 큰 벽 조각: 중심 y, 폭, 길이, 기울기[도], 방향[도]
    for y, width, length, pitch, yaw in [(-4.3, 2.2, 1.9, 14, 6), (-1.2, 2.6, 2.3, 10, -5), (2.0, 1.9, 1.7, 17, 9), (4.6, 2.0, 2.2, 12, -8)]:
        z = length / 2 * math.sin(math.radians(pitch)) + 0.08
        b.solid("FallenWalls", (X1 + 0.35 + length / 2, y, z), (length, width, T_OUT), (0, pitch, yaw), "brick")
    # 동쪽 벽을 따라 쌓인 더미와, 낮아진 남쪽, 북쪽 벽 바깥의 더미: x 범위, y 범위, 개수
    for xs, ys, n in [((22.3, 25.0), (-6.5, 6.5), 60), ((17.0, 22.5), (-7.6, -6.4), 26), ((17.0, 22.5), (6.4, 7.6), 26)]:
        for _ in range(n):
            size = [r.uniform(0.15, 0.6), r.uniform(0.15, 0.5), r.uniform(0.12, 0.35)]
            x, y = r.uniform(*xs), r.uniform(*ys)
            b.chunk("FallenWalls", (x, y, size[2] * 0.35 + r.uniform(0, 0.12)), size, r.choice(["brick", "brick", "brick", "concrete"]))


def broken_slab(b, center, length, width, rot):
    """동쪽 끝이 들쭉날쭉하게 부러진 바닥판 조각. 회전하기 전에는 길이가 x, 폭이 y 방향이다."""
    n = max(2, round(width / 0.25))
    points, faces = [], []
    for i in range(n + 1):
        y = width * (i / n - 0.5)
        x0 = -length / 2
        x1 = length / 2 - b.rng.uniform(0, 0.25)
        points += [(x0, y, -SLAB / 2), (x1, y, -SLAB / 2), (x1, y, SLAB / 2), (x0, y, SLAB / 2)]
    for i in range(n):
        p, q = 4 * i, 4 * (i + 1)
        faces += [(p, q, q + 1, p + 1), (p + 3, p + 2, q + 2, q + 3), (p + 1, q + 1, q + 2, p + 2), (p, p + 3, q + 3, q)]
    e = 4 * n
    faces += [(0, 1, 2, 3), (e + 3, e + 2, e + 1, e)]
    b.mesh("TiltedFloor", points, faces, "slab", "none", center, rot)


def tilted_floor(b):
    """동쪽 2층 바닥. 세 조각으로 갈라진 채 서쪽은 부러진 자리에 걸리고 동쪽은 주저앉았다."""
    r = b.rng
    run = X1 - T_OUT / 2 - 0.1 - CRACK_X
    for y0, y1, pitch in [(-5.88, -2.1, TILT + 0.5), (-2.06, 1.4, TILT - 0.5), (1.44, 5.88, TILT)]:
        p = math.radians(pitch)
        # 윗면의 서쪽 끝이 남은 2층 바닥의 끝 (CRACK_X, F2)와 정확히 만나게 놓는다.
        length = run / math.cos(p)
        along = (math.cos(p), -math.sin(p))
        down = (-math.sin(p) * SLAB / 2, -math.cos(p) * SLAB / 2)
        center = (CRACK_X + along[0] * length / 2 + down[0], (y0 + y1) / 2, F2 + along[1] * length / 2 + down[1])
        broken_slab(b, center, length, y1 - y0, (0, pitch, 0))
    # 부러진 자리 아래로 휘어져 나온 철근
    for i in range(30):
        y = -5.6 + i * 0.385
        middle = (CRACK_X + r.uniform(0.05, 0.2), y + r.uniform(-0.08, 0.08), CEIL - r.uniform(0.1, 0.2))
        end = (middle[0] + r.uniform(-0.1, 0.25), middle[1] + r.uniform(-0.1, 0.1), middle[2] - r.uniform(0.1, 0.3))
        b.capsule("Rebar", (CRACK_X - 0.1, y, CEIL + 0.05), middle, 0.012, "steel")
        b.capsule("Rebar", middle, end, 0.012, "steel")


def tipped(b, origin, rot, parts):
    """상자 여러 개로 된 가구를 통째로 기울여 놓는다. parts는 (가구 기준 중심, 크기) 목록이다."""
    ax, ay, az = (math.radians(v) for v in rot)
    for (x, y, z), size in parts:
        # 중심을 x, y, z축 순서로 돌린다.
        y, z = y * math.cos(ax) - z * math.sin(ax), y * math.sin(ax) + z * math.cos(ax)
        x, z = x * math.cos(ay) + z * math.sin(ay), -x * math.sin(ay) + z * math.cos(ay)
        x, y = x * math.cos(az) - y * math.sin(az), x * math.sin(az) + y * math.cos(az)
        b.solid("Spilled", (origin[0] + x, origin[1] + y, origin[2] + z), size, rot, "wood")


def broken_walls(b):
    """무너진 1층 내벽 둘레의 잔해. 벽의 구멍은 structure()에서 HOLE_Y, HOLE_X로 뚫는다."""
    r = b.rng
    # 구멍 아래에 넘어진 벽 조각
    b.solid("BrokenWalls", (12.2, 1.0, 0.12), (1.1, 0.7, 0.1), (8, -4, 12), "plaster")
    b.solid("BrokenWalls", (14.45, 3.5, 0.2), (0.6, 0.9, 0.1), (0, 25, 8), "plaster")
    # (x 범위, y 범위, 개수)
    for xs, ys, n in [((11.3, 13.2), (0.75, 1.35), 12), ((11.4, 13.2), (1.65, 1.95), 8),
                      ((13.7, 13.85), (3.1, 3.9), 5), ((14.2, 14.7), (2.9, 4.2), 10)]:
        for _ in range(n):
            size = [r.uniform(0.12, 0.35) for _ in range(3)]
            b.chunk("BrokenWalls", (r.uniform(*xs), r.uniform(*ys), size[2] * 0.35), size, r.choice(["plaster", "plaster", "brick"]))


def furniture(b):
    def table(x, y, z):
        b.box("Furniture", (x - 0.6, y - 0.35, z + 0.7), (x + 0.6, y + 0.35, z + 0.75), "wood")
        for sx in (-0.55, 0.55):
            for sy in (-0.3, 0.3):
                b.box("Furniture", (x + sx - 0.03, y + sy - 0.03, z), (x + sx + 0.03, y + sy + 0.03, z + 0.7), "wood")

    table(9.3, 1.98, F2)
    table(21.2, 5.2, 0)
    table(4.9, 1.0, F2)
    b.solid("Furniture", (16.6, 5.6, 0.95), (1.2, 0.4, 1.9), (0, 0, 0), "wood")
    b.solid("Furniture", (21.55, 5.0, F2 + 0.9), (0.4, 1.3, 1.8), (0, 0, 0), "wood")


def victim(b, name, floor, x, y, yaw):
    z = 0 if floor == 1 else F2
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    at = lambda u, v, h: (x + c * u - s * v, y + s * u + c * v, z + h)
    group = f"Victims/{name}"
    if not b.stage.GetPrimAtPath(f"{ROOT}/Victims"):
        UsdGeom.Xform.Define(b.stage, f"{ROOT}/Victims")
    parts = [
        ((0.78, 0, 0.12), (0.80, 0, 0.12), 0.11, "skin"),  # 머리
        ((0.10, 0, 0.15), (0.45, 0, 0.15), 0.15, "shirt"), ((0.42, -0.12, 0.13), (0.42, 0.12, 0.13), 0.09, "shirt"),
        ((-0.05, -0.08, 0.13), (-0.05, 0.08, 0.13), 0.12, "pants"),
        ((-0.12, 0.10, 0.09), (-0.48, 0.20, 0.09), 0.075, "pants"), ((-0.48, 0.20, 0.08), (-0.85, 0.16, 0.07), 0.055, "pants"),
        ((-0.12, -0.10, 0.09), (-0.42, -0.30, 0.09), 0.075, "pants"), ((-0.42, -0.30, 0.08), (-0.75, -0.12, 0.07), 0.055, "pants"),
        ((0.45, 0.22, 0.10), (0.25, 0.42, 0.06), 0.05, "shirt"), ((0.25, 0.42, 0.06), (0.45, 0.58, 0.05), 0.042, "skin"),
        ((0.45, -0.22, 0.10), (0.18, -0.34, 0.06), 0.05, "shirt"), ((0.18, -0.34, 0.06), (-0.05, -0.40, 0.05), 0.042, "skin"),
    ]
    for a, e, radius, material in parts:
        b.capsule(group, at(*a), at(*e), radius, material)


def lights(b):
    dome = UsdLux.DomeLight.Define(b.stage, f"{ROOT}/Lights/sky")
    dome.CreateIntensityAttr(150)  # 흐린 하늘
    dome.CreateColorAttr(Gf.Vec3f(0.82, 0.88, 1.0))
    sun = UsdLux.DistantLight.Define(b.stage, f"{ROOT}/Lights/sun")
    sun.CreateIntensityAttr(300)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(38, 22, 0))
    # 1층 실내등은 대부분 꺼졌고, 입구와 가스 방, 남쪽 통로에만 약하게 남았다.
    for x, y in [(7, 0), (11.5, 2.8), (6, -4)]:
        b.light((x, y, 2.4), 12000)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seed", type=int, default=7, help="잔해 배치를 바꾸는 번호")
    parser.add_argument("--out", type=Path, default=Path(__file__).resolve().parent.parent / "worlds")
    args, _ = parser.parse_known_args()
    args.out.mkdir(parents=True, exist_ok=True)

    usd_path = args.out / "collapsed_building.usda"
    usd_path.unlink(missing_ok=True)
    b = Builder(usd_path, args.seed)
    structure(b)
    rubble(b)
    furniture(b)
    for name, floor, x, y, yaw, _ in VICTIMS:
        victim(b, name, floor, x, y, yaw)
    lights(b)
    # 난수를 쓰는 추가 구조물은 마지막에 차례로 둔다. 앞의 잔해 배치가 바뀌지 않는다.
    damaged_columns(b)
    broken_walls(b)
    tilted_floor(b)
    fallen_walls(b)
    b.stage.GetRootLayer().Save()

    info = {
        "frame": "world: +x는 건물 안쪽, 단위 m, 1층 바닥 z=0",
        "floor_z": {"1": 0.0, "2": F2},
        "stairs": STAIRS,
        "east_floor2": {"crack_x": CRACK_X, "tilt_deg": TILT},
        "victims": [{"id": n, "floor": f, "position": [x, y, 0.15 if f == 1 else F2 + 0.15], "place": place}
                    for n, f, x, y, _, place in VICTIMS],
        "starts": STARTS,
        "routes": {k: [list(p) for p in v] for k, v in ROUTES.items()},
    }
    (args.out / "collapsed_building.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[rescue_spot] 저장: {usd_path}")


if __name__ == "__main__":
    main()
