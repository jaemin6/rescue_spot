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

# 무너져 내린 2층 바닥판 (경사로 역할)
RAMP_X0, RAMP_X1, RAMP_Y0, RAMP_Y1 = 8.0, 18.5, -5.85, -3.2
# 계단 (16단, 한 단 0.175m)
STAIR_X0, STAIR_X1, STAIR_Y0, STAIR_Y1, RISERS = 9.0, 13.5, 4.1, 5.9, 16

# 1층으로 무너져 내린 2층 바닥의 구멍: x 시작, x 끝, y 시작, y 끝
PIT_X0, PIT_X1, PIT_Y0, PIT_Y1 = 18.7, X1, -1.4, 1.4

STARTS = {"entrance": [0.0, 0.0, 0.8], "floor2": [11.0, -0.3, F2 + 0.8]}
ROUTES = {
    "floor1": [(5.5, 0), (6.7, 0.3), (6.7, 2.9), (11.5, 2.8), (6.7, 2.9), (6.7, -0.3), (13, -0.4), (17.7, -0.4),
               (17.7, 3.4), (17.7, -0.4), (16, -0.4), (16, -2.4), (7.0, -2.4), (6.1, -1.5), (5.5, 0), (0.5, 0)],
    "ramp": [(5.5, 0), (6.0, -2.5), (6.3, -4.5), (18.9, -4.5), (20.0, -4.2), (20.0, -2.3), (17.4, -2.2),
             (16.6, -0.4), (14.6, -0.6), (14.6, 4.7), (18.3, 4.7)],
    "floor2": [(14.6, -0.3), (14.6, 4.7), (18.3, 4.7), (14.6, 4.7), (14.6, -0.3), (6.3, 0), (6.2, 2.6),
               (6.3, 0), (16.6, -0.4), (17.4, -2.2), (20.0, -2.3), (20.0, -4.2)],
}
STAIRS = {"bottom": [8.3, 5.0, 0.0], "top": [13.9, 5.0, F2]}
# 이름, 층, x, y, 누운 방향[도]. V1과 V3은 평면 좌표가 같고 층만 다르다.
VICTIMS = [
    ("V1", 1, 19.8, 4.4, 80, "1층 북동쪽 방"),
    ("V2", 1, 14.6, -4.6, 15, "1층, 무너진 바닥판 아래 빈 공간"),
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

    def wall(self, group, start, end, z, height, thick, material, openings=(), broken=None):
        """축에 나란한 벽. openings=(시작, 끝, 아래, 위), broken=(최저, 최고)이면 윗부분이 부서진 벽."""
        axis = 0 if start[1] == end[1] else 1
        base, length, fixed = start[axis], end[axis] - start[axis], start[1 - axis]

        def piece(a, b, z0, z1, jag):
            n = max(1, round((b - a) / 0.35)) if jag else 1
            tops = [z1] * (n + 1)
            if jag:
                h = self.rng.uniform(*broken)
                for i in range(n + 1):
                    h = min(broken[1], max(broken[0], h + self.rng.uniform(-0.45, 0.45)))
                    tops[i] = z + h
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


def ramp_height(x):
    return F2 * (x - RAMP_X0) / (RAMP_X1 - RAMP_X0)


def structure(b):
    b.box("Ground", (-10, -16, -0.3), (34, 16, 0), "ground")

    # 1층 외벽: 입구와 창문
    win = lambda *xs: [(x, x + 1.3, 0.9, 2.0) for x in xs]
    b.wall("Floor1", (X0, Y0), (X0, Y1), 0, CEIL, T_OUT, "brick", [(-1.1, 1.1, 0, 2.3)] + win(-4.6, 3.0))
    b.wall("Floor1", (X1, Y0), (X1, Y1), 0, CEIL, T_OUT, "brick", win(-4.6, -0.6, 3.2))
    b.wall("Floor1", (X0, Y0), (X1, Y0), 0, CEIL, T_OUT, "brick", win(5.2, 10.5, 19.5))
    b.wall("Floor1", (X0, Y1), (X1, Y1), 0, CEIL, T_OUT, "brick", win(5.6, 15.4, 19.0))
    # 1층 내벽
    b.wall("Floor1", (X0, 1.5), (X1, 1.5), 0, CEIL, T_IN, "plaster",
           [(5.9, 7.5, 0, 2.2), (16.9, 18.5, 0, 2.2)] + HOLE_Y)
    b.wall("Floor1", (14.0, 1.5), (14.0, Y1), 0, CEIL, T_IN, "plaster", HOLE_X)
    b.wall("Floor1", (X0, -1.5), (X1, -1.5), 0, CEIL, T_IN, "plaster",
           [(X0 + 0.3, 7.6, 0, CEIL), (14.8, 17.2, 0, CEIL)], broken=(0.7, 2.4))
    # 멀쩡한 기둥. y = -1.5 줄의 기둥은 damaged_columns()에서 만든다.
    for x in (10.0, 14.0, 18.6):
        b.box("Floor1", (x - COLUMN / 2, 1.5 - COLUMN / 2, 0), (x + COLUMN / 2, 1.5 + COLUMN / 2, CEIL), "concrete")

    # 2층 바닥판: 경사로와 계단 자리, 복도 동쪽 끝(PIT)이 뚫려 있다.
    hole = RAMP_Y1 + 0.1
    for x0, x1, y0, y1 in [(X0, RAMP_X0, Y0, hole), (RAMP_X1, X1, Y0, hole), (X0, PIT_X0, hole, STAIR_Y0),
                           (PIT_X0, X1, hole, PIT_Y0), (PIT_X0, X1, PIT_Y1, STAIR_Y0),
                           (X0, STAIR_X0, STAIR_Y0, Y1), (STAIR_X1, X1, STAIR_Y0, Y1)]:
        b.box("Slab2", (x0, y0, CEIL), (x1, y1, F2), "slab")

    # 바닥판이 떨어져 나간 자리의 외벽 띠
    b.box("Floor1", (RAMP_X0, Y0 - T_OUT / 2, CEIL), (RAMP_X1, Y0 + T_OUT / 2, F2), "brick")
    b.box("Floor1", (STAIR_X0, Y1 - T_OUT / 2, CEIL), (STAIR_X1, Y1 + T_OUT / 2, F2), "brick")
    b.box("Floor1", (X1 - T_OUT / 2, PIT_Y0, CEIL), (X1 + T_OUT / 2, PIT_Y1, F2), "brick")

    # 무너진 바닥판: 윗면이 (8, 0)에서 (18.5, 2.8)로 이어진다.
    run = RAMP_X1 - RAMP_X0
    length, pitch = math.hypot(run, F2), math.atan2(F2, run)
    normal = (-math.sin(pitch), math.cos(pitch))
    mid = ((RAMP_X0 + RAMP_X1) / 2 - normal[0] * SLAB / 2, F2 / 2 - normal[1] * SLAB / 2)
    angle = (0, -math.degrees(pitch), 0)
    b.solid("Ramp", (mid[0], (RAMP_Y0 + RAMP_Y1) / 2, mid[1]), (length, RAMP_Y1 - RAMP_Y0, SLAB), angle, "slab")
    # 옆으로 떨어지지 않게 하는 턱 (바닥판에 붙어 있던 보)
    curb = 0.3
    b.solid("Ramp", ((RAMP_X0 + RAMP_X1) / 2 + normal[0] * curb / 2, RAMP_Y1 - 0.09, F2 / 2 + normal[1] * curb / 2),
            (length - 0.8, 0.18, curb), angle, "concrete")
    for x in (12.6, 17.6):  # 바닥판을 받치는 기둥
        b.box("Ramp", (x - 0.15, -5.8, 0), (x + 0.15, -5.5, ramp_height(x) - 0.22), "concrete")

    # 계단
    tread, rise = (STAIR_X1 - STAIR_X0) / (RISERS - 1), F2 / RISERS
    for i in range(RISERS - 1):
        x = STAIR_X0 + i * tread
        b.box("Stairs", (x, STAIR_Y0, 0), (x + tread, STAIR_Y1, (i + 1) * rise), "concrete")

    # 2층 외벽: 북동쪽은 남고 남쪽은 많이 무너졌다.
    b.wall("Floor2", (X0, Y0), (X0, Y1), F2, 2.6, T_OUT, "brick", win(-1.0, 3.0), broken=(1.1, 2.5))
    b.wall("Floor2", (X1, Y0), (X1, Y1), F2, 2.6, T_OUT, "brick", win(-1.6, 3.2), broken=(1.1, 2.6))
    b.wall("Floor2", (X0, Y0), (X1, Y0), F2, 2.6, T_OUT, "brick", broken=(0.6, 1.6))
    b.wall("Floor2", (X0, Y1), (X1, Y1), F2, 2.6, T_OUT, "brick", win(6.0, 17.5), broken=(1.4, 2.6))
    # 2층 내벽. 뚫린 바닥 둘레는 벽이나 난간으로 막아 추락을 막는다.
    b.wall("Floor2", (RAMP_X0 - 0.08, Y0), (RAMP_X0 - 0.08, Y1), F2, 2.6, T_IN, "plaster", [(-0.8, 0.8, 0, 2.6)], broken=(1.0, 2.4))
    b.wall("Floor2", (RAMP_X0, hole + 0.08), (RAMP_X1, hole + 0.08), F2, 2.6, T_IN, "plaster", broken=(0.7, 1.7))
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
    """잔해를 놓아도 통로, 계단, 경사로, 요구조자를 막지 않는지 확인한다."""
    names = ["floor1", "ramp"] if floor == 1 else ["floor2", "ramp"]
    for name in names:
        points = [tuple(STARTS["floor2" if name == "floor2" else "entrance"][:2])] + ROUTES[name]
        for a, c in zip(points, points[1:]):
            # 경사로 경로에서 층이 바뀌는 구간은 해당 층에만 적용한다.
            if name == "ramp" and floor == 1 and min(a[0], c[0]) > 14:
                continue
            if name == "ramp" and floor == 2 and max(a[0], c[0]) < 7:
                continue
            if segment_distance(x, y, a, c) < radius + 0.75:
                return False
    if any(v[1] == floor and math.hypot(x - v[2], y - v[3]) < radius + 1.1 for v in VICTIMS):
        return False
    boxes = [(6.6, 14.0, 3.6, 6.0), (5.3, 8.4, -5.9, -1.6)] if floor == 1 else [(8.0, 15.5, 3.3, 6.0), (8.0, 21.5, -6.0, -3.0)]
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
        ground = 0 if floor == 1 else F2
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
                    # 2층 바닥이 무너진 자리의 잔해는 1층으로 떨어졌다.
                    in_pit = floor == 2 and PIT_X0 < x < PIT_X1 and PIT_Y0 < y < PIT_Y1
                    lift = max(0.0, 0.5 - near) * biggest * r.uniform(0, 1.2)
                    b.chunk(f"Rubble{floor}", (x, y, (0 if in_pit else ground) + size[2] * 0.35 + lift), size, r.choice(["concrete", "concrete", "slab", "brick"]))
                    break
    # 바닥판 아래 낮은 틈은 잔해로 채운다.
    for i in range(26):
        x, y = r.uniform(9.6, 12.4), r.uniform(-5.6, -3.5)
        room = ramp_height(x) - 0.3
        size = (r.uniform(0.3, 0.7), r.uniform(0.3, 0.7), min(room, r.uniform(0.2, 0.5)))
        b.chunk("Rubble1", (x, y, size[2] * 0.4), size, r.choice(["concrete", "brick"]))

    # 기울어진 판과 쓰러진 보
    b.solid("Rubble1", (19.9, -2.2, 0.75), (1.6, 0.12, 1.7), (32, 0, 0), "slab")
    b.solid("Rubble1", (15.6, 1.15, 0.8), (1.8, 0.1, 1.7), (-20, 0, 0), "plaster")
    b.solid("Rubble2", (10.6, -2.25, F2 + 0.65), (2.4, 0.15, 1.7), (38, 0, 0), "slab")
    b.solid("Rubble2", (18.3, 1.95, F2 + 0.7), (2.0, 0.12, 1.5), (-25, 0, 0), "plaster")
    b.solid("Rubble1", (15.2, 2.6, 0.6), (2.2, 0.22, 0.22), (0, 24, 35), "wood")
    # 부서진 바닥 끝에서 튀어나온 철근
    for i in range(14):
        x = 8.3 + i * 0.27
        b.capsule("Rebar", (x, RAMP_Y1 + 0.2, CEIL + 0.1), (x + r.uniform(-0.1, 0.1), RAMP_Y1 - r.uniform(0.3, 0.7), CEIL - r.uniform(0, 0.3)), 0.012, "steel")


def tilted_column(b, x, y, lean_x, lean_y):
    """바닥의 (x, y)에서 천장까지 기울어진 기둥. lean_x, lean_y는 +x, +y 쪽으로 기운 각도[도]."""
    ax, ay = math.radians(lean_x), math.radians(lean_y)
    # 기둥이 뻗은 방향. 높이가 CEIL이 되도록 길이를 늘린다.
    direction = (math.cos(ay) * math.sin(ax), math.sin(ay), math.cos(ay) * math.cos(ax))
    length = CEIL / direction[2]
    center = (x + direction[0] * length / 2, y + direction[1] * length / 2, CEIL / 2)
    b.solid("Columns", center, (COLUMN, COLUMN, length), (-lean_y, lean_x, 0), "concrete")


def damaged_columns(b):
    """1층 y = -1.5 줄의 기둥. 걷는 길(y = -0.4, y = -2.4)은 비워 둔다."""
    r = b.rng
    tilted_column(b, 10.0, -1.5, -5, 12)
    tilted_column(b, 14.0, -1.5, 16, 4)

    # 부러진 기둥: 밑동만 남고, 윗부분은 밑동에 걸쳐 쓰러졌다.
    x, y, stump = 18.6, -1.5, 0.7
    b.box("Columns", (x - COLUMN / 2, y - COLUMN / 2, 0), (x + COLUMN / 2, y + COLUMN / 2, stump), "concrete")
    b.chunk("Columns", (x, y, stump), (0.36, 0.36, 0.3))
    length, pitch, yaw = 1.9, 20, 14
    p, w = math.radians(pitch), math.radians(yaw)
    along = (math.cos(p) * math.cos(w), math.cos(p) * math.sin(w), -math.sin(p))
    top = (x + 0.2, y + 0.1, stump + 0.2)  # 쓰러진 기둥의 위쪽 끝
    b.solid("Columns", [t + a * length / 2 for t, a in zip(top, along)], (length, COLUMN, COLUMN), (0, pitch, yaw), "concrete")
    # 부러진 자리에서 튀어나온 철근
    for dx in (-0.11, 0.11):
        for dy in (-0.11, 0.11):
            end = (x + dx + r.uniform(-0.12, 0.12), y + dy + r.uniform(-0.12, 0.12), stump + r.uniform(0.3, 0.5))
            b.capsule("Columns", (x + dx, y + dy, stump - 0.1), end, 0.012, "steel")
    # 기둥에서 떨어진 조각
    for cx, cy in [(10.0, -1.5), (14.0, -1.5), (18.9, -1.8)]:
        for _ in range(4):
            size = [r.uniform(0.1, 0.25) for _ in range(3)]
            b.chunk("Columns", (cx + r.uniform(-0.35, 0.35), cy + r.uniform(-0.3, 0.3), size[2] * 0.35), size)


def pit_edge(b):
    """2층 구멍의 들쭉날쭉한 가장자리. 남은 바닥판에서 구멍 쪽으로 조금씩 튀어나온 조각들."""
    r = b.rng
    width = 0.28

    def tooth(x0, x1, y0, y1):
        top = F2 - r.uniform(0, 0.04)
        b.box("PitEdge", (x0, y0, CEIL + r.uniform(0, 0.08)), (x1, y1, top), "slab")

    # 서쪽 가장자리 (복도 쪽)
    for i in range(round((PIT_Y1 - PIT_Y0) / width)):
        y = PIT_Y0 + i * width
        tooth(PIT_X0, PIT_X0 + r.uniform(0.05, 0.5), y, y + width)
    # 남쪽과 북쪽 가장자리
    for i in range(int((PIT_X1 - T_OUT / 2 - PIT_X0) / width)):
        x = PIT_X0 + i * width
        tooth(x, x + width, PIT_Y0, PIT_Y0 + r.uniform(0.03, 0.35))
        tooth(x, x + width, PIT_Y1 - r.uniform(0.03, 0.25), PIT_Y1)


def broken_slab(b, center, length, width, rot):
    """양쪽 끝이 들쭉날쭉하게 부러진 바닥판 조각. 회전하기 전에는 길이가 x, 폭이 y 방향이다."""
    n = max(2, round(width / 0.25))
    points, faces = [], []
    for i in range(n + 1):
        y = width * (i / n - 0.5)
        x0 = -length / 2 + b.rng.uniform(0, 0.25)
        x1 = length / 2 - b.rng.uniform(0, 0.25)
        points += [(x0, y, -SLAB / 2), (x1, y, -SLAB / 2), (x1, y, SLAB / 2), (x0, y, SLAB / 2)]
    for i in range(n):
        p, q = 4 * i, 4 * (i + 1)
        faces += [(p, q, q + 1, p + 1), (p + 3, p + 2, q + 2, q + 3), (p + 1, q + 1, q + 2, p + 2), (p, p + 3, q + 3, q)]
    e = 4 * n
    faces += [(0, 1, 2, 3), (e + 3, e + 2, e + 1, e)]
    b.mesh("FallenSlab", points, faces, "slab", "none", center, rot)


def fallen_slab(b):
    """2층 구멍(PIT)에서 떨어져 1층에 겹쳐 쌓인 바닥판 조각과 철근."""
    r = b.rng

    def hanging(x, z, y, length, width, pitch):
        """위쪽 끝이 (x, y, z)에 걸리고 동쪽으로 pitch도 꺾여 내려간 조각. 아래쪽 끝의 (x, z)를 돌려준다."""
        p = math.radians(pitch)
        dx, dz = length * math.cos(p), -length * math.sin(p)
        broken_slab(b, (x + dx / 2, y, z + dz / 2), length, width, (0, pitch, 0))
        return x + dx, z + dz

    def rebar(start, end):
        """start에서 end까지 가운데가 처진 철근."""
        middle = [(u + v) / 2 + r.uniform(-0.06, 0.06) for u, v in zip(start, end)]
        middle[2] -= r.uniform(0.08, 0.2)
        b.capsule("FallenSlab", start, middle, 0.012, "steel")
        b.capsule("FallenSlab", middle, end, 0.012, "steel")

    # 가장 큰 조각: 2층 가장자리에 걸린 채 1층 잔해 위까지 내려앉았다.
    hanging(19.0, F2 - 0.22, -0.4, 3.2, 1.5, 45)
    # 북쪽 조각은 가운데가 부러져 위쪽은 매달리고 아래쪽은 바닥에 떨어졌다.
    low_x, low_z = hanging(19.1, F2 - 0.2, 0.85, 1.2, 0.85, 68)
    broken_slab(b, (20.5, 0.8, 0.45), 2.0, 0.9, (6, 14, -8))
    # 큰 조각 위에 포개진 조각
    broken_slab(b, (21.0, -0.5, 0.92), 0.9, 0.8, (0, 38, 12))

    # 2층 가장자리와 조각을 아직 잇고 있는 철근
    for y in (-0.95, -0.6, -0.2, 0.15, 0.6, 1.05):
        rebar((PIT_X0 + 0.05, y, CEIL + 0.1), (19.3, y + r.uniform(-0.08, 0.08), CEIL - r.uniform(0.25, 0.4)))
    # 부러진 끝에서 튀어나온 철근
    for y in (0.6, 0.85, 1.1):
        rebar((low_x - 0.08, y, low_z + 0.2), (low_x + r.uniform(0.05, 0.3), y + r.uniform(-0.1, 0.1), low_z - r.uniform(0.15, 0.35)))
    # 남쪽 가장자리에서 늘어진 철근
    for i in range(6):
        x = 19.6 + i * 0.38
        rebar((x, PIT_Y0 - 0.02, CEIL + 0.1), (x + r.uniform(-0.15, 0.15), PIT_Y0 + r.uniform(0.35, 0.5), CEIL - r.uniform(0.1, 0.4)))


def tipped(b, origin, rot, parts):
    """상자 여러 개로 된 가구를 통째로 기울여 놓는다. parts는 (가구 기준 중심, 크기) 목록이다."""
    ax, ay, az = (math.radians(v) for v in rot)
    for (x, y, z), size in parts:
        # 중심을 x, y, z축 순서로 돌린다.
        y, z = y * math.cos(ax) - z * math.sin(ax), y * math.sin(ax) + z * math.cos(ax)
        x, z = x * math.cos(ay) + z * math.sin(ay), -x * math.sin(ay) + z * math.cos(ay)
        x, y = x * math.cos(az) - y * math.sin(az), x * math.sin(az) + y * math.cos(az)
        b.solid("Spilled", (origin[0] + x, origin[1] + y, origin[2] + z), size, rot, "wood")


def spilled(b):
    """2층 구멍(PIT)으로 쏟아진 가구와 잔해. 1층 경로를 막지 않게 모두 구멍 아래에 둔다."""
    r = b.rng
    # 옆으로 넘어진 책상: 상판과 다리 4개
    legs = [((x, y, -0.02), (0.06, 0.06, 0.7)) for x in (-0.5, 0.5) for y in (-0.27, 0.27)]
    tipped(b, (19.55, -0.2, 0.36), (96, 0, -72), [((0, 0, 0.35), (1.15, 0.68, 0.05))] + legs)
    # 바닥 조각을 타고 미끄러진 책장: 뒤판, 옆판 2개, 선반 5개 (길이가 x 방향)
    shelf = [((0, 0, -0.16), (1.9, 0.9, 0.03))]
    shelf += [((0, y, 0), (1.9, 0.04, 0.34)) for y in (-0.43, 0.43)]
    shelf += [((x, 0, 0), (0.04, 0.86, 0.34)) for x in (-0.93, -0.47, 0.0, 0.47, 0.93)]
    tipped(b, (20.04, -0.4, 1.92), (0, 45, 5), shelf)

    # 2층 벽에서 떨어진 큰 조각
    b.solid("Spilled", (21.5, 0.75, 0.6), (0.14, 1.1, 1.15), (0, -18, 8), "brick")
    b.solid("Spilled", (19.5, 0.95, 0.22), (0.9, 0.7, 0.13), (10, 16, 25), "plaster")
    # 콘크리트와 벽돌 덩어리: 구멍 가운데로 갈수록 높이 쌓인다.
    for _ in range(34):
        x, y = r.uniform(19.15, 21.65), r.uniform(-1.1, 1.15)
        size = [r.uniform(0.14, 0.5) for _ in range(3)]
        if x < 20.2 and -1.0 < y < 0.6:  # 책상을 뚫고 나오지 않게 비워 둔다.
            continue
        near = max(0.0, 1 - math.hypot(x - 20.7, y) / 1.3)
        z = size[2] * 0.35 + near * r.uniform(0, 0.35)
        b.chunk("Spilled", (x, y, z), size, r.choice(["concrete", "slab", "brick", "plaster"]))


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
    pit_edge(b)
    broken_walls(b)
    fallen_slab(b)
    spilled(b)
    b.stage.GetRootLayer().Save()

    info = {
        "frame": "world: +x는 건물 안쪽, 단위 m, 1층 바닥 z=0",
        "floor_z": {"1": 0.0, "2": F2},
        "stairs": STAIRS,
        "ramp": {"bottom": [RAMP_X0, -4.5, 0.0], "top": [RAMP_X1, -4.5, F2],
                 "slope_deg": round(math.degrees(math.atan2(F2, RAMP_X1 - RAMP_X0)), 1)},
        "victims": [{"id": n, "floor": f, "position": [x, y, 0.15 if f == 1 else F2 + 0.15], "place": place}
                    for n, f, x, y, _, place in VICTIMS],
        "starts": STARTS,
        "routes": {k: [list(p) for p in v] for k, v in ROUTES.items()},
    }
    (args.out / "collapsed_building.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[rescue_spot] 저장: {usd_path}")


if __name__ == "__main__":
    main()
