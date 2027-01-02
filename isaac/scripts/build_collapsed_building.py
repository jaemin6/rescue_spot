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

# 동쪽 붕괴: 2층 바닥이 x = CRACK_X부터 부서져 내려앉았다. 기둥이 부러진 가운데가 가장 깊다.
CRACK_X = 14.4

# 계단 (16단, 한 단 0.175m)
STAIR_X0, STAIR_X1, STAIR_Y0, STAIR_Y1, RISERS = 9.0, 13.5, 4.1, 5.9, 16

STARTS = {"entrance": [0.0, 0.0, 0.8], "floor2": [11.0, -0.3, F2 + 0.8]}
ROUTES = {
    # 동쪽은 무너져 지나갈 수 없으므로 x = 16에서 돌아온다.
    "floor1": [(5.5, 0), (6.7, 0.3), (6.7, 2.9), (11.5, 2.8), (6.7, 2.9), (6.7, -0.3), (13, -0.4), (16, -0.4),
               (16, -2.4), (7.0, -2.4), (6.1, -1.5), (5.5, 0), (0.5, 0)],
    "floor2": [(13.2, -0.4), (13.2, 2.7), (13.2, -0.4), (6.3, 0), (6.2, 2.6), (6.3, 0), (13.2, -0.6), (13.2, -4.0)],
    # 입구에서 계단을 올라 2층까지. 다 오르면 난간(x < 13.5)과 바닥이 끊긴 곳(x > 14.4) 사이에서 오른쪽으로 꺾는다.
    "upstairs": [(5.5, 0), (6.7, 0.3), (6.7, 2.9), (7.4, 5.0), (8.3, 5.0), (13.9, 5.0), (13.9, 3.2), (13.2, 2.4),
                 (13.2, -0.4)],
    # 2층에서 계단을 내려와 입구까지. 계단을 오르는 길을 거꾸로 걷는다. 계단 위에서는 더 들어가서(y = 5.2) 꺾는다.
    # 일찍 꺾으면 뒷발이 바닥이 끊긴 곳(x > 14.4, y < 4.3)에 빠진다.
    "downstairs": [(13.2, -0.4), (13.2, 2.4), (13.9, 3.2), (13.9, 5.2), (8.3, 5.0), (7.4, 5.0), (6.7, 2.9), (6.7, 0.3), (5.5, 0),
                   (0.5, 0)],
    # 요구조자 더미 넷을 모두 볼 수 있는 길. 1층에서 V2 옆을 돌고(동쪽 끝에서 V1이 보인다) 계단을 올라, 2층 서쪽 방의 V4까지 간다.
    "victims": [(5.5, 0), (6.7, -0.3), (13, -0.4), (16, -0.4), (16, -2.4), (7.0, -2.4), (6.1, -1.5), (6.0, 0), (6.7, 0.8),
                (6.7, 2.9), (7.4, 5.0), (8.3, 5.0), (13.9, 5.0), (13.9, 3.2), (13.2, 2.4), (13.2, -0.4), (6.3, 0), (6.2, 2.6)],
}
STAIRS = {"bottom": [8.3, 5.0, 0.0], "top": [13.9, 5.0, F2]}
# 이름, 층, x, y, 누운 방향[도]. V1과 V3은 평면 좌표가 같고 층만 다르다.
VICTIMS = [
    ("V1", 1, 19.8, 4.4, 80, "1층 북동쪽 방"),
    ("V2", 1, 14.6, -4.6, 15, "1층, 기울어진 2층 바닥이 시작되는 곳 아래"),
    ("V3", 2, 19.8, 4.4, 80, "무너져 내려앉은 2층 바닥 위 (V1 바로 위)"),
    ("V4", 2, 5.6, 4.2, -60, "2층 서쪽 방"),
]
COLORS = {
    "concrete": (0.48, 0.47, 0.45), "slab": (0.40, 0.40, 0.39), "plaster": (0.66, 0.63, 0.57),
    "brick": (0.42, 0.21, 0.15), "ground": (0.27, 0.26, 0.23), "wood": (0.36, 0.23, 0.12),
    "steel": (0.25, 0.12, 0.07), "shirt": (0.95, 0.32, 0.03), "pants": (0.06, 0.12, 0.35),
    "skin": (0.72, 0.47, 0.35), "char": (0.025, 0.023, 0.022), "ash": (0.13, 0.125, 0.12),
}
# 무늬를 입히는 재질: (무늬 이름, 색조, 무늬 하나의 크기[m]). 무늬는 make_textures.py로 만든다.
TEXTURES = {
    "concrete": ("concrete", (1.0, 1.0, 1.0), 2.5), "slab": ("concrete", (0.86, 0.87, 0.88), 3.2),
    "plaster": ("plaster", (1.0, 1.0, 1.0), 2.8), "brick": ("brick", (1.0, 1.0, 1.0), 1.0),
    "ground": ("ground", (1.0, 1.0, 1.0), 4.0), "wood": ("wood", (1.0, 1.0, 1.0), 1.0),
}
# 불이 난 곳. rescue_hazard/config/hazards.yaml의 fire.position과 같다.
FIRE = (20.4, -4.4, 0.3)
# 불에서 이 거리[m]보다 가까운 조각은 이만큼 어둡다 (밝기 배율).
BURNT = [(2.4, 0.13), (3.6, 0.27), (5.0, 0.48), (6.6, 0.74)]


class Builder:
    def __init__(self, path, seed):
        self.rng = random.Random(seed)
        self.stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.stage.SetDefaultPrim(UsdGeom.Xform.Define(self.stage, ROOT).GetPrim())
        self.count = {}
        self.slabs = []  # 무너진 2층 바닥에서 남은 조각: (꼭짓점, 중심, 기울기)
        self.profiles = []  # 벽 조각의 윗선: (축, 고정 좌표, 두께, 아래 높이, [(위치, 윗높이), ...])
        self.loose = []  # 무너진 2층에 놓은 잔해: (물체, x, y, 크기)
        self.materials = {name: self.make_material(name, color) for name, color in COLORS.items()}
        for name, (texture, tint, size) in TEXTURES.items():
            for level, (_, dark) in enumerate(BURNT):
                burnt = UsdShade.Material.Define(self.stage, f"{ROOT}/Looks/{name}_burnt{level}")
                self.materials[f"{name}_burnt{level}"] = self.textured(burnt, texture, [v * dark for v in tint], size)
        self.soot = self.make_soot()
        friction = UsdShade.Material.Define(self.stage, f"{ROOT}/Looks/friction")
        api = UsdPhysics.MaterialAPI.Apply(friction.GetPrim())
        api.CreateStaticFrictionAttr(1.0)
        api.CreateDynamicFrictionAttr(0.8)
        api.CreateRestitutionAttr(0.0)
        UsdShade.MaterialBindingAPI.Apply(self.stage.GetPrimAtPath(ROOT)).Bind(
            friction, UsdShade.Tokens.weakerThanDescendants, "physics")

    def make_material(self, name, color):
        material = UsdShade.Material.Define(self.stage, f"{ROOT}/Looks/{name}")
        if name in TEXTURES:
            return self.textured(material, *TEXTURES[name])
        shader = UsdShade.Shader.Define(self.stage, f"{ROOT}/Looks/{name}/shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.9)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return material

    def textured(self, material, texture, tint, size):
        """무늬를 입힌 재질. 물체마다 펼친 그림(UV)이 없어도 되도록 맵 좌표에서 세 방향으로 비춘다."""
        shader = UsdShade.Shader.Define(self.stage, material.GetPath().AppendChild("shader"))
        shader.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
        shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
        types = Sdf.ValueTypeNames
        for key, kind, value in [
            ("diffuse_texture", types.Asset, Sdf.AssetPath(f"./textures/{texture}.jpg")),
            ("diffuse_tint", types.Color3f, Gf.Vec3f(*tint)),
            ("reflection_roughness_constant", types.Float, 0.95),
            ("project_uvw", types.Bool, True), ("world_or_object", types.Bool, True),
            ("texture_scale", types.Float2, Gf.Vec2f(1 / size, 1 / size)),
        ]:
            shader.CreateInput(key, kind).Set(value)
        for output in (material.CreateSurfaceOutput("mdl"), material.CreateVolumeOutput("mdl"), material.CreateDisplacementOutput("mdl")):
            output.ConnectToSource(shader.ConnectableAPI(), "out")
        return material

    def make_soot(self):
        """그을음 스티커의 재질. 그림의 투명한 곳은 보이지 않는다."""
        base = f"{ROOT}/Looks/soot"
        material = UsdShade.Material.Define(self.stage, base)
        uv = UsdShade.Shader.Define(self.stage, f"{base}/uv")
        uv.CreateIdAttr("UsdPrimvarReader_float2")
        uv.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        image = UsdShade.Shader.Define(self.stage, f"{base}/image")
        image.CreateIdAttr("UsdUVTexture")
        image.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./textures/soot.png"))
        for wrap in ("wrapS", "wrapT"):
            image.CreateInput(wrap, Sdf.ValueTypeNames.Token).Set("clamp")
        image.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), "result")
        shader = UsdShade.Shader.Define(self.stage, f"{base}/shader")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.012, 0.011, 0.01))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(image.ConnectableAPI(), "a")
        shader.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.5)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return material

    def burnt(self, material, pos, scale):
        """불에서 가까운 조각일수록 어두운 재질을 고른다. 큰 물체는 한 색으로 칠하지 않고 그을음 스티커를 붙인다."""
        if material not in TEXTURES or pos is None or (scale is not None and max(scale) > 4):
            return material
        distance = math.dist(pos, FIRE) * (1 + 0.18 * rough(pos[0] * 1.3, 61) + 0.18 * rough(pos[1] * 1.3, 62))
        for level, (limit, _) in enumerate(BURNT):
            if distance < limit:
                return f"{material}_burnt{level}"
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
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.materials[self.burnt(material, pos, scale)])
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
        """approximation이 None이면 충돌이 없는 장식이다."""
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
        prim = self.finish(mesh, material, pos, rot, collide=approximation is not None)
        if approximation is not None:
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approximation)
        return prim

    def chunk(self, group, center, size, material="concrete"):
        """모서리가 불규칙한 콘크리트 조각."""
        r = self.rng
        points = [[(i - 0.5) * size[0], (j - 0.5) * size[1], (k - 0.5) * size[2]]
                  for i in (0, 1) for j in (0, 1) for k in (0, 1)]
        points = [[v * r.uniform(0.6, 1.0) for v in p] for p in points]
        quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        faces = [f for a, b, c, d in quads for f in ((a, b, c), (a, c, d))]
        rot = (r.uniform(-20, 20), r.uniform(-20, 20), r.uniform(0, 360))
        return self.mesh(group, points, faces, material, "convexHull", center, rot)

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
            self.profiles.append((axis, fixed, thick, z0, [(a + (b - a) * i / n, top) for i, top in enumerate(tops)]))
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


def rough(t, seed):
    """불규칙하지만 이어지는 값 (-1~1). 같은 seed면 항상 같은 모양이다."""
    i = math.floor(t)
    a, c = (random.Random(seed * 1009 + k).uniform(-1, 1) for k in (i, i + 1))
    f = t - i
    return a + (c - a) * f * f * (3 - 2 * f)


def floor2_height(x, y):
    """2층 바닥 윗면의 높이. 동쪽은 가운데가 깊게, 남쪽과 북쪽 벽 쪽은 덜 꺼졌다."""
    depth = 2.2 - 0.7 * (abs(y) / 5.9) ** 1.5 - 0.05 * max(0.0, y) + 0.18 * rough(y / 1.7, 3)
    s = max(0.0, min(1.0, (x - CRACK_X) / (4.8 + 0.9 * rough(y / 2.1, 5))))
    return F2 - depth * s * s * (3 - 2 * s)


def floor2_top(b, x, y, reach=0.0):
    """(x, y)를 실제로 받치는 2층 바닥 윗면의 높이. 조각이 빠진 구멍이면 None.

    reach는 물체의 반경[m]. 중심이 구멍 위라도 가장자리가 걸치면 받쳐진 것으로 본다.
    """
    best = None
    for dx, dy in [(0, 0), (reach, 0), (-reach, 0), (0, reach), (0, -reach)][:5 if reach else 1]:
        px, py = x + dx, y + dy
        if px <= CRACK_X:
            tops = [] if STAIR_X0 < px < STAIR_X1 and STAIR_Y0 < py < STAIR_Y1 else [F2]
        else:
            tops = [cz + gx * (px - cx) + gy * (py - cy) for ring, (cx, cy, cz), (gx, gy) in b.slabs if inside(px, py, ring)]
        best = max(tops + ([] if best is None else [best]), default=None)
    return best


def inside(x, y, ring):
    """점이 다각형 안에 있는지 (가로선이 변을 홀수 번 지나면 안쪽)."""
    crossed = False
    for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            crossed = not crossed
    return crossed


def crushed(y):
    """y에 있는 1층 내벽이 남을 수 있는 높이: 꺼진 2층 바닥의 바로 아래."""
    return lambda x: min(CEIL, floor2_height(x, y) - SLAB - 0.12)


def torn(seed):
    """1층 남쪽, 북쪽 외벽이 남은 높이. 동쪽으로 갈수록 들쭉날쭉하게 낮아진다."""
    return lambda x: CEIL if x <= CRACK_X else min(
        CEIL, max(0.25, CEIL - 0.24 * (x - CRACK_X) + 0.55 * rough(x / 1.3, seed) + 0.2 * rough(x / 0.4, seed + 1)))


def structure(b):
    b.box("Ground", (-10, -16, -0.3), (34, 16, 0), "ground")

    # 1층 외벽: 입구와 창문
    win = lambda *xs: [(x, x + 1.3, 0.9, 2.0) for x in xs]
    b.wall("Floor1", (X0, Y0), (X0, Y1), 0, CEIL, T_OUT, "brick", [(-1.1, 1.1, 0, 2.3)] + win(-4.6, 3.0))
    b.wall("Floor1", (X1, Y0), (X1, Y1), 0, CEIL, T_OUT, "brick", broken=(0.2, 0.8))  # 동쪽 벽은 밑동만 남았다.
    b.wall("Floor1", (X0, Y0), (X1, Y0), 0, CEIL, T_OUT, "brick", win(5.2, 10.5, 19.5), limit=torn(11))
    b.wall("Floor1", (X0, Y1), (X1, Y1), 0, CEIL, T_OUT, "brick", win(5.6, 15.4, 19.0), limit=torn(21))
    # 1층 내벽
    b.wall("Floor1", (X0, 1.5), (X1, 1.5), 0, CEIL, T_IN, "plaster",
           [(5.9, 7.5, 0, 2.2), (16.9, 18.5, 0, 2.2)] + HOLE_Y, limit=crushed(1.5))
    b.wall("Floor1", (14.0, 1.5), (14.0, Y1), 0, CEIL, T_IN, "plaster", HOLE_X)
    b.wall("Floor1", (X0, -1.5), (X1, -1.5), 0, CEIL, T_IN, "plaster",
           [(X0 + 0.3, 7.6, 0, CEIL), (14.8, 17.2, 0, CEIL)], broken=(0.7, 2.4), limit=crushed(-1.5))
    # 멀쩡한 기둥은 하나뿐이다. 나머지는 damaged_columns()에서 만든다.
    b.box("Floor1", (10.0 - COLUMN / 2, 1.5 - COLUMN / 2, 0), (10.0 + COLUMN / 2, 1.5 + COLUMN / 2, CEIL), "concrete")

    # 2층 바닥판: 서쪽만 제자리에 남았고 계단 자리가 뚫려 있다. 동쪽은 collapsed_floor()에서 만든다.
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
    # 동쪽 방의 벽은 모두 쓰러졌다 (fallen_room()). limit로 아무것도 남기지 않되, 난수 순서를 지켜 붕괴 모양을 유지한다.
    gone = lambda _: 0.0
    b.wall("Floor2", (15.5, 1.5), (15.5, Y1), F2, 2.6, T_IN, "plaster", [(3.95, 5.45, 0, 2.6)], broken=(1.4, 2.5), limit=gone)
    b.wall("Floor2", (15.5, 1.5), (X1, 1.5), F2, 2.6, T_IN, "plaster", broken=(1.0, 2.4), limit=gone)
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
                    ground = 0 if floor == 1 else floor2_height(x, y)
                    lift = max(0.0, 0.5 - near) * biggest * r.uniform(0, 1.2)
                    prim = b.chunk(f"Rubble{floor}", (x, y, ground + size[2] * 0.35 + lift), size, r.choice(["concrete", "concrete", "slab", "brick"]))
                    if floor == 2 and x > CRACK_X:
                        b.loose.append((prim, x, y, size))
                    break
    # 기울어진 판과 쓰러진 보
    b.solid("Rubble1", (15.6, 1.15, 0.8), (1.8, 0.1, 1.7), (-20, 0, 0), "plaster")
    b.solid("Rubble2", (10.6, -2.25, F2 + 0.65), (2.4, 0.15, 1.7), (38, 0, 0), "slab")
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
    """부러진 기둥: 밑동만 남고, 윗부분은 yaw[도] 방향으로 쓰러져 무너진 바닥에 깔렸다."""
    r = b.rng
    b.box("Columns", (x - COLUMN / 2, y - COLUMN / 2, 0), (x + COLUMN / 2, y + COLUMN / 2, stump), "concrete")
    b.chunk("Columns", (x, y, stump), (0.36, 0.36, 0.3))
    length, pitch = 1.7, 3
    p, w = math.radians(pitch), math.radians(yaw)
    along = (math.cos(p) * math.cos(w), math.cos(p) * math.sin(w), -math.sin(p))
    top = (x + 0.35 * math.cos(w), y + 0.35 * math.sin(w), 0.24)  # 쓰러진 기둥의 위쪽 끝
    b.solid("Columns", [t + a * length / 2 for t, a in zip(top, along)], (length, COLUMN, COLUMN), (0, pitch, yaw), "concrete")
    # 부러진 자리에서 튀어나온 철근
    for dx in (-0.11, 0.11):
        for dy in (-0.11, 0.11):
            end = (x + dx + r.uniform(-0.12, 0.12), y + dy + r.uniform(-0.12, 0.12), stump + r.uniform(0.15, 0.35))
            b.capsule("Columns", (x + dx, y + dy, stump - 0.1), end, 0.012, "steel")


def damaged_columns(b):
    """1층 기둥. 동쪽(x = 18.6) 기둥이 부러지면서 2층을 받치지 못해 동쪽이 무너졌다."""
    r = b.rng
    # 부러진 자리(CRACK_X) 옆의 기둥은 동쪽으로 끌려 기울어진 채 버틴다.
    tilted_column(b, 10.0, -1.5, -5, 12)
    tilted_column(b, 14.0, -1.5, 16, 4)
    tilted_column(b, 14.0, 1.5, 13, -3)
    broken_column(b, 18.6, -1.5, 0.35, 24)
    broken_column(b, 18.6, 1.5, 0.45, 67)
    # 기둥에서 떨어진 조각
    for cx, cy in [(10.0, -1.5), (14.0, -1.5), (18.9, -1.8), (14.2, 1.3), (18.9, 1.9)]:
        for _ in range(4):
            size = [r.uniform(0.1, 0.25) for _ in range(3)]
            b.chunk("Columns", (cx + r.uniform(-0.35, 0.35), cy + r.uniform(-0.3, 0.3), size[2] * 0.35), size)


def fallen_walls(b):
    """건물 밖으로 쏟아진 외벽. 큰 판은 제각각 깨지고, 벽에서 멀수록 조각이 드물다."""
    r = b.rng
    # 바깥으로 넘어지며 깨진 동쪽 벽
    lean = lambda x, y: 0.42 - 0.13 * (x - X1) + 0.16 * rough(y / 1.1, 31) + 0.1 * rough(x / 0.7, 32)
    shatter(b, "FallenWalls", (X1 + 0.25, 25.2), (-6.3, 6.4), 4, 11, lean, T_OUT, "brick",
            keep=lambda x, y: r.random() < 0.85 - 0.22 * (x - X1), tilt=0.22)
    # 무너진 벽을 따라 쌓인 덩어리: 시작점, 끝점, 바깥 방향, 개수
    for a, c, out, n in [((22.2, -6), (22.2, 6), (1, 0), 85), ((16.0, -6.2), (22, -6.2), (0, -1), 48), ((16.5, 6.2), (22, 6.2), (0, 1), 40)]:
        for _ in range(n):
            t, away = r.random(), min(3.5, r.expovariate(1.1))
            size = 0.1 + 0.55 * r.random() ** 3  # 작은 조각이 많고 큰 조각은 드물다.
            x, y = (p + (q - p) * t + o * away for p, q, o in zip(a, c, out))
            pile = max(0.0, 0.45 - 0.3 * away) * r.random()
            b.chunk("FallenWalls", (x, y, size * 0.2 + pile), (size, size * r.uniform(0.5, 1), size * r.uniform(0.35, 0.8)),
                    r.choice(["brick", "brick", "brick", "concrete", "plaster"]))


def shatter(b, group, xs, ys, nx, ny, height, thick, material, keep, tilt, calm=(), fits=None):
    """xs × ys 넓이의 판을 불규칙한 조각으로 깨서 height(x, y) 높이에 내려놓는다.

    keep(x, y)가 False인 조각은 떨어져 나간다. calm에 있는 점을 덮는 조각은 흔들지 않는다.
    fits(x, y)가 False인 조각은 받칠 것이 없어 만들지 않는다. 놓은 조각의 (꼭짓점, 중심, 기울기)를 돌려준다.
    """
    r = b.rng
    dx, dy = (xs[1] - xs[0]) / nx, (ys[1] - ys[0]) / ny
    # 꼭짓점을 흔든 격자. 바깥 둘레는 제자리에 둔다.
    grid = [[(xs[0] + dx * (i + (r.uniform(-0.38, 0.38) if 0 < i < nx else 0)),
              ys[0] + dy * (j + (r.uniform(-0.38, 0.38) if 0 < j < ny else 0))) for j in range(ny + 1)] for i in range(nx + 1)]
    pieces, placed = [], []
    for i in range(nx):
        for j in range(ny):
            quad = [grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]]
            if r.random() < 0.4:  # 일부는 대각선으로 한 번 더 갈라진다.
                k = r.randrange(2)
                pieces += [[quad[k], quad[k + 1], quad[k + 2]], [quad[k + 2], quad[(k + 3) % 4], quad[k]]]
            else:
                pieces.append(quad)
    for corners in pieces:
        cx, cy = (sum(p[k] for p in corners) / len(corners) for k in (0, 1))
        still = any(math.hypot(cx - x, cy - y) < 1.3 for x, y in calm)
        if not still and not keep(cx, cy):
            continue
        # 조각이 놓이는 평면: 주변 높이를 따라가되 조금씩 어긋난다.
        loose = 0.0 if still else min(1.0, abs(height(cx, cy) - height(xs[0], cy)) + 0.15)
        z = height(cx, cy) + r.uniform(-0.12, 0.07) * loose
        gx = (height(cx + 0.4, cy) - height(cx - 0.4, cy)) / 0.8 + r.uniform(-tilt, tilt) * loose
        gy = (height(cx, cy + 0.4) - height(cx, cy - 0.4)) / 0.8 + r.uniform(-tilt, tilt) * loose
        # 부러진 가장자리는 곧지 않다.
        shrink = r.uniform(0.95, 0.995)
        ring = []
        for (x0, y0), (x1, y1) in zip(corners, corners[1:] + corners[:1]):
            n = max(1, round(math.hypot(x1 - x0, y1 - y0) / 0.3))
            for k in range(n):
                wobble = 0.0 if k == 0 else r.uniform(-0.05, 0.05)
                x, y = x0 + (x1 - x0) * k / n - cx, y0 + (y1 - y0) * k / n - cy
                size = shrink + wobble / max(0.3, math.hypot(x, y))
                ring.append((x * size, y * size))
        m = len(ring)
        points = [(0, 0, 0), (0, 0, -thick)]
        for x, y in ring:
            e = r.uniform(-0.03, 0.03)
            points += [(x, y, gx * x + gy * y), (x * (1 + e), y * (1 + e), gx * x + gy * y - thick)]
        faces = []
        for k in range(m):
            p, q = 2 + 2 * k, 2 + 2 * ((k + 1) % m)
            faces += [(0, p, q), (1, q + 1, p + 1), (p, p + 1, q + 1), (p, q + 1, q)]
        if fits and not fits(cx, cy):
            continue
        b.mesh(group, points, faces, material, "none", (cx, cy, z))
        placed.append(([(cx + x, cy + y) for x, y in ring], (cx, cy, z), (gx, gy)))
    return placed


def collapsed_floor(b):
    """무너진 동쪽 2층 바닥과, 부러진 자리에 엉킨 철근."""
    r = b.rng
    # 동쪽 끝과 가운데에서 몇 조각은 떨어져 나갔다. 요구조자가 있는 곳은 남긴다.
    keep = lambda x, y: r.random() < (0.93 if x < 19.5 else 0.72)
    spots = [(v[2], v[3]) for v in VICTIMS if v[1] == 2 and v[2] > CRACK_X]
    b.slabs = shatter(b, "CollapsedFloor", (CRACK_X, X1 - T_OUT / 2), (-5.88, 5.88), 5, 7, floor2_height, SLAB, "slab", keep, 0.13, spots)
    # 철근은 드문드문 뭉쳐서 나오고 휘어진 정도도 다르다.
    for _ in range(14):
        x0, y0 = r.uniform(CRACK_X, 21), r.uniform(-5.6, 5.6)
        for _ in range(r.randint(1, 5)):
            x, y = x0 + r.uniform(-0.3, 0.3), y0 + r.uniform(-0.4, 0.4)
            top = floor2_top(b, x, y)
            held = top is not None  # 콘크리트 안에서 시작하지 않는 철근은 만들지 않는다.
            z = (top if held else F2) - SLAB / 2
            point = (x, y, z)
            side, rise = r.uniform(0, 2 * math.pi), r.uniform(-0.25, 0.3)
            for _ in range(3):
                step = r.uniform(0.12, 0.3)
                side += r.uniform(-0.7, 0.7)
                after = (point[0] + step * math.cos(side), point[1] + step * math.sin(side), max(0.05, point[2] + rise))
                if held:
                    b.capsule("Rebar", point, after, 0.009, "steel")
                point, rise = after, rise * r.uniform(0.2, 0.9) - 0.05


def settle(b):
    """무너진 2층의 잔해를 실제 바닥 조각에 맞춘다. 구멍 위의 잔해는 1층으로 떨어뜨린다."""
    for prim, x, y, size in b.loose:
        move = prim.GetAttribute("xformOp:translate")
        z, top = move.Get()[2], floor2_top(b, x, y, 0.3 * min(size[:2]))
        if top is not None:
            move.Set(Gf.Vec3d(x, y, z + top - floor2_height(x, y)))
        elif is_clear(x, y, math.hypot(size[0], size[1]) / 2, 1):
            move.Set(Gf.Vec3d(x, y, size[2] * 0.35))
        else:  # 1층 통로나 요구조자 위로 떨어질 잔해는 없앤다.
            b.stage.RemovePrim(prim.GetPath())


def tipped(b, group, origin, rot, parts):
    """상자 여러 개로 된 가구를 통째로 기울여 놓는다. parts는 (가구 기준 중심, 크기) 목록이다."""
    ax, ay, az = (math.radians(v) for v in rot)
    for (x, y, z), size in parts:
        # 중심을 x, y, z축 순서로 돌린다.
        y, z = y * math.cos(ax) - z * math.sin(ax), y * math.sin(ax) + z * math.cos(ax)
        x, z = x * math.cos(ay) + z * math.sin(ay), -x * math.sin(ay) + z * math.cos(ay)
        x, y = x * math.cos(az) - y * math.sin(az), x * math.sin(az) + y * math.cos(az)
        b.solid(group, (origin[0] + x, origin[1] + y, origin[2] + z), size, rot, "wood")


def fallen_room(b):
    """무너진 바닥 위로 쏟아진 2층 동쪽 방: 쓰러진 벽, 남은 밑동, 가구."""
    r = b.rng
    # 쓰러지며 깨진 벽. 바닥 조각 위에 얹힌다.
    fits = lambda x, y: floor2_top(b, x, y, 0.3) is not None
    on_floor = lambda x, y: floor2_height(x, y) + 0.17 + 0.07 * rough(x / 0.8, 41) + 0.07 * rough(y / 0.8, 42)
    shatter(b, "FallenRoom", (15.8, 21.6), (-0.2, 1.4), 7, 2, on_floor, T_IN, "plaster", keep=lambda x, y: r.random() < 0.6, tilt=0.2, fits=fits)
    shatter(b, "FallenRoom", (15.7, 17.3), (2.0, 5.7), 2, 5, on_floor, T_IN, "plaster", keep=lambda x, y: r.random() < 0.55, tilt=0.2, fits=fits)
    # 벽이 서 있던 줄에 군데군데 남은 밑동
    for a, c in [((15.5, 1.7), (15.5, 5.8)), ((15.7, 1.5), (21.6, 1.5))]:
        length, t = math.dist(a, c), 0.0
        while t < length:
            width, tall = r.uniform(0.3, 0.9), 0.2 + 0.8 * r.random() ** 2
            if r.random() < 0.55:
                x, y = (p + (q - p) * min(1.0, (t + width / 2) / length) for p, q in zip(a, c))
                size = (T_IN, width, tall) if a[0] == c[0] else (width, T_IN, tall)
                rot = (r.uniform(-14, 14), r.uniform(-14, 14), r.uniform(-6, 6))
                top = floor2_top(b, x, y, 0.1)
                if top is not None:
                    b.solid("FallenRoom", (x, y, top + tall / 2 - 0.08), size, rot, "plaster")
            t += width + r.uniform(0.0, 0.5)
    # 엎어진 책장: 뒤판, 옆판 2개, 선반 5개 (길이가 x 방향)
    shelf = [((0, 0, -0.16), (1.8, 0.9, 0.03))]
    shelf += [((0, y, 0), (1.8, 0.04, 0.34)) for y in (-0.43, 0.43)]
    shelf += [((x, 0, 0), (0.04, 0.86, 0.34)) for x in (-0.88, -0.44, 0.0, 0.44, 0.88)]
    tipped(b, "FallenRoom", (20.6, 2.5, floor2_height(20.6, 2.5) + 0.33), (18, 9, 38), shelf)
    # 뒤집힌 책상: 상판과 다리 (하나는 부러져 떨어졌다)
    legs = [((x, y, -0.33), (0.06, 0.06, 0.62)) for x, y in [(-0.5, -0.27), (-0.5, 0.27), (0.5, 0.27)]]
    tipped(b, "FallenRoom", (18.1, 3.3, floor2_height(18.1, 3.3) + 0.2), (166, -9, 27), [((0, 0, 0), (1.15, 0.68, 0.05))] + legs)
    b.solid("FallenRoom", (18.7, 2.6, floor2_height(18.7, 2.6) + 0.12), (0.62, 0.06, 0.06), (0, 12, 70), "wood")


def gravel(b):
    """바닥에 깔린 잔 부스러기. 밟히지 않는 장식이라 충돌은 없고, 재질마다 메시 하나로 묶는다."""
    r = b.rng
    parts = {name: ([], []) for name in ("concrete", "brick", "plaster")}
    # 시작점, 퍼진 정도, 개수, 높이 함수
    ground, upper = (lambda x, y: 0.0), floor2_height
    heaps = [((r.uniform(15, 21.5), r.uniform(-5.5, 5.5)), r.uniform(0.4, 1.3), 45, ground) for _ in range(14)]
    heaps += [((r.uniform(14.2, 21.5), r.uniform(-5.5, 5.5)), r.uniform(0.3, 1.0), 40, upper) for _ in range(14)]
    heaps += [((r.uniform(22.3, 24.5), r.uniform(-6.5, 6.5)), r.uniform(0.5, 1.4), 50, ground) for _ in range(12)]
    heaps += [((r.uniform(5, 14), r.choice([-1.2, 1.2])), r.uniform(0.3, 0.8), 30, ground) for _ in range(8)]
    for (cx, cy), spread, n, height in heaps:
        for _ in range(n):
            x, y, size = r.gauss(cx, spread), r.gauss(cy, spread), 0.015 + 0.06 * r.random() ** 2
            if height is upper and not (CRACK_X - 2 < x < X1 - 0.3 and abs(y) < 5.7):
                continue
            points, faces = parts[r.choice(["concrete", "concrete", "brick", "plaster"])]
            k, turn = len(points), r.uniform(0, 6.28)
            z = height(x, y)
            if height is upper:
                z = floor2_top(b, x, y) or 0.0  # 구멍 위라면 1층 바닥으로 떨어진다.
            for i in range(3):
                points.append((x + size * math.cos(turn + 2.1 * i), y + size * math.sin(turn + 2.1 * i), z - 0.005))
            points.append((x, y, z + size * r.uniform(0.6, 1.3)))
            faces += [(k, k + 1, k + 3), (k + 1, k + 2, k + 3), (k + 2, k, k + 3)]
    for name, (points, faces) in parts.items():
        b.mesh("Gravel", points, faces, name, None)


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


def soot_patch(b, place, us, bottom, top, center, radius):
    """벽이나 바닥에 붙이는 그을음 스티커. place(u, v)는 면 위의 좌표를 맵 좌표로 바꾼다.

    us는 (시작, 끝) 또는 나눌 위치의 목록이다. v는 bottom부터 top(u)까지 덮고, center에서 radius[m]까지 옅어진다. 충돌은 없다.
    """
    if len(us) == 2:
        n = max(1, round((us[1] - us[0]) / 0.15))
        us = [us[0] + (us[1] - us[0]) * i / n for i in range(n + 1)]
    n = len(us) - 1
    points, uvs = [], []
    for u in us:
        for v in (bottom, max(bottom, top(u))):
            points.append(Gf.Vec3f(*place(u, v)))
            uvs.append(Gf.Vec2f((u - center[0]) / (2 * radius) + 0.5, (v - center[1]) / (2 * radius) + 0.5))
    mesh = UsdGeom.Mesh.Define(b.stage, b.path("Soot"))
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr([4] * n)
    mesh.CreateFaceVertexIndicesAttr([k for i in range(n) for k in (2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1)])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(uvs)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(b.soot)


def soot_wall(b, axis, fixed, center, radius):
    """부서진 벽의 양쪽 면과 윗면에 그을음을 붙인다. 벽의 실제 윗선을 그대로 따라간다."""
    gap = 0.006
    for a, f, thick, low, line in b.profiles:
        if (a, f) != (axis, fixed) or line[-1][0] < center[0] - radius or line[0][0] > center[0] + radius:
            continue
        us, tops = [u for u, _ in line], dict(line)
        at = (lambda u, w, z: (u, w, z)) if axis == 0 else (lambda u, w, z: (w, u, z))
        for w in (fixed - thick / 2 - gap, fixed + thick / 2 + gap):
            soot_patch(b, lambda u, v: at(u, w, v), us, low, tops.get, center, radius)
        soot_patch(b, lambda u, v: at(u, v, tops[u] + gap), us, fixed - thick / 2, lambda u: fixed + thick / 2, (center[0], fixed), radius)


def fire_marks(b):
    """불이 난 남동쪽의 그을음, 탄 나무, 재. 가까운 조각의 색은 Builder.burnt()가 정한다."""
    r = b.rng
    gap = 0.006  # 면과 겹쳐 깜빡이지 않게 띄우는 거리
    corridor = lambda x: min(crushed(1.5)(x + d) for d in (-0.35, 0, 0.35)) - 0.03
    # 1층 바닥과 천장, 2층 바닥
    soot_patch(b, lambda u, v: (u, v, gap), (15.5, 21.85), -5.85, lambda u: 0.2, FIRE[:2], 4.8)
    soot_patch(b, lambda u, v: (u, v, CEIL - gap), (8.5, CRACK_X), -5.85, lambda u: 1.4, (16.0, -3.2), 7.0)
    soot_patch(b, lambda u, v: (u, v, F2 + gap), (10.5, CRACK_X), -5.85, lambda u: 2.0, (15.8, -3.6), 5.0)
    # 남쪽 외벽과, 밑동만 남은 동쪽 외벽
    soot_wall(b, 0, Y0, (20.2, 0.9), 4.6)
    soot_wall(b, 1, X1, (FIRE[1], 0.3), 3.4)
    # 복도 북쪽 벽
    soot_patch(b, lambda u, v: (u, 1.5 - T_IN / 2 - gap, v), (13.05, 16.85), 0.0, corridor, (18.0, 1.8), 4.8)

    # 타다 남은 각목
    for _ in range(16):
        x, y = min(21.6, r.gauss(FIRE[0], 1.0)), max(-5.6, r.gauss(FIRE[1], 0.8))
        z = (floor2_top(b, x, y, 0.3) or 0.02) + 0.1 if r.random() < 0.6 else 0.12
        size = (r.uniform(0.5, 1.9), r.uniform(0.05, 0.12), r.uniform(0.05, 0.12))
        b.solid("Burnt", (x, y, z), size, (r.uniform(-20, 20), r.uniform(-16, 16), r.uniform(0, 180)), "wood")
    # 재와 숯 부스러기
    for name in ("char", "ash"):
        points, faces = [], []
        for i in range(1100):
            x, y = r.gauss(FIRE[0], 1.5), r.gauss(FIRE[1], 1.2)
            if not (15 < x < 21.8 and -5.85 < y < 2):
                continue
            z = (floor2_top(b, x, y) or 0.0) if i % 2 else 0.0
            size, turn, k = 0.01 + 0.05 * r.random() ** 2, r.uniform(0, 6.28), len(points)
            points += [(x + size * math.cos(turn + 2.1 * j), y + size * math.sin(turn + 2.1 * j), z) for j in range(3)]
            points.append((x, y, z + size * r.uniform(0.3, 0.8)))
            faces += [(k, k + 1, k + 3), (k + 1, k + 2, k + 3), (k + 2, k, k + 3)]
        b.mesh("Burnt", points, faces, name, None)


def furniture(b):
    def table(x, y, z):
        b.box("Furniture", (x - 0.6, y - 0.35, z + 0.7), (x + 0.6, y + 0.35, z + 0.75), "wood")
        for sx in (-0.55, 0.55):
            for sy in (-0.3, 0.3):
                b.box("Furniture", (x + sx - 0.03, y + sy - 0.03, z), (x + sx + 0.03, y + sy + 0.03, z + 0.7), "wood")

    table(9.3, 1.98, F2)
    table(21.2, 5.2, 0)
    table(4.9, 1.0, F2)
    b.solid("Furniture", (16.6, 5.6, 0.85), (1.2, 0.4, 1.7), (0, 0, 0), "wood")


def victim(b, name, floor, x, y, yaw):
    ground = (lambda px, py: 0.0) if floor == 1 else floor2_height
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))

    def at(u, v, h):
        """몸 기준 위치를 맵 좌표로. 기울어진 바닥에서는 몸도 바닥을 따라 눕는다."""
        px, py = x + c * u - s * v, y + s * u + c * v
        return (px, py, ground(px, py) + h)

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
    collapsed_floor(b)
    settle(b)
    fallen_walls(b)
    gravel(b)
    fallen_room(b)
    fire_marks(b)
    b.stage.GetRootLayer().Save()

    info = {
        "frame": "world: +x는 건물 안쪽, 단위 m, 1층 바닥 z=0",
        "floor_z": {"1": 0.0, "2": F2},
        "stairs": STAIRS,
        "east_floor2": {"crack_x": CRACK_X},
        "victims": [{"id": n, "floor": f, "position": [x, y, 0.15 if f == 1 else round(floor2_height(x, y) + 0.15, 2)], "place": place}
                    for n, f, x, y, _, place in VICTIMS],
        "starts": STARTS,
        "routes": {k: [list(p) for p in v] for k, v in ROUTES.items()},
    }
    (args.out / "collapsed_building.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[rescue_spot] 저장: {usd_path}")


if __name__ == "__main__":
    main()
