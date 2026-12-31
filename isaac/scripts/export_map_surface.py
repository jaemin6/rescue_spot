"""맵에 있는 물체의 겉면을 점으로 뽑아 저장한다. SLAM 지도를 채점할 때 쓰는 정답이다.

출력: data/truth/collapsed_building.npy  (N x 3, 맵 좌표, m)
      data/truth/victims.npz  (요구조자 더미 V1~V4의 겉면만 이름별로)
사용법: ~/isaac-sim/python.sh export_map_surface.py   (맵을 바꾸면 다시 실행한다)
"""

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": True})

from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

ROOT = Path(__file__).resolve().parent.parent.parent
MAP = ROOT / "isaac/worlds/collapsed_building.usda"
OUT = ROOT / "data/truth/collapsed_building.npy"
VICTIMS = ROOT / "data/truth/victims.npz"
DENSITY = 2000                           # 1제곱미터에 찍는 점 개수 (약 2 cm 간격)
LOW, HIGH = (-6, -12), (28, 12)          # 이 범위의 점만 남긴다 (x, y)
SKIP = ("Soot", "Lights", "Looks")       # 그을음은 벽에 붙인 그림이라 뺀다

CUBE = np.array([(x, y, z) for x in (-0.5, 0.5) for y in (-0.5, 0.5) for z in (-0.5, 0.5)])
CUBE_FACES = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]


def capsule_points(prim, rng):
    """캡슐(요구조자, 철근)의 겉면에 점을 찍는다. 긴 축은 z다."""
    capsule = UsdGeom.Capsule(prim)
    radius, height = capsule.GetRadiusAttr().Get(), capsule.GetHeightAttr().Get()
    count = max(8, int(2 * np.pi * radius * (height + 2 * radius) * DENSITY))
    z = rng.uniform(-height / 2 - radius, height / 2 + radius, count)
    beyond = np.clip(np.abs(z) - height / 2, 0, radius)   # 둥근 끝부분
    r, turn = np.sqrt(radius ** 2 - beyond ** 2), rng.uniform(0, 2 * np.pi, count)
    return np.c_[r * np.cos(turn), r * np.sin(turn), z]


def triangles(prim):
    """메시나 상자를 삼각형으로 나눈다. (꼭짓점, 삼각형 번호)"""
    if prim.IsA(UsdGeom.Cube):
        points, faces = CUBE * UsdGeom.Cube(prim).GetSizeAttr().Get(), CUBE_FACES
    else:
        mesh = UsdGeom.Mesh(prim)
        points = np.array(mesh.GetPointsAttr().Get(), float)
        index, faces, start = list(mesh.GetFaceVertexIndicesAttr().Get()), [], 0
        for count in mesh.GetFaceVertexCountsAttr().Get():
            faces.append(index[start:start + count])
            start += count
    return points, np.array([(f[0], f[k], f[k + 1]) for f in faces for k in range(1, len(f) - 1)])


def main():
    rng = np.random.default_rng(0)
    stage, cache, parts = Usd.Stage.Open(str(MAP)), UsdGeom.XformCache(), []
    victims = {}
    for prim in stage.Traverse():
        if any(f"/{name}" in str(prim.GetPath()) for name in SKIP):
            continue
        matrix = np.array(cache.GetLocalToWorldTransform(prim))
        to_world = lambda p: (np.c_[p, np.ones(len(p))] @ matrix)[:, :3]
        if prim.IsA(UsdGeom.Capsule):
            parts.append(to_world(capsule_points(prim, rng)))
            if "/Victims/" in str(prim.GetPath()):
                name = str(prim.GetPath()).split("/Victims/")[1].split("/")[0]
                victims.setdefault(name, []).append(parts[-1])
        elif prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube):
            points, index = triangles(prim)
            a, b, c = (to_world(points)[index[:, k]] for k in range(3))
            area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
            # 넓이에 비례해서 점을 나누어 찍는다
            pick = np.repeat(np.arange(len(a)), rng.poisson(area * DENSITY))
            u = rng.random((len(pick), 2))
            u[u.sum(axis=1) > 1] = 1 - u[u.sum(axis=1) > 1]
            parts.append(a[pick] + u[:, :1] * (b - a)[pick] + u[:, 1:] * (c - a)[pick])
    points = np.concatenate(parts)
    points = points[((points[:, :2] > LOW) & (points[:, :2] < HIGH)).all(axis=1) & (points[:, 2] > -0.05)]
    OUT.parent.mkdir(parents=True, exist_ok=True)
    np.save(OUT, points.astype(np.float32))
    np.savez(VICTIMS, **{name: np.concatenate(p).astype(np.float32) for name, p in victims.items()})
    print(f"[rescue_spot] 저장: {VICTIMS} ({', '.join(sorted(victims))})", flush=True)
    print(f"[rescue_spot] 저장: {OUT} (점 {len(points)}개)", flush=True)


main()
simulation_app.close()
