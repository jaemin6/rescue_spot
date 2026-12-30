"""맵에 입힐 무늬(콘크리트, 벽돌, 회벽, 나무, 흙, 그을음)를 만든다. 사진을 쓰지 않고 난수로 그린다.

출력: isaac/worlds/textures/*.jpg  (이어 붙여도 경계가 보이지 않는 무늬), soot.png (가운데가 짙은 그을음)
사용법: python3 make_textures.py
"""

from pathlib import Path

import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parent.parent / "worlds" / "textures"
N = 1024
rng = np.random.default_rng(7)


def noise(power, stretch=(1, 1)):
    """이어지는 잡음 (평균 0, 표준편차 1). power가 클수록 얼룩이 크다."""
    fy, fx = np.meshgrid(np.fft.fftfreq(N) * N * stretch[0], np.fft.fftfreq(N) * N * stretch[1], indexing="ij")
    f = np.hypot(fx, fy)
    f[0, 0] = 1
    spectrum = np.fft.fft2(rng.normal(size=(N, N))) / f ** power
    spectrum[0, 0] = 0
    value = np.fft.ifft2(spectrum).real
    return value / value.std()


def cracks(width):
    """가는 금. 잡음이 0을 지나는 선을 따라간다."""
    line = np.exp(-(noise(1.9) / width) ** 2)
    return line * (noise(2.0) > 0.4)


def save(name, color, shade):
    """color(평균 색)에 shade(1이 기준인 밝기)를 곱해 저장한다."""
    image = np.asarray(color)[..., :] * shade[..., None]
    Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).save(OUT / f"{name}.jpg", quality=88)


def main():
    OUT.mkdir(parents=True, exist_ok=True)

    # 콘크리트: 큰 얼룩, 거친 표면, 기포 구멍, 금
    pits = np.clip(noise(0.7) - 2.1, 0, 1)
    shade = 1 + 0.13 * noise(1.7) + 0.06 * noise(0.6) - 0.5 * pits - 0.45 * cracks(0.012)
    save("concrete", (0.43, 0.42, 0.40), shade)

    # 회벽: 물 자국과, 떨어져 나가 속이 드러난 자리
    shade = 1 + 0.10 * noise(1.8, (0.35, 1)) + 0.03 * noise(0.5) - 0.4 * cracks(0.015)
    bare = np.clip((noise(1.8) - 1.25) * 6, 0, 1)[..., None]
    wall = np.array([0.58, 0.55, 0.49]) * (1 - bare) + np.array([0.36, 0.33, 0.30]) * bare
    save("plaster", wall, shade)

    # 벽돌: 한 줄씩 반 칸 어긋난 벽돌과 줄눈. 무늬 하나가 가로 4장, 세로 12줄이다.
    y, x = np.mgrid[0:N, 0:N] / N
    wobble = 0.004 * noise(1.5)
    row = np.floor(y * 12).astype(int)
    u, v = (x + wobble) * 4 + 0.5 * (row % 2), (y + wobble) * 12
    column = np.floor(u).astype(int) % 4
    edge = np.minimum(np.minimum(u % 1, 1 - u % 1) * 3, np.minimum(v % 1, 1 - v % 1))
    mortar = np.clip((0.09 + 0.02 * noise(1.0) - edge) * 25, 0, 1)[..., None]
    tone = rng.uniform(0.7, 1.2, (12, 4))[np.clip(np.floor(v).astype(int), 0, 11), column][..., None]
    brick = np.array([0.36, 0.17, 0.12]) * tone * (1 - mortar) + np.array([0.40, 0.38, 0.35]) * mortar
    save("brick", brick, 1 + 0.10 * noise(1.5) + 0.07 * noise(0.6))

    # 나무: 길게 늘어난 결
    shade = 1 + 0.16 * noise(1.3, (0.06, 1)) + 0.05 * noise(0.6, (0.1, 1))
    save("wood", (0.34, 0.22, 0.12), shade)

    # 흙바닥
    shade = 1 + 0.16 * noise(1.5) + 0.12 * noise(0.5)
    save("ground", (0.25, 0.23, 0.20), shade)

    # 그을음: 가운데가 짙고 바깥은 투명하다. 반투명 대신 고운 점을 뿌려, 렌더러 설정과 상관없이 옅어 보이게 한다.
    # 가장 짙은 곳도 72%만 덮어 밑의 벽돌 무늬가 비친다.
    radius = np.hypot(x - 0.5, y - 0.5) * 2
    cover = np.exp(-2.4 * (radius * (1 + 0.16 * noise(1.8))) ** 2) * np.clip((1 - radius) * 4, 0, 1)
    cover = np.clip(cover * (0.85 + 0.22 * noise(1.5)), 0, 0.72).repeat(2, 0).repeat(2, 1)  # 점은 두 배 곱게
    dots = rng.random(cover.shape) < cover
    soot = np.zeros((*cover.shape, 4), np.uint8)
    soot[..., :3] = 7
    soot[..., 3] = dots * 255
    Image.fromarray(soot).save(OUT / "soot.png", optimize=True)
    print(f"[rescue_spot] 저장: {OUT}")


if __name__ == "__main__":
    main()
