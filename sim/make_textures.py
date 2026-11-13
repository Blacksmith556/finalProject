#!/usr/bin/env python3
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "textures")
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(7)


def noise_base(w, h, c0, c1, scale=8):
    small = rng.random((h // scale + 1, w // scale + 1))
    img = Image.fromarray((small * 255).astype(np.uint8)).resize((w, h), Image.BICUBIC)
    a = np.asarray(img, float)[..., None] / 255.0
    rgb = (1 - a) * np.array(c0) + a * np.array(c1)
    return Image.fromarray(rgb.astype(np.uint8))


def scatter_shapes(img, n, size_range, palette):
    d = ImageDraw.Draw(img)
    w, h = img.size
    for _ in range(n):
        x, y = rng.integers(0, w), rng.integers(0, h)
        s = int(rng.integers(*size_range))
        col = tuple(int(v) for v in palette[rng.integers(len(palette))])
        kind = rng.integers(4)
        if kind == 0:
            d.rectangle([x, y, x + s, y + int(s * rng.uniform(0.3, 1.5))], fill=col)
        elif kind == 1:
            d.ellipse([x, y, x + s, y + s], outline=col, width=max(2, s // 8))
        elif kind == 2:
            d.line([x, y, x + int(rng.integers(-s, s)), y + int(rng.integers(-s, s))], fill=col, width=max(2, s // 10))
        else:
            pts = [(x + int(rng.integers(-s, s)), y + int(rng.integers(-s, s))) for _ in range(3)]
            d.polygon(pts, fill=col)
    return img


def table():
    img = noise_base(2048, 2048, (150, 110, 70), (190, 150, 105), scale=16)
    d = ImageDraw.Draw(img)
    for _ in range(140):
        y = int(rng.integers(0, 2048))
        d.line([(0, y), (2048, y + int(rng.integers(-40, 40)))], fill=(120, 85, 55), width=int(rng.integers(1, 4)))
    pal = np.array([[30, 30, 30], [230, 230, 220], [200, 60, 50], [40, 90, 170], [240, 200, 60], [60, 140, 80]])
    scatter_shapes(img, 900, (10, 60), pal)
    img.filter(ImageFilter.SMOOTH).save(os.path.join(OUT, "table.png"))


def backdrop():
    img = noise_base(2048, 1024, (200, 200, 195), (235, 235, 230), scale=32)
    pal = np.array([[20, 20, 20], [180, 40, 40], [30, 70, 150], [220, 170, 30], [50, 120, 70], [120, 60, 140]])
    scatter_shapes(img, 700, (20, 120), pal)
    img.save(os.path.join(OUT, "backdrop.png"))


def cup(name, c0, c1):
    img = noise_base(512, 256, c0, c1, scale=8)
    pal = np.array([[255, 255, 255], [15, 15, 15], [250, 220, 40]])
    scatter_shapes(img, 90, (8, 40), pal)
    img.save(os.path.join(OUT, f"cup_{name}.png"))


if __name__ == "__main__":
    table()
    backdrop()
    cup("red", (190, 40, 35), (230, 80, 60))
    cup("green", (40, 140, 60), (80, 180, 90))
    cup("blue", (35, 70, 170), (70, 110, 210))
    print("textures written to", OUT)
