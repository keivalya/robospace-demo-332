"""Pixel statistics for tools/render/parity.mjs. Prints one JSON object.

    python compare.py <a.png> <b.png>
    python compare.py --period <a.png>

period_px  median length, in pixels, of the light and dark runs along the middle row and
           column, thresholded at the image mean: the size of one checker square as the
           camera sees it

mean_abs   mean |a - b| over every RGB value, of 255
psnr       peak signal-to-noise ratio in dB (inf when identical)
luma8      mean |a - b| of the 8x8 luma grids, of 255: the inference board's own check
           (metaworld_selftest), so a number here reads the same as the board's
identical  every RGB value equal
"""
import json
import sys

import numpy as np
from PIL import Image


def load(p):
    return np.asarray(Image.open(p).convert("RGB"), dtype=np.float64)


def luma8(img):
    h, w, _ = img.shape
    y = img.mean(axis=2)
    return y[: h - h % 8, : w - w % 8].reshape(8, h // 8, 8, w // 8).mean(axis=(1, 3))


def runs(line):
    b = (line > line.mean()).astype(int)
    edges = np.nonzero(np.diff(b))[0]
    return np.diff(edges) if len(edges) > 2 else np.array([])


if sys.argv[1] == "--period":
    y = load(sys.argv[2]).mean(axis=2)
    r = np.concatenate([runs(y[y.shape[0] // 2, :]), runs(y[:, y.shape[1] // 2])])
    print(json.dumps({"period_px": None if r.size == 0 else float(np.median(r))}))
    sys.exit(0)

a, b = load(sys.argv[1]), load(sys.argv[2])
if a.shape != b.shape:
    print(json.dumps({"error": f"shapes differ: {a.shape} vs {b.shape}"}))
    sys.exit(0)
d = np.abs(a - b)
mse = float((d ** 2).mean())
print(json.dumps({
    "mean_abs": round(float(d.mean()), 3),
    "psnr": None if mse == 0 else round(10 * np.log10(255 ** 2 / mse), 2),
    "luma8": round(float(np.abs(luma8(a) - luma8(b)).mean()), 3),
    "identical": bool(mse == 0),
}))
