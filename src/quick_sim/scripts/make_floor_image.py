#!/usr/bin/env python3
"""Generate the default 5 m x 5 m arena floor image (grid + oval lane track).

    python3 make_floor_image.py [out.png]

Image convention used by the arena: image TOP = +Y (north wall),
image RIGHT = +X (east wall), image centre = world origin.
"""
import math
import os
import sys

from PIL import Image, ImageDraw, ImageFont

SIZE_M = 5.0
PX = 2048
S = PX / SIZE_M  # px per metre


def P(x, y):
    """world (m) -> pixel."""
    return ((x + SIZE_M / 2) * S, (SIZE_M / 2 - y) * S)


def stadium(r, half_straight, n=200):
    """Closed polyline of a stadium (two straights along x joined by semicircles)."""
    pts = []
    for i in range(n + 1):  # right semicircle, -90 -> +90 deg
        a = -math.pi / 2 + math.pi * i / n
        pts.append((half_straight + r * math.cos(a), r * math.sin(a)))
    for i in range(n + 1):  # left semicircle, +90 -> 270 deg
        a = math.pi / 2 + math.pi * i / n
        pts.append((-half_straight + r * math.cos(a), r * math.sin(a)))
    pts.append(pts[0])
    return pts


def resample(pts, step):
    """Evenly spaced points along a polyline (so dashes are uniform)."""
    out = [pts[0]]
    carry = 0.0
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        t = step - carry
        while t <= seg:
            out.append((x0 + (x1 - x0) * t / seg, y0 + (y1 - y0) * t / seg))
            t += step
        carry = seg - (t - step)
    return out


def main(out):
    img = Image.new('RGB', (PX, PX), (95, 95, 98))
    d = ImageDraw.Draw(img)

    # 0.5 m grid, heavier lines every 1 m
    for i in range(11):
        v = -2.5 + 0.5 * i
        w, c = (3, (135, 135, 140)) if i % 2 == 0 else (1, (115, 115, 120))
        d.line([P(v, -2.5), P(v, 2.5)], fill=c, width=w)
        d.line([P(-2.5, v), P(2.5, v)], fill=c, width=w)

    # oval lane: centre-line radius 1.1 m, straights +/-0.9 m, lane width 0.5 m
    r, hs, lane = 1.1, 0.9, 0.5
    for rr in (r - lane / 2, r + lane / 2):
        d.line([P(*p) for p in stadium(rr, hs)], fill=(245, 245, 245), width=int(0.04 * S), joint='curve')
    centre = [P(*p) for p in resample(stadium(r, hs), 0.01)]  # 1 cm spacing
    for i in range(0, len(centre) - 1, 20):  # dashed yellow centre line: 12 cm dash, 8 cm gap
        d.line(centre[i:i + 13], fill=(240, 200, 40), width=int(0.02 * S))

    # origin marker + axis labels (asymmetric, so orientation is obvious)
    d.line([P(0, 0), P(0.4, 0)], fill=(220, 50, 50), width=8)
    d.line([P(0, 0), P(0, 0.4)], fill=(50, 200, 70), width=8)
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 110)
    except OSError:
        font = ImageFont.load_default()
    d.text(P(2.05, 0.2), '+X', fill=(220, 50, 50), font=font)
    d.text(P(-0.25, 2.4), '+Y', fill=(50, 200, 70), font=font)

    img.save(out)
    print('wrote', out)


if __name__ == '__main__':
    here = os.path.dirname(os.path.realpath(__file__))
    main(sys.argv[1] if len(sys.argv) > 1 else
         os.path.join(here, '..', 'worlds', 'textures', 'arena_floor.png'))
