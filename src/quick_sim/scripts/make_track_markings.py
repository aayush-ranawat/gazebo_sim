#!/usr/bin/env python3
"""Extract the yellow and white tape markings from the rectified track photo and render
them cleanly on a plain floor: the floor texture used by worlds/track.sdf.

    python3 -s make_track_markings.py ~/gazebo_sim/track_topview.png [out.png] [--debug dbg.jpg]

Input : metric top view, 6.74 m (x, left->right) x 7.92 m (y, top->bottom), 400 px/m, door
        side at the top, white-border centre-line on the image edges (from track.jpg + the
        fitted homography in ~/gazebo_sim/track_topview_homography.txt).
Output: (6.74 + 2*MARGIN) x (7.92 + 2*MARGIN) m texture: plain mat colour, the extracted
        markings redrawn along their centre-lines at uniform tape width, and the outer white
        border redrawn from its fitted rounded-rectangle geometry.

Steps: colour/top-hat segmentation -> drop small blobs (tape rolls, paper) and thin tile-seam
highlights -> skeletonise -> prune short spurs -> redraw at TAPE_W.
(`python3 -s` = ignore ~/.local site-packages; the system OpenCV needs the system NumPy.)
"""
import argparse
import os

import cv2
import numpy as np

W, D, P = 6.74, 7.92, 400.0           # track (white-border centre-line) size, px per metre
MARGIN = 0.20                          # floor beyond the border, m (walls stand at the margin edge)
TAPE_W = 0.06                          # tape width, m (measured on the sharp, near part of the photo)
# border centre-line corner radii fitted from the photo (bottom-left is not visible -> = bottom-right)
R_TL, R_TR, R_BR, R_BL = 1.406, 1.138, 1.239, 1.239
CLUTTER_V = 7.50                       # beyond this y the photo shows barrier/boxes/real car only
MIN_EXTENT = 0.6                       # m: components smaller than this are objects, not markings
MIN_WIDTH = 0.03                       # m: thinner bright lines are tile-seam highlights
SPUR = 0.12                            # m: skeleton branches shorter than this are pruned
SMOOTH = 0.015                         # m: outline smoothing scale (Gaussian sigma)

MAT_RGB = (104, 106, 109)              # plain floor colour (median mat colour of the photo)
YELLOW_RGB = (236, 190, 30)
WHITE_RGB = (238, 238, 238)


def px(v):
    return int(round(v * P))


def rounded_rect_mask(h, w, off, thickness_px):
    """Draw the border centre-line (rounded rectangle) into a mask."""
    m = np.zeros((h, w), np.uint8)
    t = max(1, thickness_px)
    x0, y0, x1, y1 = px(off), px(off), px(off + W), px(off + D)
    cv2.line(m, (x0 + px(R_TL), y0), (x1 - px(R_TR), y0), 255, t, cv2.LINE_AA)
    cv2.line(m, (x0 + px(R_BL), y1), (x1 - px(R_BR), y1), 255, t, cv2.LINE_AA)
    cv2.line(m, (x0, y0 + px(R_TL)), (x0, y1 - px(R_BL)), 255, t, cv2.LINE_AA)
    cv2.line(m, (x1, y0 + px(R_TR)), (x1, y1 - px(R_BR)), 255, t, cv2.LINE_AA)
    for (cx, cy, r, a0) in [(x0 + px(R_TL), y0 + px(R_TL), px(R_TL), 180), (x1 - px(R_TR), y0 + px(R_TR), px(R_TR), 270),
                            (x1 - px(R_BR), y1 - px(R_BR), px(R_BR), 0), (x0 + px(R_BL), y1 - px(R_BL), px(R_BL), 90)]:
        cv2.ellipse(m, (cx, cy), (r, r), 0, a0, a0 + 90, 255, t, cv2.LINE_AA)
    return m


def crossing_number(sk):
    """Number of 0->1 transitions around each pixel's 8-neighbourhood (1 = tip, 2 = line, >=3 = junction).
    Unlike a plain neighbour count, it is 2 on diagonal 'staircase' steps of a thin line."""
    p = np.pad(sk.astype(np.int8), 1)
    h, w = sk.shape
    ring = [p[0:h, 1:w + 1], p[0:h, 2:], p[1:h + 1, 2:], p[2:, 2:],          # N NE E SE
            p[2:, 1:w + 1], p[2:, 0:w], p[1:h + 1, 0:w], p[0:h, 0:w]]       # S SW W NW
    return sum(((ring[i] == 0) & (ring[(i + 1) % 8] == 1)).astype(np.int8) for i in range(8))


def prune_spurs(sk, max_len_px):
    """Classic skeleton pruning (erode tips, then regrow).

    1. Remove all tip pixels (crossing number <= 1) max_len_px times: every branch shorter
       than that disappears, real line ends get shorter.
    2. Regrow from the surviving tips along the original skeleton by the same distance,
       restoring real line ends; removed spurs hang off junctions, not tips, so they stay gone.
    Closed loops have no tips and are untouched.
    """
    orig = sk.copy()
    cur = sk.copy()
    for _ in range(max_len_px):
        tips = cur & (crossing_number(cur) <= 1)
        if not tips.any():
            break
        cur &= ~tips
    grown = cur & (crossing_number(cur) <= 1)
    k3 = np.ones((3, 3), np.uint8)
    for _ in range(max_len_px):
        grown = (cv2.dilate(grown.astype(np.uint8), k3) > 0) & orig
    return cur | grown


def fill_small_holes(m, max_area_px):
    """Fill enclosed background regions smaller than max_area_px (blur-induced holes in tape)."""
    inv = (m == 0).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(inv, connectivity=4)
    out = m.copy()
    for i in range(1, n):
        x, y, bw, bh, area = st[i]
        touches_edge = x == 0 or y == 0 or x + bw >= m.shape[1] or y + bh >= m.shape[0]
        if area < max_area_px and not touches_edge:
            out[lab == i] = 255
    return out


def extract(top):
    h, w = top.shape[:2]
    hsv = cv2.cvtColor(top, cv2.COLOR_BGR2HSV)
    g = cv2.cvtColor(top, cv2.COLOR_BGR2GRAY)
    valid = np.ones((h, w), bool)
    valid[px(CLUTTER_V):, :] = False
    valid &= cv2.erode((top.sum(2) > 12).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0   # photo coverage
    valid &= cv2.dilate(rounded_rect_mask(h, w, 0.0, 3), cv2.getStructuringElement(
        cv2.MORPH_ELLIPSE, (2 * px(0.2) + 1, 2 * px(0.2) + 1))) == 0                          # border: redrawn

    yellow = cv2.inRange(hsv, (12, 70, 90), (40, 255, 255)) > 0
    tophat = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (81, 81)))
    white = (tophat > 45) & (hsv[:, :, 1] < 70)

    out = {}
    for name, m in (('yellow', yellow & valid), ('white', white & valid)):
        m = m.astype(np.uint8) * 255
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
        m = fill_small_holes(m, int(0.03 * P * P))          # < 0.03 m^2; smallest real enclosed area ~1.5 m^2
        n, lab, st, _ = cv2.connectedComponentsWithStats(m)
        dt = cv2.distanceTransform(m, cv2.DIST_L2, 5)
        skel = np.zeros((h, w), bool)
        for i in range(1, n):
            x, y, bw, bh, area = st[i]
            if np.hypot(bw, bh) / P < MIN_EXTENT:
                continue
            pad = 4
            ys, xs = slice(max(y - pad, 0), y + bh + pad), slice(max(x - pad, 0), x + bw + pad)
            comp = (lab[ys, xs] == i).astype(np.uint8) * 255
            sk = cv2.ximgproc.thinning(comp) > 0
            width = 2 * np.median(dt[ys, xs][sk]) / P
            if width < MIN_WIDTH:
                continue
            sk = prune_spurs(sk, px(SPUR))
            skel[ys, xs] |= sk
            print(f'  {name:6s} marking: extent {np.hypot(bw, bh) / P:.2f} m, centre-line {sk.sum() / P:.2f} m, '
                  f'measured width {100 * width:.1f} cm')
        out[name] = skel
    return out


def render(skels):
    h, w = px(D + 2 * MARGIN), px(W + 2 * MARGIN)
    img = np.empty((h, w, 3), np.float32); img[:] = MAT_RGB[::-1]
    disk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (px(TAPE_W) | 1, px(TAPE_W) | 1))
    layers = []
    for name, col in (('yellow', YELLOW_RGB), ('white', WHITE_RGB)):
        sk = np.zeros((h, w), np.uint8)
        s = skels[name].astype(np.uint8) * 255
        sk[px(MARGIN):px(MARGIN) + s.shape[0], px(MARGIN):px(MARGIN) + s.shape[1]] = s
        m = cv2.dilate(sk, disk).astype(np.float32)
        # smooth the outline: blur + re-threshold at 50 % removes wiggles / tiny forks smaller
        # than ~SMOOTH while keeping straight edges and the tape width unchanged
        m = (cv2.GaussianBlur(m, (0, 0), px(SMOOTH)) > 127).astype(np.uint8) * 255
        layers.append((m, col))
    layers.append((rounded_rect_mask(h, w, MARGIN, px(TAPE_W)), WHITE_RGB))
    for m, col in layers:
        a = cv2.GaussianBlur(m.astype(np.float32) / 255.0, (0, 0), 1.0)[:, :, None]
        img = img * (1 - a) + np.array(col[::-1], np.float32) * a
    return img.astype(np.uint8)


def main():
    here = os.path.dirname(os.path.realpath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('topview')
    ap.add_argument('out', nargs='?', default=os.path.join(here, '..', 'worlds', 'textures', 'track_markings.png'))
    ap.add_argument('--debug', help='write a side-by-side check image (photo | markings)')
    a = ap.parse_args()
    top = cv2.imread(os.path.expanduser(a.topview))
    assert top is not None and abs(top.shape[1] - W * P) < 3 and abs(top.shape[0] - D * P) < 3, 'bad top view'
    skels = extract(top)
    img = render(skels)
    cv2.imwrite(a.out, img)
    print(f'wrote {a.out}: {img.shape[1]}x{img.shape[0]} px = {W + 2 * MARGIN:.2f} x {D + 2 * MARGIN:.2f} m')
    if a.debug:
        pad = cv2.copyMakeBorder(top, px(MARGIN), px(MARGIN), px(MARGIN), px(MARGIN), cv2.BORDER_CONSTANT)
        ov = cv2.addWeighted(pad, 0.5, img, 0.5, 0)
        cv2.imwrite(a.debug, cv2.resize(np.hstack([pad, img, ov]), None, fx=1 / 4, fy=1 / 4))


if __name__ == '__main__':
    main()
