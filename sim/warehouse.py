"""The Event 3 arena from the competition page's picture: python3 sim/warehouse.py <folder>
writes world.yaml/.pgm (walls) and boxes.yaml (crates 0-3 green, 4-7 red), in m from START.
Read off the picture, 2 ft a square: the real layout may differ, and the picture doesn't say
which ID pair is where. Prints each green crate's `start` pose in front of its odd side.

Crate 1 stands right in front of crate 0: it has to go first."""
import math
import os
import sys

import numpy as np

SQUARE, PX = 0.6096, 205.0                 # m, picture pixels a square
START_PX = (175, 768)
WALLS = [((49, 45), (869, 45)), ((869, 45), (869, 865)), ((869, 865), (49, 865)), ((49, 865), (49, 45)),
         ((49, 250), (254, 250)), ((49, 455), (254, 455)), ((49, 660), (254, 660)), ((459, 45), (459, 660))]
# centre (pixels), direction the crate's front odd side faces (deg, anticlockwise from the picture's right), odd ID
GREEN = [((115, 112), -50, 1), ((165, 182), 35, 3), ((132, 354), 0, 5), ((117, 515), -50, 7)]
RED = [((541, 127), -90, 5), ((786, 127), -90, 7), ((499, 351), 0, 1), ((828, 351), 180, 3)]
ROOM = [0.30, 0.36, 0.40, 0.30]             # m in front of each green crate's odd side before a wall is too close
RES = 0.02


def m(p):
    return (p[0] - START_PX[0]) * SQUARE / PX, (START_PX[1] - p[1]) * SQUARE / PX


def write(folder, without=()):
    """without: crates to leave out, e.g. [1] as if it had been moved already."""
    os.makedirs(folder, exist_ok=True)
    x0, y0 = m((20, 895))
    x1, y1 = m((900, 15))
    w, h = int((x1 - x0) / RES), int((y1 - y0) / RES)
    img = np.full((h, w), 254, np.uint8)
    for a, b in WALLS:
        (ax, ay), (bx, by) = m(a), m(b)
        for t in np.linspace(0, 1, 400):
            cx, cy = int((ax + t * (bx - ax) - x0) / RES), int((ay + t * (by - ay) - y0) / RES)
            img[h - 1 - cy - 0:h - cy + 1, cx:cx + 2] = 0        # 4 cm thick
    with open(f'{folder}/world.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (w, h) + img.tobytes())
    with open(f'{folder}/world.yaml', 'w') as f:
        f.write(f'image: world.pgm\nresolution: {RES}\norigin: [{x0:.4f}, {y0:.4f}, 0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    with open(f'{folder}/boxes.yaml', 'w') as f:
        f.write('boxes:\n')
        for k, (c, yaw, i) in enumerate(GREEN + RED):
            if k in without:
                continue
            x, y = m(c)
            f.write(f'  - {{x: {x:.4f}, y: {y:.4f}, yaw: {yaw}, faces: [{i}, {i + 1}, {i}, {i + 1}], movable: {str(k < 4).lower()}}}\n')


def survey(folder, seed=0, xy=0.015, deg=3.0):
    """tags.yaml as the mapping run's tag_mapper would leave it, with its error (m, degrees)."""
    rng = np.random.default_rng(seed)
    with open(f'{folder}/tags.yaml', 'w') as f:
        f.write('tags:\n')
        for c, yaw, i in GREEN + RED:
            (x, y), a = m(c) + rng.normal(0, xy, 2), math.radians(yaw + rng.normal(0, deg))
            for tag, out in ((i, a), (i + 1, a + math.pi / 2)):
                f.write(f'- {{id: {tag}, x: {x:.3f}, y: {y:.3f}, yaw: {math.remainder(out + math.pi, 2 * math.pi):.3f}, '
                        f'observations: 20}}\n')


def in_front(crate, closer=0.0):
    """Start pose as far in front of a green crate's odd side as there's room, facing it."""
    c, yaw, i = GREEN[crate]
    dist = 0.05 + ROOM[crate] - closer
    (x, y), a = m(c), math.radians(yaw)
    return x + dist * math.cos(a), y + dist * math.sin(a), math.remainder(a + math.pi, 2 * math.pi), i


if __name__ == '__main__':
    write(sys.argv[1])
    for k in range(len(GREEN)):
        print('crate %d: start %.3f %.3f %.3f tag %d' % ((k,) + in_front(k)))
