#!/usr/bin/env python3
"""The competition's Event 2 arena, from a photo of 2026-12-16 (LAYOUT=photo in sim.mk).

    python3 sim/event2_photo.py OUT_DIR      # writes world.yaml/.pgm and boxes.yaml, prints the start

Measured in the photo: posts on a regular grid of 5 x 4 squares (to ~5 cm), boxes to ~3 cm. Tags 1 and 2 were read
from the photo. 3 and 4 are the numbers on the boxes, and the side their tag is on is a guess: the dead end's open
side (the sides the photo shows are blank). Which way the robot faces at the start is a guess too.
"""
import os
import sys

import numpy as np

from random_maze import MARGIN, RES, _rect, _write_map
from warehouse import POST, SQUARE

# Posts and walls: '+' a post, '--' and '|' a wall. Far side of the photo at the top, 5 x 4 squares.
MAZE = """
+--+--+--+--+--+
|  |     |     |
+  +  +--+--+  +
|           |  |
+--+  +--+  +  +
|  |     |     |
+  +--+  +--+  +
|        |     |
+--+--+--+--+--+
""".strip().splitlines()
# Squares from the top left post to the right and down, direction the tag faces (deg, 0 = right), tag ID
BOXES = [(0.55, 2.12, -90, 1), (0.48, 0.14, -90, 2), (2.89, 0.48, 180, 3), (3.10, 3.46, 0, 4)]
START = (4.56, 0.47, 180)


def main(out):
    os.makedirs(out, exist_ok=True)
    at = lambda c, r: ((c - START[0]) * SQUARE, (START[1] - r) * SQUARE)      # m from the start
    cols, rows = (len(MAZE[0]) - 1) // 3, (len(MAZE) - 1) // 2
    ox, oy = at(0, rows)[0] - MARGIN, at(0, rows)[1] - MARGIN
    occ = np.zeros((int((rows * SQUARE + 2 * MARGIN) / RES), int((cols * SQUARE + 2 * MARGIN) / RES)), bool)
    inside = np.zeros_like(occ)
    _rect(inside, ox, oy, *at(0, rows), *at(cols, 0))

    def wall(a, b, half):
        (x0, y1), (x1, y0) = at(*a), at(*b)
        _rect(occ, ox, oy, x0 - half, y0 - half, x1 + half, y1 + half)
    for j, line in enumerate(MAZE):
        for i, ch in enumerate(line):
            if ch == '+':
                wall((i // 3, j // 2), (i // 3, j // 2), POST / 2)
            elif ch == '-' and i % 3 == 1:
                wall((i // 3, j // 2), (i // 3 + 1, j // 2), 0.75 * RES)
            elif ch == '|':
                wall((i // 3, j // 2), (i // 3, j // 2 + 1), 0.75 * RES)
    _write_map(os.path.join(out, 'world'), occ, inside & ~occ, (ox, oy), 0.196)
    with open(os.path.join(out, 'boxes.yaml'), 'w', encoding='utf-8') as f:
        f.write('boxes:\n')
        for c, r, yaw, tag in BOXES:
            x, y = at(c, r)
            f.write(f'  - {{x: {x:.3f}, y: {y:.3f}, yaw: {yaw}, faces: [{tag}, null, null, null]}}\n')
    print(f'start: x=0.000 y=0.000 theta={np.radians(START[2]):.3f}')


if __name__ == '__main__':
    main(sys.argv[1])
