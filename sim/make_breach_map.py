#!/usr/bin/env python3
"""Write a test world with a wall gap the lidar sees through but the robot can't fit through.

    python3 sim/make_breach_map.py [slit_width_m]     # default 0.12

Writes mbot_nav/maps/breach_test.{pgm,yaml}. Run it with:

    make sim-explore SIM_MAP=breach_test

Layout (robot starts at 0,0 facing +x):

    +-----------+---------------------+
    |           |                     |
    |   room    |  open area (free)   |
    |  2 x 2 m  =  slit                |
    |           |                     |
    +-----------+---------------------+

Everything outside the outer border is unknown, which fake_mbot treats as wall.
A correct explorer maps the room, ignores the free cells it sees through the
slit, and returns home. A naive one keeps choosing the frontier beyond the slit.
"""
import os
import sys

import numpy as np

RES = 0.01
ORIGIN = (-1.2, -1.2)          # world coordinates of the bottom-left pixel
W_M, H_M = 4.6, 2.4            # map size, m
WALL = 0.03                    # wall thickness, m

FREE, WALL_PX, UNKNOWN = 254, 0, 205


def main():
    slit = float(sys.argv[1]) if len(sys.argv) > 1 else 0.12
    w, h = round(W_M / RES), round(H_M / RES)
    img = np.full((h, w), FREE, dtype=np.uint8)   # row 0 = bottom, flipped on write

    def cell(x, y):
        return round((x - ORIGIN[0]) / RES), round((y - ORIGIN[1]) / RES)

    def box(x0, y0, x1, y1, val):
        (c0, r0), (c1, r1) = cell(x0, y0), cell(x1, y1)
        img[max(r0, 0):r1, max(c0, 0):c1] = val

    # Outer border (encloses the room and the open area).
    box(-1.1, -1.1, 3.3, -1.1 + WALL, WALL_PX)
    box(-1.1, 1.1 - WALL, 3.3, 1.1, WALL_PX)
    box(-1.1, -1.1, -1.1 + WALL, 1.1, WALL_PX)
    box(3.3 - WALL, -1.1, 3.3, 1.1, WALL_PX)
    # Wall between the room and the open area, with a slit centred on y = 0.
    box(0.9, -1.1, 0.9 + WALL, -slit / 2, WALL_PX)
    box(0.9, slit / 2, 0.9 + WALL, 1.1, WALL_PX)
    # Unknown outside the border.
    (c0, r0), (c1, r1) = cell(-1.1, -1.1), cell(3.3, 1.1)
    img[:r0, :] = UNKNOWN
    img[r1:, :] = UNKNOWN
    img[:, :c0] = UNKNOWN
    img[:, c1:] = UNKNOWN

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'mbot_nav', 'maps')
    with open(os.path.join(out, 'breach_test.pgm'), 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(np.flipud(img).tobytes())
    with open(os.path.join(out, 'breach_test.yaml'), 'w') as f:
        f.write('image: breach_test.pgm\nmode: trinary\n'
                f'resolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    print(f'wrote breach_test.pgm/.yaml in {os.path.normpath(out)} (slit {slit * 100:.0f} cm)')


if __name__ == '__main__':
    main()
