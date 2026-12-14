#!/usr/bin/env python3
"""Event 2 tags other than the practice boxes, for fake_mbot's tags_yaml (printed to stdout).

    python3 sim/wall_papers.py WORLD.yaml BOXES.yaml walls|sides START_X START_Y SEED

walls: four papers flat on walls, two of them back to back on one wall if there is room.
sides: the boxes of BOXES.yaml, each with a tag only on the side with the most room.
IDs are random; two of them follow each other (like 46, 47), which used to mean one box.
Every tag can be read from a spot the robot can reach from the start.
"""
import math
import sys
from collections import deque

import numpy as np

from fake_camera import SolidBoxes, load_boxes
from fake_mbot_core import World

ROOM = 0.15      # m: free around the robot where it stops (mission_runner._room_at)
STAND = 0.30     # m: robot to tag


def main():
    world_yaml, boxes_yaml, kind, x0, y0, seed = sys.argv[1], sys.argv[2], sys.argv[3], *map(float, sys.argv[4:7])
    rng = np.random.default_rng(int(seed))
    w = World(world_yaml)
    boxes = load_boxes(boxes_yaml) if kind == 'sides' else []
    solid = SolidBoxes(w, boxes)

    # Where the robot's centre fits and can get to
    xs, ys = w.ox + (np.arange(w.w) + 0.5) * w.res, w.oy + (np.arange(w.h) + 0.5) * w.res
    gx, gy = np.meshgrid(xs, ys)
    bad = solid.is_blocked(gx, gy)
    k = int(math.ceil(0.13 / w.res))
    fits = ~bad
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            if dx * dx + dy * dy <= k * k:
                fits &= ~np.roll(np.roll(bad, dy, 0), dx, 1)
    c, r = (int(v) for v in w.to_cell(x0, y0))
    reach = np.zeros_like(fits)
    reach[r, c] = True
    todo = deque([(r, c)])
    while todo:
        r, c = todo.popleft()
        for a, b in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if fits[a, b] and not reach[a, b]:
                reach[a, b] = True
                todo.append((a, b))

    def readable(x, y, yaw):
        """The robot can stand in front of a tag at (x, y) facing yaw, with nothing in between."""
        t = np.linspace(0.02, STAND, 20)
        for off in np.radians((0, 15, -15, 30, -30, 45, -45) if kind == 'sides' else (0,)):   # as mission_runner
            n = np.array([math.cos(yaw + off), math.sin(yaw + off)])
            sx, sy = x + STAND * n[0], y + STAND * n[1]
            cx, cy = w.to_cell(sx, sy)
            if reach[cy, cx] and not solid.collides(sx, sy, ROOM) and \
                    not solid.is_blocked(x + t * n[0], y + t * n[1]).any():
                return True
        return False

    ids = [int(i) for i in rng.choice(np.arange(100, 500), 4, replace=False)]
    ids[1] = ids[0] + (1 if ids[0] % 2 else -1)
    out = []
    if kind == 'sides':
        for b, i in zip(boxes, ids):
            faces = [None] * 4
            # the side with the most room first: the others are covered or against walls
            room = [float(w.cast(b.x, b.y, [b.yaw + side * math.pi / 2], 0.0, 5.0)[0]) for side in range(4)]
            for side in np.argsort([-r for r in room]):
                a = b.yaw + side * math.pi / 2
                if readable(b.x + 0.051 * math.cos(a), b.y + 0.051 * math.sin(a), a):
                    faces[side] = i
                    break
            else:
                sys.exit(f'no side of the box at ({b.x}, {b.y}) can be read')
            out.append(f'  - {{x: {b.x}, y: {b.y}, yaw: {math.degrees(b.yaw):.1f}, '
                       f'faces: [{", ".join("null" if f is None else str(f) for f in faces)}]}}')
    else:
        flat = []    # (x, y, yaw) 5 mm in front of a wall that is flat across the paper
        for yaw in (0, math.pi / 2, math.pi, -math.pi / 2):
            n, s = (round(math.cos(yaw)), round(math.sin(yaw))), (round(-math.sin(yaw)), round(math.cos(yaw)))
            rows, cols = np.nonzero(w.occupied & ~np.roll(np.roll(w.occupied, -n[1], 0), -n[0], 1))
            for r, c in zip(rows, cols):
                x, y = xs[c] + (w.res / 2 + 0.005) * n[0], ys[r] + (w.res / 2 + 0.005) * n[1]
                side = np.linspace(-0.05, 0.05, 11)
                behind = w.is_blocked(x + side * s[0] - 0.01 * n[0], y + side * s[1] - 0.01 * n[1])
                front = w.is_blocked(x + side * s[0] + 0.02 * n[0], y + side * s[1] + 0.02 * n[1])
                if behind.all() and not front.any() and readable(x, y, yaw):
                    flat.append((x, y, yaw))
        flat = [flat[i] for i in rng.permutation(len(flat))]
        back = [(a, b) for a in flat for b in flat[:400]
                if math.hypot(a[0] - b[0], a[1] - b[1]) < 0.08 and abs(math.cos(a[2] - b[2]) + 1) < 0.01][:1]
        spots = list(back[0]) if back else []
        for f in flat:
            if len(spots) == 4:
                break
            if all(math.hypot(f[0] - s[0], f[1] - s[1]) > 0.2 for s in spots) and math.hypot(f[0] - x0, f[1] - y0) > 0.3:
                spots.append(f)
        out = [f'  - {{x: {x:.3f}, y: {y:.3f}, yaw: {math.degrees(a):.0f}, paper: {i}}}'
               for (x, y, a), i in zip(spots, ids)]
    print('boxes:\n' + '\n'.join(out))


if __name__ == '__main__':
    main()
