"""The Event 3 arena from the competition page's picture: python3 sim/warehouse.py <folder> [random layout no.]
writes world.yaml/.pgm (walls), map.yaml/.pgm (the same for the robot), boxes.yaml (crates 0-3 green, 4-7 red), in m from START, and view.rviz.
Read off the picture: the real layout may differ, and the picture doesn't say which ID pair is where.
The size of the squares, posts and walls: measured on the practice maze. Prints each green crate's `start` pose in front of its odd side.

Crate 1 stands right in front of crate 0: it has to go first."""
import math
import os
import random
import re
import sys

import numpy as np

SQUARE, PX = 0.6096, 205.0                 # m, picture pixels a square
START_PX = (175, 768)
WALLS = [((49, 45), (869, 45)), ((869, 45), (869, 865)), ((869, 865), (49, 865)), ((49, 865), (49, 45)),
         ((49, 250), (254, 250)), ((49, 455), (254, 455)), ((49, 660), (254, 660)), ((459, 45), (459, 660))]
WALL, POST = 0.004, 0.105                   # m: wall thickness, side of the square posts at the wall joints and ends
POSTS = [(x, y) for x in (49, 254, 459, 664, 869) for y in (45, 250, 455, 660, 865) if x != 664 or y in (45, 865)]
# centre (pixels), direction the crate's front odd side faces (deg, anticlockwise from the picture's right), odd ID
GREEN = [((115, 112), -50, 1), ((165, 182), 35, 3), ((132, 354), 0, 5), ((117, 515), -50, 7)]
RED = [((541, 127), -90, 5), ((786, 127), -90, 7), ((499, 351), 0, 1), ((828, 351), 180, 3)]
ROOM = [0.30, 0.36, 0.40, 0.30]             # m in front of each green crate's odd side before a wall is too close


def m(p):
    return (p[0] - START_PX[0]) * SQUARE / PX, (START_PX[1] - p[1]) * SQUARE / PX


def free(p, gap):
    """Whether (pixels) p is inside the arena, more than `gap` m from every wall and post."""
    px = PX / SQUARE
    return 49 < p[0] < 869 and 45 < p[1] < 865 and all(
        math.dist(p, [min(max(v, min(e)), max(e)) for v, e in zip(p, zip(a, b))]) > gap * px for a, b in WALLS) and all(
            math.hypot(*(max(abs(v - q) - POST / 2 * px, 0) for v, q in zip(p, c))) > gap * px for c in POSTS)


def red_start(seed=None):
    """Where the scored run starts: a random pose in the red area, with room to turn (the fork's tips are at 0.16 m)."""
    rnd = random.Random(seed)
    while True:
        p = rnd.uniform(459, 869), rnd.uniform(45, 865)
        if free(p, 0.18) and all(math.dist(p, c) > 0.25 * PX / SQUARE for c, _, _ in GREEN + RED):
            return *m(p), rnd.uniform(-math.pi, math.pi)


def shuffle(seed):
    """Random crates instead of the picture's: green in the rooms on the left, red in the area on the right.
    Every crate has a fork side with room in front of it, and they stand apart."""
    rnd, px = random.Random(seed), PX / SQUARE        # pixels a metre
    GREEN.clear()
    RED.clear()
    for crates, (x0, x1), (y0, y1), apart, room in ((GREEN, (90, 200), (90, 615), 0.26, 0.36),
                                                    (RED, (510, 820), (95, 815), 0.50, 0.46)):
        ids = rnd.sample([1, 3, 5, 7], 4)
        while len(crates) < 4:
            c, yaw = (rnd.uniform(x0, x1), rnd.uniform(y0, y1)), rnd.uniform(-180, 180)
            ahead = [(c[0] + s * d * px * math.cos(math.radians(yaw)), c[1] - s * d * px * math.sin(math.radians(yaw)))
                     for s in (1, -1) for d in (0.09, 0.20, room)]      # in front of both fork sides
            clear = [all(free(p, 0.15) and all(math.dist(p, o[0]) > 0.22 * px for o in crates) for p in ahead[k:k + 3][1:])
                     for k in (0, 3)]
            if free(c, 0.10) and any(clear) and all(math.dist(c, o[0]) > apart * px for o in crates):
                crates.append((c, yaw if clear[0] else yaw + 180, ids[len(crates)]))


def draw(folder, name, res):
    """<name>.yaml/.pgm: the walls and posts, in cells of `res` m."""
    (x0, y0), (x1, y1) = m((20, 895)), m((900, 15))
    img = np.full((int((y1 - y0) / res), int((x1 - x0) / res)), 254, np.uint8)
    for a, b, thick in [(a, b, WALL) for a, b in WALLS] + [(p, p, POST) for p in POSTS]:
        (ax, bx), (ay, by) = (sorted(v) for v in zip(m(a), m(b)))
        i, j = (max(0, round((v - thick / 2 - o) / res)) for v, o in ((ax, x0), (ay, y0)))
        w, h = (max(1, round((v + thick) / res)) for v in (bx - ax, by - ay))
        img[j:j + h, i:i + w] = 0
    with open(f'{folder}/{name}.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % img.shape[::-1] + img[::-1].tobytes())
    with open(f'{folder}/{name}.yaml', 'w') as f:
        f.write(f'image: {name}.pgm\nresolution: {res}\norigin: [{x0:.4f}, {y0:.4f}, 0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')


def write(folder, without=()):
    """without: crates to leave out, e.g. [1] as if it had been moved already."""
    os.makedirs(folder, exist_ok=True)
    draw(folder, 'world', 0.005)
    draw(folder, 'map', 0.02)       # what the robot gets without a mapping run: its maps' resolution
    with open(f'{folder}/boxes.yaml', 'w') as f:
        f.write('boxes:\n')
        for k, (c, yaw, i) in enumerate(GREEN + RED):
            if k in without:
                continue
            x, y = m(c)
            f.write(f'  - {{x: {x:.4f}, y: {y:.4f}, yaw: {yaw}, faces: [{i}, {i + 1}, {i}, {i + 1}], movable: {str(k < 4).lower()}}}\n')

    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'sim_tags.rviz')) as f:
        displays, views, view = f.read().partition('\n  Views:')      # displays have X, Y too
    for name, value in (('Distance', 4.2), ('X', 0.85), ('Y', 0.93), ('Pitch', 1.1)):     # the whole arena, from the side
        view = re.sub(rf'^( {{6,8}}{name}: ).*$', rf'\g<1>{value}', view, flags=re.M)
    with open(f'{folder}/view.rviz', 'w') as f:
        f.write(displays + views + view)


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
    if len(sys.argv) > 2:
        shuffle(int(sys.argv[2]))
    write(sys.argv[1])
    for k in range(len(GREEN)):
        print('crate %d: start %.3f %.3f %.3f tag %d' % ((k,) + in_front(k)))
