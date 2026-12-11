#!/usr/bin/env python3
"""Random maze worlds for testing global (initial) localization.

    python3 sim/random_maze.py SEED OUT_DIR        # writes world.{pgm,yaml}, saved.{pgm,yaml}

Each seed gives a different maze: a grid of square cells (0.5-0.65 m) carved into a maze,
with some extra walls removed (loops and open rooms) and some posts at wall corners.

Two maps are written:
  world.*  the true maze, which fake_mbot drives in and scans (unknown outside = wall).
  saved.*  what a team's saved SLAM map of it might look like, used for localization:
           slightly bent (a few cm), walls thickened in places, small gaps, stray specks,
           unknown outside the maze, and map_saver_cli's default free_thresh 0.25 (which
           makes map_server load the unknown space as free, like the team's real maps).

Both maps share one frame, so the true start pose is valid in both.
"""
import math
import os
import sys

import numpy as np

RES = 0.02                 # m per cell, same as slam_node's map
WALL_T = 0.03              # true wall thickness, m
MARGIN = 0.6               # unknown border around the maze, m
POST = 0.08                # post side, m
START_CLEARANCE = 0.16     # start at least this far from walls, m


def _carve_maze(nx, ny, rng, extra_open):
    """Walls of a grid maze. v[i][j]: wall left of cell (i, j) (i in 0..nx); h[i][j]: wall
    below cell (i, j) (j in 0..ny). Depth-first carving, then extra interior walls removed."""
    v = np.ones((nx + 1, ny), dtype=bool)
    h = np.ones((nx, ny + 1), dtype=bool)
    seen = np.zeros((nx, ny), dtype=bool)
    stack = [(int(rng.integers(nx)), int(rng.integers(ny)))]
    seen[stack[0]] = True
    while stack:
        i, j = stack[-1]
        nbrs = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                if 0 <= i + di < nx and 0 <= j + dj < ny and not seen[i + di, j + dj]]
        if not nbrs:
            stack.pop()
            continue
        ni, nj = nbrs[int(rng.integers(len(nbrs)))]
        if ni != i:
            v[max(i, ni), j] = False
        else:
            h[i, max(j, nj)] = False
        seen[ni, nj] = True
        stack.append((ni, nj))
    # Extra openings (interior walls only): loops and rooms, like real competition mazes.
    for i in range(1, nx):
        for j in range(ny):
            if v[i, j] and rng.random() < extra_open:
                v[i, j] = False
    for i in range(nx):
        for j in range(1, ny):
            if h[i, j] and rng.random() < extra_open:
                h[i, j] = False
    return v, h


def _rect(grid, ox, oy, x0, y0, x1, y1):
    """Mark cells whose centers lie in [x0, x1] x [y0, y1] (world m)."""
    gx0 = max(0, int(math.floor((x0 - ox) / RES - 0.5)) + 1)
    gx1 = min(grid.shape[1] - 1, int(math.floor((x1 - ox) / RES - 0.5)))
    gy0 = max(0, int(math.floor((y0 - oy) / RES - 0.5)) + 1)
    gy1 = min(grid.shape[0] - 1, int(math.floor((y1 - oy) / RES - 0.5)))
    if gx1 >= gx0 and gy1 >= gy0:
        grid[gy0:gy1 + 1, gx0:gx1 + 1] = True


def _shift(a, dy, dx):
    """Shift a 2D bool array without wrapping (new cells False)."""
    out = np.zeros_like(a)
    h, w = a.shape
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[yd, xd] = a[ys, xs]
    return out


def _erode(mask, r):
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out &= _shift(mask, dy, dx)
    return out


def _write_map(path_base, occupied, free, origin, free_thresh):
    """map_server-style PGM (0 occupied, 254 free, 205 unknown) + YAML. Arrays are y-up."""
    img = np.full(occupied.shape, 205, dtype=np.uint8)
    img[free] = 254
    img[occupied] = 0
    img = np.flipud(img)
    h, w = img.shape
    with open(path_base + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    with open(path_base + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(path_base)}.pgm\nmode: trinary\nresolution: {RES}\n'
                f'origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: {free_thresh}\n')
    return path_base + '.yaml'


def generate(seed, out_dir):
    """Write world.* and saved.* to out_dir. Returns a dict with paths, start pose and info."""
    rng = np.random.default_rng(seed)
    os.makedirs(out_dir, exist_ok=True)

    nx, ny = int(rng.integers(4, 8)), int(rng.integers(3, 6))
    cell = float(rng.uniform(0.50, 0.65))
    extra_open = float(rng.uniform(0.10, 0.30))
    post_prob = float(rng.uniform(0.0, 0.25))
    v, h = _carve_maze(nx, ny, rng, extra_open)

    W, H = nx * cell, ny * cell
    ox, oy = -MARGIN, -MARGIN
    gw, gh = int(math.ceil((W + 2 * MARGIN) / RES)), int(math.ceil((H + 2 * MARGIN) / RES))
    occ = np.zeros((gh, gw), dtype=bool)   # y-up
    t = WALL_T / 2
    for i in range(nx + 1):
        for j in range(ny):
            if v[i, j]:
                _rect(occ, ox, oy, i * cell - t, j * cell - t, i * cell + t, (j + 1) * cell + t)
    for i in range(nx):
        for j in range(ny + 1):
            if h[i, j]:
                _rect(occ, ox, oy, i * cell - t, j * cell - t, (i + 1) * cell + t, j * cell + t)
    posts = 0
    for i in range(1, nx):
        for j in range(1, ny):
            if rng.random() < post_prob:
                _rect(occ, ox, oy, i * cell - POST / 2, j * cell - POST / 2,
                      i * cell + POST / 2, j * cell + POST / 2)
                posts += 1

    inside = np.zeros_like(occ)
    _rect(inside, ox, oy, 0.0, 0.0, W, H)
    world_free = inside & ~occ
    world_yaml = _write_map(os.path.join(out_dir, 'world'), occ, world_free, (ox, oy), 0.196)

    # ---- Saved map: what SLAM might have produced ----
    # 1. Smooth bend of up to a few cm.
    amp = float(rng.uniform(0.005, 0.02)) / RES
    l1, l2 = rng.uniform(2.0, 4.0, size=2) / RES
    p1, p2 = rng.uniform(0, 2 * math.pi, size=2)
    gy, gx = np.mgrid[0:gh, 0:gw]
    sx = np.clip(np.rint(gx + amp * np.sin(2 * math.pi * gy / l1 + p1)).astype(int), 0, gw - 1)
    sy = np.clip(np.rint(gy + amp * np.sin(2 * math.pi * gx / l2 + p2)).astype(int), 0, gh - 1)
    s_occ = occ[sy, sx].copy()
    s_inside = inside[sy, sx]
    # 2. Walls thickened by one cell in places.
    grow = (_shift(s_occ, 1, 0) | _shift(s_occ, -1, 0) | _shift(s_occ, 0, 1) | _shift(s_occ, 0, -1)) & ~s_occ
    s_occ |= grow & (rng.random(s_occ.shape) < 0.4)
    # 3. Small gaps in walls.
    wall_cells = np.argwhere(s_occ)
    for k in rng.choice(len(wall_cells), size=max(1, len(wall_cells) // 400), replace=False):
        y, x = wall_cells[k]
        s_occ[max(0, y - 1):y + 2, max(0, x - 1):x + 2] = False
    # 4. Stray specks in free space.
    s_free = s_inside & ~s_occ
    s_occ |= s_free & (rng.random(s_occ.shape) < 0.0005)
    s_free = s_inside & ~s_occ
    saved_yaml = _write_map(os.path.join(out_dir, 'saved'), s_occ, s_free, (ox, oy), 0.25)

    # ---- Random start pose in the true world ----
    r = int(math.ceil(START_CLEARANCE / RES))
    ok = _erode(world_free, r)
    ys, xs = np.nonzero(ok)
    k = int(rng.integers(len(xs)))
    start = (ox + (xs[k] + 0.5) * RES, oy + (ys[k] + 0.5) * RES, float(rng.uniform(-math.pi, math.pi)))

    return {
        'world_yaml': world_yaml, 'saved_yaml': saved_yaml, 'start': start,
        'info': f'{nx}x{ny} cells of {cell:.2f} m, {posts} posts, bend {amp * RES * 100:.1f} cm',
    }


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    m = generate(int(sys.argv[1]), sys.argv[2])
    print(m['info'])
    print('world:', m['world_yaml'])
    print('saved:', m['saved_yaml'])
    print('start: x=%.3f y=%.3f theta=%.3f' % m['start'])
