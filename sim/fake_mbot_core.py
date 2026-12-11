"""ROS-free core of the fake MBot: world map, ray casting, diff-drive motion.

Kept separate from the ROS node so it can be tested without ROS.
"""

import math
import os

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def read_pgm(path):
    """Read a binary (P5) or ASCII (P2) PGM image as a uint8 array, row 0 = top."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        # skip whitespace and comments
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b'P5':
        pos += 1  # single whitespace after maxval
        dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
        img = np.frombuffer(data, dtype=dtype, count=w * h, offset=pos).reshape(h, w)
    elif magic == b'P2':
        img = np.array(data[pos:].split()[:w * h], dtype=np.int32).reshape(h, w)
    else:
        raise ValueError(f'{path}: not a PGM file (magic {magic!r})')
    return (img.astype(np.float64) * 255.0 / maxval).astype(np.uint8)


class World:
    """Ground-truth occupancy from a map_server-style YAML + PGM."""

    def __init__(self, yaml_path, unknown_is_wall=True):
        import yaml  # python3-yaml ships with ROS
        with open(yaml_path) as f:
            meta = yaml.safe_load(f)
        img_path = meta['image']
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
        img = read_pgm(img_path)

        negate = int(meta.get('negate', 0))
        p = img.astype(np.float64) / 255.0
        occ_prob = p if negate else 1.0 - p
        occupied = occ_prob > float(meta.get('occupied_thresh', 0.65))
        free = occ_prob < float(meta.get('free_thresh', 0.25))

        # Flip so that row index grows with +y (image row 0 is the top of the map).
        self.occupied = np.flipud(occupied)
        self.free = np.flipud(free)
        self.blocked = self.occupied | (~self.free if unknown_is_wall else False)

        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        if len(meta['origin']) > 2 and abs(float(meta['origin'][2])) > 1e-9:
            raise ValueError('Rotated map origins are not supported')
        self.h, self.w = self.blocked.shape
        self.diag = math.hypot(self.w, self.h) * self.res

    def to_cell(self, x, y):
        gx = np.floor((np.asarray(x) - self.ox) / self.res).astype(np.int64)
        gy = np.floor((np.asarray(y) - self.oy) / self.res).astype(np.int64)
        return gx, gy

    def is_blocked(self, x, y):
        """True for wall cells and for anything outside the map."""
        gx, gy = self.to_cell(x, y)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        out = np.ones(np.shape(gx), dtype=bool)
        out[inb] = self.blocked[gy[inb], gx[inb]]
        return out

    def is_free(self, x, y):
        gx, gy = self.to_cell(x, y)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        out = np.zeros(np.shape(gx), dtype=bool)
        out[inb] = self.free[gy[inb], gx[inb]]
        return out

    def cast(self, x, y, angles, range_min, range_max):
        """Range to the first wall along each world-frame angle; inf if none.

        x, y are one origin for all rays, or one origin per ray (same length as
        angles), e.g. for a lidar that sweeps while the robot moves.
        """
        angles = np.asarray(angles, dtype=np.float64)
        max_r = min(range_max, self.diag + 0.1)
        step = self.res * 0.5
        d = np.arange(range_min, max_r + step, step)
        xs = np.asarray(x, dtype=np.float64)[..., None] + np.outer(np.cos(angles), d)
        ys = np.asarray(y, dtype=np.float64)[..., None] + np.outer(np.sin(angles), d)
        gx, gy = self.to_cell(xs, ys)
        inb = (gx >= 0) & (gx < self.w) & (gy >= 0) & (gy < self.h)
        hit = np.zeros(xs.shape, dtype=bool)
        hit[inb] = self.blocked[gy[inb], gx[inb]]
        # Leaving the map counts as "nothing hit" (max range).
        any_hit = hit.any(axis=1)
        first = hit.argmax(axis=1)
        r = np.full(len(angles), np.inf)
        r[any_hit] = d[first[any_hit]]
        r[r > range_max] = np.inf
        return r

    def collides(self, x, y, radius):
        """True if a disc of the given radius at (x, y) touches a wall."""
        pts = [(x, y)]
        for r in (radius * 0.5, radius):
            n = max(8, int(2 * math.pi * r / self.res))
            a = np.linspace(0, 2 * math.pi, n, endpoint=False)
            pts.append((x + r * np.cos(a), y + r * np.sin(a)))
        return any(bool(np.any(self.is_blocked(px, py))) for px, py in pts)


# Forklift outline (m, robot frame: x forward, y left). Measured on the robot 2026-12-11 with
# rack v4_3: a bar 8 cm ahead of the centre from y = -10.5 cm (the pinion, on the right) to
# y = +6.5 cm, and the prongs reaching 16.5 cm. Tip width from Rack v5.stl (68 mm across both
# prongs; v4_3 is 44 mm); v5 has the same plate and 100 mm prongs. Update after changing parts.
FORK_BAR_X = 0.08
FORK_BAR_Y = (-0.105, 0.065)   # (right, left)
FORK_TIP_WIDTH = 0.068         # centred on the robot's axis
FORK_REACH = 0.165


def _fork_points(step=0.01):
    """Points on the forklift's outline, every ~step m: the bar and the tip's outline."""
    bar = [(FORK_BAR_X, y) for y in np.arange(FORK_BAR_Y[0], FORK_BAR_Y[1] + 1e-9, step)]
    half = FORK_TIP_WIDTH / 2
    tip_y = np.arange(-half, half + 1e-9, step)
    tip = [(x, y) for x in np.arange(FORK_BAR_X, FORK_REACH + 1e-9, step) for y in (-half, 0.0, half)]
    tip += [(FORK_REACH, y) for y in tip_y]
    return np.array(bar + tip)


FORK_POINTS = _fork_points()


class DiffDrive:
    """True robot pose plus a separately integrated, noisy odometry pose.

    Commands pass through acceleration limits so the motion looks like the real
    robot ramping up instead of teleporting to the commanded speed.
    """

    def __init__(self, x, y, theta, max_v, max_w, max_accel, max_alpha,
                 odom_v_noise, odom_w_noise, rng, gyro_bias=0.0):
        self.x, self.y, self.theta = x, y, theta          # ground truth (world frame)
        self.ox_, self.oy_, self.oth = 0.0, 0.0, 0.0       # odometry (odom frame, starts at 0)
        self.v = self.w = 0.0                              # actual velocities
        self.cmd_v = self.cmd_w = 0.0
        self.max_v, self.max_w = max_v, max_w
        self.max_accel, self.max_alpha = max_accel, max_alpha
        self.odom_v_noise, self.odom_w_noise = odom_v_noise, odom_w_noise
        self.rng = rng
        # Per-run wheel calibration error, like a slightly wrong wheel radius / base width.
        self.v_scale = 1.0 + rng.normal(0.0, odom_v_noise)
        self.w_scale = 1.0 + rng.normal(0.0, odom_w_noise)
        # Gyro heading (gyrodometry): a gyro's turn-rate scale error is small (set odom_w_noise
        # low), but it reads a small constant rate even when not turning. gyro_bias is that
        # rate's 1-sigma [rad/s]; 0 = wheel heading only (and no extra draw, so seeds don't change).
        self.gyro_bias = rng.normal(0.0, gyro_bias) if gyro_bias > 0.0 else 0.0
        self.bumped = False
        self.bumped_part = None   # 'body' or 'fork'
        self.fork = False         # set True to also collide with FORK_POINTS
        self.odom_v = self.odom_w = 0.0

    def set_cmd(self, v, w):
        self.cmd_v = float(np.clip(v, -self.max_v, self.max_v))
        self.cmd_w = float(np.clip(w, -self.max_w, self.max_w))

    def fork_hits(self, world, x, y, theta):
        """True if the fork (FORK_POINTS, robot frame) at pose (x, y, theta) touches a wall."""
        if not self.fork:
            return False
        c, s = math.cos(theta), math.sin(theta)
        fx, fy = FORK_POINTS[:, 0], FORK_POINTS[:, 1]
        return bool(np.any(world.is_blocked(x + c * fx - s * fy, y + s * fx + c * fy)))

    def step(self, dt, world=None, radius=0.0):
        dv = np.clip(self.cmd_v - self.v, -self.max_accel * dt, self.max_accel * dt)
        dw = np.clip(self.cmd_w - self.w, -self.max_alpha * dt, self.max_alpha * dt)
        self.v += dv
        self.w += dw

        # Ground truth: midpoint integration.
        th_mid = self.theta + 0.5 * self.w * dt
        nx = self.x + self.v * math.cos(th_mid) * dt
        ny = self.y + self.v * math.sin(th_mid) * dt
        nth = wrap(self.theta + self.w * dt)

        self.bumped = False
        self.bumped_part = None
        if world is not None and radius > 0.0:
            body = world.collides(nx, ny, radius)
            if body or self.fork_hits(world, nx, ny, nth):
                # Blocked by a wall: translation doesn't happen; rotation only if the fork
                # can still turn where the robot is.
                self.bumped = True
                self.bumped_part = 'body' if body else 'fork'
                nx, ny = self.x, self.y
                self.v = 0.0
                if self.fork_hits(world, nx, ny, nth):
                    nth = self.theta
                    self.w = 0.0
        self.x, self.y, self.theta = nx, ny, nth

        # Odometry: what the encoders think happened (wheels spin even when bumped).
        v_meas = self.v if not self.bumped else self.cmd_v
        v_o = v_meas * self.v_scale + self.rng.normal(0.0, self.odom_v_noise * abs(v_meas))
        w_o = self.w * self.w_scale + self.rng.normal(0.0, self.odom_w_noise * abs(self.w)) + self.gyro_bias
        th_mid_o = self.oth + 0.5 * w_o * dt
        self.ox_ += v_o * math.cos(th_mid_o) * dt
        self.oy_ += v_o * math.sin(th_mid_o) * dt
        self.oth = wrap(self.oth + w_o * dt)
        self.odom_v, self.odom_w = v_o, w_o
