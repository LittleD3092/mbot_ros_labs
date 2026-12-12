#!/usr/bin/env python3
"""Test global (initial) localization on random mazes: make sim-initial-localization.

Each trial makes a new random maze (sim/random_maze.py), puts the fake robot at a random
pose in it, and runs localization_node with global_init:=true against the maze's "saved"
map (a SLAM-like copy with small errors). The robot stays still. The estimate published on
/estimated_pose is compared with the true start pose.

    python3 sim/initial_localization_test.py [--trials 10] [--seed S]
                                             [--timeout 45] [--view [--trial N]]

--view runs one trial (--trial N of --seed S, default 1) with RViz open until Ctrl-C.
Logs and maps of each trial go to sim_runs/initial_localization/<seed>/trial_<n>/.

Outcomes:
  OK         within 10 cm and 10 deg of the truth.
  AMBIGUOUS  no pose, because the node reported that the start spot looks like another place
             (the scan fits there as well as at the truth, e.g. in a symmetric maze). Declining
             is the right answer here: no method can tell such places apart without driving.
  LOOKALIKE  a wrong place, but one where the scan fits as well as at the truth (same cause).
  WRONG      a wrong place that fits clearly worse than the truth: a real failure.
  TIMEOUT    no pose, and no lookalike place was found: a real failure.
"""
import argparse
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import random_maze  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402

OK_XY, OK_TH = 0.10, 10.0          # m, deg
HIT_DIST = 0.05                    # m: a ray "fits" if it ends this close to a wall
LOOKALIKE_MARGIN = 0.05            # fits within this fraction of the truth's fit


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ang_deg(a):
    return abs(math.degrees(math.atan2(math.sin(a), math.cos(a))))


class SavedMap:
    """Occupied cells of a map_server PGM, for measuring how well a scan fits at a pose."""

    def __init__(self, yaml_path):
        import yaml
        meta = yaml.safe_load(open(yaml_path))
        with open(os.path.join(os.path.dirname(yaml_path), meta['image']), 'rb') as f:
            data = f.read()
        parts = data.split(maxsplit=4)
        w, h = int(parts[1]), int(parts[2])
        img = np.frombuffer(parts[4][:w * h], dtype=np.uint8).reshape(h, w)
        occ = np.flipud(img < 128)
        r = int(math.ceil(HIT_DIST / meta['resolution']))
        near = occ.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    near |= np.roll(np.roll(occ, dy, 0), dx, 1)
        self.near, self.res = near, meta['resolution']
        self.ox, self.oy = meta['origin'][0], meta['origin'][1]

    def fit(self, scan, x, y, th):
        """Fraction of valid rays (<= 5 m) ending within HIT_DIST of a wall."""
        r = np.asarray(scan.ranges, dtype=float)
        b = scan.angle_min + np.arange(len(r)) * scan.angle_increment + math.pi  # lidar faces back
        ok = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, 5.0))
        ex = x + r[ok] * np.cos(th + b[ok])
        ey = y + r[ok] * np.sin(th + b[ok])
        gx = np.floor((ex - self.ox) / self.res).astype(int)
        gy = np.floor((ey - self.oy) / self.res).astype(int)
        h, w = self.near.shape
        inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        hits = np.zeros(len(gx), dtype=bool)
        hits[inb] = self.near[gy[inb], gx[inb]]
        return float(hits.mean()) if len(hits) else 0.0


class Watcher(Node):
    def __init__(self):
        super().__init__('initial_localization_test')
        self.pose = None
        self.scan = None
        self.create_subscription(PoseWithCovarianceStamped, '/estimated_pose', self._pose, 10)
        self.create_subscription(LaserScan, '/scan', self._scan, 10)

    def _pose(self, m):
        self.pose = m

    def _scan(self, m):
        self.scan = m


AMBIGUOUS_RE = re.compile(r'looks like another one: \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) (\d+)% '
                          r'vs \(([-\d.]+), ([-\d.]+), ([-\d.]+) deg\) (\d+)%')


def lookalike_from_log(log_path, sx, sy, sth):
    """The latest 'looks like another one' message from the node that names the truth as one of
    its two places: (truth_fit, (other_fit, x, y, th)). None if no message names the truth."""
    for m in reversed(AMBIGUOUS_RE.findall(open(log_path).read())):
        v = [float(s) for s in m]
        places = [(v[3] / 100, v[0], v[1], math.radians(v[2])), (v[7] / 100, v[4], v[5], math.radians(v[6]))]
        for i, (fit, x, y, th) in enumerate(places):
            if math.hypot(x - sx, y - sy) < OK_XY and ang_deg(th - sth) < OK_TH:
                return fit, places[1 - i]
    return None


def start(cmd, log_path):
    log = open(log_path, 'w')
    env = dict(os.environ, RCUTILS_LOGGING_BUFFERED_STREAM='0')   # logs readable mid-run
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=REPO, env=env,
                            start_new_session=True)


def stop(procs):
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    deadline = time.time() + 5
    for p in procs:
        try:
            p.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def run_trial(n, seed, args, out_root):
    out = os.path.join(out_root, f'trial_{n}')
    maze = random_maze.generate(seed, out)
    sx, sy, sth = maze['start']
    ros = ['ros2', 'run']
    procs = [
        start(ros + ['nav2_map_server', 'map_server', '--ros-args',
                     '-p', f'yaml_filename:={maze["saved_yaml"]}'], os.path.join(out, 'map_server.log')),
        start(ros + ['nav2_lifecycle_manager', 'lifecycle_manager', '--ros-args',
                     '-p', 'autostart:=true', '-p', 'node_names:=[map_server]',
                     '-r', '__node:=initloc_lifecycle'], os.path.join(out, 'lifecycle.log')),
        start(['python3', os.path.join(HERE, 'fake_mbot.py'), '--ros-args',
               '-p', f'map_yaml:={maze["world_yaml"]}', '-p', f'start_x:={sx}',
               '-p', f'start_y:={sy}', '-p', f'start_theta:={sth}', '-p', f'seed:={seed}'],
              os.path.join(out, 'fake_mbot.log')),
    ]
    if args.view:
        procs.append(start(ros + ['rviz2', 'rviz2', '-d',
                                  os.path.join(REPO, 'mbot_slam/rviz/localization.rviz')],
                           os.path.join(out, 'rviz.log')))
    time.sleep(2.0)
    t0 = time.time()
    procs.append(start(ros + ['mbot_slam', 'localization_node', '--ros-args',
                              '-p', 'global_init:=true'],
                       os.path.join(out, 'localization.log')))

    node = Watcher()
    t_pose = None
    while time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.pose is not None and t_pose is None:
            t_pose = time.time() - t0
        if t_pose is not None and time.time() - t0 > t_pose + 2.0:   # let it settle 2 s
            break

    row = {'n': n, 'seed': seed, 'maze': maze['info'], 'out': out, 'time': t_pose}
    if node.pose is None:
        row['outcome'] = 'TIMEOUT'
        found = lookalike_from_log(os.path.join(out, 'localization.log'), sx, sy, sth)
        if found:
            row['outcome'] = 'AMBIGUOUS'
            row['fit_true'], row['lookalike'] = found
    else:
        p = node.pose.pose.pose
        ex, ey, eth = p.position.x, p.position.y, yaw(p.orientation)
        row['err_xy'] = math.hypot(ex - sx, ey - sy)
        row['err_th'] = ang_deg(eth - sth)
        row['est'] = (ex, ey, math.degrees(eth))
        if row['err_xy'] < OK_XY and row['err_th'] < OK_TH:
            row['outcome'] = 'OK'
        else:
            fits = SavedMap(maze['saved_yaml'])
            row['fit_est'] = fits.fit(node.scan, ex, ey, eth) if node.scan else float('nan')
            row['fit_true'] = fits.fit(node.scan, sx, sy, sth) if node.scan else float('nan')
            row['outcome'] = ('LOOKALIKE' if row['fit_est'] >= row['fit_true'] - LOOKALIKE_MARGIN
                              else 'WRONG')
    row['true'] = (sx, sy, math.degrees(sth))

    if args.view:
        print_row(row)
        print('RViz is open. Press Ctrl-C to finish.')
        try:
            while True:
                rclpy.spin_once(node, timeout_sec=0.2)
        except KeyboardInterrupt:
            pass
    node.destroy_node()
    stop(procs)
    return row


def print_row(r):
    if r['outcome'] == 'AMBIGUOUS':
        f, x, y, th = r['lookalike']
        detail = (f'no pose: the scan fits {f:.0%} at ({x:.2f}, {y:.2f}, {math.degrees(th):.0f}) '
                  f'and {r["fit_true"]:.0%} at the truth ({r["true"][0]:.2f}, {r["true"][1]:.2f}, '
                  f'{r["true"][2]:.0f})')
    elif r['outcome'] == 'TIMEOUT':
        detail = 'no pose within the timeout'
    else:
        detail = (f'{r["time"]:5.1f} s  err {r["err_xy"] * 100:5.1f} cm {r["err_th"]:5.1f} deg  '
                  f'est ({r["est"][0]:.2f}, {r["est"][1]:.2f}, {r["est"][2]:.0f})  '
                  f'true ({r["true"][0]:.2f}, {r["true"][1]:.2f}, {r["true"][2]:.0f})')
        if 'fit_est' in r:
            detail += f'  scan fit {r["fit_est"]:.0%} there vs {r["fit_true"]:.0%} at truth'
    print(f'trial {r["n"]:2d} {r["outcome"]:9s} {detail}   [{r["maze"]}]', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--seed', type=int, default=None, help='default: random')
    ap.add_argument('--timeout', type=float, default=45.0)
    ap.add_argument('--view', action='store_true', help='one trial with RViz')
    ap.add_argument('--trial', type=int, default=1, help='with --view: which trial of the seed')
    ap.add_argument('--out', default=os.path.join(REPO, 'sim_runs', 'initial_localization'))
    args = ap.parse_args()
    if args.seed is None:
        args.seed = int(time.time()) % 100000
    if args.view:
        args.trials = 1
    out_root = os.path.join(args.out, str(args.seed))

    print(f'Initial localization test: {args.trials} random mazes, seed {args.seed}. '
          f'Logs: {out_root}', flush=True)
    rclpy.init()
    rows = []
    try:
        first = args.trial if args.view else 1
        for n in range(first, first + args.trials):
            row = run_trial(n, args.seed * 1000 + n, args, out_root)
            rows.append(row)
            if not args.view:
                print_row(row)
    except KeyboardInterrupt:
        print('Interrupted.')
    finally:
        rclpy.try_shutdown()

    if not rows:
        return
    counts = {k: sum(r['outcome'] == k for r in rows)
              for k in ('OK', 'AMBIGUOUS', 'LOOKALIKE', 'WRONG', 'TIMEOUT')}
    times = [r['time'] for r in rows if r['outcome'] == 'OK']
    print('\nSummary: ' + ', '.join(f'{k} {v}' for k, v in counts.items()) + f' (of {len(rows)})')
    if times:
        print(f'Time to localize (OK runs): median {statistics.median(times):.1f} s, max {max(times):.1f} s '
              f'(this computer; the Pi is slower)')
    print(f'Watch a trial in RViz: make sim-initial-localization VIEW=1 SEED={args.seed} TRIAL=<n>')


if __name__ == '__main__':
    main()
