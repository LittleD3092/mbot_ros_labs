"""Event 3: put each green crate on (or against) the red crate with the same IDs.

Where the crates stand comes from the mapping run's tag survey (tag_mapper: position, direction
and IDs of every box). The IDs are the same on both colours: left of the
middle wall (middle_wall) is green, right of it red. For each pair: drive to a spot in front of a fork
side (odd ID), line up by the tag and pick it up (crate_dock), carry it to the red crate, then

  place: stack   (carried high) line up with the red crate, set it down on top (100 points)
  place: touch   push it against the red crate, set it down (50 points; needs less lift)

The lidar can't see the crates, so this publishes the planner's map (/map_nav): the walls and
every crate where it is now, grown for the fork, or for the crate on it.

controller_node publishes /cmd_vel all the time. Launch it with /cmd_vel remapped to
/cmd_vel_nav: it is passed on only while driving to a goal, not while lining up with a crate.
"""
import math
import os
import re
import sys
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile

from mbot_competition.crate_dock import LOOSE, ODOM, TIPS, CrateDock, wrap
from mbot_competition.wall_checker import dilate

HALF = 0.05                       # m, half a crate
# The planner keeps 0.11-0.13 m around the robot's centre. Extra for what sticks out when it turns:
FORK_EXTRA, CARRY_EXTRA = 0.04, 0.08   # m: fork tips at 0.16 m, corners of a carried crate at 0.20 m
TURN_ROOM = 0.22                  # m: walls at least this far before turning with a crate
PICK_STOP = 0.09                  # m, robot centre to the crate's face with the fork all the way in
# Touch: the carried crate's far face is 0.10 m beyond its near one; push 7 mm to be sure
TOUCH_STOP = PICK_STOP + 2 * HALF - 0.007
ROOM = (0.13, 0.11)               # m: free around a spot on the grown map: the planner's clearance, then its fallback
RUN_ROOM = 0.14                   # m, robot's path to another crate's middle: half of each (0.125) and the map's error
CLOSE = 0.45                      # m: green crates with their middles this close: the safer one to pick up goes first
RESEAT = 0.03                     # m: how far to drive into the crate set down to push it back on the fork (it slid up to 17 mm)
TURN_AT = (0.24, 0.22, 0.20, 0.18, 0.17)   # m from the face: where to turn into it when coming from beside; the tips are at 0.16
RUN_TIME = 600.0                  # s: keeps trying the crates that failed until then
BODY_ROOM = 0.11                  # m, robot's centre to a wall beside it at a crate: its body and 1 cm
LINE_UP = 0.34                    # m from the face: the straight way has to be free from there, to back up and line up again
LAST_ROOM = 0.08                  # m: the same if there's no other way: a back corner (0.12 m) may push a wall 4 cm, they are loose
ANY_SIDE = (0.0, math.pi, math.pi / 2, -math.pi / 2)
TOUCH_FROM = (0.50, 0.45, 0.40)   # m from the red face: closer, the crate on the fork hides its tag (stacking carries higher)


def middle_wall(survey, near):
    """(x0, lean): the wall between the green and the red area is at x0 + lean * y, in the map saved with this survey.
    The longest straight one within 0.3 m of x = near; (near, 0) if none is 1 m long, or without a map."""
    base = survey[:-len('_tags.yaml')] if survey.endswith('_tags.yaml') else os.path.join(os.path.dirname(survey), 'map')
    try:
        with open(base + '.yaml', encoding='utf-8') as f:
            info = yaml.safe_load(f)
        with open(base + '.pgm', 'rb') as f:
            data = f.read()
    except OSError:
        return near, 0.0
    w, h = map(int, re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+\d+\s', data).groups())
    rows, cols = np.nonzero(np.frombuffer(data[-w * h:], np.uint8).reshape(h, w) < 90)     # dark: occupied
    res = float(info['resolution'])
    x, y = info['origin'][0] + (cols + 0.5) * res, info['origin'][1] + (h - rows - 0.5) * res
    lines = []
    for lean in np.arange(-0.16, 0.161, 0.02):
        x0 = x - lean * y
        for at in np.arange(near - 0.3, near + 0.301, 0.01):
            lines.append((len(np.unique(rows[np.abs(x0 - at) < 0.02])) * res, at, lean))
    lines = np.array(lines)
    best = lines[lines[:, 0] >= lines[:, 0].max() - 0.021]       # a wall is a few cells thick: the middle of those lines
    return (float(best[:, 1].mean()), float(best[:, 2].mean())) if best[0, 0] >= 1.0 else (near, 0.0)


def read_survey(path, red_from_x):
    """red_from_x: about where the middle wall is (middle_wall finds it in the map).
    {'green': {odd ID: (x, y, direction its odd side faces)}, 'red': ...} and a list of problems."""
    with open(path, encoding='utf-8') as f:
        tags = (yaml.safe_load(f) or {}).get('tags', [])
    crates, problems = {'green': {}, 'red': {}}, []
    wall, lean = middle_wall(path, red_from_x)
    for t in sorted(tags, key=lambda t: int(t['id']) % 2):     # odd IDs last: they overwrite the even guess
        x, y, tag = float(t['x']), float(t['y']), int(t['id'])
        odd = tag if tag % 2 else tag - 1
        out = float(t['yaw']) + math.pi + (0.0 if tag % 2 else math.pi / 2)   # yaw: looking at the tag
        color = 'red' if x > wall + lean * y else 'green'
        old = crates[color].get(odd)
        if old and math.hypot(old[0] - x, old[1] - y) > 0.05:
            problems.append(f'two {color} crates with ID {odd}')
        crates[color][odd] = (x, y, wrap(out))
    for odd in sorted(set(crates['green']) ^ set(crates['red'])):
        problems.append(f'ID {odd}: only the {"green" if odd in crates["green"] else "red"} crate was surveyed')
    return crates, list(dict.fromkeys(problems))


def check_survey():
    """ros2 run mbot_competition check_survey [tags.yaml]: is the mapping run good enough for the mission?
    A crate listed twice means the robot lost its place while mapping (seen in the sim: such a map scored 0)."""
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
        '~/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map_tags.yaml')
    with open(os.path.join(get_package_share_directory('mbot_competition'), 'config', 'competition.yaml'),
              encoding='utf-8') as f:
        crates, problems = read_survey(path, float(yaml.safe_load(f)['event3']['red_from_x']))
    missing = [f'ID {i}: neither crate was surveyed' for i in (1, 3, 5, 7) if not any(i in c for c in crates.values())]
    for p in problems + missing:
        print('Survey: ' + p)
    print('MAP AGAIN: the survey has problems' if problems + missing else 'Survey OK: all 8 crates, each once')
    return 1 if problems + missing else 0


def way_room(x0, y0, x1, y1, crates):
    """m from the straight way to the nearest crate's middle. Under RUN_ROOM: driving it would push that crate."""
    dx, dy, room = x1 - x0, y1 - y0, math.inf
    for c in crates:
        t = max(0.0, min(1.0, ((c[0] - x0) * dx + (c[1] - y0) * dy) / (dx * dx + dy * dy)))
        room = min(room, math.hypot(c[0] - x0 - t * dx, c[1] - y0 - t * dy))
    return room


def safer_first(todo, close, room):
    """The next crate to pick up: the first in `todo`, unless one close to it can be picked up with more room.
    close(i, j): whether two crates are; room(i, j): how far picking up i stays from j."""
    i, seen = todo[0], set()
    while i not in seen:
        seen.add(i)
        i = next((j for j in todo if j not in seen and close(i, j) and room(j, i) > room(i, j)), i)
    return i


def reachable(blocked, start):
    """Cells the robot's centre can get to from cell `start` (row, col), or from a free one within 0.16 m of it."""
    out, r0, c0 = np.zeros_like(blocked), *start
    near = [(math.hypot(r - r0, c - c0), r, c) for r in range(max(r0 - 8, 0), min(r0 + 9, blocked.shape[0]))
            for c in range(max(c0 - 8, 0), min(c0 + 9, blocked.shape[1])) if not blocked[r, c]]
    todo = [min(near)[1:]] if near else []
    while todo:
        r, c = todo.pop()
        if 0 <= r < blocked.shape[0] and 0 <= c < blocked.shape[1] and not blocked[r, c] and not out[r, c]:
            out[r, c] = True
            todo += [(r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)]
    return out


def tight(x, y, out, end, wx, wy):
    """Whether a wall (cells wx, wy) is in the body's way at the end of the run-up to the crate at (x, y), on its
    side facing `out`; end: the robot's centre to the crate's, there. A post beside the crate was hit that way."""
    return any(np.min(np.hypot(wx - x - d * math.cos(out), wy - y - d * math.sin(out)), initial=math.inf) < BODY_ROOM
               for d in (end, end + 0.05))


def turning_spot(x, y, yaw, wx, wy, crates, forward=0.0, beside=0.19):
    """How far straight back from (x, y) is the nearest spot with the walls (cells wx, wy) TURN_ROOM away;
    else the roomiest. Negative: forward, at most `forward` (the way it just backed out of).
    beside: a turn needs other crates at least this far away."""
    def rooms(back):
        px, py = x - back * math.cos(yaw), y - back * math.sin(yaw)
        return (float(np.min(np.hypot(wx - px, wy - py), initial=math.inf)),
                min((math.hypot(c[0] - px, c[1] - py) for c in crates), default=math.inf))
    best, most = 0.0, -1.0
    ways = [-i * 0.02 for i in range(1, int(forward / 0.02 + 1e-6) + 1)], [i * 0.02 for i in range(1, 21)]
    for way in ([0.0], *ways):
        for back in way:
            room, crate = rooms(back)
            if back > 0 and (room < 0.12 or crate < 0.19):
                break                    # the robot itself would touch
            room = min(room, TURN_ROOM) if crate >= beside else 0.0
            if room > most + 0.005 or (room == TURN_ROOM and abs(back) < abs(best)):
                best, most = back, room
            if room == TURN_ROOM:
                break                    # the nearest one this way
    return best


class Warehouse:
    def __init__(self, mission, survey_file, place, reseat=True):
        self.m, self.log = mission, mission.get_logger()
        cfg = mission.cfg.get('event3', {})
        if place not in ('stack', 'touch'):
            raise RuntimeError(f"event3 place must be 'stack' or 'touch', not '{place}'")
        self.place, self.reseat = place, reseat
        self.up = '/forklift/raise' if place == 'stack' else '/forklift/lift'   # height to carry at
        self.crates, self.problems = read_survey(survey_file, float(cfg.get('red_from_x', 0.85)))
        self.obstacles = {(c, i): p for c in self.crates for i, p in self.crates[c].items()}
        self.walls, self.grid, self.driving, self.carrying = None, None, False, False
        self.off_walls = self.off_stacks = CARRY_EXTRA     # m: what a carried crate keeps to them, less if there's no way
        self.fork = CrateDock(mission, mission.tf_buffer, mission.cmd_pub, 0).fork
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = mission.create_publisher(OccupancyGrid, '/map_nav', latched)
        mission.create_subscription(OccupancyGrid, '/map', self.on_walls, latched)
        mission.create_subscription(Twist, '/cmd_vel_nav', self.on_cmd, 10)

    def on_cmd(self, msg):
        if self.driving:
            self.m.cmd_pub.publish(msg)

    def on_walls(self, msg):
        self.walls = msg
        self.publish_map()

    def publish_map(self):
        self.m.map_msg = self.grown_map()    # what _room_at and _clear_view look at
        self.map_pub.publish(self.m.map_msg)

    def grown_map(self):
        """The walls and the crates, grown for the fork or the crate on it."""
        info = self.walls.info
        cells = np.array(self.walls.data, dtype=np.int8).reshape(info.height, info.width)
        walls = cells >= 50
        full, stacks = np.zeros_like(walls), np.zeros_like(walls)
        gy, gx = np.mgrid[:info.height, :info.width]
        px = info.origin.position.x + (gx + 0.5) * info.resolution
        py = info.origin.position.y + (gy + 0.5) * info.resolution
        for (color, odd), (x, y, yaw) in self.obstacles.items():
            c, s, h = math.cos(yaw), math.sin(yaw), HALF + info.resolution   # as in tag_mapper
            here = (np.abs(c * (px - x) + s * (py - y)) <= h) & (np.abs(-s * (px - x) + c * (py - y)) <= h)
            full |= here
            if color == 'green' and self.crates['red'].get(odd) == (x, y, yaw):     # placed on its match
                stacks |= here
        # Stacking carries the crate, and the fork, above the crates on the floor: only walls and stacks are in its way
        extra = self.off_walls if self.carrying else FORK_EXTRA
        over = 0.0 if self.carrying and self.place == 'stack' else extra
        full = (dilate(walls, int(round(extra / info.resolution))) | dilate(full, int(round(over / info.resolution)))
                | dilate(stacks, int(round((self.off_stacks if self.carrying else over) / info.resolution))))
        out = OccupancyGrid(header=self.walls.header, info=info)
        out.data = np.where(full, 100, cells).astype(np.int8).ravel().tolist()
        return out

    # ---------------------------------------------------------------- moves
    def wall_cells(self):
        """Where the map's wall cells are: x and y (m)."""
        info = self.walls.info
        gy, gx = np.where(np.array(self.walls.data).reshape(info.height, info.width) >= 50)
        return info.origin.position.x + (gx + 0.5) * info.resolution, info.origin.position.y + (gy + 0.5) * info.resolution

    def spots(self, crate, sides, distances, stop=PICK_STOP):
        """Places to line up from: (x, y, yaw, distance to the face, side), roomy ones first, then longest run-up.
        Sides where the robot ends up (stop: m from the face) against a wall last."""
        x, y, yaw = crate
        here, out = self.m._current_pose(), []
        for room, d in ((room, d) for room in ROOM for d in distances):
            some = []
            for side in sides:
                a = wrap(yaw + side)
                # Straight in front, or beside that if a wall is close: lining up corrects a few cm
                for off in (0.0, 0.03, -0.03, 0.06, -0.06):
                    px = x + (HALF + d) * math.cos(a) - off * math.sin(a)
                    py = y + (HALF + d) * math.sin(a) + off * math.cos(a)
                    if self.m._room_at(px, py, room) and not self.wall_between(px, py, x, y):
                        some.append((px, py, wrap(a + math.pi), d, side))
                        break
            out += sorted(some, key=lambda s: math.hypot(s[0] - here['x'], s[1] - here['y']) if here else 0)
        wx, wy = self.wall_cells()
        bad = {side: tight(x, y, yaw + side, HALF + stop, wx, wy) for side in sides}
        return sorted(out, key=lambda s: bad[s[4]])

    def within_reach(self, spots):
        """The spots there is a way to, with the planner's fallback clearance."""
        m, p = self.m.map_msg, self.m._current_pose()
        if not p:
            return []
        info = m.info
        cell = lambda x, y: (int((y - info.origin.position.y) / info.resolution), int((x - info.origin.position.x) / info.resolution))
        grid = np.array(m.data, dtype=np.int8).reshape(info.height, info.width)
        ok = reachable(dilate((grid >= 50) | (grid < 0), int(round(ROOM[1] / info.resolution))), cell(p['x'], p['y']))
        return [s for s in spots if any(ok[r, c] for r0, c0 in [cell(s[0], s[1])]
                                        for r in range(r0 - 1, r0 + 2) for c in range(c0 - 1, c0 + 2))]

    def wall_between(self, x, y, cx, cy):
        info, n = self.walls.info, int(math.hypot(cx - x, cy - y) / 0.01)
        for i in range(n + 1):
            gx = int((x + (cx - x) * i / n - info.origin.position.x) / info.resolution)
            gy = int((y + (cy - y) * i / n - info.origin.position.y) / info.resolution)
            if self.walls.data[gy * info.width + gx] >= 50:
                return True
        return False

    def drive(self, x, y, yaw):
        self.driving = True
        try:
            if self.m._send_goal(x, y, yaw):
                return True
            p = self.m._current_pose()         # close enough for lining up to correct the rest?
            return bool(p) and math.hypot(p['x'] - x, p['y'] - y) < 0.08 and abs(wrap(p['yaw'] - yaw)) < math.radians(12)
        finally:
            self.driving = False
            self.m.cmd_pub.publish(Twist())

    def dock_to(self, tag, crate, side, dist):
        """CrateDock for one side of a crate; a tag with the same ID elsewhere is ignored."""
        a = crate[2] + side
        fx, fy = crate[0] + HALF * math.cos(a), crate[1] + HALF * math.sin(a)
        t = self.m.tf_buffer.lookup_transform(ODOM, self.m.map_frame, rclpy.time.Time()).transform
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        near = (t.translation.x + math.cos(yaw) * fx - math.sin(yaw) * fy,
                t.translation.y + math.sin(yaw) * fx + math.cos(yaw) * fy)
        return CrateDock(self.m, self.m.tf_buffer, self.m.cmd_pub, tag, dist, near)

    def seen_at(self, dock, side):
        """Where the crate is (x, y, direction its odd side faces), from the side the dock has measured."""
        t = self.m.tf_buffer.lookup_transform(self.m.map_frame, ODOM, rclpy.time.Time()).transform
        yaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
        x, y, into = dock.face
        x, y = x + HALF * math.cos(into), y + HALF * math.sin(into)
        return (t.translation.x + math.cos(yaw) * x - math.sin(yaw) * y,
                t.translation.y + math.sin(yaw) * x + math.cos(yaw) * y, wrap(into + yaw + math.pi - side))

    def put_down_here(self):
        """Give up carrying: set the crate down where the robot stands and back away from it."""
        p = self.m._current_pose()
        self.fork('/forklift/lower')
        dock = CrateDock(self.m, self.m.tf_buffer, self.m.cmd_pub, 0)
        dock.face_ahead(PICK_STOP)
        dock.back_off(0.40)          # so there's room to pick it up again
        d = PICK_STOP + HALF
        return p['x'] + d * math.cos(p['yaw']), p['y'] + d * math.sin(p['yaw']), wrap(p['yaw'] + math.pi)

    def run_up(self, crate, spot, others):
        """way_room of the run-up from this spot to a green crate."""
        end = HALF + PICK_STOP
        return way_room(spot[0], spot[1], crate[0] - end * math.cos(spot[2]), crate[1] - end * math.sin(spot[2]), others)

    def pick_spots(self, odd):
        """Where to pick this green crate up from, best first: no other crate in the way."""
        crate, others = self.crates['green'][odd], [c for k, c in self.obstacles.items() if k != ('green', odd)]
        return [s for s in self.spots(crate, (0.0, math.pi), (0.40, 0.35, 0.30, 0.26))
                if self.run_up(crate, s, others) >= RUN_ROOM]

    def line_free(self, crate, side, until, body=BODY_ROOM):
        """Whether the walls leave the body room on the straight way in, from `until` m from the face."""
        wx, wy = self.wall_cells()
        a = crate[2] + side
        return all(np.min(np.hypot(wx - crate[0] - (HALF + d) * math.cos(a), wy - crate[1] - (HALF + d) * math.sin(a)),
                          initial=math.inf) >= body for d in np.linspace(PICK_STOP, until, 8))

    def side_ways(self, odd):
        """Ways to a green crate with something on the straight way in (robot, 2026-12-16: the post at the end of a wall):
        (x, y, yaw, where to turn into it, side, whether to turn around to leave), the least sideways first.
        Touching nothing if possible, else pushing a wall a little."""
        return self.ways_with(odd, BODY_ROOM) or self.ways_with(odd, LAST_ROOM)

    def ways_with(self, odd, body, anyway=False):
        crate, others = self.crates['green'][odd], [c for k, c in self.obstacles.items() if k != ('green', odd) and not anyway]
        (wx, wy), out = self.wall_cells(), []
        room = lambda px, py: float(np.min(np.hypot(wx - px, wy - py), initial=math.inf))
        for turn_at, side in ((d, side) for d in TURN_AT for side in (0.0, math.pi)):
            a = wrap(crate[2] + side)
            c, s = math.cos(a), math.sin(a)
            at = lambda d, off: (crate[0] + (HALF + d) * c - off * s, crate[1] + (HALF + d) * s + off * c)
            if (out and out[0][1][3] != turn_at) or not self.line_free(crate, side, turn_at, body):
                continue                         # the furthest from the crate that works
            tx, ty = at(turn_at, 0.0)
            for d in (0.45, 0.40, 0.35, 0.30):
                for off in (0.09, -0.09, 0.12, -0.12, 0.15, -0.15, 0.18, -0.18):
                    x, y = at(d, off)
                    if not self.m._room_at(x, y, ROOM[-1]) or self.wall_between(x, y, *at(0.02, 0.0)):
                        continue
                    leg, into = math.atan2(ty - y, tx - x), wrap(a + math.pi)
                    way = [(x + (tx - x) * i / 8, y + (ty - y) * i / 8) for i in range(9)]
                    if min(room(*p) for p in way) < body or way_room(x, y, tx, ty, others) < RUN_ROOM:
                        continue

                    def turns(to, reach, half):
                        """Whether what is `reach` m ahead and `half` m to both sides can turn there from `into`."""
                        sweep = [(tx + reach * math.cos(h) - w * math.sin(h), ty + reach * math.sin(h) + w * math.cos(h))
                                 for h in (into + wrap(to - into) * i / 12 for i in range(13)) for w in (-half, 0.0, half)]
                        return all(room(*p) >= 0.02 and all(math.dist(p, o[:2]) >= 0.08 for o in others) for p in sweep)
                    # The fork's tips on the way in, and the crate on it on the way out: its far corners
                    ahead = not turns(leg, 0.19, HALF)
                    if turns(leg, TIPS, 0.03) and (not ahead or turns(leg + math.pi, 0.19, HALF)):
                        fx, fy = at(0.0, 0.0)
                        out.append((abs(off) / d, (x, y, math.atan2(fy - y, fx - x), turn_at, side, ahead)))
        return [w for _, w in sorted(out)]

    def next_up(self, todo):
        """todo's first, unless picking up a green crate close to it keeps further from it than the other way round."""
        green, spots = self.crates['green'], {}

        def close(i, j):
            a, b = green[i], green[j]
            return math.dist(a[:2], b[:2]) < CLOSE and not self.wall_between(a[0], a[1], b[0], b[1])

        def room(i, j):
            if i not in spots:
                spots[i] = self.pick_spots(i) or self.side_ways(i)
            return self.run_up(green[i], spots[i][0], [green[j]]) if spots[i] else -1.0
        return safer_first(todo, close, room)

    def pick(self, odd, anyway=False):
        """'ok', 'blocked' (no room in front of it now) or 'failed'. anyway: even if it pushes a crate or a wall."""
        # First the straight ways with room to line up, and to back up for it
        spots = self.pick_spots(odd)
        ways = ([(s, False) for s in spots if self.line_free(self.crates['green'][odd], s[4], LINE_UP)][:3]
                or [(s, True) for s in self.side_ways(odd)[:2]]
                or [(s, False) for s in spots[:3]])
        if not ways and anyway:
            ways = ([(s, True) for s in self.ways_with(odd, 0.05, anyway)[:2]]
                    + [(s, False) for s in self.spots(self.crates['green'][odd], (0.0, math.pi), (0.40, 0.35, 0.30, 0.26))[:2]])
        if not ways:
            return 'blocked'
        measured = anyway
        while ways:
            (x, y, yaw, d, side, *ahead), beside = ways.pop(0)
            if not self.drive(x, y, yaw):
                continue
            crate = self.crates['green'][odd]
            dock = self.dock_to(odd, crate, side, d)
            if not measured and dock.see(8):     # the survey is a few degrees and cm off: too much beside a post
                measured = True
                crate = self.crates['green'][odd] = self.obstacles[('green', odd)] = self.seen_at(dock, side)
                if not self.line_free(crate, side, LINE_UP):
                    around = self.side_ways(odd)
                    if around or not self.line_free(crate, side, 0.20, LAST_ROOM):    # straight in would hit the wall
                        ways = [(s, True) for s in around[:2]]
                        continue
            if beside:
                self.log.info(f'Crate {odd}: a wall on the straight way in, turning into it {d * 100:.0f} cm from its face')
                if (self.fork('/forklift/lower') and dock.slip_in(PICK_STOP, d) and self.fork(self.up)
                        and dock.slip_out(d, *ahead)):
                    if not dock.still_there():
                        dock.leg.back_off(dock.leg.error()[0] + self.back_to_turn(odd, 0.0), further=True)
                        return 'ok'
                    self.log.warn(f'Crate {odd} is still on the floor')
                self.fork('/forklift/lower')
                continue
            if dock.pick(PICK_STOP, self.up):
                if dock.still_there():
                    self.log.warn(f'Crate {odd} is still on the floor')
                    self.fork('/forklift/lower')
                    return 'failed'
                at = dock.error()[0]
                back = self.back_to_turn(odd, at - PICK_STOP)
                if back > 0:
                    dock.back_off(at + back, further=True)
                elif back < 0:
                    dock.go_in(at + back)
                return 'ok'
            self.fork('/forklift/lower')
            if dock.face:
                dock.back_off(d)
        return 'failed'

    def back_to_turn(self, odd, forward):
        """How far straight back (m; negative: forward) the carried crate clears the walls in a turn, or has
        the most room."""
        p = self.m._current_pose()
        if not p:
            return 0.0
        wx, wy = self.wall_cells()
        others = [c for k, c in self.obstacles.items() if k != ('green', odd)]
        # Carried low, the crate sweeps 0.20 m around the robot: the others' middles have to be 0.27 m away
        return turning_spot(p['x'], p['y'], p['yaw'], wx, wy, others, forward, 0.19 if self.place == 'stack' else 0.27)

    def beside(self, red, side):
        """Where a crate pushed against this side of a red one stands."""
        a = red[2] + side
        return red[0] + 2 * HALF * math.cos(a), red[1] + 2 * HALF * math.sin(a), wrap(a)

    def keeps_room(self, odd, side, others):
        """Whether the other red crates can still be reached with this one placed on that side of its match."""
        before = self.m.map_msg
        self.obstacles[('green', odd)] = self.beside(self.crates['red'][odd], side)
        self.m.map_msg = self.grown_map()
        ok = all(self.spots(self.crates['red'][i], ANY_SIDE, TOUCH_FROM) for i in others)
        del self.obstacles[('green', odd)]
        self.m.map_msg = before
        return ok

    def push_back(self, x, y, yaw):
        """Set the carried crate down, drive into it and lift it again: all the way back and straight on the fork.
        False if the fork isn't up again."""
        ahead = PICK_STOP + HALF + RESEAT
        others = list(self.obstacles.values())
        if way_room(x, y, x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), others) < 2 * HALF + RESEAT:
            self.log.warn('A crate where this one would be set down: not pushing it back on the fork')
            return True
        dock = CrateDock(self.m, self.m.tf_buffer, self.m.cmd_pub, 0)
        if self.fork('/forklift/lower'):
            dock.face_ahead(RESEAT)
            dock.go_in(0.0)
        return self.fork(self.up)

    def put(self, odd, others):
        """Carry the crate to its red one and place it. Where it ended up: ('placed', pose) or ('failed', pose)."""
        red = self.crates['red'][odd]
        stack = self.place == 'stack'
        if stack:         # from any side: the prongs stay in the green one's slots, above the red one
            # Less room only if there's no way: a stack can narrow the only one (layout 7), and so can a 38 cm doorway
            for self.off_walls, self.off_stacks in (
                    (w, s) for w in (CARRY_EXTRA, 0.06, FORK_EXTRA) for s in (CARRY_EXTRA, CARRY_EXTRA / 2, 0.0)):
                self.publish_map()
                spots = self.spots(red, ANY_SIDE, (0.40, 0.35, 0.30))
                there = self.within_reach(spots)
                if there:
                    spots = there
                    break
        else:
            spots = self.spots(red, ANY_SIDE, TOUCH_FROM, TOUCH_STOP)
            good = {side: self.keeps_room(odd, side, others) for side in {s[4] for s in spots}}
            spots.sort(key=lambda s: not good[s[4]])
        for x, y, yaw, d, side in spots[:4]:
            if not self.drive(x, y, yaw):
                continue
            if stack and self.reseat and not self.push_back(x, y, yaw):
                break                            # fork not up: it would ram the red one
            tag = odd if side in (0.0, math.pi) else odd + 1
            dock = self.dock_to(tag, red, side, d)
            if stack:
                # Not that tag: it was turned since the mapping run, so the pair's other one (any side will do)
                for dock in (dock, self.dock_to(2 * odd + 1 - tag, red, side, d)):
                    if dock.run(PICK_STOP, allowed=LOOSE) and self.fork('/forklift/release'):
                        dock.face_ahead(PICK_STOP)   # straight out: along the red one's line would drag the crate
                        dock.back_off(d)
                        self.fork('/forklift/lower')
                        return 'placed', red
                    if dock.face:
                        break
            elif dock.run(TOUCH_STOP, gate=0.26) and self.fork('/forklift/lower'):
                dock.back_off(d)
                return 'placed', self.beside(red, side)
            if dock.face:
                dock.back_off(d)
            self.fork(self.up)
        self.log.error(f'Could not place crate {odd} (no room in front of the red one, or not lined up): setting it down')
        return 'failed', self.put_down_here()

    def move(self, odd, others, anyway):
        """Pick up a crate and place it: ('placed', 'blocked' or 'failed', where it is now)."""
        try:
            result = self.pick(odd, anyway)
            if result != 'ok':
                return result, self.crates['green'][odd]
            del self.obstacles[('green', odd)]
            self.carrying = True
            self.publish_map()
            return self.put(odd, others)
        except Exception as e:                   # one crate's trouble must not end the run for the others
            self.m.cmd_pub.publish(Twist())
            self.log.error(f'Crate {odd}: {type(e).__name__}: {e}')
            return 'failed', self.put_down_here() if self.carrying else self.crates['green'][odd]

    # ----------------------------------------------------------------- run
    def run(self):
        for p in self.problems:
            self.log.warn(f'Survey: {p}')
        # The red crate farthest from START first: one that's been placed at may block the way to those behind it
        todo = sorted((i for i in self.crates['green'] if i in self.crates['red']),
                      key=lambda i: -math.hypot(*self.crates['red'][i][:2]))
        if not todo:
            self.log.error('No pair of crates in the survey')
            return False
        # The arena looks nearly the same turned by 180 deg: the lidar alone often can't tell where it is
        if not self.m.recover_localization() or not self.m._capture_start() or not self.m._spin_wait(lambda: self.walls is not None, 10, '/map'):
            return False
        start, pairs, placed, blocked, anyway = time.monotonic(), len(todo), 0, 0, False
        while not self.fork('/forklift/lower'):  # nothing works without the fork
            if time.monotonic() - start > RUN_TIME:
                return False
            time.sleep(1.0)
        # Giving up scores nothing: none has room, then try anyway; one failed, then again after the others
        while todo and time.monotonic() - start < RUN_TIME:
            if blocked == len(todo):
                if anyway:
                    break                        # not even a place to stand
                blocked, anyway = 0, True
            odd = self.next_up(todo[:len(todo) - blocked])      # the blocked ones are at the end
            todo.remove(odd)
            self.log.info(f'Crate {odd}: picking up the green one')
            result, pose = self.move(odd, todo, anyway)
            if result == 'blocked':              # e.g. another crate in front: that one first
                self.log.info(f'Crate {odd}: no room in front of it now, later')
                todo.append(odd)
                blocked += 1
                continue
            blocked, anyway = 0, False
            self.carrying = False
            self.crates['green'][odd] = self.obstacles[('green', odd)] = pose
            self.publish_map()
            if result == 'placed':
                placed += 1
                self.log.info(f'Crate {odd}: placed ({self.place}), {time.monotonic() - start:.0f} s so far')
            else:
                self.log.warn(f'Crate {odd}: failed, trying again later')
                todo.append(odd)
        for odd in todo:
            self.log.error(f'Crate {odd}: not placed')
        self.log.info(f'{placed} of {pairs} crates placed ({self.place})')
        return placed == pairs
