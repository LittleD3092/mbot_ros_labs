#!/usr/bin/env python3
"""fake_mbot with physics (MuJoCo), for Event 3: the crates can be pushed, forked, lifted, dropped
and stacked. Same topics as fake_mbot.py, plus the forklift services (/forklift/lift, /forklift/lower).
Logs what happens to each crate: PICKED UP, PUT DOWN, DROPPED, TOUCHING (50 points), STACKED (100).

  python3 sim/physics_mbot.py --ros-args -p map_yaml:=... -p tags_yaml:=... -p viewer:=true

Modelled: contact, friction and weight; wheels that push with limited force; a fork with limited
force; the lidar hitting a raised crate and the rack; the camera looking under a raised crate.
Not modelled: the robot tipping, rack and pinion teeth, the servo overheating.
"""
import math
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mujoco
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.task import Future
from std_srvs.srv import Trigger

import fake_camera
import fake_mbot
from fake_mbot_core import DiffDrive, wrap
from tag_images import tag_pngs

fake_mbot.RANGE_MIN = 0.15      # the real RPLIDAR A1 sees nothing closer

# ---- Crate, measured by hand except the mass (m, kg): a box on two panels with three beams between
CUBE, PALLET = 0.100, 0.018
DECK = 0.003                      # the top and the bottom panel, so the slots are 12 mm high, 3 mm off the floor
SIDE_BLOCK, MID_BLOCK = 0.012, 0.012   # widths of the beams: the slots are 32 mm wide
CRATE_MASS = 0.15                 # guess
# ---- Fork, from Rack v7_3.stl (prongs 28 mm wide, 16 mm apart, 5 mm thick, 75 mm long)
PLATE_X = (0.070, 0.085)          # robot frame. 0.085 measured with rack v4_3: check on v7
PRONG_LEN, PRONG_Y, PRONG_Z = 0.075, (0.008, 0.036), (0.003, 0.008)
# The rounded tips: (m from the tip, half width less than the prong's)
TIP = ((0.0003, 0.0076), (0.001, 0.0058), (0.002, 0.0041), (0.004, 0.0021), (0.006, 0.0009), (0.010, 0.0))
PLATE_HALF, POST_Y, RACK_H = 0.059, (-0.039, -0.020), 0.174
GROUND_GAP = 0.0005               # under the rack when it's all the way down: the prongs' upper side at ~8 mm
LIFT_SPEED, LIFT_FORCE = 0.028, 20.0    # m/s, as `speed` in forklift.yaml; guess: N
# ---- Robot
MASS, PUSH_FORCE, SIDE_FORCE, TURN_TORQUE = 1.5, 8.0, 15.0, 0.6   # guess: what the tyres hold
LIDAR_HEIGHT = fake_mbot.BASE_LINK_Z + fake_mbot.LIDAR_Z
CRATE_H = CUBE + PALLET


def wall_boxes(world):
    """The map's blocked cells as few rectangles (cx, cy, half x, half y)."""
    left, out = world.blocked.copy(), []
    for gy in range(world.h):
        for gx in np.flatnonzero(left[gy]):
            if not left[gy, gx]:
                continue
            x1 = gx
            while x1 < world.w and left[gy, x1]:
                x1 += 1
            y1 = gy + 1
            while y1 < world.h and left[y1, gx:x1].all():
                y1 += 1
            left[gy:y1, gx:x1] = False
            r = world.res
            out.append((world.ox + (gx + x1) / 2 * r, world.oy + (gy + y1) / 2 * r,
                        (x1 - gx) / 2 * r, (y1 - gy) / 2 * r))
    return out


def box(name, x, y, z, extra=''):
    """A box geom from its (min, max) on each axis."""
    c = [(a + b) / 2 for a, b in (x, y, z)]
    h = [(b - a) / 2 for a, b in (x, y, z)]
    return f'<geom name="{name}" type="box" pos="{c[0]} {c[1]} {c[2]}" size="{h[0]} {h[1]} {h[2]}" {extra}/>'


def prong(name, middle, half):
    """(mesh, geom): one prong with its rounded tip."""
    outline = [(PLATE_X[1], half)] + [(PLATE_X[1] + PRONG_LEN - back, half - less) for back, less in reversed(TIP)]
    v = ' '.join(f'{x} {middle + side * y} {GROUND_GAP + z}' for x, y in outline for side in (-1, 1) for z in PRONG_Z)
    return f'<mesh name="{name}" vertex="{v}"/>', f'<geom name="{name}" type="mesh" mesh="{name}" mass="0.02" group="2"/>'


def footprint_gap(a, b):
    """Gap (m) between two standing crates. (mj_geomDistance is mm off for nearly parallel boxes.)"""
    gaps = []
    for k in (a.yaw, a.yaw + math.pi / 2, b.yaw, b.yaw + math.pi / 2):
        half = sum(CUBE / 2 * (abs(math.cos(k - o.yaw)) + abs(math.sin(k - o.yaw))) for o in (a, b))
        gaps.append(abs(math.cos(k) * (a.x - b.x) + math.sin(k) * (a.y - b.y)) - half)
    return max(gaps)


def model_xml(world, boxes, prong_width):
    ids, pics = sorted({t for b in boxes for t, _ in b.tags}), tempfile.mkdtemp()
    tag_pngs(ids, pics)
    tags = ''.join(f'<texture name="tag{i}" type="2d" file="{pics}/tag{i}.png"/><material name="tag{i}" texture="tag{i}"/>' for i in ids)
    walls = ''.join(f'<geom name="wall{i}" type="box" pos="{x} {y} 0.1" size="{hx} {hy} 0.1" rgba="0.3 0.3 0.3 1"/>'
                    for i, (x, y, hx, hy) in enumerate(wall_boxes(world)) if world.near(x, y))
    crates = ''
    h = CUBE / 2
    for i, b in enumerate(boxes):
        # Slots run along the box's own x axis: the side facing yaw (odd tag) and the one opposite
        parts = [box(f'crate{i}_cube', (-h, h), (-h, h), (PALLET, PALLET + CUBE), f'mass="{CRATE_MASS * .85}" rgba="{"0.2 0.7 0.3" if b.movable else "0.8 0.25 0.2"} 1"'),
                 box(f'crate{i}_deck', (-h, h), (-h, h), (PALLET - DECK, PALLET), f'mass="{CRATE_MASS * .06}" rgba="0.8 0.6 0.3 1"'),
                 box(f'crate{i}_bottom', (-h, h), (-h, h), (0, DECK), f'mass="{CRATE_MASS * .06}" rgba="0.8 0.6 0.3 1"')]
        for k, y in enumerate(((-h, -h + SIDE_BLOCK), (-MID_BLOCK / 2, MID_BLOCK / 2), (h - SIDE_BLOCK, h))):
            parts.append(box(f'crate{i}_b{k}', (-h, h), y, (DECK, PALLET - DECK), f'mass="{CRATE_MASS * .01}" rgba="0.8 0.6 0.3 1"'))
        for tag, face in b.tags:                       # 9 cm printed tag; odd = the side with fork slots
            c, s = math.cos(face), math.sin(face)
            parts.append(f'<geom type="box" contype="0" conaffinity="0" mass="0" pos="{c * h} {s * h} {PALLET + h}" '
                         f'size="0.045 0.045 0.0005" xyaxes="{-s} {c} 0 0 0 1" material="tag{tag}"/>')
        crates += (f'<body name="crate{i}" pos="{b.x} {b.y} 0.0005" euler="0 0 {b.yaw}"><freejoint name="crate{i}"/>'
                   + ''.join(parts) + '</body>')
    g = GROUND_GAP
    meshes, prongs = zip(*(prong(n, side * sum(PRONG_Y) / 2, prong_width / 2) for n, side in (('fork_l', 1), ('fork_r', -1))))
    fork = ''.join((
        *prongs,
        box('fork_plate', PLATE_X, (-PLATE_HALF, PLATE_HALF), (g, g + 0.008), 'mass="0.02" group="2"'),
        box('fork_post', PLATE_X, POST_Y, (g, g + RACK_H), 'mass="0.04" group="2"')))
    return f"""<mujoco><compiler angle="radian"/>
<option timestep="0.002" cone="elliptic" impratio="10" integrator="implicitfast"/>
<default><geom friction="0.4 0.005 0.0001" solref="0.004 1"/></default>
<visual><headlight ambient="0.5 0.5 0.5"/><map znear="0.01"/><global offwidth="960" offheight="720"/></visual>
<asset>{tags}{''.join(meshes)}</asset>
<worldbody><light pos="0 0 3" dir="0 0 -1"/>
<geom name="floor" type="plane" size="10 10 0.1" rgba="0.85 0.85 0.82 1"/>{walls}{crates}
<body name="robot"><joint name="x" type="slide" axis="1 0 0"/><joint name="y" type="slide" axis="0 1 0"/>
<joint name="yaw" type="hinge" axis="0 0 1"/>
<geom name="chassis" type="box" pos="-0.015 0 0.085" size="0.08 0.075 0.065" mass="{MASS}" rgba="0.2 0.35 0.8 1"/>
<geom name="lidar" type="cylinder" contype="0" conaffinity="0" pos="0 0 {LIDAR_HEIGHT}" size="0.035 0.02" mass="0" rgba="0.1 0.1 0.1 1"/>
<body name="fork"><joint name="lift" type="slide" axis="0 0 1" damping="5"/>{fork}</body></body>
</worldbody>
<actuator><position name="lift" joint="lift" kp="3000" kv="60" forcerange="-{LIFT_FORCE} {LIFT_FORCE}"/></actuator>
</mujoco>"""


class PhysicsRobot(DiffDrive):
    """DiffDrive (commands, acceleration limits, odometry) whose motion comes from MuJoCo."""

    def __init__(self, old, world, boxes, prong_width):
        self.__dict__.update(old.__dict__)
        self.boxes = boxes
        world.near = lambda x, y: True
        self.m = mujoco.MjModel.from_xml_string(model_xml(world, boxes, prong_width))
        self.d = mujoco.MjData(self.m)
        self.adr = [self.m.joint(n).qposadr[0] for n in ('x', 'y', 'yaw')]
        self.dof = [self.m.joint(n).dofadr[0] for n in ('x', 'y', 'yaw')]
        self.lift_adr = self.m.joint('lift').qposadr[0]
        self.d.qpos[self.adr] = self.x, self.y, self.theta
        self.lift_goal, self.lift_cmd, self.left_over = 0.0, 0.0, 0.0
        self.names = [self.m.geom(i).name for i in range(self.m.ngeom)]
        self.parts = [[g for g, n in enumerate(self.names) if n.startswith(f'crate{i}_')] for i in range(len(boxes))]
        self.touch = set()
        mujoco.mj_forward(self.m, self.d)

    @property
    def lift(self):
        return float(self.d.qpos[self.lift_adr])

    def contacts(self):
        """Pairs of bodies touching: 'wall', 'floor', 'chassis', 'fork', 'crate<i>'."""
        def part(g):
            n = self.names[g]
            return n.split('_')[0] if n.startswith(('crate', 'fork')) else n.rstrip('0123456789')
        return {frozenset((part(c.geom1), part(c.geom2))) for c in self.d.contact[:self.d.ncon] if c.dist < 0}

    def step(self, dt, world=None, radius=0.0):
        self.v += np.clip(self.cmd_v - self.v, -self.max_accel * dt, self.max_accel * dt)
        self.w += np.clip(self.cmd_w - self.w, -self.max_alpha * dt, self.max_alpha * dt)
        self.left_over += dt
        self.touch = set()
        h = self.m.opt.timestep
        while self.left_over >= h:
            self.left_over -= h
            self.lift_cmd += float(np.clip(self.lift_goal - self.lift_cmd, -LIFT_SPEED * h, LIFT_SPEED * h))
            self.d.ctrl[0] = self.lift_cmd
            vx, vy, wz = self.d.qvel[self.dof]
            c, s = math.cos(self.d.qpos[self.adr[2]]), math.sin(self.d.qpos[self.adr[2]])
            ahead = np.clip(400 * (self.v - (c * vx + s * vy)), -PUSH_FORCE, PUSH_FORCE)   # tyres: limited push,
            side = np.clip(-400 * (-s * vx + c * vy), -SIDE_FORCE, SIDE_FORCE)             # hardly any side slip
            self.d.qfrc_applied[self.dof] = (c * ahead - s * side, s * ahead + c * side,
                                             np.clip(3 * (self.w - wz), -TURN_TORQUE, TURN_TORQUE))
            mujoco.mj_step(self.m, self.d)
            self.touch |= self.contacts()
        self.x, self.y = (float(self.d.qpos[a]) for a in self.adr[:2])
        self.theta = wrap(float(self.d.qpos[self.adr[2]]))
        held = self.held()
        hits = [p for p in ('chassis', 'fork', *(f'crate{i}' for i in held)) if frozenset((p, 'wall')) in self.touch]
        self.bumped, self.bumped_part = bool(hits), hits[0] if hits else None
        for i, b in enumerate(self.boxes):     # what the camera and lidar see
            q = self.d.body(f'crate{i}')
            R = q.xmat.reshape(3, 3)
            b.x, b.y, b.z = (float(v) for v in q.xpos)
            b.yaw, b.upright = math.atan2(R[1, 0], R[0, 0]), bool(R[2, 2] > math.cos(math.radians(10)))
        # Odometry: the wheels turn as commanded, also when the robot is held back
        v_o = self.v * self.v_scale + self.rng.normal(0.0, self.odom_v_noise * abs(self.v))
        w_o = self.w * self.w_scale + self.rng.normal(0.0, self.odom_w_noise * abs(self.w)) + self.gyro_bias
        th = self.oth + 0.5 * w_o * dt
        self.ox_ += v_o * math.cos(th) * dt
        self.oy_ += v_o * math.sin(th) * dt
        self.oth = wrap(self.oth + w_o * dt)
        self.odom_v, self.odom_w = v_o, w_o

    def held(self):
        """Crates resting on the fork and on nothing else."""
        return [i for i, b in enumerate(self.boxes) if frozenset(('fork', f'crate{i}')) in self.touch
                and not any(f'crate{i}' in t and t & {'floor', *(f'crate{j}' for j in range(len(self.boxes)) if j != i)}
                            for t in self.touch)]


class WithCrates:
    """The walls plus what sticks up into the lidar's plane: raised crates and the raised rack."""

    def __init__(self, world, robot):
        self.world, self.robot = world, robot

    def cast(self, x, y, angles, range_min, range_max):
        # From 0, not range_min: what is closer blocks the beam, and gives no reading
        r = self.world.cast(x, y, angles, 0.0, range_max)
        bot = self.robot
        rects = [(b.x, b.y, b.yaw, CUBE / 2, CUBE / 2) for b in bot.boxes
                 if getattr(b, 'z', 0.0) < LIDAR_HEIGHT < getattr(b, 'z', 0.0) + CRATE_H]
        if GROUND_GAP + bot.lift + RACK_H > LIDAR_HEIGHT:
            px, py = sum(PLATE_X) / 2, sum(POST_Y) / 2
            c, s = math.cos(bot.theta), math.sin(bot.theta)
            rects.append((bot.x + c * px - s * py, bot.y + s * px + c * py, bot.theta,
                          (PLATE_X[1] - PLATE_X[0]) / 2, (POST_Y[1] - POST_Y[0]) / 2))
        for cx, cy, yaw, hx, hy in rects:      # ray against a rotated rectangle
            c, s = math.cos(yaw), math.sin(yaw)
            ox, oy = c * (x - cx) + s * (y - cy), -s * (x - cx) + c * (y - cy)
            with np.errstate(divide='ignore', invalid='ignore'):
                dx, dy = np.cos(angles - yaw), np.sin(angles - yaw)
                tx, ty = np.sort([(-hx - ox) / dx, (hx - ox) / dx], axis=0), np.sort([(-hy - oy) / dy, (hy - oy) / dy], axis=0)
            near, far = np.maximum(tx[0], ty[0]), np.minimum(tx[1], ty[1])
            hit = (near <= far) & (near > 0)
            r[hit] = np.minimum(r[hit], near[hit])
        r[r < range_min] = np.inf
        return r


class PhysicsMBot(fake_mbot.FakeMBot):
    def __init__(self):
        super().__init__()
        # Fork heights (m), as in config/forklift.yaml: carry, above a crate, set down on a crate
        self.heights = {'lift': 0.095, 'raise': 0.139, 'release': 0.1245, 'lower': 0.0035}
        shift = self.declare_parameter('tag_shift', 0.0).value
        for b in self.boxes:
            b.movable, b.z, b.tag_shift = getattr(b, 'movable', True), 0.0, shift
        self.robot = PhysicsRobot(self.robot, self.world, self.boxes, self.declare_parameter('prong_width', PRONG_Y[1] - PRONG_Y[0]).value)
        self.solid.boxes_touching = lambda *_: []   # only walls count as a BUMP here
        self.waiting = None
        own = ReentrantCallbackGroup()   # in the default group, a waiting service stops the physics timer
        for name, height in self.heights.items():
            self.create_service(Trigger, f'/forklift/{name}', self.fork_service(height), callback_group=own)
        self.state, self.pairs = ['floor'] * len(self.boxes), {}
        self.viewer = None
        if self.declare_parameter('viewer', False).value:
            import mujoco.viewer
            self.viewer = mujoco.viewer.launch_passive(self.robot.m, self.robot.d, show_left_ui=False, show_right_ui=False)
            self.viewer.cam.lookat[:] = self.robot.x, self.robot.y, 0.05
            self.viewer.cam.distance, self.viewer.cam.elevation = 1.2, -30
        self.get_logger().info('Physics on (MuJoCo)')

    def fork_hides(self, corners):
        """The raised fork is in front of a part of the tag (corners in pixels)."""
        r, hit = self.robot, np.zeros(1, np.int32)
        x, y, th = fake_camera.camera_pose(r.x, r.y, r.theta)
        eye, fork = np.array([x, y, fake_camera.CAM_HEIGHT]), np.array([0, 0, 1, 0, 0, 0], np.uint8)   # geom group 2
        us, vs = zip(*corners)
        for u in np.linspace(min(us), max(us), 3):
            for v in np.linspace(min(vs), max(vs), 3):
                right, down = (u - fake_camera.CX) / fake_camera.FX, (v - fake_camera.CY) / fake_camera.FY
                ray = np.array([math.cos(th) + right * math.sin(th), math.sin(th) - right * math.cos(th), -down])
                if mujoco.mj_ray(r.m, r.d, eye, ray, fork, 1, -1, hit) >= 0:
                    return True
        return False

    def fork_service(self, height):
        async def go(_, response):            # rclpy only awaits real async functions, not lambdas
            return await self.move_fork(height, response)
        return go

    async def move_fork(self, height, response):
        """Like forklift_controller: answers once the fork is there, or after 8 s if it's stuck."""
        self.robot.lift_goal = height
        done = Future(executor=self.executor)   # so it wakes this callback
        self.waiting = (height, done, self.get_clock().now() + rclpy.duration.Duration(seconds=8))
        response.success = await done
        response.message = f'Fork at {self.robot.lift * 1000:.0f} mm' + ('' if response.success else ': stuck')
        return response

    def publish_scan(self, end_time):
        world, self.world = self.world, WithCrates(self.world, self.robot)
        try:
            super().publish_scan(end_time)
        finally:
            self.world = world

    def on_step(self):
        super().on_step()
        r = self.robot
        if self.waiting:
            goal, done, end = self.waiting
            if abs(r.lift - goal) < 0.002 or self.get_clock().now() > end:
                self.waiting = None
                done.set_result(bool(abs(r.lift - goal) < 0.002))
        if self.step_count % 10 == 0:
            self.watch_crates()
        if self.viewer and self.viewer.is_running():
            self.viewer.sync()

    def watch_crates(self):
        r, held = self.robot, self.robot.held()
        for i, b in enumerate(self.boxes):
            on = next((j for j, o in enumerate(self.boxes) if j != i and frozenset((f'crate{i}', f'crate{j}')) in r.touch
                       and b.z > o.z + CRATE_H - 0.01), None)
            if i in held and b.z > 0.005:
                new = 'fork'
            elif on is not None and frozenset(('fork', f'crate{i}')) not in r.touch:
                new = f'on {on}'
            elif b.z < 0.003:
                new = 'floor' if b.upright else 'fallen'
            else:
                continue                          # on its way
            old, self.state[i] = self.state[i], new
            if new == old:
                continue
            what = {'fork': f'PICKED UP ({b.z * 1000:.0f} mm)', 'fallen': 'FELL OVER',
                    'floor': 'DROPPED' if old == 'fork' and r.lift > 0.02 else 'PUT DOWN'}.get(new)
            if on is not None and new.startswith('on'):
                what = 'STACKED on its match (100 points)' if self.boxes[on].name == b.name else f'on the wrong crate {on}'
            self.get_logger().info(f'CRATE {i} ({b.name}): {what}')
        # Score of each pair as it stands now: stacked 100, touching (within 0.5 mm) 50
        for i, a in enumerate(self.boxes):
            for j in range(i):
                if a.name != self.boxes[j].name or any(frozenset(('fork', f'crate{k}')) in r.touch for k in (i, j)):
                    continue              # scored once the fork lets go
                gap = footprint_gap(a, self.boxes[j])
                points = 100 if f'on {j}' == self.state[i] or f'on {i}' == self.state[j] \
                    else 50 if gap < 0.0005 else 0
                if points != self.pairs.get(a.name, 0):
                    self.pairs[a.name] = points
                    self.get_logger().info(f'SCORE {sum(self.pairs.values())}: pair {a.name} now {points}' + (f' (gap {gap * 1000:.1f} mm)' if points < 100 else ''))


def main():
    rclpy.init()
    node = PhysicsMBot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
