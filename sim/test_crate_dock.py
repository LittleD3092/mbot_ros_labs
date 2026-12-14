"""Self-check for crate_dock on the fake MBot: python3 sim/test_crate_dock.py [runs] [fork_right, m]
(sourced workspace, its own ROS_DOMAIN_ID). Random starts ~0.35-0.55 m from a crate, up to 8 cm and
12 deg off the line; checks where the robot really ended up against the crate's face."""
import math, os, random, subprocess, sys, tempfile, time
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped

SIM, STOP = os.path.dirname(os.path.abspath(__file__)), 0.15
runs = int(sys.argv[1]) if len(sys.argv) > 1 else 10
right = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0     # the robot has to end up this far left
d = tempfile.mkdtemp()
open(f'{d}/w.pgm', 'wb').write(b'P5\n150 150\n255\n' + np.full((150, 150), 254, np.uint8).tobytes())
open(f'{d}/w.yaml', 'w').write('image: w.pgm\nresolution: 0.02\norigin: [-1.5, -1.5, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
open(f'{d}/b.yaml', 'w').write('boxes:\n  - {x: 0.0, y: 0.0, yaw: 180, faces: [1, 2, 1, 2]}\n')   # face 1 at x = -0.05
rclpy.init()
node = rclpy.create_node('dock_check')
pose = {}
node.create_subscription(PoseStamped, '/sim/true_pose', lambda m: pose.update(p=m.pose), 10)
rnd, bad = random.Random(1), 0
for i in range(runs):
    back, left, off = rnd.uniform(0.35, 0.55), rnd.uniform(-0.08, 0.08), math.radians(rnd.uniform(-12, 12))
    start = (-0.05 - back, left, off)
    robot = subprocess.Popen(['python3', f'{SIM}/fake_mbot.py', '--ros-args', '-p', f'map_yaml:={d}/w.yaml',
                              '-p', f'tags_yaml:={d}/b.yaml', '-p', f'seed:={i}', '-p', f'start_x:={start[0]:.4f}',
                              '-p', f'start_y:={start[1]:.4f}', '-p', f'start_theta:={start[2]:.4f}'],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        t = time.time()
        time.sleep(2)
        out = subprocess.run(['ros2', 'run', 'mbot_competition', 'crate_dock', '--ros-args', '-p', 'tag_id:=1',
                              '-p', f'stop:={STOP}', '-p', f'fork_right:={right}'], capture_output=True, text=True, timeout=90)
        t, log = time.time() - t - 2, out.stdout + out.stderr
        end = time.time() + 2           # past the poses queued while it drove
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        robot.kill()
    bumps = robot.stdout.read().count('BUMP')
    p = pose['p']                       # in the start's frame
    x = start[0] + math.cos(off) * p.position.x - math.sin(off) * p.position.y
    y = start[1] + math.sin(off) * p.position.x + math.cos(off) * p.position.y
    h = math.degrees(math.remainder(off + 2 * math.atan2(p.orientation.z, p.orientation.w), 2 * math.pi))
    ok = 'NOT DOCKED' not in log and 'DOCKED' in log and not bumps and \
        abs(y - right) < 0.015 and abs(h) < 4 and abs(-0.05 - x - STOP) < 0.015
    bad += not ok
    print(f'{"ok  " if ok else "FAIL"} start {back:.2f} m, {left * 100:+.1f} cm, {math.degrees(off):+.0f} deg -> '
          f'{(-0.05 - x) * 100:.1f} cm from the face, {y * 100:+.1f} cm, {h:+.1f} deg, '
          f'{log.count("Backing up")} retries, {t:.0f} s, {bumps} bumps', flush=True)
    if not ok:
        print(log[-600:])
print(f'{runs - bad} of {runs} ok')
sys.exit(bad > 0)
