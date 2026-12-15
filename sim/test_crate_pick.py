"""Self-check, physics sim: picks up each green crate from starts up to 3 cm and 8 deg off.
python3 sim/test_crate_pick.py [runs] [tag glued on this far off, mm] [prong width, mm] (sourced workspace, its own ROS_DOMAIN_ID)."""
import math, os, random, re, subprocess, sys, tempfile, time
SIM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM)
import warehouse

runs, d = int(sys.argv[1]) if len(sys.argv) > 1 else 8, tempfile.mkdtemp()
shift, width = (float(a) / 1000 for a in (sys.argv[2:] + ['0', '28'][len(sys.argv[2:]):])[:2])
rnd, bad = random.Random(3), 0
for i in range(runs):
    warehouse.write(d, without=[1] if i % 4 == 0 else [])
    x, y, yaw, tag = warehouse.in_front(i % 4, rnd.uniform(0.0, 0.05))
    left, off = rnd.uniform(-0.03, 0.03), math.radians(rnd.uniform(-8, 8))
    x, y, yaw = x - left * math.sin(yaw), y + left * math.cos(yaw), yaw + off
    log = open(f'{d}/robot.log', 'w+')
    robot = subprocess.Popen(['python3', f'{SIM}/physics_mbot.py', '--ros-args', '-p', f'map_yaml:={d}/world.yaml',
                              '-p', f'tags_yaml:={d}/boxes.yaml', '-p', f'seed:={i}', '-p', f'start_x:={x:.4f}',
                              '-p', f'tag_shift:={shift * (-1) ** (i // 4)}', '-p', f'prong_width:={width}',
                              '-p', f'start_y:={y:.4f}', '-p', f'start_theta:={yaw:.4f}'], stdout=log, stderr=log)
    try:
        time.sleep(4)
        t = time.time()
        out = subprocess.run(['ros2', 'run', 'mbot_competition', 'crate_dock', '--ros-args', '-p', f'tag_id:={tag}',
                              '-p', 'pick:=true', '-p', f'back_to:={warehouse.ROOM[i % 4]}'], capture_output=True, text=True, timeout=120)
        t = time.time() - t
        time.sleep(2)                # does it stay on the fork?
    finally:
        robot.kill()
        robot.wait()
    log.seek(0)
    text, nav = log.read(), out.stdout + out.stderr
    crates = re.findall(r'CRATE (\d) \([\d/]+\): ([A-Z ]+)', text)
    ok = [(c, w.strip()) for c, w in crates] == [(str(i % 4), 'PICKED UP')] and 'BUMP' not in text \
        and 'NOT PICKED' not in nav and 'PICKED' in nav
    bad += not ok
    print(f'{"ok  " if ok else "FAIL"} crate {i % 4}: start {left * 100:+.1f} cm, {math.degrees(off):+.0f} deg -> '
          f'{crates}, {nav.count("Backing up")} retries, {text.count("BUMP")} bumps, {t:.0f} s', flush=True)
    if not ok:
        print('\n'.join((nav + text).strip().splitlines()[-14:]))
print(f'{runs - bad} of {runs} ok')
sys.exit(bad > 0)
