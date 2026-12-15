#!/usr/bin/env python3
"""Pick up one crate, stack it on another, back off. Run on the MBot, in the sourced workspace:

    python3 stack_crate.py 5 7      # the crate showing tag 5, onto the one showing tag 7

Starts the lidar, the camera and the fork controller if they aren't running, and stops those again at
the end (their output: /tmp/stack_crate_*.log). Keep 50 cm free behind the robot. Ctrl-C stops the wheels.
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from mbot_competition.crate_dock import LOOSE, CrateDock
from mbot_competition.warehouse import PICK_STOP

BACK = 0.40   # m from a crate's face: where to put the robot, and how far it backs off
CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../mbot_competition/config/forklift.yaml')
PROGRAMS = {  # what shows that it runs: how to start it
    'lidar': ['ros2', 'launch', 'mbot_competition', 'hardware.launch.py'],
    'camera': ['ros2', 'launch', 'mbot_competition', 'vision.launch.py'],
    'fork': ['ros2', 'run', 'mbot_competition', 'forklift_controller', '--ros-args', '--params-file', CONFIG]}


def prepare(node, started):
    """Start what isn't running, into `started`. What is still missing then, or None."""
    heard = set()
    for name, kind, topic in (('lidar', LaserScan, '/scan'), ('camera', AprilTagDetectionArray, '/detections'),
                              ('wheels', Odometry, '/odom')):
        node.create_subscription(kind, topic, lambda _, name=name: heard.add(name), qos_profile_sensor_data)
    fork = node.create_client(Trigger, '/forklift/lower')

    def missing(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            if fork.service_is_ready():
                heard.add('fork')
            if len(heard) == 4:
                break
        return [name for name in (*PROGRAMS, 'wheels') if name not in heard]

    print('Checking what is running ...')
    for name in missing(3.0):
        if name in PROGRAMS:
            if name == 'fork':
                input('Push the fork all the way down: the controller takes that as 0. Enter: start it ')
            print(f'Starting the {name}')
            # Own session: Ctrl-C here must not stop the fork controller, which holds the crate up
            started[name] = subprocess.Popen(PROGRAMS[name], stdout=open(f'/tmp/stack_crate_{name}.log', 'w'),
                                             stderr=subprocess.STDOUT, start_new_session=True)
    left = missing(40.0)
    if 'wheels' in left:
        return "no /odom: press the control board's reset button, wait 10 s and try again"
    return f'no answer from: {", ".join(left)} (see /tmp/stack_crate_*.log)' if left else None


def stop(started):
    for p in started.values():
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            continue
        try:
            p.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def stack(node, tf, cmd, carried, lower):
    """What went wrong, or None."""
    input(f'Put the crate with tag {carried} {BACK * 100:.0f} cm ahead, its slots facing the robot. Enter: pick it up ')
    dock = CrateDock(node, tf, cmd, carried, BACK)
    if not dock.pick(PICK_STOP, '/forklift/raise'):
        return f'crate {carried} was not picked up'
    if dock.still_there():
        return f'crate {carried} is still on the floor'
    input(f'Put the crate with tag {lower} {BACK * 100:.0f} cm ahead, any side. Enter: stack crate {carried} on it ')
    dock = CrateDock(node, tf, cmd, lower, BACK)
    if not dock.run(PICK_STOP, allowed=LOOSE):
        return f'not lined up with crate {lower}; crate {carried} is still on the fork'
    if not dock.fork('/forklift/release'):
        return 'the fork did not set the crate down'
    dock.face_ahead(PICK_STOP)     # straight out, as warehouse.py does
    if not dock.back_off(BACK):
        return 'did not back off all the way'
    return None if dock.fork('/forklift/lower') else 'the fork did not go down'


def main():
    if len(sys.argv) != 3 or not all(a.isdigit() for a in sys.argv[1:]):
        sys.exit(__doc__)
    # rclpy's own Ctrl-C handler would shut ROS down before the wheels could be told to stop
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('stack_crate')
    tf = Buffer()
    TransformListener(tf, node)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    started, wrong = {}, 'an error'
    try:
        wrong = prepare(node, started) or stack(node, tf, cmd, *map(int, sys.argv[1:]))
    except KeyboardInterrupt:
        wrong = 'Ctrl-C'
    finally:
        cmd.publish(Twist())
        print(f'\nSTOPPED: {wrong}' if wrong else 'STACKED (check it: the robot only knows that every step ran)')
        try:
            if wrong and 'fork' in started:
                input('The fork lets go when this ends: hold the crate if one is up. Enter: end ')
        except (KeyboardInterrupt, EOFError):
            pass
        stop(started)
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(bool(wrong))


if __name__ == '__main__':
    main()
