#!/usr/bin/env python3
"""Find the forklift servo's down and up positions. Run on the MBot (needs mbot_servo_lib).

    python3 servo_jog.py [servo_id]        # default ID 1

Keys:
  f       free: torque off, move the fork by hand (then press p to read the position)
  h       hold: torque on, holding where it is now
  p       print the position
  w / s   +10 / -10 counts (~1 deg), torque on (which way is up depends on the mounting)
  W / S   +50 / -50 counts (~4 deg)
  + / -   +200 / -200 counts (~18 deg): a bigger gap means a stronger push
  b       the fork is all the way DOWN now: count heights from here
  u / d   go to LIFT mm above the bottom / to the bottom in one move (after b)
  e       show the servo's error status (32 = overload; clear it with tests/reboot.py)
  q       quit (torque off)

4096 counts a turn. Extended position mode: the count goes on past a turn (the v7 pinion needs
~1.5 turns for the full lift), so it doesn't matter where in its turn the servo was mounted.
After b, no key goes below the bottom or more than TRAVEL mm above it.
"""
import sys
import time
import termios
import tty

from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
from mbot_servo_library.xseries_wrapper import *  # Servo, PortHandler, BAUDRATE

SPEED = 50  # slow while testing (XL330: 1-500)
COUNTS_PER_MM = 41.3   # 4096 / (18 gear teeth x 5.51 mm, rack v7_3). Negative if the fork goes up with smaller numbers
LIFT, TRAVEL = 127, 128   # mm above the bottom


def getch():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        return sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main():
    servo_id = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    initialize_GPIO()
    port = PortHandler("/dev/ttyAMA0")
    port.openPort()
    port.setBaudRate(BAUDRATE)
    time.sleep(1)
    servo = Servo(servo_id, port, GPIOPacketHandler())
    servo.disable_torque()
    servo.set_control_mode("extended_position")
    servo.set_pos_ctl_speed(SPEED)

    def pos():
        # Without an answer, get_position returns 0: moving from there could run the fork into its end
        p = servo.get_position()
        if p == 0:
            raise SystemExit("No position from the servo: check its power, wires and ID, then start again")
        return p

    bottom = None

    def height():
        return "" if bottom is None else f" = {(pos() - bottom) / COUNTS_PER_MM:.1f} mm above the bottom"

    def hold(goal=None):
        # Torque on first, then the goal (as tests/position_control.py does): a goal written
        # while torque is off was ignored on the real servo (it stayed put after 'c').
        goal = pos() if goal is None else goal
        servo.enable_torque()
        if bottom is not None:
            ends = sorted((bottom, bottom + round(TRAVEL * COUNTS_PER_MM)))
            goal = max(ends[0], min(ends[1], goal))
        servo.set_position(goal)

    print(__doc__)
    print(f"Torque is OFF. Position: {pos()}")
    try:
        while True:
            k = getch()
            if k in ("q", "\x03", "\x1b"):
                break
            elif k == "f":
                servo.disable_torque()
            elif k == "e":
                servo.look_error_info()
            elif k == "h":
                hold()
            elif k in "wsWS+-":
                step = {"w": 10, "s": -10, "W": 50, "S": -50, "+": 200, "-": -200}[k]
                hold(pos() + step)
                time.sleep(0.4 if abs(step) < 200 else 1.5)
            elif k == "b":
                bottom = pos()
            elif k in "ud":
                if bottom is None:
                    print("Lower the fork all the way and press b first\r")
                    continue
                hold(bottom + (round(LIFT * COUNTS_PER_MM) if k == "u" else 0))
                time.sleep(8.0)   # 1.5 turns at speed 50 (~69 deg/s)
            if k in "fhpwsWS+-udb":
                print(f"Position: {pos()}{height()}\r")
    finally:
        servo.disable_torque()
        port.closePort()
        close_GPIO()


if __name__ == "__main__":
    main()
