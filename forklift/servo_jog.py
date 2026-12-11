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
  u / d   go to UP / DOWN in one move (full push, like a real lift)
  c       go to 2048, the middle of the range (only with the arm detached!)
  e       show the servo's error status (32 = overload; clear it with tests/reboot.py)
  q       quit (torque off)

Positions are 0-4095 for one turn (11.4 counts per degree). Position mode can't cross from
4095 to 0, so mount the arm with its whole travel well inside that range (around 2048).
"""
import sys
import time
import termios
import tty

from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
from mbot_servo_library.xseries_wrapper import *  # Servo, PortHandler, BAUDRATE

SPEED = 50  # slow while testing (XL330: 1-500)
UP, DOWN = 3580, 440   # measured: top 3601, pick-up height 434 (lift = larger number)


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
    servo.set_control_mode("position")
    servo.set_pos_ctl_speed(SPEED)

    def pos():
        # With torque off the servo counts whole turns (e.g. -1192 = 2904 - 4096); position
        # mode only takes 0-4095, so read positions modulo one turn.
        return servo.get_position() % 4096

    def hold(goal=None):
        # Torque on first, then the goal (as tests/position_control.py does): a goal written
        # while torque is off was ignored on the real servo (it stayed put after 'c').
        goal = pos() if goal is None else goal
        servo.enable_torque()
        servo.set_position(max(0, min(4095, goal)))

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
            elif k in "ud":
                hold(UP if k == "u" else DOWN)
                time.sleep(5.0)   # the whole travel at speed 50 takes ~4 s
            elif k == "c":
                hold(2048)
                time.sleep(3.0)   # up to ~180 deg at speed 50 (~69 deg/s)
            if k in "fhpwsWS+-udc":
                print(f"Position: {pos()}\r")
    finally:
        servo.disable_torque()
        port.closePort()
        close_GPIO()


if __name__ == "__main__":
    main()
