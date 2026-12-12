# Forklift servo

The forklift is a rack and pinion: the servo turns a pinion that drives the rack (with the
fork) up and down a guide rail. 3D-printed parts: "Botlab 3D print" folder on the team's
Google Drive. The servo is a Dynamixel X-series (XL330 or XL430). The Pi talks to it
over its UART with the course's `mbot_servo_lib`. The MBot firmware (`mbot_firmware_ros`)
is not involved: its `SV` slots only power the servo.

`servo_jog.py` moves the servo by hand from the keyboard, to mount the fork and to find its
positions. Run it on the robot.

## One-time setup (on the robot)

1. Wiring (see the [servo guide](https://rob550-docs.github.io/docs/botlab/how-to-guide/mbot-servo-lib-guide.html)):
   servo power (red, black) to an `SV` slot on the control board; the UART board's
   blue, yellow and green to the Pi's RX, TX and CTL pins, and its white wire to 3V3 (pin 17).
2. Enable the Pi's UART: add to the end of `/boot/firmware/config.txt`

   ```
   [pi5]
   dtoverlay=uart0-pi5
   ```

   then `sudo usermod -a -G dialout $USER`, `sudo reboot`, and check that
   `ls /dev | grep ttyAMA` lists `ttyAMA0`.
3. Install the library: clone `mbot_servo_lib` from the class GitLab to `~`, then
   `cd ~/mbot_servo_lib && ./install.sh`.
4. Find the servo's ID (connect only this servo): `python3 ~/mbot_servo_lib/tests/check_servo_id.py`.

## servo_jog.py

```bash
python3 servo_jog.py [servo_id]      # default ID 1
```

| Key | Action |
|---|---|
| `f` | free: torque off, move the fork by hand |
| `p` | print the position |
| `h` | hold: torque on, where it is now |
| `w` / `s` | +10 / -10 counts (~1°) |
| `W` / `S` | +50 / -50 counts (~4°) |
| `+` / `-` | +200 / -200 counts (~18°) |
| `u` / `d` | go to `UP` / `DOWN` in one move (full push, like a real lift) |
| `c` | go to 2048, the middle of the range |
| `e` | show the servo's error status (`32` = overload) |
| `q` | quit (torque off) |

Positions are 0-4095 for one turn, about 11.4 counts per degree. `UP` and `DOWN` are set at
the top of the script. It runs the servo slowly (speed 50) while testing.

## Mounting: keep the travel away from 0/4095

**Mount the fork so that its whole travel, top to bottom, stays inside 0-4095 and never
crosses from 4095 to 0.** In position mode the servo can't cross that point: told to go
from one side of it to the other, it turns the long way round, through the mechanism.

The position at which the fork is attached decides this, so check it every time the fork
is put back on:

1. With the fork **off**, run `servo_jog.py` and set the servo to the mounting position
   (`c` for 2048, then `+`/`-`), then `q`. Choose it so the travel is centred on 2048: for
   the current fork, which travels ~3170 counts and is attached at its top, about **3600**.
2. Attach the fork without turning the shaft.
3. Press `f` and sweep the fork slowly from top to bottom by hand, pressing `p` every
   ~20°. The numbers must change **smoothly in one direction**. A jump from ~4000 to ~100
   (or back) means the travel crosses 0/4095: take the fork off and mount it again.
4. Note the top and bottom, and set `UP` / `DOWN` in the script ~20 counts inside them.
5. Make sure the horn is seated firmly and its screw is tight: reading the top a few times,
   across runs, should give the same number within ~±20. If it drifts, the fork is
   slipping on the shaft and the saved positions stop matching it.

## Current values (mount of 2026-12-10)

| | Position |
|---|---|
| Top (measured) | 3601 |
| Bottom, pick-up height (measured) | 434 |
| `UP` / `DOWN` (in the script) | 3580 / 440 |
| Direction | lift = larger number |

Remeasure after any re-mount.

## Known issues

- **The lift stalls (rack v4_3 / guide rail v4_3).** A full lift (`u`) from the bottom stopped
  at ~1020 (about 53° of the pinion's 278° travel) with an overload error. With a rack and
  pinion the load on the servo is about the same along the whole travel, so a stall at one
  point suggests friction or binding there (the rack catching in the guide rail). Rack and
  guide rail v5 are meant to fix it. Small steps stall sooner, because the servo pushes in
  proportion to how far it is from its goal.
- **Overload error** (`Hardware error occurred`, status `32`): the servo turns its torque
  off and ignores commands. Clear it with `python3 ~/mbot_servo_lib/tests/reboot.py` (ID in
  the file) or by unplugging its power; let it cool before trying again. Hold the fork:
  it can drop when torque goes off.
- **Torque on before the goal.** A goal written while torque is off was ignored: turning
  torque on reset it to the present position. `servo_jog.py` turns torque on first.
- **Positions with torque off count whole turns** (e.g. -1192 for 2904). `servo_jog.py`
  reads them modulo 4096.
