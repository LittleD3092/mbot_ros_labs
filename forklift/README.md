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
| `b` | the fork is all the way down now: count heights from here |
| `u` / `d` | after `b`: go to the full lift (135 mm) / the bottom in one move |
| `e` | show the servo's error status (`32` = overload) |
| `q` | quit (torque off) |

4096 counts are one turn (about 11.4 a degree). The script uses the servo's extended position
mode, where the count simply goes on past a turn, so the fork can be attached at any servo
position. It runs the servo slowly (speed 50) while testing.

## Pick up and stack, without the mission

`python3 stack_crate.py 5 7` picks up the crate showing tag 5, stacks it on the one showing tag 7 and
backs off. It starts the lidar, the camera and the fork controller itself if they aren't running, and
waits for Enter before each part. The workspace has to be sourced.

## After putting the rack back on

Nothing to write down or calibrate: heights are counted from the bottom.

1. Run `servo_jog.py`, press `f`, push the fork all the way down by hand, press `b`.
2. `u` lifts it to 135 mm, `d` brings it down. Once, measure the real height after `u`. If it's not
   135 mm, change `COUNTS_PER_MM` to its value x 135 / measured (Event 3's `forklift.yaml` has the
   same number). If the fork tries to go down, make it negative.
3. If the servo strains, skips or stops before that, press `f`: check the rack's teeth, not the script.

For Event 3 the fork must be all the way down when `event3.launch.py` starts.

## The old fork (v4_3, mount of 2026-12-10)

Travelled about 96 mm in 3140 counts (32.7 counts/mm), top 3601, bottom 434, lift = larger number.
