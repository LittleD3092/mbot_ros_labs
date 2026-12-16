#!/usr/bin/env bash
# Event 2 Level 2 or 3 in the sim, the way it runs on the robot: Level 1 explores and saves the
# map and tag survey, then everything restarts for the patrol (Level 2, from the start) or the
# recovery (Level 3, from START or a random free spot). Run from the workspace root in the sim
# container (make sim-e2l2 / make sim-e2l3 do).
#
#   sim/event2_sim.sh 2 [LAYOUT]     Level 1 (unless already done), then Level 2
#   sim/event2_sim.sh 3 [LAYOUT]     Level 1 (unless already done), then Level 3
# LAYOUT: a number, or photo: the competition's arena (sim/event2_photo.py)
# Env: PAPERS=walls (default) papers with random IDs on the walls; PAPERS=sides boxes with one side
#      showing (both: sim/wall_papers.py); PAPERS=boxes boxes with two IDs each;
#      FRESH=1 explore again even if sim_runs/event2[_layoutN][_PAPERS] has a Level 1 map;
#      START="x y theta" Level 3 start (world frame); SEED=n repeatable random Level 3 start.
set -m   # own process groups, so the Level 1 launch can be stopped with SIGINT
LEVEL=$1
LAYOUT=$2
PAPERS=${PAPERS:-walls}
[ "$LAYOUT" = photo ] && PAPERS=boxes   # it has its own
[ "$PAPERS" = boxes ] && PAPERS=
OUT=sim_runs/event2${LAYOUT:+_layout$LAYOUT}${PAPERS:+_$PAPERS}
mkdir -p "$OUT"

if [ -n "$LAYOUT" ]; then
  if [ "$LAYOUT" = photo ]; then python3 sim/event2_photo.py "$OUT/arena"
  else python3 sim/random_maze.py "$LAYOUT" "$OUT/arena"; fi > "$OUT/arena.txt"
  read -r X0 Y0 TH0 <<< "$(grep '^start:' "$OUT/arena.txt" | sed 's/[a-z:=]//g')"
  WORLD=$OUT/arena/world.yaml BOXES=$OUT/arena/boxes.yaml
else
  X0=0.0 Y0=0.0 TH0=0.0 WORLD=sim/worlds/event2.yaml BOXES=sim/worlds/event2_boxes.yaml
fi

if [ -n "$PAPERS" ]; then
  python3 sim/wall_papers.py "$WORLD" "$BOXES" "$PAPERS" "$X0" "$Y0" "${LAYOUT:-0}" > "$OUT/papers.yaml" || exit 1
  BOXES=$OUT/papers.yaml
fi

# A map made with other boxes (the arena generator changed) is stale: explore again
if [ -f "$OUT/map.yaml" ] && ! cmp -s "$BOXES" "$OUT/level1_boxes.yaml"; then
  echo "== The boxes changed since Level 1 in $OUT: exploring again"; FRESH=1
fi
if [ -n "$FRESH" ] || [ ! -f "$OUT/map.yaml" ]; then
  echo "== Level 1: exploring. The map and tag survey go to $OUT"
  rm -f "$OUT/map.yaml" "$OUT/map.pgm" "$OUT/tags.yaml" "$OUT/level1.log"   # an old log ends the wait below at once
  ros2 launch sim/explore_sim.launch.py map:="$WORLD" tags:="$BOXES" tags_out:="$PWD/$OUT/tags.yaml" \
    start_x:="$X0" start_y:="$Y0" start_theta:="$TH0" > >(tee "$OUT/level1.log") 2>&1 &
  L1=$!
  until grep -q 'Exploration complete' "$OUT/level1.log" 2>/dev/null; do
    kill -0 $L1 2>/dev/null || { echo "Level 1 stopped before exploring was done"; exit 1; }
    sleep 2
  done
  ros2 run nav2_map_server map_saver_cli -f "$OUT/map" --free 0.196 --ros-args -p save_map_timeout:=20.0 ||   # as event2.launch.py
    { echo "The Level 1 map was not saved"; kill -INT $L1; exit 1; }
  cp "$BOXES" "$OUT/level1_boxes.yaml"
  kill -INT $L1; wait $L1
  echo "== Level 1 done: $(grep -c . "$OUT/tags.yaml") lines of tags in $OUT/tags.yaml"
else
  echo "== Using the Level 1 map and tags in $OUT (FRESH=1 to explore again)"
fi

if [ "$LEVEL" = 3 ]; then
  if [ -z "$START" ]; then   # a random free spot, away from the start and the boxes
    START=$(python3 - "$WORLD" "$BOXES" "${SEED:--1}" "$X0" "$Y0" <<'PY'
import math, sys
import numpy as np
sys.path.insert(0, 'sim')
from fake_mbot_core import World
import fake_camera
world, boxes, seed, x0, y0 = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
w = World(world, unknown_is_wall=True)
b = fake_camera.SolidBoxes(w, fake_camera.load_boxes(boxes))
rng = np.random.default_rng(None if seed < 0 else seed)
for _ in range(100000):
    x, y = w.ox + rng.uniform(0, w.w * w.res), w.oy + rng.uniform(0, w.h * w.res)
    if math.hypot(x - x0, y - y0) > 0.8 and w.is_free(x, y) and not b.collides(x, y, 0.2) and \
            all(w.is_free(x + 0.2 * math.cos(a), y + 0.2 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 13)):
        print(f'{x:.2f} {y:.2f} {rng.uniform(-math.pi, math.pi):.2f}')
        break
PY
)
  fi
  read -r X Y TH <<< "$START"
  echo "== Level 3: the robot is placed at ($X, $Y, $TH) and has to find where it is"
  MODE=event2_recovery
else
  X=$X0 Y=$Y0 TH=$TH0
  echo "== Level 2: patrol from the start"
  MODE=event2_patrol
fi
echo "== Output also saved to $OUT/level$LEVEL.log"
ros2 launch sim/patrol_sim.launch.py run_dir:="$OUT" mode:=$MODE map:="$WORLD" tags:="$BOXES" \
  start_x:="$X" start_y:="$Y" start_theta:="$TH" frame_x:="$X0" frame_y:="$Y0" frame_theta:="$TH0" 2>&1 | tee "$OUT/level$LEVEL.log"
