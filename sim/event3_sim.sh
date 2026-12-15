#!/usr/bin/env bash
# Event 3 in the sim, the way it runs on the robot: a mapping run explores the arena and saves the map
# and every crate's place and IDs, then everything restarts for the scored run, with physics. Run from
# the workspace root in the sim container (make sim-e3 does).
#
#   sim/event3_sim.sh [PLACE] [LAYOUT]   stack (default) or touch; random crate layout no. LAYOUT
# Env: FRESH=1 map again even if sim_runs/event3[_layoutN] has a map of this arena; VIEW=false no windows.
#      START="x y theta" where the scored run starts (from START on the picture), instead of a random pose in
#      the red area; SEED=n repeatable random start.
set -m   # own process groups, so the mapping launch can be stopped with SIGINT
PLACE=${1:-stack} LAYOUT=$2 VIEW=${VIEW:-true}
OUT=$PWD/sim_runs/event3${LAYOUT:+_layout$LAYOUT}
mkdir -p "$OUT"
python3 sim/warehouse.py "$OUT/arena" $LAYOUT > /dev/null || exit 1

if [ -n "$FRESH" ] || [ ! -f "$OUT/map.yaml" ] || ! cmp -s "$OUT/arena/boxes.yaml" "$OUT/mapped_boxes.yaml" \
  || ! cmp -s "$OUT/arena/world.pgm" "$OUT/mapped_world.pgm"; then   # the arena changed: the map is stale
  echo "== Mapping run: exploring. The map and the crates go to $OUT"
  rm -f "$OUT/map.yaml" "$OUT/map.pgm" "$OUT/tags.yaml" "$OUT/mapping.log"   # an old log ends the wait below at once
  LOOK=$(python3 -c "import yaml; print(yaml.safe_load(open('mbot_competition/config/competition.yaml'))['event3']['look_first'])")
  # As event3_explore.launch.py, with the rack off the robot: the fork catches posts and crates when it turns
  ros2 launch sim/explore_sim.launch.py map:="$OUT/arena/world.yaml" tags:="$OUT/arena/boxes.yaml" tags_out:="$OUT/tags.yaml" \
    fork:=false tags_on_walls:=false boxes_per_pair:=2 keep_walls:=0.16 floor_first:=true look_first:="$LOOK" explore_time:=480.0 rviz:="$VIEW" rviz_config:="$OUT/arena/view.rviz" \
    > >(tee "$OUT/mapping.log") 2>&1 &
  L1=$!
  until grep -q 'Exploration complete' "$OUT/mapping.log" 2>/dev/null; do
    kill -0 $L1 2>/dev/null || { echo "The mapping run stopped before exploring was done"; exit 1; }
    sleep 2
  done
  ros2 run nav2_map_server map_saver_cli -f "$OUT/map" --free 0.196 --ros-args -p save_map_timeout:=20.0   # as event2.launch.py
  [ -f "$OUT/map.yaml" ] || { echo "The map was not saved: run it again"; kill -INT $L1; wait $L1; exit 1; }
  cp "$OUT/arena/boxes.yaml" "$OUT/mapped_boxes.yaml"
  cp "$OUT/arena/world.pgm" "$OUT/mapped_world.pgm"
  kill -INT $L1; wait $L1
  echo "== Mapping done: $(grep -c 'id:' "$OUT/tags.yaml") tags in $OUT/tags.yaml"
  ros2 run mbot_competition check_survey "$OUT/tags.yaml" || echo "== To map again: FRESH=1"
else
  echo "== Using the map and crates in $OUT (FRESH=1 to map again)"
fi

echo "== Scored run. Output also saved to $OUT/mission.log"
ros2 launch sim/warehouse_sim.launch.py place:="$PLACE" ${LAYOUT:+layout:="$LAYOUT"} ${START:+start:="$START"} ${SEED:+start_seed:="$SEED"} explored:="$OUT" viewer:="$VIEW" 2>&1 | tee "$OUT/mission.log"
