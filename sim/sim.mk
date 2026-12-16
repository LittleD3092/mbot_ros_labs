# Included from the main Makefile (include sim/sim.mk).
# ---------------------------------------------------------------------------
# Simulation: fake MBot on the laptop (see sim/README.md).
# Own DDS domain, local-only discovery and no static peer, so nothing started
# here can talk to the real robot. Uses the same container name, so
# `make shell` opens more terminals in it.
SIM_MAP ?= final_map
SIM_FORK ?= false
# Random layout no. for sim-e2l1, sim-e2l2, sim-e2l3 and sim-e3 (empty: the real or the picture's one)
# ARENA=7, the old name for Event 2, still works
LAYOUT ?= $(ARENA)
SIM_DOCKER := docker run -it --rm --net=host \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri \
  -e ROS_STATIC_PEERS= -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --user $$(id -u):$$(id -g) -e HOME=/tmp \
  -v $(CURDIR):/ws -w /ws

.PHONY: sim-build sim sim-explore sim-e2l1 sim-e2l2 sim-e2l3 sim-e3 sim-initial-localization

sim-build: image
	$(SIM_DOCKER) $(IMAGE) bash -c 'colcon build --packages-up-to mbot_nav mbot_slam mbot_competition'

# Shell in the sim container; run nodes yourself (one per `make shell`).
sim: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) --name $(CONTAINER) $(IMAGE) bash -c '$(SHELL_INIT)'

# Everything at once: fake MBot + SLAM + planner + controller + explorer + RViz.
sim-explore: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) --name $(CONTAINER) $(IMAGE) bash -c 'source install/setup.bash && ros2 launch sim/explore_sim.launch.py map:=$(SIM_MAP) fork:=$(SIM_FORK)'

# Event 2 Level 1 (exploration): the same stack event2.launch.py starts in its default mode
# (slam, navigation, controller, exploration_node), with the fake MBot instead of the hardware,
# tag boxes and the simulated camera. RViz shows the boxes (tag faces green while the camera
# reads them) and the camera's view. Ctrl-C to stop.
#   make sim-e2l1               the real Event 2 arena (sim/worlds/event2) with 4 papers on the walls
#   make sim-e2l1 LAYOUT=photo  the competition's arena, from a photo (also for sim-e2l2 and sim-e2l3)
#   make sim-e2l1 LAYOUT=7      random layout 7 (sim/random_maze.py 7)
#   make sim-e2l1 PAPERS=boxes  4 boxes with two IDs each (PAPERS=sides: with a tag on one side)
PAPERS ?= walls
sim-e2l1: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) --name $(CONTAINER) $(IMAGE) bash -c 'source install/setup.bash && \
	  X=0.0 Y=0.0 TH=0.0 WORLD=sim/worlds/event2.yaml TAGS=sim/worlds/event2_boxes.yaml; \
	  if [ -n "$(LAYOUT)" ]; then \
	    read X Y TH <<< $$(python3 sim/$(if $(filter photo,$(LAYOUT)),event2_photo.py,random_maze.py $(LAYOUT)) /tmp/arena | grep "^start:" | sed "s/[a-z:=]//g"); \
	    WORLD=/tmp/arena/world.yaml TAGS=/tmp/arena/boxes.yaml; \
	  fi; \
	  if [ "$(PAPERS)" != boxes ] && [ "$(LAYOUT)" != photo ]; then \
	    python3 sim/wall_papers.py $$WORLD $$TAGS $(PAPERS) $$X $$Y $(or $(LAYOUT),0) > /tmp/papers.yaml || exit 1; \
	    TAGS=/tmp/papers.yaml; \
	  fi; \
	  ros2 launch sim/explore_sim.launch.py map:=$$WORLD tags:=$$TAGS start_x:=$$X start_y:=$$Y start_theta:=$$TH'

# Event 2 Levels 2 and 3, the way they run on the robot: Level 1 explores and saves the map and
# tag survey (sim_runs/event2/, or sim_runs/event2_layoutN/), then everything restarts with that
# map for the patrol (Level 2, from the start) or the recovery (Level 3, robot placed elsewhere).
# A Level 1 already saved there is reused; FRESH=1 explores again. RViz throughout. Ctrl-C to stop.
#   make sim-e2l2                       Level 2 in the Event 2 arena
#   make sim-e2l3                       Level 3 from a random free spot (SEED=n: repeatable)
#   make sim-e2l3 START="1.39 0.01 0.34"  Level 3 from this pose (world frame; a spot where the
#                                         lidar fits two places, so it turns to find a tag)
#   make sim-e2l2 LAYOUT=7               random layout 7 instead
#   make sim-e2l2 PAPERS=boxes          boxes with two IDs each instead of papers on the walls
#                                       (PAPERS=sides: boxes with a tag on one side)
sim-e2l2 sim-e2l3: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) -e FRESH=$(FRESH) -e PAPERS=$(PAPERS) -e START="$(START)" -e SEED=$(SEED) --name $(CONTAINER) $(IMAGE) \
	  bash -c 'source install/setup.bash && sim/event2_sim.sh $(subst sim-e2l,,$@) $(LAYOUT)'

# Event 3 with physics (MuJoCo), on the arena of the competition page's picture, the way it runs on the
# robot: first the mapping run (saved to sim_runs/event3/, or sim_runs/event3_layoutN/), then the
# scored run with that map. A map already saved there is reused; FRESH=1 maps again. The log says
# what really happened to the crates (PICKED UP, DROPPED, ..., SCORE). Ctrl-C to stop.
#   make sim-e3               stacking each crate on its match (100 points)
#   make sim-e3 PLACE=touch   pushing them together instead (50 points)
#   make sim-e3 LAYOUT=7      random crate positions and IDs no. 7, instead of the picture's
#   make sim-e3 SEED=3        the scored run starts at a random pose in the red area; SEED: repeatable
#   make sim-e3 START="1.4 0 1.57"  ... or at this one (m, rad, from the mapping run's START)
#   make sim-e3 CRATE=2       no mapping: only pick up one green crate, 0-3, from right in front of it
CRATE ?=
PLACE ?= stack
sim-e3: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) -e FRESH=$(FRESH) -e START="$(START)" -e SEED=$(SEED) --name $(CONTAINER) $(IMAGE) bash -c 'source install/setup.bash && \
	  $(if $(CRATE),ros2 launch sim/warehouse_sim.launch.py crate:=$(CRATE) $(if $(LAYOUT),layout:=$(LAYOUT)),sim/event3_sim.sh $(PLACE) $(LAYOUT))'

# Global (initial) localization on random mazes: each trial makes a new maze, starts the fake
# MBot at a random pose and checks the pose localization_node finds with no '2D Pose Estimate'.
#   make sim-initial-localization                     10 random mazes, summary at the end
#   make sim-initial-localization TRIALS=30 SEED=5    more trials, repeatable mazes
#   make sim-initial-localization VIEW=1 SEED=5 TRIAL=3  watch trial 3 of seed 5 in RViz (Ctrl-C)
# Own container and ROS domain (78), so it can run while `make sim` is open.
# Maps and logs: sim_runs/initial_localization/<seed>/trial_<n>/
TRIALS ?= 10
SEED ?=
VIEW ?=
TRIAL ?= 1
sim-initial-localization: sim-build
	xhost +local: >/dev/null
	$(subst ROS_DOMAIN_ID=77,ROS_DOMAIN_ID=78,$(SIM_DOCKER)) --name $(CONTAINER)-initloc $(IMAGE) bash -c \
	  'source install/setup.bash && python3 sim/initial_localization_test.py --trials $(TRIALS) \
	   $(if $(SEED),--seed $(SEED)) $(if $(VIEW),--view --trial $(TRIAL))'
