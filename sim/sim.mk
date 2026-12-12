# Included from the main Makefile (include sim/sim.mk).
# ---------------------------------------------------------------------------
# Simulation: fake MBot on the laptop (see sim/README.md).
# Own DDS domain, local-only discovery and no static peer, so nothing started
# here can talk to the real robot. Uses the same container name, so
# `make shell` opens more terminals in it.
SIM_MAP ?= final_map
SIM_FORK ?= false
SIM_DOCKER := docker run -it --rm --net=host \
  -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri \
  -e ROS_STATIC_PEERS= -e ROS_DOMAIN_ID=77 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --user $$(id -u):$$(id -g) -e HOME=/tmp \
  -v $(CURDIR):/ws -w /ws

.PHONY: sim-build sim sim-explore sim-e2l1 sim-initial-localization

sim-build: image
	$(SIM_DOCKER) $(IMAGE) bash -c 'colcon build --packages-up-to mbot_nav mbot_slam'

# Shell in the sim container; run nodes yourself (one per `make shell`).
sim: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) --name $(CONTAINER) $(IMAGE) bash -c '$(SHELL_INIT)'

# Everything at once: fake MBot + SLAM + planner + controller + explorer + RViz.
sim-explore: sim-build
	xhost +local: >/dev/null
	$(SIM_DOCKER) --name $(CONTAINER) $(IMAGE) bash -c 'source install/setup.bash && ros2 launch sim/explore_sim.launch.py map:=$(SIM_MAP) fork:=$(SIM_FORK)'

# Event 2 Level 1 (exploration): the same stack event2.launch.py starts in its default mode
# (mbot_nav exploration.launch.py: slam, navigation, controller, exploration_node), with the
# fake MBot instead of the hardware. Map: SIM_MAP=maze2. Ctrl-C to stop.
sim-e2l1: sim-explore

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
