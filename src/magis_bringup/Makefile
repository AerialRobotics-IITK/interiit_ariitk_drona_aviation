###############################################################################
# MagisV2 workspace commands: hardware firmware, SITL, Gazebo sims, ROS 2 dev.
#
# Lives in magis_bringup; the workspace root Makefile includes it (run make from the root).
#
#   make docker       build the image (ROS 2 Foxy + Gazebo 11)    make build   build the workspace
#   make dev          ROS 2 Foxy shell (workspace built and sourced), in Docker
#   make sim 4        Gazebo + 4 drones (SITL + magisros each), in Docker
#   make real FCU=... the same ROS interface on real Plutos over MSP (+ mocap)
#   (or start the pieces yourself from your own swarm manager: README section 4)
#   make fw           hardware firmware .hex          make flash   flash it
#   make help         everything else
###############################################################################

WS      := $(abspath $(dir $(firstword $(MAKEFILE_LIST))))
FW      ?= $(realpath $(WS)/src/MagisV2)
BOARD   ?= PRIMUS_X2_v1
IMAGE   ?= magis-sim:foxy
CONTEXT ?= default
MODEL   ?= magis_x2
GUI     ?= true
WORLD   ?= mocap_arena
DRIFT   ?= 1
HW      ?=
PLUGINS ?=
SPAWN   ?=
SHAPE   ?=
FCU     ?= tcp://192.168.4.1:23
MOCAP   ?= true
MAX_DRONES ?= 10
GPU     ?= auto
RUN_DIR ?= $(HOME)/.magis/sitl
ROS_DOMAIN_ID ?= 0
SERIAL_DEVICE ?= $(firstword $(wildcard /dev/ttyUSB*) /dev/ttyUSB0)

# Container builds go to their own dirs (Ubuntu 20.04 glibc != host glibc).
FW_FOXY_BUILD := $(FW)/Build/foxy
SITL_FOXY_BIN := $(FW_FOXY_BUILD)/SITL/magis_sitl

# colcon only sees these (src/MagisV2 is the firmware, not a ROS package)
COLCON_PATHS := src/magis_gazebo src/magisros src/magis_control src/magis_formation src/magis_bringup src/pluto_ros2_package

# "make sim 4" / "make sim-lite 3": a trailing number is the drone count
ifneq ($(filter sim sim-lite,$(firstword $(MAKECMDGOALS))),)
  N := $(word 2,$(MAKECMDGOALS))
  ifneq ($(N),)
    $(eval $(N):;@:)
  endif
endif
N := $(if $(N),$(N),1)
ifneq ($(filter sim sim-lite,$(firstword $(MAKECMDGOALS))),)
  ifneq ($(shell echo '$(N)' | grep -Eqx '[0-9]+' && [ $(N) -ge 1 ] && [ $(N) -le $(MAX_DRONES) ] && echo ok),ok)
    $(error drone count must be 1..$(MAX_DRONES), got '$(N)'  (e.g.  make $(firstword $(MAKECMDGOALS)) 4))
  endif
endif

ifeq ($(GPU),auto)
  GPU := $(if $(shell docker --context $(CONTEXT) info 2>/dev/null | grep -i 'runtimes:.*nvidia'),1,0)
endif

# -t only when attached to a terminal (scripts/CI run without one)
TTY := $(shell test -t 0 && echo -t)

DOCKER_RUN = docker --context $(CONTEXT) run --rm --init -i $(TTY) \
	--network host --ipc host \
	$(if $(filter 1,$(GPU)),--gpus all,) \
	-e DISPLAY=$(DISPLAY) -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
	--device /dev/dri \
	$(if $(filter 1,$(GPU)),-e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia,) \
	--user $$(id -u):$$(id -g) -e HOME=/home/magis \
	-e ROS_DOMAIN_ID=$(ROS_DOMAIN_ID) \
	-e MAGIS_WS=$(WS) -e MAGIS_FW=$(FW) -e MAGIS_SITL_BIN=$(SITL_FOXY_BIN) \
	-v $(WS):$(WS) -v $(FW):$(FW) -v $(RUN_DIR):/home/magis/.magis/sitl \
	-w $(WS)

.PHONY: sim formation formation-run real preview run help fw flash st-flash fw-clean sitl sitl-test sim-lite docker build dev shell stop clean clean-ws ws-check

help:
	@echo "MagisV2 workspace ($(WS))"
	@echo ""
	@echo "Hardware (host, ARM toolchain)"
	@echo "  make fw [BOARD=$(BOARD)]     build firmware .hex"
	@echo "  make flash                   flash over serial ($(SERIAL_DEVICE))"
	@echo "  make st-flash                flash with ST-Link"
	@echo ""
	@echo "SITL on the host (no Docker)"
	@echo "  make sitl                    build Build/SITL/magis_sitl"
	@echo "  make sitl-test               closed-loop flight test (built-in physics)"
	@echo "  make sim-lite [N]            N SITLs + built-in physics, no Gazebo (MSP 5761, 5771, ...)"
	@echo ""
	@echo "ROS 2 Foxy + Gazebo 11 (Docker image $(IMAGE))"
	@echo "  make docker                  build the image"
	@echo "  make build                   colcon build + container SITL build"
	@echo "  make sim [N] [GUI=false] [WORLD=$(WORLD)] [DRIFT=0] [HW=profile.yaml] [MODEL=$(MODEL)]"
	@echo "                               Gazebo + N = 1..$(MAX_DRONES) drones: SITL + magisros in /drone1../droneN,"
	@echo "                               magis_mocap -> /droneK/odom (world frame)"
	@echo "  make formation [SHAPE=circle|line] [SPAWN=\"x1,y1;x2,y2;...\"] [GUI=false] [PLOT=swarm|drone|both|none] [Z=direct|althold]"
	@echo "                               formation in simulation: asks the shape, the number of drones and"
	@echo "                               their start x,y (unless given), then Gazebo + drones fly it"
	@echo "  make dev                     shell with the workspace sourced (open as many as you like)"
	@echo ""
	@echo "Real drones (MSP over WiFi / serial, same ROS topics as sim)"
	@echo "  make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 [MOCAP=false]"
	@echo "                               magisros per drone (drone1, drone2, ... in FCU order)"
	@echo "                               + magis_mocap from /vrpn_mocap/droneK/pose"
	@echo "  make preview [MODEL=$(MODEL)]   render a model to $(RUN_DIR)/preview/ (iso, top, side)"
	@echo "  make run CMD=\"...\"           one command in a workspace container"
	@echo "  make stop                    stop all magis containers"
	@echo "  make clean-ws                remove colcon build/install/log"
	@echo ""
	@echo "Examples:  make sim 4      then in another terminal:  make dev"
	@echo "Your own swarm manager can start the same pieces itself: README section 4."

# ---- hardware --------------------------------------------------------------
fw:
	$(MAKE) -C $(FW) TARGET=$(BOARD)

flash:
	$(MAKE) -C $(FW) TARGET=$(BOARD) flash SERIAL_DEVICE=$(SERIAL_DEVICE)

st-flash:
	$(MAKE) -C $(FW) TARGET=$(BOARD) st-flash

fw-clean:
	$(MAKE) -C $(FW) TARGET=$(BOARD) clean

# ---- host SITL ---------------------------------------------------------------
sitl:
	$(MAKE) -C $(FW) TARGET=SITL -j$$(nproc)

sitl-test: sitl
	python3 -I $(FW)/tools/sitl_flight_test.py

sim-lite: sitl
	python3 -I $(FW)/tools/sim_magis.py --no-build -n $(N) --run-dir $(RUN_DIR)-lite

# ---- Docker / ROS 2 -------------------------------------------------------------
ws-check:
	@test -n "$(FW)" || (echo "firmware not found: link it with  ln -s ~/MagisV2 $(WS)/src/MagisV2"; exit 1)
	@docker --context $(CONTEXT) image inspect $(IMAGE) >/dev/null 2>&1 || (echo "image $(IMAGE) missing: run  make docker"; exit 1)
	@mkdir -p $(RUN_DIR)
	@xhost +local: >/dev/null 2>&1 || true

docker:
	docker --context $(CONTEXT) build -t $(IMAGE) \
		--build-arg USER_UID=$$(id -u) --build-arg USER_GID=$$(id -g) $(WS)/src/magis_bringup/docker

build: ws-check
	$(DOCKER_RUN) $(IMAGE) bash -c '\
		make -s -C $(FW) TARGET=SITL BUILD_DIR=$(FW_FOXY_BUILD) -j$$(nproc) && \
		colcon build --symlink-install --base-paths $(COLCON_PATHS) --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo'

sim: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py count:=$(N) max_count:=$(MAX_DRONES) gui:=$(GUI) world:=$(WORLD) model:=$(MODEL) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS)) $(if $(SPAWN),spawn:="$(SPAWN)")'

# formation in simulation: formation_sim.sh asks for SHAPE / SPAWN, then runs formation-run
formation:
	@bash $(WS)/src/magis_formation/scripts/formation_sim.sh "$(SHAPE)" "$(SPAWN)" "$(GUI)" "$(WS)"

formation-run: ws-check
	@test -f $(WS)/install/magis_formation/share/magis_formation/launch/formation_sim.launch.py -a -x $(SITL_FOXY_BIN) \
		|| $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_formation formation_sim.launch.py formation:=$(or $(SHAPE),circle) spawn:="$(SPAWN)" gui:=$(GUI) world:=$(WORLD) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(PLOT),error_plot:=$(PLOT)) $(if $(Z),z_mode:=$(Z))'

# real drones: one magisros per FCU url (drone1, drone2, ... in order) + mocap bridge
real: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-real --group-add dialout \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup real.launch.py fcu_urls:=$(FCU) mocap:=$(MOCAP) $(if $(PLUGINS),plugins:=$(PLUGINS)) $(ARGS)'

dev: ws-check
	$(DOCKER_RUN) --name magis-dev-$$$$ --hostname magis-dev --group-add dialout \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		test -f install/setup.bash || echo "workspace not built yet: run  make build  (or colcon build here)"; \
		exec bash --rcfile <(echo "source /opt/ros/foxy/setup.bash; source /usr/share/gazebo/setup.sh; \
		  test -f install/setup.bash && source install/setup.bash; \
		  alias cb=\"colcon build --symlink-install --base-paths $(COLCON_PATHS) && source install/setup.bash\"; \
		  PS1=\"(magis-foxy) \\w\\$$ \"; echo \"ROS 2 Foxy dev shell. cb = colcon build + source.\"")'

shell: dev

# render the drone model from three cameras (worlds/model_preview.world), headless
preview: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_gazebo preview_model.sh /home/magis/.magis/sitl/preview $(MODEL)'

# run one command in a workspace container, e.g.  make run CMD="ros2 topic list"
run: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(CMD)'

stop:
	-@docker --context $(CONTEXT) ps -q --filter name=magis- | xargs -r docker --context $(CONTEXT) stop

clean-ws:
	rm -rf $(WS)/build $(WS)/install $(WS)/log

clean: clean-ws
	$(MAKE) -C $(FW) TARGET=SITL clean
	rm -rf $(FW_FOXY_BUILD)
