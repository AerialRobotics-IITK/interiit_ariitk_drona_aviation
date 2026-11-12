###############################################################################
# MagisV2 workspace commands: hardware firmware, SITL, Gazebo sims, ROS 2 dev.
#
# Lives in magis_bringup; the workspace root Makefile includes it (run make from the root).
#
#   make docker       build the ONE image (ROS 2 Humble + Gazebo 11 + Isaac ROS 3.2 AprilTag + RealSense)
#   make build        build the workspace          make dev   ROS 2 Humble shell (workspace sourced), in Docker
#   make sim_without_cam 4    Gazebo + 4 drones, Gazebo ground truth as odometry (no camera, no Isaac, no GPU needed)
#   make sim_with_camera 4    the same + overhead RealSense D435i + AprilTag on every drone + Isaac ROS (needs the GPU)
#   make apriltag             the REAL D435i + Isaac AprilTag, no drones: see where each tag is (bench test)
#   make real FCU=... the same ROS interface on real Plutos over MSP (+ mocap, or ODOM=apriltag: overhead camera)
#   (or start the pieces yourself from your own swarm manager: README section 4)
#   make fw           hardware firmware .hex          make flash   flash it
#   make help         everything else
###############################################################################

WS      := $(abspath $(dir $(firstword $(MAKEFILE_LIST))))
FW      ?= $(realpath $(WS)/src/MagisV2)
BOARD   ?= PRIMUS_X2_v1
IMAGE   ?= magis-sim:humble
# 1 = Isaac ROS 3.2 + RealSense in the image (CUDA base). 0 = sim-only image (plain ubuntu:22.04)
WITH_ISAAC ?= 1
CUDA_BASE  ?= nvidia/cuda:12.6.3-devel-ubuntu22.04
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
# overhead camera (Intel RealSense D435i), sim_with_camera / apriltag / real ODOM=apriltag
CAM_HEIGHT ?= 4.0
CAM_XY     ?=
CAM_YAW    ?=
DETECTOR   ?= isaac
# the Isaac AprilTag detector's compute backend (VPI). CPU is the default: measured in the simulator it gives sub-pixel corners
# (depth within 0.2 %) and 23 Hz; CUDA gives whole-pixel corners (depth 4 % too far) and drops detections (14-16 Hz, gaps > 0.3 s)
ISAAC_BACKENDS ?= CPU
# evaluation (make eval): scripted flight of N drones on the camera odometry, recorded against Gazebo's truth
EVAL_LAPS  ?= 2
EVAL_AMPL  ?= 0.35
EVAL_ALT   ?= 1.0
EVAL_DWELL ?= 0.6
EVAL_NAME  ?= $(shell date +%Y%m%d-%H%M%S)
DURATION   ?= 60
# controller test (make test-controller): CAMERA=1 flies it on the camera odometry, CONTROL_ARGS = magis_control launch arguments
CAMERA     ?= 0
EVAL_CHECK ?= 0
# make check: the camera test uses Isaac ROS when the GPU is available in Docker, else the OpenCV fallback
CHECK_DETECTOR ?= $(if $(filter 1,$(GPU)),isaac,cpu)
CHECK_DRONES   ?= 2
CONTROL_ARGS ?=
EVAL_RUN   ?= $(lastword $(sort $(wildcard $(RUN_DIR)/eval/*)))
# a path under ~/.magis/sitl or the workspace, as the container sees it
IN_CONTAINER = $(if $(filter $(abspath $(RUN_DIR))/%,$(abspath $(1))),/home/magis/.magis/sitl/$(patsubst $(abspath $(RUN_DIR))/%,%,$(abspath $(1))),$(abspath $(1)))
CAM_RES    ?= 1280x720x30
CAM_SERIAL ?=
TAG_SIZE   ?= 0.12
TAGS       ?= 1
ODOM       ?= mocap
# your camera pose calibration file (YAML: xyz, rpy of ceiling_cam_link in the world). Used when it exists; else CAM_HEIGHT.
CALIB      ?= $(RUN_DIR)/camera_calibration.yaml
CALIB_IN_CONTAINER = $(if $(filter $(abspath $(RUN_DIR))/%,$(abspath $(CALIB))),/home/magis/.magis/sitl/$(notdir $(CALIB)),$(abspath $(CALIB)))
GPU     ?= auto
RUN_DIR ?= $(HOME)/.magis/sitl
ROS_DOMAIN_ID ?= 0
SERIAL_DEVICE ?= $(firstword $(wildcard /dev/ttyUSB*) /dev/ttyUSB0)

# Container builds go to their own dirs (Ubuntu 22.04 glibc != host glibc).
FW_HUMBLE_BUILD := $(FW)/Build/humble
SITL_HUMBLE_BIN := $(FW_HUMBLE_BUILD)/SITL/magis_sitl

# colcon only sees these (src/MagisV2 is the firmware, not a ROS package)
COLCON_PATHS := src/magis_gazebo src/magisros src/magis_control src/magis_apriltag src/magis_formation src/magis_bringup src/pluto_ros2_package

# "make sim_with_camera 4" / "make sim-lite 3": a trailing number is the drone count
SIM_GOALS := sim sim_without_cam sim_with_camera sim_with_cam sim-lite eval eval-record
ifneq ($(filter $(SIM_GOALS),$(firstword $(MAKECMDGOALS))),)
  N := $(word 2,$(MAKECMDGOALS))
  ifneq ($(N),)
    $(eval $(N):;@:)
  endif
endif
N := $(if $(N),$(N),1)
ifneq ($(filter $(SIM_GOALS),$(firstword $(MAKECMDGOALS))),)
  ifneq ($(shell echo '$(N)' | grep -Eqx '[0-9]+' && [ $(N) -ge 1 ] && [ $(N) -le $(MAX_DRONES) ] && echo ok),ok)
    $(error drone count must be 1..$(MAX_DRONES), got '$(N)'  (e.g.  make $(firstword $(MAKECMDGOALS)) 4))
  endif
endif

# GPU for the container: the nvidia runtime, or CDI (nvidia-ctk cdi generate -> /etc/cdi/nvidia.yaml)
ifeq ($(GPU),auto)
  GPU := $(if $(or $(shell docker --context $(CONTEXT) info 2>/dev/null | grep -i 'runtimes:.*nvidia'),$(wildcard /etc/cdi/nvidia.yaml /var/run/cdi/nvidia.yaml)),1,0)
endif

# -t only when attached to a terminal (scripts/CI run without one)
TTY := $(shell test -t 0 && echo -t)

DOCKER_RUN = docker --context $(CONTEXT) run --rm --init -i $(TTY) \
	--network host --ipc host \
	$(if $(filter 1,$(GPU)),--gpus all,) \
	-e DISPLAY=$(DISPLAY) -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
	$(if $(wildcard /dev/dri),--device /dev/dri,) \
	$(if $(filter 1,$(GPU)),-e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia,) \
	--user $$(id -u):$$(id -g) -e HOME=/home/magis \
	-e ROS_DOMAIN_ID=$(ROS_DOMAIN_ID) \
	-e MAGIS_WS=$(WS) -e MAGIS_FW=$(FW) -e MAGIS_SITL_BIN=$(SITL_HUMBLE_BIN) \
	-v $(WS):$(WS) -v $(FW):$(FW) -v $(RUN_DIR):/home/magis/.magis/sitl \
	-w $(WS)

# The real RealSense on USB: hot-pluggable (cgroup rules for video4linux 81 and usb 189), udev for hotplug events
CAM_DEVICES = -v /dev/bus/usb:/dev/bus/usb -v /run/udev:/run/udev:ro \
	--device-cgroup-rule='c 81:* rmw' --device-cgroup-rule='c 189:* rmw' --group-add video --group-add plugdev

# the Isaac ROS part runs on the GPU only
NEED_GPU = @test "$(GPU)" = 1 -o "$(DETECTOR)" = cpu || { echo ""; \
	echo "This needs the NVIDIA GPU in Docker (Isaac ROS runs on CUDA) and none was found."; \
	echo "  - install nvidia-container-toolkit on the host, then:"; \
	echo "      sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker"; \
	echo "      (or CDI: sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml)"; \
	echo "  - check:  docker run --rm --gpus all $(IMAGE) nvidia-smi"; \
	echo "  - or force it with GPU=1 if you know it works."; \
	echo "  - without the GPU: DETECTOR=cpu uses an OpenCV detector instead of Isaac ROS (slower, less precise),"; \
	echo "    or make sim_without_cam (no camera at all)"; \
	echo ""; exit 1; }

.PHONY: sim formation formation-run sim_without_cam sim_with_camera sim_with_cam real apriltag camera-dump eval eval-record eval-report test-controller check test preview run help fw flash st-flash fw-clean sitl sitl-test sim-lite docker build dev shell stop clean clean-ws ws-check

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
	@echo "ROS 2 Humble + Gazebo 11 + Isaac ROS 3.2 (ONE Docker image $(IMAGE))"
	@echo "  make docker [WITH_ISAAC=0]   build the image (WITH_ISAAC=0: sim-only, no CUDA / Isaac / RealSense)"
	@echo "  make build                   colcon build + container SITL build"
	@echo "  make sim_without_cam [N] [GUI=false] [WORLD=$(WORLD)] [DRIFT=0] [HW=profile.yaml] [MODEL=$(MODEL)]"
	@echo "                               Gazebo + N = 1..$(MAX_DRONES) drones: SITL + magisros in /drone1../droneN,"
	@echo "                               FOR TESTING: odometry is Gazebo's ground truth only (published as /droneK/odom, /droneK/pose,"
	@echo "                               TF). No camera, no AprilTag, no Isaac ROS, no GPU needed. (make sim [N] is the same)"
	@echo "  make sim_with_camera [N] [CAM_HEIGHT=$(CAM_HEIGHT)] [CAM_RES=$(CAM_RES)] [CAM_XY=\"x y\"] [CAM_YAW=rad] [DETECTOR=cpu]"
	@echo "                               the same, but the odometry comes from a simulated overhead RealSense D435i"
	@echo "                               watching an AprilTag on every drone, through Isaac ROS (needs the GPU)"
	@echo "  make formation [SHAPE=circle|line] [SPAWN=\"x1,y1;x2,y2;...\"] [GUI=false] [PLOT=drone|both|none] [Z=direct|althold]"
	@echo "                               formation in simulation: asks the shape, the number of drones and"
	@echo "                               their start x,y (SHAPE / SPAWN skip the questions); see magis_formation/README.md"
	@echo "  make dev                     shell with the workspace sourced (open as many as you like)"
	@echo "  make test                    unit tests (magis_apriltag math, magis_control)"
	@echo ""
	@echo "The real overhead camera (Intel RealSense D435i on USB + Isaac ROS AprilTag), no drones needed"
	@echo "  make apriltag [TAGS=1] [CAM_HEIGHT=$(CAM_HEIGHT)] [CAM_RES=$(CAM_RES)] [CAM_SERIAL=...]"
	@echo "                               prints where each tag (id 1..TAGS) is in the world; /droneK/odom, TF"
	@echo "  make eval [N] [DETECTOR=cpu] [CAM_HEIGHT=4.0] [EVAL_LAPS=2]   evaluation: N drones fly laps on the camera odometry in Gazebo,"
	@echo "                               recorded against Gazebo's truth -> metrics + graphs in $(RUN_DIR)/eval/<time>/ (summary.md, *.png)"
	@echo "  make test-controller [CAMERA=1] [CONTROL_ARGS=\"max_tilt_deg:=8.0\"] [DRIFT=0]   closed-loop test of the cmd_pos / cmd_vel controller"
	@echo "                               on the real firmware, headless: steps, speed, braking, safety -> PASS/FAIL table + graph"
	@echo "  make check                   EVERYTHING, headless: unit tests, closed-loop controller test, camera pose estimation test:"
	@echo "                               one PASS / FAIL verdict (exit code), reports in $(RUN_DIR)/eval/check-*/"
	@echo "  make eval-record [N] [DURATION=60]   record camera odometry vs truth of a RUNNING sim_with_camera (you fly it)"
	@echo "  make eval-report [EVAL_RUN=dir]      (re)make the metrics and graphs of a recorded run (default: the newest)"
	@echo "  make camera-dump             (with make apriltag running) save the D435i factory calibration for the sim"
	@echo ""
	@echo "Real drones (MSP over WiFi / serial, same ROS topics as sim)"
	@echo "  make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 [MOCAP=false] [ODOM=apriltag CAM_HEIGHT=4.0]"
	@echo "                               magisros per drone (drone1, drone2, ... in FCU order)"
	@echo "                               + magis_mocap from /vrpn_mocap/droneK/pose (ODOM=mocap, default)"
	@echo "                               or the overhead D435i + Isaac AprilTag (ODOM=apriltag)"
	@echo "  make preview [MODEL=$(MODEL)]   render a model to $(RUN_DIR)/preview/ (iso, top, side)"
	@echo "  make run CMD=\"...\"           one command in a workspace container"
	@echo "  make stop                    stop all magis containers"
	@echo "  make clean-ws                remove colcon build/install/log"
	@echo ""
	@echo "Examples:  make sim_without_cam 4   or   make sim_with_camera 4     then in another terminal:  make dev"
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
		--build-arg WITH_ISAAC=$(WITH_ISAAC) \
		--build-arg BASE_IMAGE=$(if $(filter 1,$(WITH_ISAAC)),$(CUDA_BASE),ubuntu:22.04) \
		--build-arg USER_UID=$$(id -u) --build-arg USER_GID=$$(id -g) $(WS)/src/magis_bringup/docker

build: ws-check
	$(DOCKER_RUN) $(IMAGE) bash -c '\
		make -s -C $(FW) TARGET=SITL BUILD_DIR=$(FW_HUMBLE_BUILD) -j$$(nproc) && \
		py=$$(python3 -c "import sys; print(\"python%d.%d\" % sys.version_info[:2])") && \
		if grep -rhoE --include=CMakeCache.txt "python3\.[0-9]+" build 2>/dev/null | grep -qvFx "$$py"; then \
			echo "build/ was made with another Python than $$py (old Foxy/host build): cleaning build install log"; \
			rm -rf build install log; \
		fi && \
		colcon build --symlink-install --base-paths $(COLCON_PATHS) --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo'

# FOR TESTING: Gazebo + N drones, odometry = Gazebo ground truth only (magis_mocap source:=gazebo publishes
# /droneK/odom, /droneK/pose and TF). NO camera, NO AprilTag, NO Isaac ROS, NO GPU needed. odom_source is fixed to gazebo here.
sim_without_cam: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_HUMBLE_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py count:=$(N) max_count:=$(MAX_DRONES) gui:=$(GUI) world:=$(WORLD) model:=$(MODEL) odom_source:=gazebo drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS))'

# same + simulated overhead RealSense D435i + AprilTag on every drone + Isaac ROS: /droneK/odom comes from the camera
sim_with_camera: ws-check
	$(NEED_GPU)
	@test -f $(WS)/install/setup.bash -a -x $(SITL_HUMBLE_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py count:=$(N) max_count:=$(MAX_DRONES) gui:=$(GUI) world:=$(WORLD) model:=$(MODEL) odom_source:=apriltag detector:=$(DETECTOR) isaac_backends:=$(ISAAC_BACKENDS) camera_height:=$(CAM_HEIGHT) camera_res:=$(CAM_RES) $(if $(CAM_XY),camera_xy:="$(CAM_XY)") $(if $(CAM_YAW),camera_yaw:=$(CAM_YAW)) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS))'

sim_with_cam: sim_with_camera
sim: sim_without_cam

# formation in simulation: formation_sim.sh asks for SHAPE / SPAWN, then runs formation-run
formation:
	@bash $(WS)/src/magis_formation/scripts/formation_sim.sh "$(SHAPE)" "$(SPAWN)" "$(GUI)" "$(WS)"

formation-run: ws-check
	@test -f $(WS)/install/magis_formation/share/magis_formation/launch/formation_sim.launch.py -a -x $(SITL_HUMBLE_BIN) \
		|| $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_formation formation_sim.launch.py formation:=$(or $(SHAPE),circle) spawn:="$(SPAWN)" gui:=$(GUI) world:=$(WORLD) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(PLOT),error_plot:=$(PLOT)) $(if $(Z),z_mode:=$(Z))'

# real drones: one magisros per FCU url (drone1, drone2, ... in order) + odometry from mocap (default)
# or from the overhead RealSense D435i + Isaac AprilTag (ODOM=apriltag, needs the GPU and the camera on USB)
real: ws-check
	$(if $(filter apriltag,$(ODOM)),$(NEED_GPU))
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-real --group-add dialout $(if $(filter apriltag,$(ODOM)),$(CAM_DEVICES)) \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup real.launch.py fcu_urls:=$(FCU) mocap:=$(MOCAP) odom_source:=$(ODOM) detector:=$(DETECTOR) isaac_backends:=$(ISAAC_BACKENDS) camera_height:=$(CAM_HEIGHT) camera_res:=$(CAM_RES) tag_size:=$(TAG_SIZE) \
		$(if $(CAM_XY),camera_xy:="$(CAM_XY)") $(if $(CAM_YAW),camera_yaw:=$(CAM_YAW)) $(if $(CAM_SERIAL),camera_serial:=$(CAM_SERIAL)) \
		$(if $(wildcard $(CALIB)),camera_calibration:=$(CALIB_IN_CONTAINER)) \
		$(if $(PLUGINS),plugins:=$(PLUGINS)) $(ARGS)'

# the REAL D435i + Isaac AprilTag without any drone: prints where each tag is, publishes /droneK/odom + TF
apriltag: ws-check
	$(NEED_GPU)
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-apriltag $(CAM_DEVICES) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_apriltag apriltag.launch.py source:=realsense detector:=$(DETECTOR) backends:=$(ISAAC_BACKENDS) count:=$(TAGS) camera_height:=$(CAM_HEIGHT) resolution:=$(CAM_RES) tag_size:=$(TAG_SIZE) \
		$(if $(CAM_XY),camera_xy:="$(CAM_XY)") $(if $(CAM_YAW),camera_yaw:=$(CAM_YAW)) $(if $(CAM_SERIAL),serial_no:=$(CAM_SERIAL)) \
		$(if $(wildcard $(CALIB)),calibration_file:=$(CALIB_IN_CONTAINER)) $(ARGS)'

# save the real D435i's factory calibration for the simulated camera (make apriltag running in another terminal)
camera-dump: ws-check
	$(DOCKER_RUN) --name magis-dump-$$$$ $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 run magis_apriltag camera_info_dump --ros-args -p output:=$(WS)/src/magis_apriltag/config/d435i.yaml'

# unit tests (no GPU, no Gazebo needed)
test: ws-check
	$(DOCKER_RUN) --name magis-test-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		python3 -m pytest -q src/magis_apriltag/test src/magis_control/test src/magisros/magisros/test'

dev: ws-check
	$(DOCKER_RUN) --name magis-dev-$$$$ --hostname magis-dev --group-add dialout $(CAM_DEVICES) \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		test -f install/setup.bash || echo "workspace not built yet: run  make build  (or colcon build here)"; \
		exec bash --rcfile <(echo "source /opt/ros/humble/setup.bash; source /usr/share/gazebo/setup.sh; \
		  test -f install/setup.bash && source install/setup.bash; \
		  alias cb=\"colcon build --symlink-install --base-paths $(COLCON_PATHS) && source install/setup.bash\"; \
		  PS1=\"(magis-humble) \\w\\$$ \"; echo \"ROS 2 Humble dev shell. cb = colcon build + source.\"")'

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
	rm -rf $(FW_HUMBLE_BUILD)

# ---- evaluation: camera odometry against Gazebo's ground truth ---------------------------------------------
# one command: sim with the camera (headless), controllers, scripted flight, recorder, report
eval: ws-check
	$(NEED_GPU)
	@test -f $(WS)/install/setup.bash -a -x $(SITL_HUMBLE_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-eval $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 run magis_apriltag eval_run --count $(N) --detector $(DETECTOR) --isaac-backends $(ISAAC_BACKENDS) --camera-height $(CAM_HEIGHT) --camera-res $(CAM_RES) \
		$(if $(CAM_XY),--camera-xy "$(CAM_XY)") $(if $(CAM_YAW),--camera-yaw $(CAM_YAW)) $(if $(HW),--hw $(abspath $(HW))) \
		--laps $(EVAL_LAPS) --amplitude $(EVAL_AMPL) --altitude $(EVAL_ALT) --dwell $(EVAL_DWELL) $(if $(filter 1 true yes,$(EVAL_CHECK)),--check) --out /home/magis/.magis/sitl/eval/$(EVAL_NAME)'
	@echo "results: $(RUN_DIR)/eval/$(EVAL_NAME)   (summary.md and the graphs)"

# record a running simulation (start make sim_with_camera in another terminal and fly it yourself)
eval-record: ws-check
	$(DOCKER_RUN) --name magis-evalrec-$$$$ $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 run magis_apriltag eval_record --ros-args -p count:=$(N) -p duration:=$(DURATION) -p use_sim_time:=true \
		-p camera_xyz:="[$(or $(word 1,$(CAM_XY)),0.0), $(or $(word 2,$(CAM_XY)),0.0), $(CAM_HEIGHT)]" -p detector:=$(DETECTOR) \
		-p output:=/home/magis/.magis/sitl/eval/$(EVAL_NAME)'
	@echo "recorded: $(RUN_DIR)/eval/$(EVAL_NAME)   ->  make eval-report EVAL_RUN=$(RUN_DIR)/eval/$(EVAL_NAME)"

eval-report: ws-check
	@test -n "$(EVAL_RUN)" || { echo "no recorded run in $(RUN_DIR)/eval: run  make eval  first"; exit 1; }
	$(DOCKER_RUN) --name magis-evalrep-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_apriltag eval_report $(call IN_CONTAINER,$(EVAL_RUN))'
	@echo "report: $(EVAL_RUN)"

# closed-loop test of the position / velocity controller (cmd_pos, cmd_vel) on the real firmware in Gazebo, headless.
# odometry from Gazebo by default; CAMERA=1: from the overhead camera pipeline (DETECTOR=cpu without the GPU).
test-controller: ws-check
	$(if $(filter 1 true yes,$(CAMERA)),$(NEED_GPU))
	@test -f $(WS)/install/setup.bash -a -x $(SITL_HUMBLE_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-ctest $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 run magis_apriltag eval_controller --odom $(if $(filter 1 true yes,$(CAMERA)),camera,gazebo) --detector $(DETECTOR) --camera-height $(CAM_HEIGHT) \
		$(if $(CONTROL_ARGS),--control-args "$(CONTROL_ARGS)") $(if $(filter 0 false no off,$(DRIFT)),--no-drift) \
		--out /home/magis/.magis/sitl/eval/controller-$(EVAL_NAME)'
	@echo "report: $(RUN_DIR)/eval/controller-$(EVAL_NAME)   (controller_report.md, controller_steps.png)"

# the whole repository, headless: unit tests (all packages), the closed-loop controller test on the real firmware (cmd_pos and
# cmd_vel), and the camera pose estimation against Gazebo's truth. Runs all three even if one fails; exit code 1 if any did.
# CHECK_DETECTOR: isaac with the GPU, else cpu (OpenCV). CHECK_DRONES drones in the camera test.
check: ws-check
	@rc=0; stamp=$(EVAL_NAME); \
	echo "=== 1/3 unit tests"; $(MAKE) --no-print-directory test || rc=1; \
	echo "=== 2/3 closed-loop controller test (cmd_pos, cmd_vel), odometry from Gazebo"; \
	$(MAKE) --no-print-directory test-controller EVAL_NAME=check-$$stamp-controller || rc=1; \
	echo "=== 3/3 camera pose estimation vs Gazebo truth ($(CHECK_DRONES) drones, detector $(CHECK_DETECTOR))"; \
	$(MAKE) --no-print-directory eval $(CHECK_DRONES) DETECTOR=$(CHECK_DETECTOR) EVAL_CHECK=1 EVAL_NAME=check-$$stamp-camera || rc=1; \
	if [ $$rc = 0 ]; then echo "=== CHECK PASSED"; else echo "=== CHECK FAILED (see the reports above)"; fi; exit $$rc
