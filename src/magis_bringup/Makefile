###############################################################################
# MagisV2 workspace commands: hardware firmware, SITL, Gazebo sims, ROS 2 dev.
#
# Lives in magis_bringup; the workspace root Makefile includes it (run make from the root).
#
#   make docker       build the image (ROS 2 Foxy + Gazebo 11)    make build   build the workspace
#   make dev          ROS 2 Foxy shell (workspace built and sourced), in Docker
#   make sim 4        Gazebo + 4 drones (SITL + magisros each), in Docker
#   make sim_aruco 2 the same with two Gazebo cameras + ArUco markers: odometry from the cameras
#   make real FCU=... the same ROS interface on real Plutos over MSP (+ mocap), starts the C920x cameras if present
#   make aruco        ArUco detection + EKF on the real cameras: /droneK/odom_in (run next to make real)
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
FCU     ?= tcp://192.168.4.1:23
MOCAP   ?= true
MAX_DRONES ?= 10
GPU     ?= auto
RUN_DIR ?= $(HOME)/.magis/sitl
ROS_DOMAIN_ID ?= 0
# ArUco camera tracking (magis_aruco)
MARKER_CM  ?= 5
MARKER_DICT ?= 3x3
CAM_FPS    ?= 30
ODOM       ?= aruco
# Two simulation methods, BOTH with the calibrated camera (the fitted real lens and the calibrated roof pose,
# src/magis_aruco/config/camera_error_c920.yaml, evaluations/realism/REPORT.md):
#   make sim_aruco        IDEAL: Gazebo's sharp, noise-free picture; the EKF is told the exact lens and pose (the previous method)
#   make sim_aruco_real   REAL:  the picture of the real C920x (motion blur, softness, noise, dropped frames, latency) and a lens / pose as a
#                         calibration gives them; detector and EKF in their real-mode configuration
# CAM_PROFILE picks the profile: ideal (sim_aruco) | real_calibrated (sim_aruco_real) | real_uncalibrated (the real camera as `make aruco` runs it today
# without `make aruco_calib`: nominal lens and the calibration output's nominal-lens pose).  make sim_aruco_real CAM_PROFILE=real_uncalibrated
CAM_PROFILE ?= real_calibrated
sim_aruco sim_aruco_check sim_aruco_formation_check: CAM_PROFILE := ideal
sim_aruco_formation_check sim_aruco_real_formation_check: PATTERN := formation
ARUCO_WORLD ?= $(if $(filter ideal,$(CAM_PROFILE)),aruco_room,aruco_room_real)
# Spawn grid and flight-pattern centre of the camera simulation: the middle of what the CALIBRATED roof camera sees at 1 m flight height. It looks
# 6 deg off vertical (toward -x, +y) and its principal point is 30 px above the image centre, so at 1 m it only sees y > -0.45: (0,0) loses drones.
SPAWN      ?= -0.08,0.23
comma      := ,
# The real camera blurs a moving marker (effective exposure ~27 ms, measured on real recordings): above ~0.3-0.4 m/s the marker is lost (the real roof
# recording loses it 22-34 % of the time above 0.5 m/s). The REAL-camera checks therefore fly the controller slower than its Gazebo-truth defaults.
CONTROL_ARGS ?= $(if $(filter ideal,$(CAM_PROFILE)),,max_vel_xy:=0.25 max_accel_xy:=0.6)
# the slow controller needs longer to reach the next shape (circle -> line is the longest move)
FLIGHT_ARGS ?= $(if $(filter formation,$(PATTERN)),$(if $(filter ideal,$(CAM_PROFILE)),,-p hold_s:=14.0 -p settle_s:=10.0))
CAM1       ?= /dev/cam1
CAM_W      ?= 1920
CAM_H      ?= 1080
CAM2       ?= none
CAMERAS    ?= auto
MOCAP_SOURCE ?=
CAM_DIR    ?= $(HOME)/.magis/cameras
EVAL_DIR   ?= $(HOME)/.magis/aruco_eval
SERIAL_DEVICE ?= $(firstword $(wildcard /dev/ttyUSB*) /dev/ttyUSB0)

# Container builds go to their own dirs (Ubuntu 20.04 glibc != host glibc).
FW_FOXY_BUILD := $(FW)/Build/foxy
SITL_FOXY_BIN := $(FW_FOXY_BUILD)/SITL/magis_sitl

# colcon only sees these (src/MagisV2 is the firmware, not a ROS package)
COLCON_PATHS := src/magis_gazebo src/magisros src/magis_control src/magis_aruco_msgs src/magis_aruco src/magis_mocap_udp src/magis_bringup src/pluto_ros2_package

# "make sim 4" / "make sim_aruco 2" / "make sim-lite 3": a trailing number is the drone count
COUNT_GOALS := sim sim-lite sim_aruco sim_aruco_check sim_aruco_real sim_aruco_real_check sim_aruco_formation_check sim_aruco_real_formation_check aruco mocap mocap_record
ifneq ($(filter $(COUNT_GOALS),$(firstword $(MAKECMDGOALS))),)
  N := $(word 2,$(MAKECMDGOALS))
  ifneq ($(N),)
    $(eval $(N):;@:)
  endif
endif
N := $(if $(N),$(N),$(if $(filter sim_aruco sim_aruco_real,$(firstword $(MAKECMDGOALS))),4,1))
ifneq ($(filter $(COUNT_GOALS),$(firstword $(MAKECMDGOALS))),)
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
	$(if $(wildcard /dev/dri),--device /dev/dri,) \
	$(if $(filter 1,$(GPU)),-e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia,) \
	--user $$(id -u):$$(id -g) -e HOME=/home/magis \
	-e ROS_DOMAIN_ID=$(ROS_DOMAIN_ID) \
	-e MAGIS_WS=$(WS) -e MAGIS_FW=$(FW) -e MAGIS_SITL_BIN=$(SITL_FOXY_BIN) \
	-v $(WS):$(WS) -v $(FW):$(FW) -v $(RUN_DIR):/home/magis/.magis/sitl \
	-v $(CAM_DIR):/home/magis/.magis/cameras -v $(EVAL_DIR):/home/magis/.magis/aruco_eval \
	-w $(WS)

.PHONY: sim real preview run help fw flash st-flash fw-clean sitl sitl-test sim-lite docker build dev shell stop clean clean-ws ws-check sim_aruco sim_aruco_check sim_aruco_real sim_aruco_real_check aruco aruco_selftest aruco_eval aruco_extrinsics aruco_calib aruco_plot aruco_zero aruco_textures test mocap mocap_record mocap_extrinsics mocap_compare mocap_probe ekf_analysis ekf_sweep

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
	@echo "  make dev                     shell with the workspace sourced (open as many as you like)"
	@echo "  make test                    unit tests (magis_control, magis_aruco) in the container"
	@echo ""
	@echo "ArUco camera tracking, simulation (two Gazebo C920x, 5 x 5 x 4 m room, marker on every drone)"
	@echo "  make sim_aruco [N] [MARKER_CM=$(MARKER_CM)] [ODOM=aruco|gazebo] [GUI=false]      IDEAL camera (Gazebo's picture), calibrated lens + roof pose"
	@echo "  make sim_aruco_real [N] [same options] [CAM_PROFILE=real_calibrated|real_uncalibrated]"
	@echo "                               REAL camera: the C920x's blur, softness, noise, dropped frames, latency; EKF told a calibration's lens + pose"
	@echo "                               like make sim, plus cameras + detection + EKF + comparison with Gazebo"
	@echo "                               ODOM=aruco (default): /droneK/odom comes from the cameras;"
	@echo "                               ODOM=gazebo: drones fly on Gazebo truth, cameras run in shadow"
	@echo "  make sim_aruco_check [N]     headless: fly a pattern, compare camera positions with Gazebo, PASS/FAIL   (sim_aruco_real_check: the real camera)"
	@echo "  make sim_aruco_formation_check [N] / sim_aruco_real_formation_check [N]   headless: line -> circle -> rotated circle -> line, one altitude layer"
	@echo "                               per drone, occlusion-aware slot assignment; prints shape / separation / camera-odometry errors, PASS/FAIL"
	@echo "                               more than ~4 drones on a loaded machine: ARGS=\"spacing:=0.6 cam_timeout:=0.8\" CONTROL_ARGS=\"... odom_timeout:=0.8\""
	@echo ""
	@echo "Real drones (MSP over WiFi / serial, same ROS topics as sim)"
	@echo "  make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 [MOCAP=false] [CAMERAS=auto|true|false]"
	@echo "                               magisros per drone (drone1, drone2, ... in FCU order)"
	@echo "                               + magis_mocap from /vrpn_mocap/droneK/pose, or from the cameras"
	@echo "                               + the C920x ($(CAM1)) when they exist (CAMERAS=auto)"
	@echo "  make aruco [N] [MARKER_MM=60,50,40] [CAM1=/dev/video0]   camera + ArUco detection + EKF: /droneK/odom_in (uses calibration/output)"
	@echo "                               WORLD_OFFSET=x,y,z (m): shift the world origin (published = calibrated - offset);"
	@echo "                               live: ros2 param set /aruco_ekf world_offset \"[x, y, z]\""
	@echo "                               ATT_OFFSET=roll,pitch,yaw (deg): subtracted from the published attitude;"
	@echo "                               live: ros2 param set /aruco_ekf attitude_offset_deg \"[r, p, y]\""
	@echo "                               marker axes (x red, y green, z blue) + distance on /cam1/debug_image (AXES=false: off)"
	@echo "  make aruco_zero [DRONE=1]     origin = that drone's pose now: it reads 0,0,0 and roll/pitch/yaw 0 (RESET=1 clears)"
	@echo "  make aruco_plot [DRONES=1,2] live plot of /droneK/odom_filtered: map, x y z, roll pitch yaw, jitter (PLOT=true on make aruco opens it too)"
	@echo "  make aruco_extrinsics REFS=refs.yaml      camera poses from floor reference markers"
	@echo "  make aruco_calib             lens calibration with ROS camera_calibration (checkerboard, CAM1=/dev/videoN)"
	@echo ""
	@echo "Mocap ground truth (lab ROS 1 mocap over UDP, src/magis_mocap_udp/README.md)"
	@echo "  make mocap [N]                       receiver: /mocap/plate/{pose,velocity,rpy_deg}, /mocap/camera/{...}"
	@echo "  make mocap_record [N] NAME=run1      receiver + bag of mocap, markers, odom, rpy -> mocap_bags/ (IMAGES=1 adds images)"
	@echo "  make mocap_extrinsics BAG=...        camera pose in the mocap frame -> calibration/output/cameras_mocap.yaml"
	@echo "  make mocap_compare BAG=...           camera vs mocap: errors, csv, plots -> <bag>/compare/"
	@echo "  make ekf_analysis BAG=...            full EKF evaluation (report + 9 figures) -> ekf_analysis/results/<bag>/"
	@echo "  make ekf_sweep BAG=...               replay several EKF configs on the bag and rank them (sweep.md)"
	@echo "  make mocap_probe                     raw UDP check: does anything arrive from the lab PC, which format?"
	@echo "                                       MOCAP_PORT=5555 MOCAP_PLATE=2 MOCAP_CAMERA=1 (packet bodies, lab convention) MOCAP_STAMP=auto|receive|sender MOCAP_YUP=false DRONE=1"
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
	@mkdir -p $(RUN_DIR) $(CAM_DIR) $(EVAL_DIR)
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
		ros2 launch magis_bringup sim.launch.py count:=$(N) max_count:=$(MAX_DRONES) gui:=$(GUI) world:=$(WORLD) model:=$(MODEL) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS))'

# real drones: one magisros per FCU url (drone1, drone2, ... in order) + mocap bridge
# + the two C920x cameras when CAMERAS=true, or CAMERAS=auto (default) and the devices exist.
# With cameras the drones' /droneK/odom comes from the camera EKF (make aruco) unless MOCAP_SOURCE says otherwise.
CAM_DEVS := $(wildcard $(CAM1))
ifeq ($(CAMERAS),auto)
  CAMERAS_ON := $(if $(CAM_DEVS),true,false)
else
  CAMERAS_ON := $(CAMERAS)
endif
real: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	@echo "cameras: $(CAMERAS_ON) $(if $(filter true,$(CAMERAS_ON)),($(or $(CAM_DEVS),no $(CAM1) / $(CAM2) found))) ; mocap source: $(or $(MOCAP_SOURCE),$(if $(filter true,$(CAMERAS_ON)),odom (cameras: run make aruco),pose))"
	$(DOCKER_RUN) --name magis-real --group-add dialout $(if $(filter true,$(CAMERAS_ON)),--group-add video) \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) \
		$(if $(filter true,$(CAMERAS_ON)),$(foreach d,$(CAM_DEVS),--device $(d))) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup real.launch.py fcu_urls:=$(FCU) mocap:=$(MOCAP) $(if $(PLUGINS),plugins:=$(PLUGINS)) \
		$(if $(filter true,$(CAMERAS_ON)),cameras:=true cam_width:=$(CAM_W) cam_height:=$(CAM_H) cam1_device:=$(if $(wildcard $(CAM1)),$(CAM1),none) cam2_device:=none mocap_source:=$(or $(MOCAP_SOURCE),odom),$(if $(MOCAP_SOURCE),mocap_source:=$(MOCAP_SOURCE))) $(ARGS)'

# ---- ArUco camera tracking (magis_aruco) ---------------------------------------------------
MARKER_M = $(shell awk 'BEGIN{printf "%g", $(MARKER_CM)/100}')

# simulation with cameras: 3 x 3 x 3 m room, ONE C920x on the roof, marker on every drone, detection + EKF + comparison with Gazebo
sim_aruco sim_aruco_real: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py count:=$(N) max_count:=$(MAX_DRONES) gui:=$(GUI) world:=$(ARUCO_WORLD) spawn_center:=$(SPAWN) model:=$(MODEL) drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) \
		cameras:=true cam_profile:=$(CAM_PROFILE) odom_source:=$(ODOM) marker_size:=$(MARKER_M) marker_dict:=$(MARKER_DICT) cam_fps:=$(CAM_FPS) $(if $(filter command line,$(origin CAMERAS_FILE)),cameras_file:=$(abspath $(CAMERAS_FILE))) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS)) $(ARGS)'

# the same, headless and scripted: fly a pattern, compare camera positions with Gazebo's pose, PASS / FAIL
sim_aruco_check sim_aruco_real_check sim_aruco_formation_check sim_aruco_real_formation_check: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-sim $(IMAGE) bash -c '\
		PATTERN=$(PATTERN) FLIGHT_ARGS="$(FLIGHT_ARGS)" CONTROL_ARGS="$(CONTROL_ARGS)" CENTER_X=$(word 1,$(subst $(comma), ,$(SPAWN))) CENTER_Y=$(word 2,$(subst $(comma), ,$(SPAWN))) $(WS)/src/magis_bringup/scripts/aruco_sim_check.sh $(N) $(ODOM) world:=$(ARUCO_WORLD) spawn_center:=$(SPAWN) marker_size:=$(MARKER_M) marker_dict:=$(MARKER_DICT) cam_fps:=$(CAM_FPS) cam_profile:=$(CAM_PROFILE) $(ARGS)'

# real cameras: ArUco detection + EKF -> /droneK/odom_in (the cameras are started by make real)
# Real camera: detection + EKF -> /droneK/odom_in in metric ENU, using the room calibration (calibration/SETUP.md):
#   make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40      drone K <-> marker id K, its own printed size in mm (3x3 dictionary)
# It also starts the camera node (CAMERA=false when `make real` already does). The camera pose, height, tilt and corner_grow_px come from
# calibration/output/cameras_calibrated.yaml when it exists (CAMERAS_FILE=... to override), else from config/cameras_real.yaml (nominal).
CAL_FILE     := $(wildcard $(WS)/calibration/output/cameras_calibrated.yaml)
ARUCO_CAMS   := $(if $(filter command line,$(origin CAMERAS_FILE)),$(CAMERAS_FILE),$(CAL_FILE))
MARKER_SIZES := $(if $(MARKER_MM),$(shell echo '$(MARKER_MM)' | awk -F, '{for(i=1;i<=NF;i++) printf "%s%g",(i>1?",":""),$$i/1000}'))
CAMERA       ?= true
DRONE_LIST   := $(shell seq -s, 1 $(N))
ARUCO_DICT   := $(if $(filter 3x3,$(MARKER_DICT)),CUSTOM_3X3,DICT_4X4_50)
aruco: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	@echo "cameras file: $(or $(ARUCO_CAMS),config/cameras_real.yaml (NOMINAL: run calibration/locate_roof_camera.py))"
	@echo "markers: $(MARKER_DICT), $(if $(MARKER_MM),$(MARKER_MM) mm (drone 1, 2, ...),$(MARKER_CM) cm all); camera: $(if $(filter true,$(CAMERA)),$(CAM1) at $(CAM_W)x$(CAM_H),not started (CAMERA=false))"
	@$(if $(filter true,$(CAMERA)),test -e $(CAM1) || { echo "no camera at $(CAM1): CAM1=/dev/videoN (python3 -I calibration/check_cameras.py)"; exit 1; },true)
	$(DOCKER_RUN) --name magis-aruco $(if $(filter true,$(CAMERA)),--group-add video --device $(CAM1)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		$(if $(filter true,$(CAMERA)),ros2 launch magis_aruco aruco_cameras.launch.py cam1_device:=$(CAM1) cam2_device:=none width:=$(CAM_W) height:=$(CAM_H) fps:=$(CAM_FPS) & sleep 4; ) \
		$(if $(filter true,$(PLOT)),ros2 run magis_aruco aruco_plot --ros-args -p drones:="[$(DRONE_LIST)]" >/dev/null 2>&1 & ) \
		ros2 launch magis_aruco aruco_detect.launch.py mode:=real drones:=$(N) marker_size:=$(MARKER_M) dictionary:=$(ARUCO_DICT) \
		$(if $(MARKER_SIZES),marker_sizes:=$(MARKER_SIZES)) $(if $(ARUCO_CAMS),cameras_file:=$(ARUCO_CAMS)) $(if $(WORLD_OFFSET),world_offset:=$(WORLD_OFFSET)) $(if $(ATT_OFFSET),attitude_offset:=$(ATT_OFFSET)) $(if $(AXES),draw_axes:=$(AXES)) $(ARGS)'

# live plot of /droneK/odom_filtered (map, x y z, roll pitch yaw over time, jitter): make aruco_plot [DRONES=1,2]; run next to make aruco (or: make aruco PLOT=true)
aruco_plot: ws-check
	$(DOCKER_RUN) --name magis-plot -e XDG_RUNTIME_DIR=/tmp $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_aruco aruco_plot --ros-args -p drones:="[$(DRONES)]" $(PLOT_ARGS)'

# zero the camera odometry at drone DRONE's current pose: it then reads 0, 0, 0 and roll / pitch / yaw 0 (sets world_offset + attitude_offset_deg
# of the running aruco_ekf; not saved: the reply prints WORLD_OFFSET=... ATT_OFFSET=... for the next run). RESET=1 clears both offsets.
DRONE ?= 1
ARUCO_ZERO_CMD = ros2 service call /drone$(DRONE)/set_origin std_srvs/srv/Trigger
ARUCO_RESET_CMD = ros2 param set /aruco_ekf world_offset "[0.0, 0.0, 0.0]" && ros2 param set /aruco_ekf attitude_offset_deg "[0.0, 0.0, 0.0]"
aruco_zero: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(if $(filter 1 true,$(RESET)),$(ARUCO_RESET_CMD),$(ARUCO_ZERO_CMD))'

# the real software path without hardware: fake cameras -> detector -> EKF -> compare with the truth, PASS / FAIL
aruco_selftest: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c '$(WS)/src/magis_bringup/scripts/aruco_selftest.sh $(or $(SECS),40) $(CAMERAS_FILE_ARG)'
CAMERAS_FILE_ARG = $(if $(filter command line,$(origin CAMERAS_FILE)),$(CAMERAS_FILE))

# compare /droneK/odom_in with /droneK/gz/odom of a running make sim_aruco (extra terminal; Ctrl-C prints the summary)
aruco_eval: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_aruco aruco_eval_node --ros-args -p use_sim_time:=true -p drones:="[$(DRONES)]" $(ARGS)'
DRONES ?= 1

# camera poses from floor reference markers: make aruco_extrinsics REFS=path/to/refs.yaml [CAMERAS_FILE=...]
REFS ?= $(WS)/src/magis_aruco/config/references_example.yaml
CAMERAS_FILE ?= $(WS)/src/magis_aruco/config/cameras_real.yaml
aruco_extrinsics: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_aruco aruco_extrinsics --ros-args -p cameras_file:=$(CAMERAS_FILE) -p reference_file:=$(REFS) \
		-p out:=/home/magis/.magis/cameras/cameras_refined.yaml $(ARGS)'

# lens calibration of THE camera with the ROS 2 camera_calibration package (cameracalibrator): starts the camera node (raw images,
# locked focus), opens the calibrator window; move the checkerboard until CALIBRATE lights up, press CALIBRATE, SAVE, then close it.
# Chessboard: INNER corners CALIB_SIZE (10x7 squares = 9x6), square side CALIB_SQUARE in metres (25 mm, calibration/boards/).
# Result -> $(CAM_DIR)/cam1_c920.yaml, which cameras_real.yaml (intrinsics_file) and calibration/locate_roof_camera.py read.
CALIB_SIZE   ?= 9x6
CALIB_SQUARE ?= 0.025
aruco_calib: ws-check
	@test -e $(CAM1) || { echo "no camera at $(CAM1) (CAM1=/dev/videoN)"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ --group-add video --device $(CAM1) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_aruco aruco_cameras.launch.py cam1_device:=$(CAM1) cam2_device:=none width:=$(CAM_W) height:=$(CAM_H) publish_raw:=true strict:=false >/dev/null 2>&1 & \
		sleep 6; rm -f /tmp/calibrationdata.tar.gz; \
		ros2 run camera_calibration cameracalibrator --size $(CALIB_SIZE) --square $(CALIB_SQUARE) --fix-aspect-ratio \
			-c cam1 --no-service-check --ros-args -r image:=/cam1/image_raw; \
		kill %1 2>/dev/null; \
		test -f /tmp/calibrationdata.tar.gz || { echo "no calibration saved (press SAVE in the window)"; exit 1; }; \
		cd /tmp && tar xzf calibrationdata.tar.gz ost.yaml && mkdir -p /home/magis/.magis/cameras && \
		cp ost.yaml /home/magis/.magis/cameras/cam1_c920.yaml && \
		echo "wrote $(CAM_DIR)/cam1_c920.yaml (reprojection error is in the calibrator terminal; keep the focus locked)"'

# regenerate the marker textures + Ogre material (committed: only needed to change them)
aruco_textures:
	python3 $(WS)/src/magis_gazebo/scripts/make_aruco_textures.py

# unit tests in the container (build first: make build)
test: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-run-$$$$ -e PYTHONDONTWRITEBYTECODE=1 $(IMAGE) bash -c '\
		source install/setup.bash && \
		(cd $(WS)/src/magis_control && python3 -m pytest -q -p no:cacheprovider test) && \
		(cd $(WS)/src/magis_aruco && python3 -m pytest -q -p no:cacheprovider test)'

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

# ---- Mocap ground truth: the lab's ROS 1 mocap over UDP (src/magis_mocap_udp/README.md) -----------------------------
# lab PC:  src/magis_mocap_udp/lab_pc/ (debug kit + senders, see its README.txt)
#   make mocap_record NAME=calib            (next to: make aruco ...)   move the plate around, Ctrl-C
#   make mocap_extrinsics BAG=mocap_bags/calib_...   -> calibration/output/cameras_mocap.yaml
#   make aruco ... CAMERAS_FILE=$(PWD)/calibration/output/cameras_mocap.yaml ; make mocap_record NAME=test1 ; make mocap_compare BAG=...
MOCAP_PORT  ?= 5555
MOCAP_STAMP ?= auto
MOCAP_YUP   ?= false
MOCAP_PLATE  ?= 2
MOCAP_CAMERA ?= 1
MOCAP_FILE  ?= $(WS)/calibration/output/cameras_mocap.yaml
MOCAP_BAGS  ?= $(WS)/mocap_bags
NAME        ?= run
IMAGES      ?= 0
MOCAP_LAUNCH = ros2 launch magis_mocap_udp mocap.launch.py port:=$(MOCAP_PORT) plate_body:=$(MOCAP_PLATE) camera_body:=$(MOCAP_CAMERA) stamp:=$(MOCAP_STAMP) y_up:=$(MOCAP_YUP) \
	drones:=$(N) $(if $(wildcard $(MOCAP_FILE)),extrinsics_file:=$(MOCAP_FILE))
MOCAP_TOPICS = /mocap/plate/pose /mocap/plate/velocity /mocap/plate/rpy_deg /mocap/plate/drone_pose /mocap/plate/drone_rpy_deg \
	/mocap/camera/pose /mocap/camera/velocity /mocap/camera/rpy_deg /cam1/markers /cam1/camera_info /tf_static \
	$(foreach d,$(shell seq 1 $(N)),/drone$(d)/odom_in /drone$(d)/odom_filtered /drone$(d)/odom \
	/drone$(d)/odom_in/rpy_deg /drone$(d)/odom_filtered/rpy_deg /drone$(d)/aruco_ekf/diag) \
	$(if $(filter 1 true,$(IMAGES)),/cam1/image_raw/compressed /cam1/debug/compressed)

mocap: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-mocap $(IMAGE) bash -c 'source install/setup.bash && $(MOCAP_LAUNCH)'

# receiver + bag; the cameras file make aruco runs with, and its offsets, are saved next to the bag (mocap_compare needs them)
mocap_record: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
	@mkdir -p $(MOCAP_BAGS)
	$(DOCKER_RUN) --name magis-mocap $(IMAGE) bash -c 'source install/setup.bash && set -m && \
		BAG=$(MOCAP_BAGS)/$(NAME)_$$(date +%Y%m%d_%H%M%S); \
		$(MOCAP_LAUNCH) > /tmp/mocap_rx.log 2>&1 & RX=$$!; sleep 3; \
		CF=$$(timeout 10 ros2 param get /aruco_ekf cameras_file 2>/dev/null | sed -n "s/^String value is: //p"); \
		WO=$$(timeout 10 ros2 param get /aruco_ekf world_offset 2>/dev/null | tail -n +2 | tr -d "\n "); \
		AO=$$(timeout 10 ros2 param get /aruco_ekf attitude_offset_deg 2>/dev/null | tail -n +2 | tr -d "\n "); \
		if [ -z "$$CF" ]; then echo "WARNING: make aruco is not running (no /aruco_ekf): only the mocap will be recorded"; fi; \
		if ! timeout 4 ros2 topic echo --once /mocap/plate/pose >/dev/null 2>&1; then \
			echo "WARNING: no /mocap/plate/pose yet - recording anyway. Receiver says:"; grep -a "WARN\|ERROR" /tmp/mocap_rx.log | tail -2; fi; \
		echo "recording -> $$BAG   (Ctrl-C to stop)"; \
		ros2 bag record -o $$BAG $(MOCAP_TOPICS) & REC=$$!; set +m; \
		trap "kill -INT -- -$$REC 2>/dev/null" INT TERM; \
		while kill -0 $$REC 2>/dev/null; do wait $$REC; done; \
		kill -INT -- -$$RX 2>/dev/null; timeout 5 tail --pid=$$RX -f /dev/null || kill -9 -- -$$RX 2>/dev/null; \
		if [ -d "$$BAG" ]; then \
			test -n "$$CF" && cp "$$CF" $$BAG/cameras_runtime.yaml; \
			printf "name: $(NAME)\ndate: %s\ncameras_file: %s\nworld_offset: %s\nattitude_offset_deg: %s\ndrones: $(N)\nmocap_port: $(MOCAP_PORT)\nmocap_plate_body: $(MOCAP_PLATE)\nmocap_camera_body: $(MOCAP_CAMERA)\nmocap_stamp: $(MOCAP_STAMP)\n" \
				"$$(date -Iseconds)" "$$CF" "$$WO" "$$AO" > $$BAG/meta.yaml; \
			cp /tmp/mocap_rx.log $$BAG/receiver.log; \
			ros2 bag info $$BAG | sed -n "/Duration/,\$$p"; \
			echo; echo "bag: $$BAG"; \
		fi'

# full EKF evaluation of a mocap_record bag: report + figures -> ekf_analysis/results/<bag>/ (ekf_analysis/README.md)
FRAME ?= auto
ekf_analysis: ws-check
	@test -n "$(BAG)" || { echo "usage: make ekf_analysis BAG=mocap_bags/<bag> MARKER_MM=60 [EKF=\"r_px_x=2.0\"] [FRAME=auto|mocap|plate_up]"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		python3 $(WS)/ekf_analysis/analyze_ekf.py $(abspath $(BAG)) --extrinsics $(MOCAP_FILE) --drone $(DRONE) \
		--marker-size $(MARKER_M) $(if $(MARKER_SIZES),--marker-sizes $(MARKER_SIZES)) --frame $(FRAME) $(if $(EKF),--ekf $(EKF)) $(ARGS)'

# replay a bag through several EKF configurations and rank them -> ekf_analysis/results/<bag>/sweep.md
ekf_sweep: ws-check
	@test -n "$(BAG)" || { echo "usage: make ekf_sweep BAG=mocap_bags/<bag> MARKER_MM=60"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		python3 $(WS)/ekf_analysis/sweep_ekf.py $(abspath $(BAG)) --extrinsics $(MOCAP_FILE) --drone $(DRONE) \
		--marker-size $(MARKER_M) $(if $(MARKER_SIZES),--marker-sizes $(MARKER_SIZES)) --frame $(FRAME) $(ARGS)'

# raw UDP check (no ROS): is anything arriving from the lab PC, in which format? (stop make mocap / mocap_record first)
mocap_probe: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) python3 -u $(WS)/src/magis_mocap_udp/magis_mocap_udp/probe.py $(MOCAP_PORT)

mocap_extrinsics: ws-check
	@test -n "$(BAG)" || { echo "usage: make mocap_extrinsics BAG=mocap_bags/<calibration bag> [DRONE=1] [MARKER_MM=50]"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_mocap_udp mocap_extrinsics $(abspath $(BAG)) --drone $(DRONE) --marker-size $(MARKER_M) \
		$(if $(MARKER_SIZES),--marker-sizes $(MARKER_SIZES)) --out $(MOCAP_FILE) $(ARGS)'

mocap_compare: ws-check
	@test -n "$(BAG)" || { echo "usage: make mocap_compare BAG=mocap_bags/<test bag> [DRONE=1] [MARKER_MM=50]"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_mocap_udp mocap_compare $(abspath $(BAG)) --extrinsics $(MOCAP_FILE) --drone $(DRONE) \
		--marker-size $(MARKER_M) $(if $(MARKER_SIZES),--marker-sizes $(MARKER_SIZES)) $(if $(EKF),--ekf $(EKF)) $(ARGS)'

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
