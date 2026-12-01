###############################################################################
# MagisV2 workspace commands: hardware firmware, SITL, Gazebo sims, ROS 2 dev.
#
# Lives in magis_bringup; the workspace root Makefile includes it (run make from the root).
#
#   make docker       build the image (ROS 2 Foxy + Gazebo 11)    make build   build the workspace
#   make dev          ROS 2 Foxy shell (workspace built and sourced), in Docker
#   make use <profile>   choose the test once: real-camera | real-mocap | gazebo-camera (make use shows the current one)
#   then the same commands in separate terminals, in the order of the profile:
#   make camera / aruco / drones / ekf_fusion / mocap / controller   (every step prints `profile: ...`)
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
# real drones: FCU=... on the command line, else every enabled drone in DRONES (drone K = K-th entry),
# else the one Pluto on its own WiFi (tcp://192.168.4.1:23)
DRONES  ?= $(WS)/src/magis_bringup/config/drones.yaml
# IDS=1,3 given on the command line: the addresses of exactly those drones (drones.py fcu FILE IDS), else the enabled ones
FCU     ?= $(shell python3 $(WS)/src/magis_bringup/scripts/drones.py fcu $(DRONES) $(if $(filter command line,$(origin IDS)),$(IDS)) 2>/dev/null || echo tcp://192.168.4.1:23)
# the drone number of every real drone = the ArUco id of the marker on it (aruco_id in drones.yaml; same order as FCU).
# IDS=1,3,4 on the command line, or FCU=... alone (then 1, 2, ... in FCU order)
IDS     ?= $(if $(filter command line,$(origin FCU)),$(shell seq -s, 1 $(words $(subst $(comma), ,$(FCU)))),$(shell python3 $(WS)/src/magis_bringup/scripts/drones.py ids $(DRONES) 2>/dev/null || echo 1))
MOCAP   ?= true
MAX_DRONES ?= 10
GPU     ?= auto
RUN_DIR ?= $(HOME)/.magis/sitl
ROS_DOMAIN_ID ?= 0
# ArUco camera tracking (aruco_detection)
# printed drone marker side [cm]: drone_marker_cm of config/markers.yaml (THE place for marker sizes; MARKER_CM=.. on the command line wins,
# a profile's marker_cm: too), else 6; feeds make camera (the detector), make ekf_fusion, Gazebo, the replay
MARKERS_FILE ?= $(WS)/src/magis_bringup/config/markers.yaml
MARKER_CM  ?= $(or $(call PCFG,marker_cm,),$(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py drone_marker_cm $(MARKERS_FILE) 2>/dev/null),6)
MARKER_DICT ?= 3x3
CAM_FPS    ?= 30
ODOM       ?=
ARUCO_WORLD ?= aruco_room
SPAWN      ?= 0,0
MOCAP_SOURCE ?=
CAM_DIR    ?= $(HOME)/.magis/cameras
EVAL_DIR   ?= $(HOME)/.magis/aruco_eval
VISION_DIR ?= $(HOME)/.magis/vision_tests
SERIAL_DEVICE ?= $(firstword $(wildcard /dev/ttyUSB*) /dev/ttyUSB0)

# Container builds go to their own dirs (Ubuntu 20.04 glibc != host glibc).
FW_FOXY_BUILD := $(FW)/Build/foxy
SITL_FOXY_BIN := $(FW_FOXY_BUILD)/SITL/magis_sitl

# colcon only sees these (src/MagisV2 is the firmware, not a ROS package)
COLCON_PATHS := src/localization_eval src/magis_gazebo src/magisros src/magis_swarm_control src/aruco_detection_msgs src/camera_driver src/aruco_detection src/ekf_fusion src/magis_mocap_udp src/magis_bringup src/pluto_ros2_package

# "make sim-lite 3": a trailing number is the drone count
COUNT_GOALS := sim-lite
ifneq ($(filter $(COUNT_GOALS),$(firstword $(MAKECMDGOALS))),)
  N := $(word 2,$(MAKECMDGOALS))
  ifneq ($(N),)
    $(eval $(N):;@:)
  endif
endif
REAL_CONFIG ?= $(WS)/src/magis_bringup/config/real.yaml
# one value of config/real.yaml (default when the file or key is missing)
RC = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(REAL_CONFIG) 2>/dev/null),$(2))
N := $(if $(N),$(N),1)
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
	-v $(VISION_DIR):/home/magis/.magis/vision_tests -e MAGIS_VISION_TESTS=/home/magis/.magis/vision_tests \
	-w $(WS)

.PHONY: start camera_test view _gate _monitor topics hz echo info runs report replay _real_eval _gazebo_eval _real_record _gazebo_record _real_drones _real_camera _real_ekf_fusion _real_mocap _real_controller _gazebo_controller _gazebo_camera _gazebo_drones _gazebo_ekf_fusion docker_app drones_check camera aruco drones ekf_fusion mocap controller use preview run help fw flash st-flash fw-clean sitl sitl-test sim-lite docker build dev shell stop clean clean-ws ws-check aruco_extrinsics calibrate aruco_textures test mocap mocap_extrinsics mocap_probe board_mocap_calib calibration_ext _calib_cam_free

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
	@echo "  make docker_app              standalone image from ./Dockerfile: docker run -p 8080:8080 $(APP_IMAGE)"
	@echo "  make build                   colcon build + container SITL build"
	@echo "  make dev                     shell with the workspace sourced (open as many as you like)"
	@echo "  make test                    unit tests (aruco_detection) in the container"
	@echo ""
	@echo "Profiles: ONE choice, then short commands (src/magis_bringup/profiles/<name>.yaml)"
	@echo "  make use real-camera         real drone, the camera gives the position:  camera, aruco, drones, ekf_fusion, controller"
	@echo "  make use real-mocap          real drone, the lab mocap gives it:         mocap, drones, controller"
	@echo "  make use gazebo-camera       simulation, simulated camera (no ground truth anywhere): camera, aruco, drones, ekf_fusion, controller"
	@echo "                               (gazebo: make camera starts Gazebo + room + camera, make drones places COUNT=N or IDS=1,3 drones into it)"
	@echo "  make use                     show the current profile"
	@echo ""
	@echo "Real drones (MSP over WiFi / serial, same ROS topics as sim)"
	@echo "  drone numbers = ArUco ids of the markers: aruco_id in drones.yaml, or IDS=1,3,4 (make drones, ekf_fusion, controller follow it)"
	@echo "  make drones_check            check the drones of drones.yaml (reachable, IP moved)"
	@echo "  steps (see make use): make camera [MODE=auto|udp|usb|jetson_http|browser], make aruco, make drones [FCU=...], make ekf_fusion [TOF=true|false],"
	@echo "                               make mocap, make controller; settings: config/real.yaml, camera_driver.yaml, ekf_fusion/config/real.yaml"
	@echo "  DEBUG, no profile needed (src/magis_bringup/debug/README.md): each one starts what it checks and shows live if it works"
	@echo "  make cam_check | mocap_check | drones_live     camera+ArUco | mocap bodies | drones (magisros); CHECK_ONLY=1 = look only, start nothing"
	@echo "  make doctor [ENV=gazebo] [IDS=1,2]             one snapshot of camera, mocap, drones, EKF, odom: what is missing and why"
	@echo "  make bag [T=\"/topic ...\"] [NAME=x]             record topics without a profile (into ~/.magis/bags)"
	@echo "  make calibrate [MODE=usb]     lens calibration (intrinsics) with a checkerboard: Jetson camera, or the USB one"
	@echo "  make aruco_extrinsics REFS=refs.yaml      camera poses from floor reference markers"
	@echo "  make calibration_ext [SESSION=..] [CAM_DEVICE=/dev/videoN] [SQUARE=85.0] [MARKER=59.5] [SOLVE=1] [CALIB_BOARD=old]"
	@echo "                               roof camera pose from the ChArUco board on the floor (locate_roof_camera.py --board-is-world,"
	@echo "                               host python, camera found like make camera: Jetson UDP, else USB) -> calibration/output/cameras_calibrated.yaml"
	@echo ""
	@echo "Mocap ground truth (lab ROS 1 mocap over UDP, MOCAP_README.md)"
	@echo "  make mocap                           receiver (terminal A): /real/mocap/<body>/pose + /velocity for the bodies of config/real.yaml"
	@echo "  make mocap_extrinsics BAG=...        camera pose in the mocap frame -> calibration/output/cameras_mocap.yaml"
	@echo "  make board_mocap_calib BAG=... H=..  the same from the ChArUco board session (board body charuco, host python)"
	@echo "  make mocap_probe                     raw UDP check: does anything arrive from the lab PC, which format?"
	@echo "                                       options live in config/real.yaml; one run: MOCAP_PORT=.. MOCAP_NAMES=.. MOCAP_STAMP=.. MOCAP_YUP=.. MOCAP_WORLD=.. MOCAP_WORLD_YAW=.."
	@echo "  make preview [MODEL=$(MODEL)]   render a model to $(RUN_DIR)/preview/ (iso, top, side)"
	@echo "  make run CMD=\"...\"           one command in a workspace container"
	@echo "  make camera_test               only the camera + ArUco detector: topics and the picture with the markers (no use case)"
	@echo "  make start                     the whole chosen profile in one tmux session (steps one by one, each checked; make stop closes it)"
	@echo "  make topics | hz T=/topic | echo T=/topic [SEC=3] [FIELD=..] | info T=/topic     look at topics (in the container: knows our message types)"
	@echo "  make stop                    stop all magis containers"
	@echo "  make clean-ws                remove colcon build/install/log"
	@echo ""
	@echo "Examples:  make use gazebo-camera, then make camera / aruco / drones / ekf_fusion / controller, one terminal each"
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
	@mkdir -p $(RUN_DIR) $(CAM_DIR) $(EVAL_DIR) $(VISION_DIR)
	@xhost +local: >/dev/null 2>&1 || true

docker:
	docker --context $(CONTEXT) build -t $(IMAGE) --target dev -f $(WS)/Dockerfile \
		--build-arg USER_UID=$$(id -u) --build-arg USER_GID=$$(id -g) $(WS)

# the standalone image (workspace built in, webcam page on 8080):  docker run --rm -p 8080:8080 $(APP_IMAGE)
APP_IMAGE ?= magis:latest
docker_app:
	docker --context $(CONTEXT) build -t $(APP_IMAGE) -f $(WS)/Dockerfile $(WS)

build: ws-check
	$(DOCKER_RUN) $(IMAGE) bash -c '\
		make -s -C $(FW) TARGET=SITL BUILD_DIR=$(FW_FOXY_BUILD) -j$$(nproc) && \
		colcon build --symlink-install --base-paths $(COLCON_PATHS) --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo'

# real drones: one magisros per FCU url (drone1, drone2, ... in order) + drone_odom_publisher.
#   make drones                  /droneK/odom from the lab mocap (every topic in config/real.yaml)
#   make drones                 the drones only (magisros); /droneK/odom then comes from make ekf_fusion (the camera test)
# The camera is NOT started here: make camera (the camera driver) and make aruco (the detector) are their own commands.
_real_drones: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(if $(filter command line,$(origin IDS)),$(if $(filter command line,$(origin FCU)),,@python3 $(WS)/src/magis_bringup/scripts/drones.py validate $(DRONES) $(IDS)))
	@echo "drones: $(FCU)"
	$(if $(REAL_MODE),@echo "mode: $(REAL_MODE)  (every topic from $(REAL_CONFIG))")
	@echo "odometry source: $(if $(filter camera,$(REAL_MODE)),none here: make ekf_fusion makes /droneK/odom,$(or $(MOCAP_SOURCE),$(if $(REAL_MODE),from $(REAL_CONFIG),pose: /vrpn_mocap/droneK/pose)))"
	$(DOCKER_RUN) --name magis-real --group-add dialout \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup real.launch.py fcu_urls:=$(FCU) drone_ids:=$(IDS) mocap:=$(MOCAP) $(if $(PLUGINS),plugins:=$(PLUGINS)) \
		$(if $(REAL_MODE),mode:=$(REAL_MODE) config:=$(REAL_CONFIG)) \
		$(if $(MOCAP_SOURCE),mocap_source:=$(MOCAP_SOURCE)) $(ARGS)'

# the drones of $(DRONES): reachable? (laptop must be on their router)
drones_check:
	@python3 $(WS)/src/magis_bringup/scripts/drones.py check $(DRONES)

# ---- the camera driver (src/camera_driver): the Jetson network camera, a USB camera or a browser webcam -------------------
#   make camera                 the mode in config/camera_driver.yaml (`mode:` is THE switch: jetson | jetson_http | usb | browser)
#   make camera MODE=auto       decides by itself, in the order of auto.order (default: the Jetson UDP camera if its frames arrive, else the USB camera)
#   make camera MODE=udp        = MODE=jetson;  MODE=usb = the USB camera;  case does not matter (also: make cam_check MODE=usb)
#   make camera MODE=jetson     the Jetson pole camera: this PC receives its UDP frames over Ethernet (host / bind / port in the config, JETSON_* for one run)
#   make camera MODE=jetson_http  the earlier Jetson test server (MJPEG over HTTP on the USB cable; JETSON_HTTP_* for one run)
#   make camera MODE=usb        the previous USB camera (found by name, see CAM_MATCH), read directly; focus / exposure / gain are set
#   make camera MODE=browser    a webcam captured by a web page: open http://localhost:<port> and press Start
# All publish /real/camera/image_raw/compressed + /real/camera/camera_info; every setting is in the config file.
CAMERA_CONFIG ?= $(WS)/src/camera_driver/config/camera_driver.yaml
CAMCFG = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(CAMERA_CONFIG) 2>/dev/null),$(2))
MODE ?= $(or $(mode),$(call PCFG,camera_mode,),$(call CAMCFG,camera_driver.mode,auto))
# the camera source is `usb` or `udp` (udp = the Jetson pole camera = mode jetson) or `auto`; typed in any case on the command line (MODE=USB, MODE=udp, mode=usb) or as `mode:` in camera_driver.yaml
override MODE_REQ := $(subst udp,jetson,$(shell echo '$(MODE)' | tr 'A-Z' 'a-z'))
# MODE=auto: scripts/detect_camera.py takes the first source of auto.order (udp, then usb) that is really there: PCAM frames arriving from the Jetson,
# else a USB camera. It runs ONCE, only when a camera recipe first needs MODE (never for make help / stop / ...), and answers "<jetson|usb|none> <why>".
_AUTO_RES = $(or $(_AUTO_CACHE),$(eval _AUTO_CACHE := $(or $(strip $(shell python3 $(WS)/src/magis_bringup/scripts/detect_camera.py --config $(CAMERA_CONFIG) --host $(JETSON_HOST) --port $(JETSON_PORT) --bind $(JETSON_BIND) --match $(CAM_MATCH) $(if $(CAM_DEVICE),--device $(CAM_DEVICE)) 2>/dev/null; true)),none the detection script gave no answer))$(_AUTO_CACHE))
override MODE = $(if $(filter auto,$(MODE_REQ)),$(firstword $(_AUTO_RES)),$(MODE_REQ))
_AUTO_WHY = $(if $(filter auto,$(MODE_REQ)),$(wordlist 2,400,$(_AUTO_RES)))
# typed on the command line for one run (they replace the value of the config file):
#   make camera CAM_DEVICE=/dev/video4    make camera MODE=browser CAM_PORT=8081      CAM_RAW=true (calibration)  CAM_STRICT=false
# The device number /dev/videoN changes whenever the camera is re-plugged or another camera is present, so make camera looks the camera up by
# NAME every time it starts (scripts/find_camera.py: /dev/cam1 if it exists, else the capture node whose name contains CAM_MATCH, default C920).
# CAM_DEVICE=/dev/videoN overrides it for one run.
CAM_MATCH ?= $(call CAMCFG,camera_driver.usb.match,C920)
CAMERA_DEVICE = $(or $(CAM_DEVICE),$(shell python3 $(WS)/src/magis_bringup/scripts/find_camera.py $(CAM_MATCH) 2>/dev/null))
CAMERA_PORT = $(or $(CAM_PORT),$(call CAMCFG,camera_driver.browser.port,8080))
# the Jetson pole camera (mode jetson, UDP frames over Ethernet): the values of camera_driver.jetson in the config; JETSON_HOST= / JETSON_PORT= /
# JETSON_BIND= replace them for one run. The earlier HTTP test server (mode jetson_http) has JETSON_HTTP_HOST= / _PORT= / _PATH=.
JETSON_HOST ?= $(call CAMCFG,camera_driver.jetson.host,192.168.10.2)
JETSON_PORT ?= $(call CAMCFG,camera_driver.jetson.port,5600)
JETSON_BIND ?= $(call CAMCFG,camera_driver.jetson.bind,0.0.0.0)
JETSON_HTTP_HOST ?= $(call CAMCFG,camera_driver.jetson_http.host,192.168.55.1)
JETSON_HTTP_PORT ?= $(call CAMCFG,camera_driver.jetson_http.port,8080)
JETSON_HTTP_PATH ?= $(call CAMCFG,camera_driver.jetson_http.path,/stream)
_CLI = $(filter command line environment,$(origin $(1)))
JETSON_ARGS      = $(if $(call _CLI,JETSON_HOST),host:=$(JETSON_HOST)) $(if $(call _CLI,JETSON_PORT),port:=$(JETSON_PORT)) $(if $(call _CLI,JETSON_BIND),bind:=$(JETSON_BIND))
JETSON_HTTP_ARGS = $(if $(call _CLI,JETSON_HTTP_HOST),host:=$(JETSON_HTTP_HOST)) $(if $(call _CLI,JETSON_HTTP_PORT),port:=$(JETSON_HTTP_PORT)) $(if $(call _CLI,JETSON_HTTP_PATH),path:=$(JETSON_HTTP_PATH))
# warnings (not stops: UDP needs no connection, the driver waits for the Jetson) when the Jetson is not reachable now
JETSON_CHECK = @if ping -c1 -W1 $(JETSON_HOST) >/dev/null 2>&1; then echo "jetson: $(JETSON_HOST) answers ping (UDP $(JETSON_PORT) must be free: only one receiver)"; else echo "WARNING: the Jetson $(JETSON_HOST) does not answer ping: powered (it needs ~40 s to boot) and the Ethernet cable connected? This PC needs 192.168.10.1/24 on its Ethernet port (ip -br addr; one time: sudo nmcli con add type ethernet ifname <port> con-name pole ipv4.method manual ipv4.addresses 192.168.10.1/24 ipv4.never-default yes ipv6.method ignore). The driver keeps waiting and shows the frames when they arrive."; fi; (ss -uln 2>/dev/null | grep -q ':$(JETSON_PORT) ' && echo "WARNING: something on this PC already listens on UDP $(JETSON_PORT) (pole_viewer.py? another make camera?): the driver will say 'already in use'") || true
JETSON_HTTP_CHECK = @curl -s -m 3 -o /dev/null http://$(JETSON_HTTP_HOST):$(JETSON_HTTP_PORT)/ && echo "jetson_http: http://$(JETSON_HTTP_HOST):$(JETSON_HTTP_PORT)/ answers" || echo "WARNING: the Jetson HTTP server does not answer at http://$(JETSON_HTTP_HOST):$(JETSON_HTTP_PORT)/ : is it powered and the USB cable connected? The driver keeps waiting and connects by itself when it comes up."
# make camera (real profiles) = the camera driver AND the ArUco detector in one container: both start together and stop together.
#   direct from the camera:  /real/camera/image_raw/compressed, /real/camera/camera_info
#   after the detection:     /real/camera/markers, /real/camera/debug_image, /raw_aruco_detection/droneK/odom
# ARGS = extra launch arguments of the camera driver, ARUCO_ARGS = of the detector.
# CORNER_GROW [px] = the detector's corner_grow_px, from the profile's corner_grow_px (not set: 0). The profile value
# `from_cameras_file` = the marker.corner_grow_px that make calibration_ext wrote into the profile's cameras_file
# (calibration/output/cameras_calibrated.yaml); missing file or key = 0 + a warning. CORNER_GROW=<px> on the command line wins.
CORNER_GROW_CFG = $(call PCFG,corner_grow_px,)
CORNER_GROW_FILE = $(if $(CAMFILE_USE),$(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py marker.corner_grow_px $(CAMFILE_USE) 2>/dev/null))
CORNER_GROW ?= $(if $(filter from_cameras_file,$(CORNER_GROW_CFG)),$(CORNER_GROW_FILE),$(CORNER_GROW_CFG))
CORNER_GROW_SRC = $(if $(call _CLI,CORNER_GROW),the command line,$(if $(filter from_cameras_file,$(CORNER_GROW_CFG)),$(if $(CORNER_GROW_FILE),$(CAMFILE_USE),WARNING: marker.corner_grow_px not found in the cameras_file '$(or $(CAMFILE_USE),missing)': 0 is used),$(if $(CORNER_GROW_CFG),the profile $(PROFILE),default 0)))
_real_camera: ws-check
	@test -f $(WS)/install/aruco_detection/lib/aruco_detection/raw_pose_node -a -f $(WS)/install/camera_driver/share/camera_driver/package.xml || $(MAKE) --no-print-directory build
	$(if $(filter auto,$(MODE_REQ)),@echo "$(_AUTO_WHY)")
	@test "$(MODE)" != none || exit 1
	@test "$(MODE)" = usb -o "$(MODE)" = browser -o "$(MODE)" = jetson -o "$(MODE)" = jetson_http || { echo "MODE must be auto, udp (= jetson), jetson_http, usb or browser (got '$(MODE)')"; exit 1; }
	@test "$(MODE)" != usb -o -n "$(CAMERA_DEVICE)" || { echo "no USB camera found (looking for a name containing '$(CAM_MATCH)'): plug it in, or give CAM_DEVICE=/dev/videoN, or CAM_MATCH=<part of its name>"; python3 $(WS)/src/magis_bringup/scripts/find_camera.py $(CAM_MATCH) 2>&1 | tail -n +2; exit 1; }
	@echo "camera: mode $(MODE)$(if $(filter usb,$(MODE)), on $(CAMERA_DEVICE))$(if $(filter jetson,$(MODE)), from the Jetson $(JETSON_HOST) on UDP $(JETSON_PORT))$(if $(filter jetson_http,$(MODE)), from http://$(JETSON_HTTP_HOST):$(JETSON_HTTP_PORT)$(JETSON_HTTP_PATH)) + the ArUco detector (marker $(MARKER_CM) cm)  (camera settings from $(CAMERA_CONFIG))"
	$(if $(filter jetson,$(MODE)),$(JETSON_CHECK))
	$(if $(filter jetson_http,$(MODE)),$(JETSON_HTTP_CHECK))
	$(CAMFILE_CHECK)
	@echo "corner_grow_px: $(or $(CORNER_GROW),0) (from $(CORNER_GROW_SRC))"
	@echo "marker size: $(MARKER_M) m = $(MARKER_CM) cm x $(MARKER_SCALE) (scale from $(MARKER_SCALE_SRC))"
	$(if $(filter browser,$(MODE)),@echo "browser: open http://localhost:$(CAMERA_PORT) and press Start")
	$(DOCKER_RUN) --name magis-camera --group-add video \
		$(if $(filter usb,$(MODE)),--device $(CAMERA_DEVICE)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		ros2 launch camera_driver camera_driver.launch.py config:=$(CAMERA_CONFIG) mode:=$(MODE) \
		$(if $(filter usb,$(MODE)),device:=$(CAMERA_DEVICE)) $(if $(filter browser,$(MODE)),$(if $(CAM_PORT),port:=$(CAM_PORT))) $(if $(filter jetson,$(MODE)),$(JETSON_ARGS)) $(if $(filter jetson_http,$(MODE)),$(JETSON_HTTP_ARGS)) $(if $(CAM_RAW),publish_raw:=$(CAM_RAW)) $(if $(CAM_STRICT),strict:=$(CAM_STRICT)) $(ARGS) & \
		ros2 launch aruco_detection aruco_detect.launch.py mode:=real marker_size:=$(MARKER_M) $(if $(CAMFILE_USE),cameras_file:=$(CAMFILE_USE)) $(if $(CORNER_GROW),corner_grow_px:=$(CORNER_GROW)) $(ARUCO_ARGS) & \
		wait -n; echo "one of the two (camera driver / detector) stopped: stopping both"'

# ---- the EKF fusion for the camera test (src/ekf_fusion): the filter + drone_odom_publisher -> /droneK/odom ----------------------
#   make ekf_fusion TOF=false     camera + IMU + FC attitude          make ekf_fusion TOF=true     also the ToF range /droneK/magisros/tof
# Start it AFTER make camera, make aruco and make drones. The drone numbers follow make drones (drones.yaml or FCU=...);
# the IMU rate is the `camera.imu_rate` of config/real.yaml, the same value make drones gives to magisros.
EKF_CONFIG ?= $(WS)/src/ekf_fusion/config/real.yaml
EKFCFG = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(EKF_CONFIG) 2>/dev/null),$(2))
TOF ?= $(or $(call PCFG,tof,),false)
EKF_DRONES = $(IDS)
_real_ekf_fusion: ws-check
	$(CAMFILE_CHECK)
	@echo "marker size: $(MARKER_M) m = $(MARKER_CM) cm x $(MARKER_SCALE) (scale from $(MARKER_SCALE_SRC))"
	@test -f $(WS)/install/ekf_fusion/share/ekf_fusion/package.xml || $(MAKE) --no-print-directory build
	@test "$(TOF)" = true -o "$(TOF)" = false || { echo "TOF must be true or false (got '$(TOF)')"; exit 1; }
	@echo "ekf fusion: drones $(EKF_DRONES), tof $(TOF), imu_rate $(call RC,camera.imu_rate,25)  (settings: $(EKF_CONFIG))"
	@bash $(WS)/src/magis_bringup/analysis/save_params.sh $(WS) ekf "drones=$(EKF_DRONES) tof=$(TOF) imu_rate=$(call RC,camera.imu_rate,25) marker_cm=$(MARKER_CM) marker_scale=$(MARKER_SCALE) marker_m=$(MARKER_M) corner_grow_px=$(CORNER_GROW) $(ARGS)" real "$(CAMFILE_USE)" "$(EKF_CONFIG)" "$(if $(call PCFG,extrinsics_file,),$(EXTR_FILE_ABS))"
	$(DOCKER_RUN) --name magis-ekf-fusion $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch ekf_fusion ekf_fusion.launch.py config:=$(EKF_CONFIG) $(if $(CAMFILE_USE),cameras_file:=$(CAMFILE_USE)) marker_size:=$(MARKER_M) drones:=$(EKF_DRONES) tof:=$(TOF) imu_rate:=$(call RC,camera.imu_rate,25) $(ARGS)'

# ---- ArUco camera tracking (aruco_detection) ---------------------------------------------------
# the marker size the detector / EKF run with = MARKER_CM x MARKER_SCALE. MARKER_SCALE: the profile's marker_size_scale; the value
# `from_cameras_file` = marker.size_scale that make calibration_ext wrote into the cameras_file (drone markers on the board: the size
# at which the drone pipeline reads a printed marker right); missing = 1. MARKER_CM=.. or MARKER_SCALE=.. on the command line: as given.
MARKER_SCALE_CFG  = $(call PCFG,marker_size_scale,)
MARKER_SCALE_FILE = $(if $(CAMFILE_USE),$(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py marker.size_scale $(CAMFILE_USE) 2>/dev/null))
MARKER_SCALE ?= $(if $(call _CLI,MARKER_CM),1,$(if $(filter from_cameras_file,$(MARKER_SCALE_CFG)),$(or $(MARKER_SCALE_FILE),1),$(or $(MARKER_SCALE_CFG),1)))
MARKER_SCALE_SRC = $(if $(call _CLI,MARKER_SCALE),the command line,$(if $(call _CLI,MARKER_CM),MARKER_CM on the command line: not scaled,$(if $(filter from_cameras_file,$(MARKER_SCALE_CFG)),$(if $(MARKER_SCALE_FILE),$(CAMFILE_USE),no marker.size_scale in the cameras_file '$(or $(CAMFILE_USE),missing)': 1),$(if $(MARKER_SCALE_CFG),the profile $(PROFILE),default 1))))
MARKER_M = $(shell awk 'BEGIN{printf "%g", $(MARKER_CM)/100*$(MARKER_SCALE)}')

# (the ArUco detector of the real profiles runs inside make camera, see _real_camera above)

# camera poses from floor reference markers: make aruco_extrinsics REFS=path/to/refs.yaml [CAMERAS_FILE=...]
REFS ?= $(WS)/src/aruco_detection/config/references_example.yaml
CAMERAS_FILE ?= $(WS)/src/aruco_detection/config/cameras_real.yaml
aruco_extrinsics: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run aruco_detection aruco_extrinsics --ros-args -p cameras_file:=$(CAMERAS_FILE) -p reference_file:=$(REFS) \
		-p out:=/home/magis/.magis/cameras/cameras_refined.yaml \
		-r /cam1/markers:=/real/camera/markers -r /cam1/camera_info:=/real/camera/camera_info \
		-r /cam2/markers:=/real/camera2/markers -r /cam2/camera_info:=/real/camera2/camera_info $(ARGS)'

# make calibrate [MODE=udp|usb] [SIZE=9x6] [SQUARE=0.025]: the ROS camera_calibration GUI on the live camera (starts the driver itself, stop
# `make camera` first: one receiver of the Jetson UDP port). SIZE = inner corners of the board, SQUARE = square side in metres.
# udp (Jetson pole camera) -> $(CAM_DIR)/cam1_pole.yaml, usb -> cam1_c920.yaml; the old file is kept as .bak. In the window: move the board
# until X/Y/Size/Skew are green, CALIBRATE, SAVE (the file is written when you close the window).
CALIB_SIZE   ?= $(or $(SIZE),9x6)
CALIB_SQUARE ?= $(or $(SQUARE),0.025)
CALIB_MODE   := $(if $(filter usb USB,$(MODE)),usb,udp)
CALIB_FILE   := $(if $(filter usb,$(CALIB_MODE)),cam1_c920.yaml,cam1_pole.yaml)
calibrate: ws-check
	@xhost +local: >/dev/null 2>&1 || true
	@test -n "$(DISPLAY)" || { echo "no display (DISPLAY is empty): run it from the desktop session"; exit 1; }
	@mkdir -p $(CAM_DIR)
	$(DOCKER_RUN) --name magis-run-$$$$ --group-add video $(if $(filter usb,$(CALIB_MODE)),$(foreach d,$(wildcard $(CAMERA_DEVICE)),--device $(d)),) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch camera_driver camera_driver.launch.py config:=$(CAMERA_CONFIG) mode:=$(CALIB_MODE) publish_raw:=true strict:=false >/tmp/camera_driver.log 2>&1 & \
		sleep 6; rm -f /tmp/calibrationdata.tar.gz; \
		ros2 run camera_calibration cameracalibrator --size $(CALIB_SIZE) --square $(CALIB_SQUARE) --no-service-check --ros-args -r image:=/real/camera/image_raw; \
		kill %1 2>/dev/null; \
		test -f /tmp/calibrationdata.tar.gz || { echo "no result: press CALIBRATE and then SAVE in the window (camera log: tail /tmp/camera_driver.log)"; exit 1; }; \
		cd /tmp && tar xzf calibrationdata.tar.gz ost.yaml && \
		{ test ! -f /home/magis/.magis/cameras/$(CALIB_FILE) || cp /home/magis/.magis/cameras/$(CALIB_FILE) /home/magis/.magis/cameras/$(CALIB_FILE).bak; } && \
		cp ost.yaml /home/magis/.magis/cameras/$(CALIB_FILE) && \
		echo "wrote $(CAM_DIR)/$(CALIB_FILE) (restart make camera)"'

# regenerate the marker textures + Ogre material (committed: only needed to change them)
aruco_textures:
	python3 $(WS)/src/magis_gazebo/scripts/make_aruco_textures.py

# unit tests in the container (build first: make build)
test: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-run-$$$$ -e PYTHONDONTWRITEBYTECODE=1 $(IMAGE) bash -c '\
		source install/setup.bash && \
		(cd $(WS)/src/aruco_detection && python3 -m pytest -q -p no:cacheprovider test); ARUCO=$$?; \
		(cd $(WS)/src/camera_driver && python3 -m pytest -q -p no:cacheprovider test); CAMERA=$$?; \
		(cd $(WS)/src/localization_eval && python3 -m pytest -q -p no:cacheprovider test); EVALP=$$?; \
		(cd $(WS)/src/magis_mocap_udp && python3 -m pytest -q -p no:cacheprovider test); MOCAP=$$?; \
		(cd $(WS)/src/magisros/magisros && python3 -m pytest -q -p no:cacheprovider test); MAGISROS=$$?; \
		build/ekf_fusion/ekf_fusion_tests; FUSION=$$?; \
		build/magis_swarm_control/camera_view_test && build/magis_swarm_control/yaw_lock_test && \
		build/magis_swarm_control/fault_hold_test && build/magis_swarm_control/start_spread_test && build/magis_swarm_control/view_fit_test && build/magis_swarm_control/formation_settle_test && build/magis_swarm_control/retreat_test; SWARM=$$?; \
		test $$ARUCO -eq 0 && test $$CAMERA -eq 0 && test $$EVALP -eq 0 && test $$MOCAP -eq 0 && test $$MAGISROS -eq 0 && test $$FUSION -eq 0 && test $$SWARM -eq 0'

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

# ---- Mocap ground truth: the lab's ROS 1 mocap over UDP (MOCAP_README.md) -----------------------------
# lab PC:  src/magis_mocap_udp/lab_pc/ (debug kit + senders, see its README.txt)
#   profile real-vision-test: make record NAME=calib (move drone 1 around, Ctrl-C), then make mocap_extrinsics RUN=calib_...
#   -> calibration/output/cameras_mocap.yaml (the camera pose in the mocap frame), which the profile gives to aruco and ekf_fusion
# the extrinsics calibration always uses ArUco marker 1: the mocap body drone1 and the raw detection /raw_aruco_detection/drone1/odom;
# the marker size is the one make aruco used (MARKER_CM). A plate instead: ARGS="--mocap-topic /real/mocap/charuco/pose"
# the receiver's options come from config/real.yaml (mocap.receiver); MOCAP_PORT=... etc. on the command line override one run
MOCAP_PORT  ?= $(call RC,mocap.receiver.port,5555)
MOCAP_STAMP ?= $(call RC,mocap.receiver.stamp,auto)
MOCAP_YUP   ?= $(call RC,mocap.receiver.y_up,false)
MOCAP_NAMES ?= $(call RC,mocap.receiver.body_names,)
MOCAP_WORLD ?= $(call RC,mocap.receiver.world_offset,0.0,0.0,0.0)
MOCAP_WORLD_YAW ?= $(call RC,mocap.receiver.world_yaw_deg,0.0)
override_arg = $(if $(filter command line environment,$(origin $(1))),$(2):=$($(1)))
comma := ,
MOCAP_FILE  ?= $(WS)/calibration/output/cameras_mocap.yaml
MOCAP_LAUNCH = ros2 launch magis_mocap_udp mocap.launch.py config:=$(REAL_CONFIG) $(call override_arg,MOCAP_PORT,port) \
	$(call override_arg,MOCAP_STAMP,stamp) $(call override_arg,MOCAP_YUP,y_up) $(call override_arg,MOCAP_NAMES,body_names) \
	$(call override_arg,MOCAP_WORLD,world_offset) $(call override_arg,MOCAP_WORLD_YAW,world_yaw_deg)

# the UDP receiver -> /real/mocap/<body>/pose + /velocity (options: config/real.yaml); step `mocap` of the profile real-mocap
_real_mocap: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-mocap $(IMAGE) bash -c 'source install/setup.bash && $(MOCAP_LAUNCH)'

# raw UDP check (no ROS): is anything arriving from the lab PC, in which format? (stop make mocap /  first)
mocap_probe: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) python3 -u $(WS)/src/magis_mocap_udp/magis_mocap_udp/probe.py $(MOCAP_PORT)

# RUN=<run of make record> (or latest, a number of make runs, a name) or BAG=<bag folder>
mocap_extrinsics: ws-check
	@test -n "$(RUN)$(BAG)" || { echo "usage: make mocap_extrinsics RUN=calib_...   (a run recorded with make record NAME=calib)"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run magis_mocap_udp mocap_extrinsics $(if $(RUN),$$(ros2 run localization_eval localization_runs path $(RUN))/bag,$(abspath $(BAG))) \
		--out $(MOCAP_FILE) $(ARGS)'

# the camera's world (ChArUco board, locate_roof_camera.py --board-is-world) vs the mocap frame, from the board's mocap body `charuco`
# recorded during the whole board session (make mocap + make bag NAME=board_calib NOIMAGES=1). Runs on the HOST (python3 + scipy,
# like the calibration scripts). H = height of the body origin above the printed surface [m]. -> $(MOCAP_FILE) (+ _report.txt)
board_mocap_calib:
	@test -n "$(BAG)" -a -n "$(H)" || { echo "usage: make board_mocap_calib BAG=~/.magis/bags/board_calib_<time> H=<body origin height above the print, m>"; exit 1; }
	python3 -I $(WS)/calibration/mocap_board_align.py --bag $(BAG) --body-height $(H) --out $(MOCAP_FILE) $(ARGS)


# make calibration_ext: the roof camera's pose (extrinsics) from the ChArUco board on the floor = calibration/locate_roof_camera.py
# --board-is-world (calibration/README.md 3), on the HOST like the other calibration scripts, interactive (it asks per placement).
#   camera            found by itself like make camera (MODE=auto, scripts/detect_camera.py): Jetson PCAM frames arriving on UDP 5600
#                     -> --jetson (lens ~/.magis/cameras/cam1_pole.yaml), else the USB C920 (the script opens /dev/cam1 or the first
#                     Logitech; lens cam1_c920.yaml). Pin it with MODE=udp|usb or CAM_DEVICE=/dev/videoN.
#   SESSION=name      frames stored in calibration/output/sessions/<name> (default roof_<date>_<time>, an existing session is never
#                     overwritten); re-solve them with SOLVE=1 (without SESSION: the newest session)
#                     (no camera needed: the Jetson lens unless MODE=usb / CAM_DEVICE= says the frames came from the USB camera)
#   SQUARE=<mm>       measured square size of the print (default 85.0 = calibration.charuco_square of config/markers.yaml)
#   MARKER=<mm>       measured ArUco marker inside the board squares (default 59.5 = calibration.charuco_marker of markers.yaml)
#   TEST_MARKER=<mm>  the small separate test marker below the grid (default 49.5 = calibration.test_marker_mm; gives corner_grow_px)
#   MEASURED=1        the tape-measure mode (you type every placement's position) instead of --board-is-world
#   CALIB_BOARD=old|<yaml>  the board: default the drone-marker board (charuco_7x5_85mm_drone_A1); old = the 8x6 board with the test marker
#   placements        floor (camera pose) and raised (any height / tilt: drone marker calibration; an optional typed height is
#                     checked against the picture and then helps the camera pose, ARGS="--height-tol-mm 40 --ignore-heights")
#   ARGS="..."        anything else of locate_roof_camera.py (--frames, --focus, ...)
# The previous cameras_calibrated.yaml is kept as cameras_calibrated.<time>.yaml.
CALIB_SESSION ?= $(if $(SOLVE),$(notdir $(patsubst %/,%,$(shell ls -td $(WS)/calibration/output/sessions/*/ 2>/dev/null | head -1))),roof_$(shell date +%Y%m%d_%H%M))
# CALIB_BOARD=old = the 8x6 board without drone markers, CALIB_BOARD=<file.yaml> any board file (default: calibration.board of markers.yaml)
CALIB_BOARD_ARG = $(if $(CALIB_BOARD),--board $(if $(filter old,$(CALIB_BOARD)),boards/charuco_8x6_85mm_A1.yaml,$(abspath $(CALIB_BOARD))))
CALIB_SRC = $(if $(CAM_DEVICE),usb,$(if $(and $(SOLVE),$(filter auto,$(MODE_REQ))),jetson,$(MODE)))
CALIB_WHY = $(if $(or $(CAM_DEVICE),$(SOLVE)),,$(_AUTO_WHY))
# a running camera container holds the camera / UDP port 5600: the detection would not see the frames, the script could not open them
# (SOLVE=1 re-solves stored frames: no camera, no check)
_calib_cam_free:
	@if [ -z "$(SOLVE)" ] && docker ps --format '{{.Names}}' 2>/dev/null | grep -qE '^magis-(camera|dbg-cam)'; then \
		echo "a camera container is running (it holds the camera / UDP port 5600): make stop first"; exit 1; fi
calibration_ext: _calib_cam_free
	@case "$(CALIB_SRC)" in jetson|usb) ;; \
		*) echo "no camera for the calibration: $(or $(CALIB_WHY),MODE=$(CALIB_SRC) is not udp or usb)"; exit 1;; esac
	@echo "camera: $(CALIB_SRC)$(if $(CALIB_WHY), ($(CALIB_WHY)))   session: $(or $(SESSION),$(CALIB_SESSION))"
	@f=$(WS)/calibration/output/cameras_calibrated.yaml; b=$${f%.yaml}.$$(date +%Y%m%d_%H%M%S).yaml; \
		if test -f $$f; then cp $$f $$b && echo "kept the old pose as $$b"; fi
	cd $(WS)/calibration && python3 -I locate_roof_camera.py $(if $(MEASURED),,--board-is-world) $(CALIB_BOARD_ARG) \
		$(if $(filter jetson,$(CALIB_SRC)),--jetson,$(if $(CAM_DEVICE),--device $(CAM_DEVICE))) \
		--session $(or $(SESSION),$(CALIB_SESSION)) $(if $(SQUARE),--square-mm $(SQUARE)) \
		$(if $(MARKER),--charuco-marker-mm $(MARKER)) $(if $(TEST_MARKER),--marker-mm $(TEST_MARKER)) $(if $(SOLVE),--solve-only) $(ARGS)

# ---- profiles: choose the test ONCE, then the same short commands in every terminal -------------------------------------------
#   make use real-camera | real-mocap | real-vision-test | gazebo-camera   (remembered in .magis_profile, shared by all terminals; `make use` shows it)
#   make camera | aruco | drones | ekf_fusion | mocap | controller | eval | record   (the steps of the profile; every one prints `profile: ...`)
# A profile (src/magis_bringup/profiles/<name>.yaml) names the environment (real | gazebo), the steps and the values that were typed
# before (camera mode, TOF, drone count, ...). The settings of each step stay in the config file of its package.
comma := ,
empty :=
space := $(empty) $(empty)
PROFILE_FILE := $(WS)/.magis_profile
PROFILE_DIR  := $(WS)/src/magis_bringup/profiles
PROFILES     := $(sort $(basename $(notdir $(wildcard $(PROFILE_DIR)/*.yaml))))
PROFILE      ?= $(strip $(shell cat $(PROFILE_FILE) 2>/dev/null))
PCFG         = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(PROFILE_DIR)/$(PROFILE).yaml 2>/dev/null),$(2))
STEP_ENV     := $(call PCFG,env,)
STEP_TEST    := $(call PCFG,test,)
STEPS        := $(subst $(comma),$(space),$(call PCFG,steps,))
ifeq ($(firstword $(MAKECMDGOALS)),use)
  USE_NAME := $(word 2,$(MAKECMDGOALS))
  ifneq ($(USE_NAME),)
    $(eval $(USE_NAME):;@:)
  endif
endif
use:
	@if [ -z "$(USE_NAME)" ]; then \
		echo "profile now: $(or $(PROFILE),none)"; echo "profiles: $(PROFILES)"; echo "choose one:  make use <profile>"; \
	elif ! echo " $(PROFILES) " | grep -q " $(USE_NAME) "; then \
		echo "unknown profile '$(USE_NAME)'; profiles: $(PROFILES)"; exit 1; \
	else \
		echo "$(USE_NAME)" > $(PROFILE_FILE); echo "profile: $(USE_NAME)"; \
		echo "steps, one terminal each, in this order: $$(python3 $(WS)/src/magis_bringup/scripts/real_config.py steps $(PROFILE_DIR)/$(USE_NAME).yaml | tr ',' ' ')"; \
	fi

define STEP
$(1):
	@test -n "$(PROFILE)" || { echo "no profile chosen yet. Choose one:  make use <$(subst $(space),|,$(PROFILES))>"; exit 1; }
	@echo "profile: $(PROFILE)   step: $(1)"
	@echo " $(STEPS) " | grep -q " $(1) " || { echo "make $(1) is not a step of the profile $(PROFILE) (its steps: $(STEPS))"; exit 1; }
	@$$(MAKE) --no-print-directory _$(STEP_ENV)_$(1) $(if $(filter drones,$(1)),$(if $(filter real,$(STEP_ENV)),REAL_MODE=$(STEP_TEST)))
endef
$(foreach s,camera aruco drones ekf_fusion mocap controller eval record,$(eval $(call STEP,$(s))))

# ---- the controller (all profiles): the number of drones and use_sim_time come from the profile ------------------------------
# the simulated drones: IDS=1,3 given on the command line, else 1..COUNT (drone K = namespace /droneK, ArUco marker K)
GZ_IDS   = $(if $(filter command line environment,$(origin IDS)),$(subst $(space),$(comma),$(strip $(IDS))),$(shell seq -s, 1 $(or $(COUNT),$(call PCFG,count,1))))
CTRL_IDS = $(if $(filter gazebo,$(STEP_ENV)),$(GZ_IDS),$(IDS))
CTRL_COUNT = $(words $(subst $(comma), ,$(CTRL_IDS)))
CTRL_SIMTIME = $(call PCFG,use_sim_time,false)
_real_controller _gazebo_controller: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	@echo "controller: drones $(CTRL_IDS) (ArUco ids), use_sim_time $(CTRL_SIMTIME); commands: ARM, TAKEOFF, ... on /swarm/command (see magis_swarm_control/README.md)"
	@bash $(WS)/src/magis_bringup/analysis/save_params.sh $(WS) controller "ids=$(CTRL_IDS) $(ARGS)"
	$(DOCKER_RUN) --name magis-controller $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_swarm_control swarm_control.launch.py ids:=$(CTRL_IDS) use_sim_time:=$(CTRL_SIMTIME) $(if $(CAMFILE_USE),cameras_file:=$(CAMFILE_USE)) $(ARGS)'

# ---- the Gazebo steps (profile gazebo-camera): everything the drone senses comes from simulated sensors ---------------------------
# camera: Gazebo + the room + the simulated camera (/gazebo/camera/...); drones: the drones, their firmware (SITL) and magisros are
# placed into that running Gazebo; aruco / ekf_fusion are the same programs as on the real drone with /gazebo/camera/... topics.
GZ_COUNT = $(words $(subst $(comma), ,$(GZ_IDS)))
GZ_WORLD = $(call PCFG,world,aruco_room)
GZ_GUI   = $(if $(filter command line environment,$(origin GUI)),$(GUI),$(call PCFG,gui,true))
GZ_IMU   = $(call PCFG,imu_rate,100)
GZ_ATT   = $(call PCFG,attitude_rate,25)
# make camera (gazebo profile) = Gazebo + the room + the simulated camera AND the ArUco detector (mode sim) in one container
_gazebo_camera: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	@echo "gazebo: world $(GZ_WORLD), gui $(GZ_GUI): /gazebo/camera/image_raw, camera_info  and the detector: /gazebo/camera/markers  (marker $(MARKER_CM) cm)"
	$(DOCKER_RUN) --name magis-gazebo $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		ros2 launch magis_bringup sim.launch.py part:=world world:=$(GZ_WORLD) gui:=$(GZ_GUI) cam_fps:=$(CAM_FPS) $(ARGS) & \
		ros2 launch aruco_detection aruco_detect.launch.py mode:=sim marker_size:=$(MARKER_M) $(ARUCO_ARGS) & \
		wait -n; echo "Gazebo or the detector stopped: stopping both"'
_gazebo_drones: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	@echo "gazebo: placing drone(s) $(GZ_IDS) (+ SITL + magisros) into the running Gazebo (start make camera first)"
	$(DOCKER_RUN) --name magis-drones-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py part:=drones ids:=$(GZ_IDS) max_count:=$(MAX_DRONES) model:=$(MODEL) \
		drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) marker_size:=$(MARKER_M) marker_dict:=$(MARKER_DICT) \
		imu_rate:=$(GZ_IMU) attitude_rate:=$(GZ_ATT) truth:=$(TRUTH) spawn_center:=$(SPAWN) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS)) $(ARGS)'
_gazebo_ekf_fusion: ws-check
	@test -f $(WS)/install/ekf_fusion/share/ekf_fusion/package.xml || $(MAKE) --no-print-directory build
	@test "$(TOF)" = true -o "$(TOF)" = false || { echo "TOF must be true or false (got '$(TOF)')"; exit 1; }
	@echo "ekf fusion (gazebo): drones $(GZ_IDS), tof $(TOF), imu_rate $(GZ_IMU)"
	@bash $(WS)/src/magis_bringup/analysis/save_params.sh $(WS) ekf "drones=$(GZ_IDS) tof=$(TOF) imu_rate=$(GZ_IMU) marker_cm=$(MARKER_CM) $(ARGS)" gazebo
	$(DOCKER_RUN) --name magis-ekf-fusion $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch ekf_fusion ekf_fusion.launch.py env:=gazebo marker_size:=$(MARKER_M) drones:=$(GZ_IDS) tof:=$(TOF) imu_rate:=$(GZ_IMU) $(ARGS)'


# ---- profile real-vision-test and the evaluation (src/localization_eval) -------------------------------------------------------------
# the camera pose file of the profile (relative to the repo): given to make aruco (raw detection) and make ekf_fusion; if it does not exist yet
# the nominal one is used and a warning says so
CAMFILE      = $(call PCFG,cameras_file,)
CAMFILE_PATH = $(if $(CAMFILE),$(if $(filter /%,$(CAMFILE)),$(CAMFILE),$(WS)/$(CAMFILE)))
CAMFILE_USE  = $(if $(CAMFILE_PATH),$(if $(wildcard $(CAMFILE_PATH)),$(CAMFILE_PATH)))
CAMFILE_CHECK = @$(if $(CAMFILE_PATH),$(if $(wildcard $(CAMFILE_PATH)),echo "camera pose: $(CAMFILE_PATH)",echo "WARNING: $(CAMFILE_PATH) does not exist yet: the NOMINAL camera pose is used. First: make record NAME=calib, then make mocap_extrinsics RUN=calib_..."),true)
EXTR_FILE    = $(or $(call PCFG,extrinsics_file,),calibration/output/cameras_mocap.yaml)
NAME        ?= run
NOTE        ?=
PLOT        ?= true
PLOT_DRONE   = $(if $(filter false 0 no off,$(PLOT)),0,$(or $(DRONE_PLOT),$(firstword $(subst $(comma), ,$(EVAL_IDS)))))
IMAGES      ?= 0
TRUTH       ?= $(call PCFG,truth,false)
EVAL_IDS     = $(CTRL_IDS)
EVAL_SOURCE  = $(if $(filter gazebo,$(STEP_ENV)),gazebo,mocap_drone)
# one live window per drone (each drone is compared with its own mocap body); PLOT=false: no window, DRONE_PLOT=2: only that drone
PLOT_DRONES  = $(if $(filter false 0 no off,$(PLOT)),,$(or $(DRONE_PLOT),$(EVAL_IDS)))
EVAL_SIMTIME = $(if $(filter gazebo,$(STEP_ENV)),true,false)
RUN_NEW      = ros2 run localization_eval localization_runs new "$(NAME)" --note "$(NOTE)" --set profile=$(PROFILE) --set env=$(STEP_ENV) --set drones=$(EVAL_IDS) \
	--set cameras_file=$(or $(CAMFILE_USE),) --set extrinsics_file=$(EXTR_FILE_ABS) --set tof=$(TOF) --set imu_rate=$(if $(filter gazebo,$(STEP_ENV)),$(GZ_IMU),$(call RC,camera.imu_rate,25)) --set marker_size=$(MARKER_M)
EXTR_FILE_ABS = $(if $(filter /%,$(EXTR_FILE)),$(EXTR_FILE),$(WS)/$(EXTR_FILE))
# the mocap bodies recorded: those of config/real.yaml
REC_MOCAP    = $(foreach b,$(filter-out -,$(subst $(comma), ,$(MOCAP_NAMES))),/real/mocap/$(b)/pose /real/mocap/$(b)/velocity)
REC_RAW      = $(sort /raw_aruco_detection/drone1/odom $(foreach d,$(subst $(comma), ,$(EVAL_IDS)),/raw_aruco_detection/drone$(d)/odom))
REC_COMMON   = $(foreach d,$(subst $(comma), ,$(EVAL_IDS)),/drone$(d)/magisros/imu/data /drone$(d)/magisros/attitude /drone$(d)/magisros/altitude /drone$(d)/magisros/tof)
REC_REAL     = /real/camera/markers /real/camera/camera_info $(REC_RAW) $(REC_COMMON) $(REC_MOCAP) $(if $(filter 1 true,$(IMAGES)),/real/camera/image_raw/compressed)
REC_GAZEBO   = /gazebo/camera/markers /gazebo/camera/camera_info $(REC_RAW) $(REC_COMMON) $(if $(filter true,$(TRUTH)),$(foreach d,$(subst $(comma), ,$(EVAL_IDS)),/drone$(d)/gz/odom))

_real_eval _gazebo_eval: ws-check
	@test -f $(WS)/install/localization_eval/share/localization_eval/package.xml || $(MAKE) --no-print-directory build
	@$(if $(filter gazebo,$(STEP_ENV)),test "$(TRUTH)" = true || { echo "profile gazebo-camera: the evaluation needs the Gazebo pose as truth: restart make drones with TRUTH=true"; exit 1; },true)
	@echo "evaluation: drones $(EVAL_IDS), truth from the $(EVAL_SOURCE)$(if $(filter mocap_drone mocap,$(EVAL_SOURCE)), (the drone bodies; camera pose + time offset from $(EXTR_FILE))), windows: $(if $(PLOT_DRONES),drone $(PLOT_DRONES),none), run name $(NAME)"
	$(DOCKER_RUN) --name magis-eval $(IMAGE) bash -c '\
		source install/setup.bash && \
		RUN=$$($(RUN_NEW) --reuse 120 --without csv) && echo "run folder: $$RUN" && \
		ros2 launch localization_eval eval.launch.py drones:=$(EVAL_IDS) run_dir:=$$RUN $(if $(PLOT_DRONES),plot_drones:=$(PLOT_DRONES)) source:=$(EVAL_SOURCE) \
		extrinsics_file:=$(EXTR_FILE_ABS) use_sim_time:=$(EVAL_SIMTIME) $(ARGS)'

_real_record _gazebo_record: ws-check
	@test -f $(WS)/install/localization_eval/share/localization_eval/package.xml || $(MAKE) --no-print-directory build
	@echo "recording the inputs of drones $(EVAL_IDS) into the run '$(NAME)' (Ctrl-C to stop)"
	$(DOCKER_RUN) --name magis-record $(IMAGE) bash -c '\
		source install/setup.bash && \
		RUN=$$($(RUN_NEW) --reuse 120 --without bag) && echo "run folder: $$RUN" && \
		ros2 bag record -o $$RUN/bag --qos-profile-overrides-path $(WS)/src/localization_eval/config/bag_qos.yaml \
		$(if $(filter gazebo,$(STEP_ENV)),$(REC_GAZEBO),$(REC_REAL))'

# after the test, any time, no profile needed
runs: ws-check
	@$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && ros2 run localization_eval localization_runs list'

# make report RUN=latest|<number of make runs>|<name>|a,b  [SEGMENT=12:40] [DRONE_N=1]
report: ws-check
	@test -n "$(RUN)" || { echo "usage: make report RUN=latest|<number>|<name>|a,b [SEGMENT=12:40] [DRONE_N=1]   (make runs lists them)"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run localization_eval localization_report "$(RUN)" $(if $(SEGMENT),--segment $(SEGMENT)) $(if $(DRONE_N),--drone $(DRONE_N))'

# make replay RUN=<run with a bag>  [SET="camera.pos_noise_xy=0.003 imu.accel_noise=0.5"] [RATE=1.0]: the whole chain again on the recorded inputs
replay: ws-check
	@test -n "$(RUN)" || { echo "usage: make replay RUN=<run recorded with make record> [SET=\"key=value ...\"] [RATE=1.0]"; exit 1; }
	@test -f $(WS)/install/localization_eval/share/localization_eval/package.xml || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-replay $(IMAGE) bash -c '\
		source install/setup.bash && \
		SRC=$$(ros2 run localization_eval localization_runs path "$(RUN)") && \
		OUT=$$(ros2 run localization_eval localization_runs new "$$(basename $$SRC)_replay" --set replay_of=$$SRC --set "settings=$(SET)") && \
		echo "replaying $$SRC -> $$OUT" && \
		ros2 launch localization_eval replay.launch.py run:=$$SRC out_dir:=$$OUT set:="$(SET)" rate:=$(or $(RATE),1.0) plot_drone:=$(PLOT_DRONE_REPLAY) $(ARGS) && \
		ros2 run localization_eval localization_report $$OUT'
PLOT_DRONE_REPLAY = $(if $(filter true 1 yes,$(PLOT)),$(or $(DRONE_PLOT),1),0)

# run one command in a workspace container, e.g.  make run CMD="ros2 topic list"
run: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(CMD)'

# ---- look at the topics without opening a shell -------------------------------------------------------------------------------
# Always use these (or make dev), NOT a plain terminal: the container knows every message type of this workspace (aruco_detection_msgs,
# magisros_msgs, ...); a normal terminal of your laptop (ROS 2 Humble, workspace not loaded) answers "The message type ... is invalid".
#   make topics                           every topic and its type
#   make hz   T=/real/camera/markers [SEC=10]   the rate of a topic (also best-effort ones: the camera, the detector), SEC: stop after
#   make echo T=/raw_aruco_detection/drone1/odom [SEC=3] [FIELD=pose.pose.position]    print it (SEC: stop after that many seconds)
#   make info T=/real/camera/markers      publishers, subscribers and QoS
topics: ws-check
	@$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && ros2 topic list -t'

hz: ws-check
	@test -n "$(T)" || { echo "usage: make hz T=/topic"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && python3 $(WS)/src/magis_bringup/scripts/topic_hz.py $(T) $(SEC)'

echo: ws-check
	@test -n "$(T)" || { echo "usage: make echo T=/topic [SEC=3] [FIELD=pose.pose.position]"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(if $(SEC),timeout $(SEC)) ros2 topic echo --qos-reliability best_effort $(if $(FIELD),--field $(FIELD)) $(T)'

info: ws-check
	@test -n "$(T)" || { echo "usage: make info T=/topic"; exit 1; }
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && ros2 topic info -v $(T)'

stop:
	-@tmux kill-session -t magis 2>/dev/null
	-@tmux kill-session -t magiscam 2>/dev/null
	-@docker --context $(CONTEXT) ps -q --filter name=magis- | xargs -r docker --context $(CONTEXT) stop

# ---- make start: the whole profile in one tmux session, the steps one by one, each after the previous one proved itself ----------
#   make start [COUNT=2] [IDS=1,3] [GATE_TIMEOUT=90]     panes: steps of the profile, live topic checklist, controller (see scripts/start.py)
# The gate of a step = its topics flow (scripts/start_gates.py); a gate that fails stops the chain and turns the status line red.
BODIES        = $(call RC,mocap.receiver.body_names,)
GATE_TIMEOUT ?= 0
START_COMMON  = --profile $(PROFILE) --ws $(WS) --ids $(CTRL_IDS) --bodies "$(BODIES)" $(if $(CAMERA_TEST),--env $(CAMERA_ENV))
start:
	@test -n "$(PROFILE)" || { echo "no profile chosen yet. Choose one:  make use <$(subst $(space),|,$(PROFILES))>"; exit 1; }
	@python3 $(WS)/src/magis_bringup/scripts/start.py $(START_COMMON) --timeout $(GATE_TIMEOUT) --overrides "$(MAKEOVERRIDES)"

# make camera_test: ONLY the camera and the ArUco detector, no use case, no drones: a tmux window with the camera + detector, the topics
# (camera, detection, ids in view) and the picture with the detected markers (rqt_image_view) opens by itself.   make stop closes it.
#   make camera_test [MODE=auto|udp|usb|jetson_http|browser] [CAM_DEVICE=/dev/videoN] [MARKER_CM=6]      (a USB camera is found by name)
CAMERA_ENV ?= real
camera_test:
	@python3 $(WS)/src/magis_bringup/scripts/start.py --camera-test --env $(CAMERA_ENV) --profile camera-test --ws $(WS) --ids 1 --timeout $(GATE_TIMEOUT) --overrides "$(MAKEOVERRIDES)"

# make view: the camera picture with the detected markers drawn in (rqt_image_view on the detector's debug image, topic given: nothing to
# select). make start opens it by itself after the camera step, as its own window. The detector publishes it at debug_image_hz (2 Hz).
VIEW_TOPIC = $(if $(filter gazebo,$(STEP_ENV)),/gazebo/camera/debug_image,/real/camera/debug_image)
view: ws-check
	@test -n "$(DISPLAY)" || { echo "no display (DISPLAY is empty): run it from the desktop session"; exit 1; }
	@echo "image view: $(VIEW_TOPIC) (the camera with the detected markers); close the window or make stop to end it"
	@$(DOCKER_RUN) --name magis-view $(IMAGE) bash -c 'source install/setup.bash && ros2 run rqt_image_view rqt_image_view $(VIEW_TOPIC)'

# used by start (one container each)
_gate: ws-check
	@$(DOCKER_RUN) --name magis-gate-$$$$ $(IMAGE) bash -c 'source install/setup.bash && python3 $(WS)/src/magis_bringup/scripts/start_ros.py gate $(GATE_STEP) $(START_COMMON) --timeout $(GATE_TIMEOUT)'

_monitor: ws-check
	@$(DOCKER_RUN) --name magis-monitor $(IMAGE) bash -c 'source install/setup.bash && python3 $(WS)/src/magis_bringup/scripts/start_ros.py monitor $(START_COMMON)'

clean-ws:
	rm -rf $(WS)/build $(WS)/install $(WS)/log

clean: clean-ws
	$(MAKE) -C $(FW) TARGET=SITL clean
	rm -rf $(FW_FOXY_BUILD)

# profile-free debug targets (cam_check, mocap_check, drones_live, doctor, bag): src/magis_bringup/debug/README.md
include $(WS)/src/magis_bringup/debug/debug.mk

# automatic recording of every test + graphs (analyze.sh): src/magis_bringup/analysis/README.md
include $(WS)/src/magis_bringup/analysis/analysis.mk
