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
FCU     ?= $(shell python3 $(WS)/src/magis_bringup/scripts/drones.py fcu $(DRONES) 2>/dev/null || echo tcp://192.168.4.1:23)
MOCAP   ?= true
MAX_DRONES ?= 10
GPU     ?= auto
RUN_DIR ?= $(HOME)/.magis/sitl
ROS_DOMAIN_ID ?= 0
# ArUco camera tracking (aruco_detection)
MARKER_CM  ?= 5
MARKER_DICT ?= 3x3
CAM_FPS    ?= 30
ODOM       ?=
ARUCO_WORLD ?= aruco_room
SPAWN      ?= 0,0
MOCAP_SOURCE ?=
CAM_DIR    ?= $(HOME)/.magis/cameras
EVAL_DIR   ?= $(HOME)/.magis/aruco_eval
SERIAL_DEVICE ?= $(firstword $(wildcard /dev/ttyUSB*) /dev/ttyUSB0)

# Container builds go to their own dirs (Ubuntu 20.04 glibc != host glibc).
FW_FOXY_BUILD := $(FW)/Build/foxy
SITL_FOXY_BIN := $(FW_FOXY_BUILD)/SITL/magis_sitl

# colcon only sees these (src/MagisV2 is the firmware, not a ROS package)
COLCON_PATHS := src/magis_gazebo src/magisros src/magis_swarm_control src/aruco_detection_msgs src/camera_driver src/aruco_detection src/ekf_fusion src/magis_mocap_udp src/magis_bringup src/pluto_ros2_package

# "make sim-lite 3" / "make mocap_record 2": a trailing number is the drone count
COUNT_GOALS := sim-lite mocap_record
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
	-w $(WS)

.PHONY: _real_drones _real_camera _real_aruco _real_ekf_fusion _real_mocap _real_controller _gazebo_controller _gazebo_camera _gazebo_aruco _gazebo_drones _gazebo_ekf_fusion docker_app drones_check camera aruco drones ekf_fusion mocap controller use preview run help fw flash st-flash fw-clean sitl sitl-test sim-lite docker build dev shell stop clean clean-ws ws-check aruco_extrinsics aruco_calib aruco_textures test mocap mocap_record mocap_extrinsics mocap_compare mocap_probe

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
	@echo "                               (gazebo: make camera starts Gazebo + room + camera, make drones places COUNT=N drones into it)"
	@echo "  make use                     show the current profile"
	@echo ""
	@echo "Real drones (MSP over WiFi / serial, same ROS topics as sim)"
	@echo "  make drones_check            check the drones of drones.yaml (reachable, IP moved)"
	@echo "  steps (see make use): make camera [MODE=usb|browser], make aruco, make drones [FCU=...], make ekf_fusion [TOF=true|false],"
	@echo "                               make mocap, make controller; settings: config/real.yaml, camera_driver.yaml, ekf_fusion/config/real.yaml"
	@echo "  make aruco_extrinsics REFS=refs.yaml      camera poses from floor reference markers"
	@echo "  make aruco_calib             intrinsics of the camera (camera_calibration, checkerboard)"
	@echo ""
	@echo "Mocap ground truth (lab ROS 1 mocap over UDP, docs/mocap/README.md)"
	@echo "  make mocap                           receiver (terminal A): /real/mocap/<body>/pose + /velocity for the bodies of config/real.yaml"
	@echo "  make mocap_record [N] NAME=run1      receiver + bag of mocap, markers, estimator odom -> mocap_bags/ (IMAGES=1 adds images)"
	@echo "  make mocap_extrinsics BAG=...        camera pose in the mocap frame -> calibration/output/cameras_mocap.yaml"
	@echo "  make mocap_compare BAG=...           camera vs mocap: errors, csv, plots -> <bag>/compare/"
	@echo "  make mocap_probe                     raw UDP check: does anything arrive from the lab PC, which format?"
	@echo "                                       options live in config/real.yaml; one run: MOCAP_PORT=.. MOCAP_NAMES=.. MOCAP_STAMP=.. MOCAP_YUP=.. MOCAP_WORLD=.. MOCAP_WORLD_YAW=.."
	@echo "  make preview [MODEL=$(MODEL)]   render a model to $(RUN_DIR)/preview/ (iso, top, side)"
	@echo "  make run CMD=\"...\"           one command in a workspace container"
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
	@mkdir -p $(RUN_DIR) $(CAM_DIR) $(EVAL_DIR)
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
	@echo "drones: $(FCU)"
	$(if $(REAL_MODE),@echo "mode: $(REAL_MODE)  (every topic from $(REAL_CONFIG))")
	@echo "odometry source: $(if $(filter camera,$(REAL_MODE)),none here: make ekf_fusion makes /droneK/odom,$(or $(MOCAP_SOURCE),$(if $(REAL_MODE),from $(REAL_CONFIG),pose: /vrpn_mocap/droneK/pose)))"
	$(DOCKER_RUN) --name magis-real --group-add dialout \
		$(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup real.launch.py fcu_urls:=$(FCU) mocap:=$(MOCAP) $(if $(PLUGINS),plugins:=$(PLUGINS)) \
		$(if $(REAL_MODE),mode:=$(REAL_MODE) config:=$(REAL_CONFIG)) \
		$(if $(MOCAP_SOURCE),mocap_source:=$(MOCAP_SOURCE)) $(ARGS)'

# the drones of $(DRONES): reachable? (laptop must be on their router)
drones_check:
	@python3 $(WS)/src/magis_bringup/scripts/drones.py check $(DRONES)

# ---- the camera driver (src/camera_driver): a USB camera or a browser webcam ------------------------------------------
#   make camera                 the mode in config/camera_driver.yaml (usb)
#   make camera MODE=usb        the USB camera (/dev/cam1), read directly; focus / exposure / gain are set
#   make camera MODE=browser    a webcam captured by a web page: open http://localhost:<port> and press Start
# Both publish /real/camera/image_raw/compressed + /real/camera/camera_info; every setting is in the config file.
CAMERA_CONFIG ?= $(WS)/src/camera_driver/config/camera_driver.yaml
CAMCFG = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(CAMERA_CONFIG) 2>/dev/null),$(2))
MODE ?= $(or $(mode),$(call PCFG,camera_mode,),$(call CAMCFG,camera_driver.mode,usb))
# typed on the command line for one run (they replace the value of the config file):
#   make camera MODE=usb CAM_DEVICE=/dev/video0      make camera MODE=browser CAM_PORT=8081      CAM_RAW=true (calibration)  CAM_STRICT=false
CAMERA_DEVICE = $(or $(CAM_DEVICE),$(call CAMCFG,camera_driver.usb.device,/dev/cam1))
CAMERA_PORT = $(or $(CAM_PORT),$(call CAMCFG,camera_driver.browser.port,8080))
_real_camera: ws-check
	@test -f $(WS)/install/camera_driver/share/camera_driver/package.xml || $(MAKE) --no-print-directory build
	@test "$(MODE)" = usb -o "$(MODE)" = browser || { echo "MODE must be usb or browser (got '$(MODE)')"; exit 1; }
	@echo "camera driver: mode $(MODE)  (every setting from $(CAMERA_CONFIG))"
	$(if $(filter browser,$(MODE)),@echo "browser: open http://localhost:$(CAMERA_PORT) and press Start")
	$(DOCKER_RUN) --name magis-camera --group-add video \
		$(if $(filter usb,$(MODE)),$(foreach d,$(wildcard $(CAMERA_DEVICE)),--device $(d))) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch camera_driver camera_driver.launch.py config:=$(CAMERA_CONFIG) mode:=$(MODE) \
		$(if $(CAM_DEVICE),device:=$(CAM_DEVICE)) $(if $(CAM_PORT),port:=$(CAM_PORT)) $(if $(CAM_RAW),publish_raw:=$(CAM_RAW)) $(if $(CAM_STRICT),strict:=$(CAM_STRICT)) $(ARGS)'

# ---- the EKF fusion for the camera test (src/ekf_fusion): the filter + drone_odom_publisher -> /droneK/odom ----------------------
#   make ekf_fusion TOF=false     camera + IMU + FC attitude          make ekf_fusion TOF=true     also the ToF range /droneK/magisros/tof
# Start it AFTER make camera, make aruco and make drones. The drone numbers follow make drones (drones.yaml or FCU=...);
# the IMU rate is the `camera.imu_rate` of config/real.yaml, the same value make drones gives to magisros.
EKF_CONFIG ?= $(WS)/src/ekf_fusion/config/real.yaml
EKFCFG = $(or $(shell python3 $(WS)/src/magis_bringup/scripts/real_config.py $(1) $(EKF_CONFIG) 2>/dev/null),$(2))
TOF ?= $(or $(call PCFG,tof,),false)
EKF_DRONES = $(shell seq -s, 1 $(words $(subst $(comma), ,$(FCU))))
_real_ekf_fusion: ws-check
	@test -f $(WS)/install/ekf_fusion/share/ekf_fusion/package.xml || $(MAKE) --no-print-directory build
	@test "$(TOF)" = true -o "$(TOF)" = false || { echo "TOF must be true or false (got '$(TOF)')"; exit 1; }
	@echo "ekf fusion: drones $(EKF_DRONES), tof $(TOF), imu_rate $(call RC,camera.imu_rate,25)  (settings: $(EKF_CONFIG))"
	$(DOCKER_RUN) --name magis-ekf-fusion $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch ekf_fusion ekf_fusion.launch.py config:=$(EKF_CONFIG) drones:=$(EKF_DRONES) tof:=$(TOF) imu_rate:=$(call RC,camera.imu_rate,25) $(ARGS)'

# ---- ArUco camera tracking (aruco_detection) ---------------------------------------------------
MARKER_M = $(shell awk 'BEGIN{printf "%g", $(MARKER_CM)/100}')

# real camera: ArUco detection -> /real/camera/markers (the camera is started by make drones; ekf_fusion reads the markers)
_real_aruco: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-aruco $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch aruco_detection aruco_detect.launch.py mode:=real $(ARGS)'

# camera poses from floor reference markers: make aruco_extrinsics REFS=path/to/refs.yaml [CAMERAS_FILE=...]
REFS ?= $(WS)/src/aruco_detection/config/references_example.yaml
CAMERAS_FILE ?= $(WS)/src/aruco_detection/config/cameras_real.yaml
aruco_extrinsics: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ $(IMAGE) bash -c 'source install/setup.bash && \
		ros2 run aruco_detection aruco_extrinsics --ros-args -p cameras_file:=$(CAMERAS_FILE) -p reference_file:=$(REFS) \
		-p out:=/home/magis/.magis/cameras/cameras_refined.yaml \
		-r /cam1/markers:=/real/camera/markers -r /cam1/camera_info:=/real/camera/camera_info \
		-r /cam2/markers:=/real/camera2/markers -r /cam2/camera_info:=/real/camera2/camera_info $(ARGS)'

# intrinsics of one camera (CAM=1|2) with a checkerboard (inner corners 9x6, 25 mm squares): result -> $(CAM_DIR)/camK_c920.yaml
CAM ?= 1
aruco_calib: ws-check
	$(DOCKER_RUN) --name magis-run-$$$$ --group-add video $(foreach d,$(wildcard $(CAMERA_DEVICE)),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch camera_driver camera_driver.launch.py config:=$(CAMERA_CONFIG) mode:=usb publish_raw:=true strict:=false >/dev/null 2>&1 & \
		sleep 6; rm -f /tmp/calibrationdata.tar.gz; \
		ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025 --no-service-check --ros-args -r image:=/real/camera/image_raw; \
		kill %1 2>/dev/null; \
		cd /tmp && tar xzf calibrationdata.tar.gz ost.yaml && cp ost.yaml /home/magis/.magis/cameras/cam$(CAM)_c920.yaml && \
		echo "wrote $(CAM_DIR)/cam$(CAM)_c920.yaml (record the locked focus in it)"'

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
		build/ekf_fusion/ekf_fusion_tests; FUSION=$$?; \
		test $$ARUCO -eq 0 && test $$CAMERA -eq 0 && test $$FUSION -eq 0'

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

# ---- Mocap ground truth: the lab's ROS 1 mocap over UDP (docs/mocap/README.md) -----------------------------
# lab PC:  src/magis_mocap_udp/lab_pc/ (debug kit + senders, see its README.txt)
#   make mocap_record NAME=calib            (next to: make aruco ...)   move the plate around, Ctrl-C
#   make mocap_extrinsics BAG=mocap_bags/calib_...   -> calibration/output/cameras_mocap.yaml
#   make aruco ... CAMERAS_FILE=$(PWD)/calibration/output/cameras_mocap.yaml ; make mocap_record NAME=test1 ; make mocap_compare BAG=...
# marker size for the mocap tools: MARKER_MM=50 (one size) or 60,50,40 (drone K its own); default MARKER_CM
DRONE       ?= 1
MARKER_SIZES := $(if $(MARKER_MM),$(shell echo '$(MARKER_MM)' | awk -F, '{for(i=1;i<=NF;i++) printf "%s%g",(i>1?",":""),$$i/1000}'))
MOCAP_MARKER_M = $(if $(MARKER_MM),$(shell echo '$(MARKER_MM)' | awk -F, '{printf "%g",$$1/1000}'),$(MARKER_M))
# the receiver's options come from config/real.yaml (mocap.receiver); MOCAP_PORT=... etc. on the command line override one run
MOCAP_PORT  ?= $(call RC,mocap.receiver.port,5555)
MOCAP_STAMP ?= $(call RC,mocap.receiver.stamp,auto)
MOCAP_YUP   ?= $(call RC,mocap.receiver.y_up,false)
MOCAP_NAMES ?= $(call RC,mocap.receiver.body_names,camera,aruco_marker1,drone1)
MOCAP_WORLD ?= $(call RC,mocap.receiver.world_offset,0.0,0.0,0.0)
MOCAP_WORLD_YAW ?= $(call RC,mocap.receiver.world_yaw_deg,0.0)
override_arg = $(if $(filter command line environment,$(origin $(1))),$(2):=$($(1)))
comma := ,
MOCAP_FILE  ?= $(WS)/calibration/output/cameras_mocap.yaml
MOCAP_BAGS  ?= $(WS)/mocap_bags
NAME        ?= run
IMAGES      ?= 0
MOCAP_LAUNCH = ros2 launch magis_mocap_udp mocap.launch.py config:=$(REAL_CONFIG) $(call override_arg,MOCAP_PORT,port) \
	$(call override_arg,MOCAP_STAMP,stamp) $(call override_arg,MOCAP_YUP,y_up) $(call override_arg,MOCAP_NAMES,body_names) \
	$(call override_arg,MOCAP_WORLD,world_offset) $(call override_arg,MOCAP_WORLD_YAW,world_yaw_deg)
MOCAP_BODIES = $(filter-out -,$(subst $(comma), ,$(MOCAP_NAMES)))
MOCAP_TOPICS = $(foreach b,$(MOCAP_BODIES),/real/mocap/$(b)/pose /real/mocap/$(b)/velocity) /real/camera/markers /real/camera/camera_info /tf_static \
	$(foreach d,$(shell seq 1 $(N)),/drone$(d)/ekf2/px4/odom /drone$(d)/ekf2/px4/diag /drone$(d)/ekf2/camera_pnp /drone$(d)/odom) \
	$(if $(filter 1 true,$(IMAGES)),/real/camera/image_raw/compressed /real/camera/debug/compressed)

# the UDP receiver -> /real/mocap/<body>/pose + /velocity (options: config/real.yaml); step `mocap` of the profile real-mocap
_real_mocap: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-mocap $(IMAGE) bash -c 'source install/setup.bash && $(MOCAP_LAUNCH)'

# receiver + bag; the cameras file ekf_fusion runs with (CAMERAS_FILE) is saved next to the bag (mocap_compare needs it)
mocap_record: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
	@mkdir -p $(MOCAP_BAGS)
	$(DOCKER_RUN) --name magis-mocap $(IMAGE) bash -c 'source install/setup.bash && set -m && \
		BAG=$(MOCAP_BAGS)/$(NAME)_$$(date +%Y%m%d_%H%M%S); \
		$(MOCAP_LAUNCH) > /tmp/mocap_rx.log 2>&1 & RX=$$!; sleep 3; \
		CF=$(CAMERAS_FILE); \
		if ! timeout 6 ros2 topic list 2>/dev/null | grep -q "/ekf2/px4/odom"; then echo "WARNING: ekf_fusion (mode px4) is not running: only the mocap and the markers will be recorded"; fi; \
		if ! timeout 4 ros2 topic echo /real/mocap/aruco_marker1/pose 2>/dev/null | grep -q .; then \
			echo "WARNING: no /real/mocap/aruco_marker1/pose yet - recording anyway. Receiver says:"; grep -a "WARN\|ERROR" /tmp/mocap_rx.log | tail -2; fi; \
		echo "recording -> $$BAG   (Ctrl-C to stop)"; \
		ros2 bag record -o $$BAG $(MOCAP_TOPICS) & REC=$$!; set +m; \
		trap "kill -INT -- -$$REC 2>/dev/null" INT TERM; \
		while kill -0 $$REC 2>/dev/null; do wait $$REC; done; \
		kill -INT -- -$$RX 2>/dev/null; timeout 5 tail --pid=$$RX -f /dev/null || kill -9 -- -$$RX 2>/dev/null; \
		if [ -d "$$BAG" ]; then \
			test -n "$$CF" && cp "$$CF" $$BAG/cameras_runtime.yaml; \
			printf "name: $(NAME)\ndate: %s\ncameras_file: %s\ndrones: $(N)\nmocap_port: $(MOCAP_PORT)\nmocap_bodies: $(MOCAP_NAMES)\nmocap_world_offset: [$(MOCAP_WORLD)]\nmocap_world_yaw_deg: $(MOCAP_WORLD_YAW)\nmocap_stamp: $(MOCAP_STAMP)\n" \
				"$$(date -Iseconds)" "$$CF" > $$BAG/meta.yaml; \
			cp /tmp/mocap_rx.log $$BAG/receiver.log; \
			ros2 bag info $$BAG | sed -n "/Duration/,\$$p"; \
			echo; echo "bag: $$BAG"; \
		fi'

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
		--marker-size $(MOCAP_MARKER_M) $(if $(MARKER_SIZES),--marker-sizes $(MARKER_SIZES)) $(ARGS)'


# ---- profiles: choose the test ONCE, then the same short commands in every terminal -------------------------------------------
#   make use real-camera | real-mocap | gazebo-camera      (remembered in .magis_profile, shared by all terminals; `make use` shows it)
#   make camera | aruco | drones | ekf_fusion | mocap | controller      (the steps of the profile; every one prints `profile: ...`)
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
$(foreach s,camera aruco drones ekf_fusion mocap controller,$(eval $(call STEP,$(s))))

# ---- the controller (all profiles): the number of drones and use_sim_time come from the profile ------------------------------
CTRL_COUNT = $(if $(filter gazebo,$(STEP_ENV)),$(or $(COUNT),$(call PCFG,count,1)),$(words $(subst $(comma), ,$(FCU))))
CTRL_SIMTIME = $(call PCFG,use_sim_time,false)
_real_controller _gazebo_controller: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	@echo "controller: $(CTRL_COUNT) drone(s), use_sim_time $(CTRL_SIMTIME); commands: ARM, TAKEOFF, ... on /swarm/command (see magis_swarm_control/README.md)"
	$(DOCKER_RUN) --name magis-controller $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_swarm_control swarm_control.launch.py count:=$(CTRL_COUNT) use_sim_time:=$(CTRL_SIMTIME) $(ARGS)'

# ---- the Gazebo steps (profile gazebo-camera): everything the drone senses comes from simulated sensors ---------------------------
# camera: Gazebo + the room + the simulated camera (/gazebo/camera/...); drones: the drones, their firmware (SITL) and magisros are
# placed into that running Gazebo; aruco / ekf_fusion are the same programs as on the real drone with /gazebo/camera/... topics.
GZ_COUNT = $(or $(COUNT),$(call PCFG,count,1))
GZ_WORLD = $(call PCFG,world,aruco_room)
GZ_GUI   = $(if $(filter command line environment,$(origin GUI)),$(GUI),$(call PCFG,gui,true))
GZ_IMU   = $(call PCFG,imu_rate,100)
GZ_ATT   = $(call PCFG,attitude_rate,25)
_gazebo_camera: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	@echo "gazebo: world $(GZ_WORLD), gui $(GZ_GUI): the simulated camera publishes /gazebo/camera/image_raw and camera_info"
	$(DOCKER_RUN) --name magis-gazebo $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py part:=world world:=$(GZ_WORLD) gui:=$(GZ_GUI) cam_fps:=$(CAM_FPS) $(ARGS)'
_gazebo_aruco: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	$(DOCKER_RUN) --name magis-aruco $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch aruco_detection aruco_detect.launch.py mode:=sim $(ARGS)'
_gazebo_drones: ws-check
	@test -f $(WS)/install/setup.bash -a -x $(SITL_FOXY_BIN) || $(MAKE) --no-print-directory build
	@echo "gazebo: placing $(GZ_COUNT) drone(s) (+ SITL + magisros) into the running Gazebo (start make camera first)"
	$(DOCKER_RUN) --name magis-drones-sim $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch magis_bringup sim.launch.py part:=drones count:=$(GZ_COUNT) max_count:=$(MAX_DRONES) model:=$(MODEL) \
		drift:=$(if $(filter 0 false no off,$(DRIFT)),false,true) marker_size:=$(MARKER_M) marker_dict:=$(MARKER_DICT) \
		imu_rate:=$(GZ_IMU) attitude_rate:=$(GZ_ATT) spawn_center:=$(SPAWN) $(if $(HW),hardware:=$(abspath $(HW))) $(if $(PLUGINS),plugins:=$(PLUGINS)) $(ARGS)'
_gazebo_ekf_fusion: ws-check
	@test -f $(WS)/install/ekf_fusion/share/ekf_fusion/package.xml || $(MAKE) --no-print-directory build
	@test "$(TOF)" = true -o "$(TOF)" = false || { echo "TOF must be true or false (got '$(TOF)')"; exit 1; }
	@echo "ekf fusion (gazebo): drones $(shell seq -s, 1 $(GZ_COUNT)), tof $(TOF), imu_rate $(GZ_IMU)"
	$(DOCKER_RUN) --name magis-ekf-fusion $(IMAGE) bash -c '\
		source install/setup.bash && \
		ros2 launch ekf_fusion ekf_fusion.launch.py env:=gazebo drones:=$(shell seq -s, 1 $(GZ_COUNT)) tof:=$(TOF) imu_rate:=$(GZ_IMU) $(ARGS)'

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
