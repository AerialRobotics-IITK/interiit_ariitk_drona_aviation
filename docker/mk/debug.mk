# ---- debug targets: NO profile needed, every one starts what it checks AND shows live whether it works ------------------------------
# Included at the end of docker/Makefile. Nothing here changes the profiles, make start or the swarm_*.sh scripts.
# Docs: monitoring/debug/README.md and the root docs/SCRIPTS_USAGE.md (section "Debugging one part").
#
#   make cam_check        camera driver + ArUco detector + live check (MODE=auto | usb | udp; default = mode: of camera_driver.yaml = auto: the Jetson UDP camera if its frames arrive, else the USB camera) (picture, camera_info, markers in view, raw detection)
#                         + rqt_image_view on the debug picture (markers drawn in); VIEW=false = no window
#   make mocap_check      raw UDP check, then the receiver + live table of every mocap body (rate, position, empty slot, stale)
#   make drones_live      drones_check (reachable?) + magisros of the drones + live check (connected, ok_to_arm, imu, attitude, altitude)
#   make doctor           ONE snapshot of everything that runs (camera, mocap, drones, EKF, odom), what is missing and why; exit 1 if
#                         something required is missing. Starts nothing: run it next to swarm_up.sh or the steps.
#   make bag              record ALL topics (profile-free `make record`) into logs/hardware/bags: NAME=<name>, NOIMAGES=1 (no camera pictures),
#                         T="topic ..." (only those), SET=default (the short list of camera, detections, drones, EKF, mocap)
#   (the picture alone: cam_check opens it; ./docker/scripts/swarm_up.sh opens it with the internal _view)
# ONCE=8 = print one snapshot after 8 s and exit (exit code 1 if something required is missing; for scripts).
# Common options: IDS=1,3 (drones; default: the enabled ones of drones.yaml)  ENV=real|gazebo  CHECK_ONLY=1 (do not start the
# driver / receiver / drones: only look at what already runs, e.g. under swarm_up.sh)  ROS_DOMAIN_ID=21 (the one of swarm_up.sh)
DBG_DIR   := $(WS)/monitoring/debug
DBG_ENV   ?= $(or $(ENV),real)
DBG_IDS   ?= $(IDS)
DBG_BODIES ?= $(or $(MOCAP_NAMES),camera,drone1,drone2,drone3,drone4,charuco)
DBG_CHECK  = python3 $(DBG_DIR)/dbg_check.py $(if $(ONCE),--once $(ONCE))
# cam_check also opens rqt_image_view on the detector's debug picture (markers drawn in): needs a display, not with ONCE; VIEW=false: no window
DBG_VIEW_TOPIC = $(if $(filter gazebo,$(DBG_ENV)),/gazebo/camera/debug_image,/real/camera/debug_image)
DBG_VIEWER = $(if $(filter false 0 no off,$(VIEW)),,$(if $(DISPLAY),$(if $(ONCE),,ros2 run rqt_image_view rqt_image_view $(DBG_VIEW_TOPIC) >/tmp/view.log 2>&1 &)))
BAG_DIR   ?= $(WS)/logs/hardware/bags
# make bag records EVERYTHING (-a). T="/a /b" = only those topics; SET=default = the short list below; NOIMAGES=1 = everything except the camera pictures
BAG_NOIMG  = -x "/real/camera/image_raw.*|/real/camera/debug.*|/gazebo/camera/image_raw.*|/gazebo/camera/debug.*"
BAG_TOPICS ?= $(if $(T),$(T),$(if $(filter default,$(SET)),$(DBG_BAG_DEFAULT),-a $(if $(NOIMAGES),$(BAG_NOIMG))))
DBG_BAG_DEFAULT = /real/camera/markers /real/camera/camera_info /real/camera/image_raw/compressed \
	$(foreach d,$(subst $(comma), ,$(DBG_IDS)),/raw_aruco_detection/drone$(d)/odom /drone$(d)/magisros/imu/data /drone$(d)/magisros/attitude /drone$(d)/magisros/altitude /drone$(d)/magisros/tof /drone$(d)/magisros/state /ekf2/drone$(d)/odom) \
	$(foreach b,$(filter-out -,$(subst $(comma), ,$(DBG_BODIES))),/real/mocap/$(b)/pose /real/mocap/$(b)/velocity)

.PHONY: cam_check mocap_check drones_live doctor bag

# these targets ignore the chosen profile (its camera pose file, camera mode, ...): the nominal settings of the config files are used
cam_check mocap_check drones_live doctor bag: PROFILE :=

# camera driver + detector (same two programs as make camera) + the checker, one container, all stop together
cam_check: ws-check
	@test -f $(WS)/install/aruco_detection/lib/aruco_detection/raw_pose_node -a -f $(WS)/install/camera_driver/share/camera_driver/package.xml || $(MAKE) --no-print-directory build
ifeq ($(or $(CHECK_ONLY),$(filter gazebo,$(DBG_ENV))),)
	$(if $(filter auto,$(MODE_REQ)),@echo "$(_AUTO_WHY)")
	@test "$(MODE)" != none || exit 1
	@test "$(MODE)" = usb -o "$(MODE)" = browser -o "$(MODE)" = jetson -o "$(MODE)" = jetson_http || { echo "MODE must be auto, udp (= jetson), jetson_http, usb or browser (got '$(MODE)')"; exit 1; }
	@test "$(MODE)" != usb -o -n "$(CAMERA_DEVICE)" || { echo "no USB camera found (looking for a name containing '$(CAM_MATCH)'): plug it in, or CAM_DEVICE=/dev/videoN, or CAM_MATCH=<part of its name>"; python3 $(WS)/localization/camera_driver/host_tools/find_camera.py $(CAM_MATCH) 2>&1 | tail -n +2; exit 1; }
	@echo "cam_check: camera $(MODE)$(if $(filter usb,$(MODE)), on $(CAMERA_DEVICE))$(if $(filter jetson,$(MODE)), from the Jetson $(JETSON_HOST) on UDP $(JETSON_PORT))$(if $(filter jetson_http,$(MODE)), from http://$(JETSON_HTTP_HOST):$(JETSON_HTTP_PORT)$(JETSON_HTTP_PATH)) + ArUco detector (marker $(MARKER_CM) cm, dict $(MARKER_DICT)) + live check. Stop other 'make camera' first (one program per camera)."
	$(if $(filter browser,$(MODE)),@echo "browser: open http://localhost:$(CAMERA_PORT) and press Start")
	$(if $(filter jetson,$(MODE)),$(JETSON_CHECK))
	$(if $(filter jetson_http,$(MODE)),$(JETSON_HTTP_CHECK))
	$(DOCKER_RUN) --name magis-dbg-camera --group-add video $(if $(filter usb,$(MODE)),--device $(CAMERA_DEVICE)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		ros2 launch --noninteractive camera_driver camera_driver.launch.py config:=$(CAMERA_CONFIG) mode:=$(MODE) $(if $(filter usb,$(MODE)),device:=$(CAMERA_DEVICE)) $(if $(filter browser,$(MODE)),$(if $(CAM_PORT),port:=$(CAM_PORT))) $(if $(filter jetson,$(MODE)),$(JETSON_ARGS)) $(if $(filter jetson_http,$(MODE)),$(JETSON_HTTP_ARGS)) $(if $(CAM_RAW),publish_raw:=$(CAM_RAW)) $(if $(CAM_STRICT),strict:=$(CAM_STRICT)) $(ARGS) >/tmp/camera.log 2>&1 & \
		ros2 launch --noninteractive aruco_detection aruco_detect.launch.py mode:=real marker_size:=$(MARKER_M) $(ARUCO_ARGS) >/tmp/aruco.log 2>&1 & \
		$(DBG_VIEWER) \
		$(DBG_CHECK) camera --env real --ids $(DBG_IDS)'
else
	@echo "cam_check: only looking at what runs ($(DBG_ENV)), nothing is started"
	@$(DOCKER_RUN) --name magis-dbg-camera-$$$$ $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		$(DBG_VIEWER) \
		$(DBG_CHECK) camera --env $(DBG_ENV) --ids $(DBG_IDS)'
endif

# the raw UDP check first (is anything arriving at all?), then the receiver and the live table
mocap_check: ws-check
	@test -f $(WS)/install/magis_mocap_udp/share/magis_mocap_udp/package.xml || $(MAKE) --no-print-directory build
ifeq ($(CHECK_ONLY),)
	@echo "mocap_check: 1/2 raw UDP on port $(MOCAP_PORT) for 4 s (nothing arrives = the lab PC sender / IP / firewall, not ROS)"
	-@$(DOCKER_RUN) --name magis-dbg-probe-$$$$ $(IMAGE) bash -c 'timeout 4 python3 -u $(WS)/localization/magis_mocap_udp/magis_mocap_udp/probe.py $(MOCAP_PORT) | tail -n 6'
	@echo "mocap_check: 2/2 receiver (bodies $(DBG_BODIES)) + live table"
	$(DOCKER_RUN) --name magis-dbg-mocap $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		$(MOCAP_LAUNCH) >/tmp/mocap.log 2>&1 & \
		$(DBG_CHECK) mocap --bodies $(DBG_BODIES)'
else
	@$(DOCKER_RUN) --name magis-dbg-mocap-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(DBG_CHECK) mocap --bodies $(DBG_BODIES)'
endif

# the drones: reachable?, then magisros only (no odometry) + live check
drones_live: ws-check
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
ifeq ($(CHECK_ONLY),)
	-@python3 $(WS)/safety/preflight/drones.py check $(DRONES)
	@echo "drones_live: magisros of $(FCU) (ids $(IDS)): connected, ok_to_arm, imu, attitude, altitude. Propellers off."
	$(DOCKER_RUN) --name magis-dbg-drones --group-add dialout $(foreach d,$(wildcard /dev/ttyUSB* /dev/ttyACM*),--device $(d)) $(IMAGE) bash -c '\
		source install/setup.bash && \
		cleanup() { trap - EXIT INT TERM; kill -INT 0 2>/dev/null; }; trap cleanup EXIT INT TERM; \
		ros2 launch --noninteractive magis_bringup real.launch.py fcu_urls:=$(FCU) drone_ids:=$(IDS) mocap:=false mode:=camera config:=$(REAL_CONFIG) $(ARGS) >/tmp/drones.log 2>&1 & \
		$(DBG_CHECK) drones --ids $(IDS)'
else
	@$(DOCKER_RUN) --name magis-dbg-drones-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(DBG_CHECK) drones --ids $(DBG_IDS)'
endif

# one snapshot of everything: starts nothing (SEC=4: sampling time). exit code 1 = a required topic is missing
doctor: ws-check
	@$(DOCKER_RUN) --name magis-dbg-doctor-$$$$ $(IMAGE) bash -c 'source install/setup.bash && $(DBG_CHECK) doctor --env $(DBG_ENV) --ids $(DBG_IDS) --bodies $(DBG_BODIES) --seconds $(or $(SEC),4)'

# profile-free record: T="/topic /topic2" (default: camera, detections, drones, EKF, mocap bodies), NAME=<name>
bag: ws-check
	@mkdir -p $(BAG_DIR)
	@echo "recording into $(BAG_DIR)/$(or $(NAME),bag)_<time> (ROS_DOMAIN_ID=$(ROS_DOMAIN_ID)): $(if $(filter -a%,$(BAG_TOPICS)),ALL topics$(if $(NOIMAGES), except the camera pictures),$(BAG_TOPICS))  (Ctrl-C to stop; the domain must be the one of swarm_up.sh: ROS_DOMAIN_ID=21)"
	$(DOCKER_RUN) --name magis-dbg-bag -v $(BAG_DIR):/home/magis/.magis/bags $(IMAGE) bash -c '\
		source install/setup.bash && cd /home/magis/.magis/bags && \
		ros2 bag record -o $(or $(NAME),bag)_$$(date +%Y%m%d_%H%M%S) --qos-profile-overrides-path $(WS)/config/localization/localization_eval/bag_qos.yaml $(BAG_TOPICS)'
