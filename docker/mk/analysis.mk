# ---- analysis: every test is recorded into logs/<simulation|hardware>/<case>/<run>/bag by itself, and ./docker/scripts/analyze.sh makes the graphs ------------------------------
# Included at the end of docker/Makefile. Nothing here changes the profiles, make start or the swarm_*.sh scripts, except that
# swarm_up.sh and make start start `_record_run` next to the steps. Docs: the root docs/SCRIPTS_USAGE.md (section 7).
#
#   ./docker/scripts/analyze.sh <case> [run] [T=10:40]     graphs of a recorded test (case: real_mocap real_camera gazebo_camera vision_test; run: a folder name or a
#                                           part of it, default the newest)     ./docker/scripts/analyze.sh list [case]   lists the recorded tests
#   _record_run   (started by swarm_up.sh / make start, not by hand): ros2 bag record of the topics of the test into logs/<simulation|hardware>/<case>/<run>/bag
#                 BAG_IMAGES=            (default) no camera pictures (they are huge)     BAG_IMAGES=all   everything (-a), pictures too     BAG_IMAGES=debug   + the picture with the boxes
ANALYSIS_DIR  ?= $(WS)/logs
BAG_IMAGES    ?=
BAG_QOS_FILE   = $(WS)/config/monitoring/bag_qos.yaml
# Foxy's `ros2 bag record` cannot exclude topics (no -x), so without pictures the topics are listed: every topic of this experiment's drones
# (the controller, the drones, the EKF, the mocap, the detector) and the shared ones. Topics that are not there in this experiment are
# simply never recorded. BAG_IMAGES=all uses -a (everything, pictures included).
BAG_IDS        = $(subst $(comma), ,$(CTRL_IDS))
BAG_SHARED     = /clock /tf /rosout /parameter_events /swarm/command /ekf2/fault_start \
	/real/camera/camera_info /real/camera/markers /gazebo/camera/camera_info /gazebo/camera/markers \
	/real/mocap/camera/pose /real/mocap/camera/velocity /real/mocap/charuco/pose /real/mocap/charuco/velocity
BAG_PER_DRONE  = $(foreach d,$(BAG_IDS),/drone$(d)/cmd_pos /drone$(d)/odom /drone$(d)/pose /drone$(d)/rpty /drone$(d)/controller/tracking /drone$(d)/gz/odom \
	$(foreach t,altitude attitude battery imu/data imu/mag rc/in rc/override state tof,/drone$(d)/magisros/$(t)) \
	/ekf2/drone$(d)/odom /ekf2/drone$(d)/diag /ekf2/drone$(d)/camera_pnp /raw_aruco_detection/drone$(d)/odom \
	/real/mocap/drone$(d)/pose /real/mocap/drone$(d)/velocity)
BAG_DEBUG_PIC  = /real/camera/debug_image /real/camera/debug/compressed /gazebo/camera/debug_image /gazebo/camera/debug/compressed
BAG_TOPICS     = $(if $(filter all,$(BAG_IMAGES)),-a,$(BAG_SHARED) $(BAG_PER_DRONE) $(if $(filter debug,$(BAG_IMAGES)),$(BAG_DEBUG_PIC)))

.PHONY: _record_run analyze

_record_run analyze: PROFILE :=

# ANALYSIS_RUN = the absolute run folder (made by swarm_up.sh / start.py). The bag is run/bag. Stop with Ctrl-C / SIGINT so the bag closes cleanly.
# record_run.py runs ros2 bag record and watches it: a topic that exists but is not recorded for 8 s (Foxy's discovery can stop for good)
# is recorded by an extra recorder into run/bag/late_<n>/ (WARN line in bag.log); bag_reader.py reads those with the main bag.
_record_run: ws-check
	@test -n "$(ANALYSIS_RUN)" || { echo "_record_run needs ANALYSIS_RUN=<logs/<simulation|hardware>/<case>/<run>>"; exit 1; }
	@mkdir -p $(ANALYSIS_RUN)
	@echo "recording $(if $(filter all,$(BAG_IMAGES)),ALL topics with every picture,every topic of drones $(CTRL_IDS) and the shared ones$(if $(filter debug,$(BAG_IMAGES)), + the picture with the boxes,, no camera pictures)) into $(ANALYSIS_RUN)/bag (ROS_DOMAIN_ID=$(ROS_DOMAIN_ID))"
	@$(DOCKER_RUN) --name magis-bag $(IMAGE) bash -c '\
		source install/setup.bash && cd $(ANALYSIS_RUN) && \
		python3 -u $(WS)/monitoring/analysis/record_run.py --out bag --qos $(BAG_QOS_FILE) -- $(BAG_TOPICS)'

# RUN_PATH = the run folder (absolute), CASE = its case; the graphs go to RUN_PATH/plots. Runs in the container (it reads the bag with rclpy).
analyze: ws-check
	@test -d "$(RUN_PATH)/bag" || { echo "no bag in '$(RUN_PATH)'"; exit 1; }
	@test -f $(WS)/install/setup.bash || $(MAKE) --no-print-directory build
	@$(DOCKER_RUN) --name magis-analyze-$$$$ $(IMAGE) bash -c '\
		source install/setup.bash && \
		python3 $(WS)/monitoring/analysis/analyze.py "$(RUN_PATH)" --case $(CASE) $(if $(DRONES_LIST),--drones $(DRONES_LIST)) $(if $(T),--window $(T)) 2>&1 | grep -v "Warning\|tight_layout"'
