#!/usr/bin/env bash
# Save the settings of the test that is being recorded, at the moment a program starts (make controller / make ekf_fusion call this):
#   logs/<simulation|hardware>/<case>/<test>/params/controller_<time>/   the YAML files of magis_swarm_control
#   logs/<simulation|hardware>/<case>/<test>/params/ekf_<time>/          the YAML files of ekf_fusion, config/real.yaml and the camera files used
#   (+ info.txt in each: what it was started with, git commit, uncommitted changes of those settings)
# So real_mocap gets the controller's, vision_test the EKF's, real_camera and gazebo_camera both. One folder per start, so a restart with
# other values is kept too. It only COPIES into the test folder, never changes a setting. Nothing is recorded -> nothing saved. Never fails.
#   save_params.sh <repo> controller "<started with>"
#   save_params.sh <repo> ekf        "<started with>" real|gazebo [camera pose file] [ekf run file (real.yaml)] [camera in the mocap frame]
set -u
ws="${1:?repo path}"
what="${2:?controller or ekf}"
started_with="${3:-}"
env_name="${4:-real}"
cameras="${5:-}"
ekf_config="${6:-}"
extrinsics="${7:-}"

# the running recorder (container magis-bag) says which test folder is being recorded
run="$(docker inspect magis-bag --format '{{join .Config.Cmd " "}}' 2>/dev/null | sed -n 's|.*cd \([^ ]*/logs/[^ ]*\) .*|\1|p' | head -1)"
if [ -z "$run" ] || [ ! -d "$run" ]; then
  echo "$what settings not saved: no test is being recorded"
  exit 0
fi
case $what in
  controller) config_dirs=(config/swarm config/control config/safety) ;;   # the controller's settings are in three groups
  ekf) config_dirs=(config/localization/ekf_fusion) ;;
  *) echo "save_params: unknown '$what'" >&2; exit 0 ;;
esac
out="$run/params/${what}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out" && for d in "${config_dirs[@]}"; do cp "$ws/$d"/*.yaml "$out"/ || exit 1; done || { echo "WARNING: could not save the $what settings into $out" >&2; exit 0; }

copy() { # file, name in the folder: copy it if it exists, else note it
  if [ -f "$1" ]; then cp "$1" "$out/$2"; else echo "missing_file=$1" >>"$out/missing.txt"; fi
}

if [ "$what" = ekf ]; then
  copy "$ws/config/real.yaml" bringup_real.yaml
  [ -z "$ekf_config" ] || [ "$ekf_config" = "$ws/config/localization/ekf_fusion/real.yaml" ] || copy "$ekf_config" "run_file_used.yaml"
  # the camera pose file the EKF uses (the same rule as ekf_fusion.launch.py)
  if [ "$env_name" = gazebo ]; then
    cameras="$ws/config/localization/aruco_detection/cameras_sim.yaml"
  else
    if [ -z "$cameras" ]; then
      cameras="$(sed -n 's/^ *cameras_file: *\([^ #]*\).*/\1/p' "${ekf_config:-$ws/config/localization/ekf_fusion/real.yaml}" 2>/dev/null | head -1)"
      cameras="${cameras/#\~/$HOME}"
      [ -z "$cameras" ] || [ "${cameras#/}" != "$cameras" ] || cameras="$ws/$cameras"
    fi
    [ -f "$cameras" ] || cameras="$ws/config/localization/aruco_detection/cameras_real.yaml"      # the nominal one, as the launch file does
  fi
  copy "$cameras" camera_pose_used.yaml
  [ -z "$extrinsics" ] || copy "$extrinsics" camera_pose_mocap.yaml   # for the graphs that compare with the mocap
  intrinsics="$(sed -n 's/^ *intrinsics_file: *\([^ #]*\).*/\1/p' "$cameras" 2>/dev/null | head -1)"
  [ -z "$intrinsics" ] || [ "$env_name" = gazebo ] || copy "${intrinsics/#\~/$HOME}" camera_intrinsics_used.yaml
fi

{
  echo "started=$(date -Is)"
  echo "started_with=$started_with"
  [ "$what" != ekf ] || echo "camera_pose_file=$cameras"
  echo "git_commit=$(git -C "$ws" rev-parse --short HEAD 2>/dev/null)"
  echo "uncommitted_changes_of_these_settings:"
  git -C "$ws" diff -- "${config_dirs[@]}" 2>/dev/null
} >"$out/info.txt"
echo "$what settings saved into ${out#"$ws"/}"
