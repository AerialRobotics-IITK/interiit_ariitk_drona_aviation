#!/bin/bash
# Render a model (default magis_x2, or $2) in worlds/model_preview.world headless and copy one
# image per camera to $1
# (default ./magis_preview). Needs the workspace sourced (GAZEBO_MODEL_PATH) and a display/GPU.
set -e
OUT=${1:-./magis_preview}
SHARE=$(ros2 pkg prefix magis_gazebo)/share/magis_gazebo
rm -rf /tmp/magis_preview; mkdir -p "$OUT"
MODEL=${2:-magis_x2}
xacro "$SHARE/models/$MODEL/model.sdf.xacro" namespace:=preview instance:=9 drift:=0 > /tmp/magis_preview_model.sdf
# no SITL: the plugin just waits; gravity is off in the preview world
gzserver "$SHARE/worlds/model_preview.world" > "$OUT/gz.log" 2>&1 &
GZ=$!
trap "kill $GZ 2>/dev/null; wait $GZ 2>/dev/null || true" EXIT
for i in $(seq 40); do gz topic -l >/dev/null 2>&1 && break; sleep 0.5; done
gz model -m preview -f /tmp/magis_preview_model.sdf -x 0 -y 0 -z 0
sleep 6
for c in iso top side; do
  f=$(ls -t /tmp/magis_preview/$c/* 2>/dev/null | head -1)
  if [ -n "$f" ]; then cp "$f" "$OUT/$c.${f##*.}"; echo "$OUT/$c.${f##*.}"; else echo "no image from camera $c (see "$OUT/gz.log")"; fi
done
