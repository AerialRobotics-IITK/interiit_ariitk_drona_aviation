#!/usr/bin/env python3
"""
Render one drone's SDF from a model folder and a hardware profile.

  ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 -o drone1.sdf
  ros2 run magis_gazebo render_model.py --instance 3 --namespace drone4 --model my_quad \
      --hardware ~/magis_ws/src/my_pluto.yaml --no-drift -o drone4.sdf

What it does (the building block for your own swarm manager):
  1. renders <model>/model.sdf.xacro with instance (UDP port 9002 + 10 * instance) and namespace
  2. merges the profile (default <model>/hardware.yaml) with its drones.<namespace> overrides
  3. draws the random drift values (seeded by the UDP port, or drift.seed) for anything not
     measured in the profile, and writes every value explicitly into the SDF: inertial,
     MagisPlugin airframe parameters, drift, per-motor thrust_scale
  4. writes the SDF (-o) and prints the drone's drift values; --json prints them as JSON
  5. optional ArUco marker plate on top (hardware.yaml `aruco:` section, or --marker SIZE_M)

Spawn the result with:  ros2 run gazebo_ros spawn_entity.py -entity drone1 -file drone1.sdf -x 0 -y 0 -z 0.02
"""
import argparse
import copy
import json
import math
import os
import random
import sys
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = _merge(out.get(k, {}), v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def drone_hardware(hardware, name):
    """The profile for one drone: the defaults merged with drones.<name> overrides."""
    base = {k: v for k, v in hardware.items() if k != "drones"}
    return _merge(base, (hardware.get("drones") or {}).get(name))


def resolve_drift(hw, port):
    """Concrete drift values for one drone: measured ones from the profile, the rest drawn
    once from a generator seeded by drift.seed (or the drone's UDP port)."""
    dr = copy.deepcopy(hw.get("drift", {}))
    imu, motors, wind = dr.setdefault("imu", {}), dr.setdefault("motors", {}), dr.setdefault("wind", {})
    seed = dr.get("seed")
    rng = random.Random(port if seed is None else int(seed))
    u = lambda: rng.uniform(-1.0, 1.0)
    # always draw everything, in a fixed order: setting one value doesn't change the others
    am, gm = float(imu.get("accel_bias_max", 0.05)), float(imu.get("gyro_bias_max", 0.005))
    acc = [round(am * u(), 4), round(am * u(), 4), round(0.3 * am * u(), 4)]
    gyr = [round(gm * u(), 5) for _ in range(3)]
    mis = float(motors.get("thrust_mismatch", 0.03))
    thr = [round(1.0 + mis * u(), 4) for _ in range(4)]
    d, sp = math.pi * u(), float(wind.get("mean_max", 0.05)) * 0.5 * (u() + 1.0)
    wnd = [round(sp * math.cos(d), 4), round(sp * math.sin(d), 4)]
    for key, sec, val in (("accel_bias", imu, acc), ("gyro_bias", imu, gyr), ("thrust_scale", motors, thr), ("mean", wind, wnd)):
        if sec.get(key) is None:
            sec[key] = val
    return dr


def apply_hardware(sdf_xml, hw, drift):
    """Write a hardware profile into a rendered model SDF (first link's inertial, MagisPlugin, drift)."""
    root = ET.fromstring(sdf_xml)
    af, dr = hw["airframe"], hw.get("drift", {})
    imu, motors, wind = dr.get("imu", {}), dr.get("motors", {}), dr.get("wind", {})
    inertial = root.find("./model/link/inertial")
    inertial.find("mass").text = str(af["mass"])
    for tag, val in zip(("ixx", "iyy", "izz"), af.get("inertia", [])):
        inertial.find("inertia/" + tag).text = str(val)
    plugin = next(p for p in root.iter("plugin") if p.get("filename") == "libMagisPlugin.so")

    def put(tag, value):
        el = plugin.find(tag)
        if value is None:
            if el is not None:
                plugin.remove(el)
            return
        if el is None:
            el = ET.SubElement(plugin, tag)
        el.text = " ".join(str(v) for v in value) if isinstance(value, (list, tuple)) else str(value)

    for tag in ("thrust_max", "torque_per_thrust", "motor_time_constant", "linear_drag"):
        put(tag, af.get(tag))
    put("drift", 1 if drift else 0)
    put("drift_seed", dr.get("seed"))
    put("accel_bias", imu.get("accel_bias"))
    put("accel_bias_max", imu.get("accel_bias_max"))
    put("gyro_bias", imu.get("gyro_bias"))
    put("gyro_bias_max", imu.get("gyro_bias_max"))
    put("accel_noise", imu.get("accel_noise"))
    put("gyro_noise", imu.get("gyro_noise"))
    put("thrust_mismatch", motors.get("thrust_mismatch"))
    mean = wind.get("mean")
    put("wind_mean", list(mean) + [0.0] if mean is not None and len(mean) == 2 else mean)
    put("wind_mean_max", wind.get("mean_max"))
    put("wind_gust", wind.get("gust"))
    put("wind_gust_tau", wind.get("gust_tau"))
    scales = motors.get("thrust_scale")
    for c in plugin.findall("control"):
        old = c.find("thrust_scale")
        if old is not None:
            c.remove(old)
        if scales is not None:
            ET.SubElement(c, "thrust_scale").text = str(scales[int(c.get("channel"))])
    return ET.tostring(root, encoding="unicode")


def drone_number(namespace, instance):
    digits = "".join(ch for ch in namespace if ch.isdigit())
    return int(digits) if digits else instance + 1


def render(model, instance, namespace, hardware_file=None, drift=True, aruco=None, truth=False):
    """Return (sdf_xml, hardware_dict_used) for one drone.

    aruco: None (use hardware.yaml's `aruco:` section) or a dict {enabled, size, id, yaw} overriding it."""
    model_dir = os.path.join(get_package_share_directory("magis_gazebo"), "models", model)
    xacro_file = os.path.join(model_dir, "model.sdf.xacro")
    if not os.path.isfile(xacro_file):
        raise RuntimeError("model '%s' not found: %s (rebuild after adding a model: make build)" % (model, xacro_file))
    hw_file = os.path.expanduser(hardware_file) if hardware_file else os.path.join(model_dir, "hardware.yaml")
    with open(hw_file) as f:
        hw = drone_hardware(yaml.safe_load(f), namespace)
    hw_drift = drift and bool(hw.get("drift", {}).get("enabled", True))
    if hw_drift:
        hw["drift"] = resolve_drift(hw, 9002 + 10 * instance)
    ar = dict(hw.get("aruco") or {})
    ar.update(aruco or {})
    hw["aruco"] = ar
    marker_id = ar.get("id")
    mappings = {
        "instance": str(instance), "namespace": namespace,
        "mass": str(hw["airframe"]["mass"]), "thrust_max": str(hw["airframe"]["thrust_max"]),
        "drift": "1" if hw_drift else "0", "truth": "1" if truth else "0"}
    if ar.get("enabled"):
        mappings.update(marker="1", marker_size=str(ar.get("size", 0.05)), marker_yaw=str(ar.get("yaw", 0.0)),
                        marker_id=str(drone_number(namespace, instance) if marker_id is None else int(marker_id)),
                        marker_dict=str(ar.get("dict", "4x4")), marker_cells="5" if str(ar.get("dict", "4x4")) == "3x3" else "6")
    sdf = xacro.process_file(xacro_file, mappings=mappings).toxml()
    return apply_hardware(sdf, hw, hw_drift), dict(hw, drift_enabled=hw_drift, hardware_file=hw_file)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--instance", type=int, required=True, help="0-based; UDP port 9002 + 10 * instance")
    ap.add_argument("--namespace", required=True, help="model name and ROS namespace, e.g. drone1")
    ap.add_argument("--model", default="magis_x2", help="folder in magis_gazebo/models")
    ap.add_argument("--hardware", help="hardware profile YAML (default <model>/hardware.yaml)")
    ap.add_argument("--no-drift", action="store_true", help="ideal drone: no sensor errors, no wind")
    ap.add_argument("--marker", type=float, metavar="SIZE_M", help="put the ArUco marker (black-border side in m) on the drone, id = drone number")
    ap.add_argument("-o", "--output", help="SDF file to write (default: stdout)")
    ap.add_argument("--json", action="store_true", help="print the values used as JSON (on stderr if SDF goes to stdout)")
    args = ap.parse_args()
    aruco = {"enabled": True, "size": args.marker} if args.marker else None
    sdf, hw = render(args.model, args.instance, args.namespace, args.hardware, not args.no_drift, aruco)
    if args.output:
        with open(args.output, "w") as f:
            f.write(sdf)
    else:
        sys.stdout.write(sdf)
    info = sys.stderr if not args.output else sys.stdout
    if args.json:
        print(json.dumps(hw), file=info)
    elif hw["drift_enabled"]:
        d = hw["drift"]
        print("%s drift: accel bias %s m/s2, gyro bias %s rad/s, thrust scale %s, wind %s m/s" % (
            args.namespace, d["imu"]["accel_bias"], d["imu"]["gyro_bias"], d["motors"]["thrust_scale"],
            d["wind"]["mean"]), file=info)
    else:
        print("%s: drift off" % args.namespace, file=info)
    return 0


if __name__ == "__main__":
    sys.exit(main())
