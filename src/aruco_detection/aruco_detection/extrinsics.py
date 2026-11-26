"""Camera poses from floor reference markers (ids 40..43) at surveyed positions.

  ros2 run aruco_detection aruco_extrinsics --ros-args -p cameras_file:=<cameras_real.yaml> \
      -p reference_file:=<references.yaml> -p frames:=60 -p out:=~/.magis/cameras/cameras_refined.yaml

reference_file:
  markers:                       # flat on the floor, normal up
    40: {position: [-1.0, -1.0, 0.0], size: 0.15, yaw_deg: 0.0}   # yaw: marker "top edge" direction, 0 = +y
    41: {position: [ 1.0, -1.0, 0.0], size: 0.15, yaw_deg: 0.0}
    ...
Averages the detected corners of `frames` frames per camera, solves solvePnP on all reference corners
(16 for four markers) starting from the tape-measure pose, prints the reprojection error and writes
the refined cameras file (position + full rotation). Target: reprojection error < 1 px.
"""
import math
import os
import sys

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node

from aruco_detection_msgs.msg import MarkerDetections

from .geometry import load_cameras, marker_corners_marker
from .nodes_common import DETECTION_QOS


def reference_corners_world(spec):
    """world corners (4,3) of one reference marker in ArUco order TL TR BR BL."""
    yaw = math.radians(spec.get("yaw_deg", 0.0))
    # marker top edge toward world (-sin yaw, cos yaw): yaw 0 = +y ; marker x = right = (cos yaw, sin yaw)
    R = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]])
    return marker_corners_marker(float(spec["size"])) @ R.T + np.array(spec["position"], dtype=float)


def solve_camera(K, dist, world_pts, image_pts, R0, c0):
    """Camera pose (R_wc optical->world, c) from 3D-2D correspondences, started from (R0, c0)."""
    R_cw = R0.T
    rvec0, _ = cv2.Rodrigues(R_cw)
    tvec0 = -R_cw @ c0
    ok, rvec, tvec = cv2.solvePnP(world_pts, image_pts, K, dist, rvec0.copy(), tvec0.reshape(3, 1).copy(),
                                  useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP failed")
    R_cw, _ = cv2.Rodrigues(rvec)
    proj, _ = cv2.projectPoints(world_pts, rvec, tvec, K, dist)
    err = np.linalg.norm(proj.reshape(-1, 2) - image_pts, axis=1)
    return R_cw.T, (-R_cw.T @ tvec.ravel()), float(np.sqrt(np.mean(err ** 2))), float(err.max())


class Extrinsics(Node):
    def __init__(self):
        super().__init__("aruco_extrinsics")
        self.declare_parameter("cameras_file", "")
        self.declare_parameter("reference_file", "")
        self.declare_parameter("frames", 60)
        self.declare_parameter("out", "~/.magis/cameras/cameras_refined.yaml")
        self.cams_file = os.path.expanduser(self.get_parameter("cameras_file").value)
        self.cams = load_cameras(self.cams_file)["cameras"]
        with open(os.path.expanduser(self.get_parameter("reference_file").value)) as f:
            self.refs = {int(k): v for k, v in yaml.safe_load(f)["markers"].items()}
        self.need = int(self.get_parameter("frames").value)
        self.acc = {c["index"]: {} for c in self.cams}         # camera -> id -> list of (4,2)
        self.frames = {c["index"]: 0 for c in self.cams}
        for c in self.cams:
            self.create_subscription(MarkerDetections, "/cam%d/markers" % c["index"],
                                     lambda m, i=c["index"]: self._on(i, m), DETECTION_QOS)
        self.create_timer(2.0, lambda: self.get_logger().info(
            "frames with all reference markers: %s (need %d)" % (self.frames, self.need)))
        self.done = False

    def _on(self, idx, msg):
        got = {m.id: np.array(m.corners).reshape(4, 2) for m in msg.markers if m.id in self.refs}
        if len(got) < len(self.refs) or self.frames[idx] >= self.need:
            return
        for k, uv in got.items():
            self.acc[idx].setdefault(k, []).append(uv)
        self.frames[idx] += 1
        if all(n >= self.need for n in self.frames.values()):
            self.done = True

    def solve_and_write(self):
        out = {"intrinsics": {"width": self.cams[0]["width"], "height": self.cams[0]["height"]}, "cameras": []}
        for cam in self.cams:
            ids = sorted(self.refs)
            world = np.vstack([reference_corners_world(self.refs[k]) for k in ids])
            img = np.vstack([np.mean(self.acc[cam["index"]][k], axis=0) for k in ids])
            R, c, rms, worst = solve_camera(cam["K"], cam["dist"], world, img, cam["R_wc"], cam["c"])
            moved = np.linalg.norm(c - cam["c"])
            self.get_logger().info("%s: reprojection RMS %.2f px (max %.2f)%s; moved %.1f cm from the YAML" % (
                cam["name"], rms, worst, "  <- above 1 px: check the survey" if rms > 1.0 else "", 100 * moved))
            out["cameras"].append({"index": cam["index"], "name": cam["name"], "position": [float(v) for v in c],
                                   "R_wc": [float(v) for v in R.ravel()],
                                   "intrinsics": {"fx": float(cam["K"][0, 0]), "fy": float(cam["K"][1, 1]),
                                                  "cx": float(cam["K"][0, 2]), "cy": float(cam["K"][1, 2]),
                                                  "width": cam["width"], "height": cam["height"],
                                                  **({"distortion": [float(v) for v in cam["dist"]]}
                                                     if cam["dist"] is not None else {})}})
        path = os.path.expanduser(self.get_parameter("out").value)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            yaml.safe_dump(out, f, sort_keys=False)
        self.get_logger().info("wrote %s (use it with cameras_file:=%s)" % (path, path))


def main(args=None):
    rclpy.init(args=args)
    node = Extrinsics()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.done:
            node.solve_and_write()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if node.done else 1)


if __name__ == "__main__":
    main()
