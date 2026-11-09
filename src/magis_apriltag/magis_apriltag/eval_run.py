"""eval_run: one command, a complete evaluation of the camera odometry against Gazebo's ground truth.

  ros2 run magis_apriltag eval_run --count 4                 # (make eval 4)

  1. starts the simulation with the overhead camera (sim.launch.py odom_source:=apriltag), headless
  2. waits until every drone is connected and the camera chain delivers /droneK/odom
  3. starts the position controllers (magis_control) and the recorder (eval_record)
  4. flies: arm, take off, laps of a small square, land, all drones at once (eval_flight)
  5. stops everything and writes the report: summary.md / summary.json and the graphs (evaluation.py)

The drones fly on the CAMERA odometry (that is what is being tested); the truth is only recorded.
Everything goes to one folder: <out>/{est,truth}.csv, meta.json, the report, and the logs (sim.log, flight.log, ...).
"""
import argparse
import os
import signal
import subprocess
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from magis_apriltag import camera_config, evaluation


class Procs:
    """Child processes, each in its own process group so that Ctrl-C and shutdown reach the whole launch tree."""

    def __init__(self, out):
        self.out = out
        self.p = {}

    def start(self, name, cmd):
        log = open(os.path.join(self.out, name + ".log"), "w")
        self.p[name] = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        return self.p[name]

    def stop(self, name, wait=20.0):
        pr = self.p.pop(name, None)
        if pr is None or pr.poll() is not None:
            return
        for sig, t in ((signal.SIGINT, wait), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(pr.pid, sig)
            except ProcessLookupError:
                return
            try:
                pr.wait(timeout=t)
                return
            except subprocess.TimeoutExpired:
                continue

    def stop_all(self):
        for n in list(self.p):
            self.stop(n)


class Ready(Node):
    def __init__(self, names):
        super().__init__("eval_ready")
        from magisros_msgs.msg import State
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.connected, self.odom = set(), set()
        for n in names:
            self.create_subscription(Odometry, "/%s/odom" % n, lambda m, n=n: self.odom.add(n), qos)
            self.create_subscription(State, "/%s/magisros/state" % n, lambda m, n=n: self.connected.add(n) if m.connected else None, qos)


def wait_ready(names, timeout, procs):
    node = Ready(names)
    t0 = time.monotonic()
    last = 0.0
    try:
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            if len(node.connected) == len(names) and len(node.odom) == len(names):
                return True
            if procs.p["sim"].poll() is not None:
                return False
            if time.monotonic() - last > 10:
                last = time.monotonic()
                print("  waiting: FCU connected %s, camera odometry %s" % (sorted(node.connected), sorted(node.odom)), flush=True)
        return False
    finally:
        node.destroy_node()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--count", type=int, default=2, help="number of drones")
    ap.add_argument("--detector", default="isaac", choices=["isaac", "cpu"])
    ap.add_argument("--camera-height", type=float, default=4.0)
    ap.add_argument("--camera-xy", default="", help="'x y' of the camera")
    ap.add_argument("--camera-yaw", default="")
    ap.add_argument("--camera-res", default="1280x720x30")
    ap.add_argument("--isaac-backends", default="CPU", choices=["CUDA", "CPU"], help="Isaac AprilTag backend (VPI)")
    ap.add_argument("--hw", default="", help="hardware profile YAML (tag size, drift) for the drones")
    ap.add_argument("--world", default="mocap_arena")
    ap.add_argument("--laps", type=int, default=2)
    ap.add_argument("--amplitude", type=float, default=0.35, help="half side of the flown square, m")
    ap.add_argument("--altitude", type=float, default=1.0)
    ap.add_argument("--dwell", type=float, default=0.6, help="hold time at each corner, s (amplitude 0 + long dwell = a hover test)")
    ap.add_argument("--ready-timeout", type=float, default=240.0)
    ap.add_argument("--out", default="", help="output folder (default ~/.magis/sitl/eval/<time>)")
    ap.add_argument("--note", default="")
    ap.add_argument("--no-report", action="store_true")
    ap.add_argument("--check", action="store_true", help="also judge the result against the acceptance limits (evaluation.ACCEPT): "
                                                          "exit code 1 if the camera odometry is not good enough (make check)")
    a = ap.parse_args(argv)

    out = os.path.expanduser(a.out) if a.out else os.path.expanduser("~/.magis/sitl/eval/" + time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out, exist_ok=True)
    names = ["drone%d" % (i + 1) for i in range(a.count)]
    cam_xy = [float(v) for v in a.camera_xy.split()] if a.camera_xy.split() else [0.0, 0.0]
    hw_path = a.hw or os.path.join(get_package_share_directory("magis_gazebo"), "models", "magis_x2", "hardware.yaml")
    with open(hw_path) as f:
        tag_size = float((yaml.safe_load(f).get("apriltag") or {}).get("size", 0.12))
    sim_cmd = ["ros2", "launch", "magis_bringup", "sim.launch.py", "count:=%d" % a.count, "gui:=false", "world:=" + a.world,
               "odom_source:=apriltag", "detector:=" + a.detector, "camera_height:=%s" % a.camera_height,
               "camera_res:=" + a.camera_res, "isaac_backends:=" + a.isaac_backends]
    if a.camera_xy.split():
        sim_cmd.append('camera_xy:=%s' % a.camera_xy)
    if a.camera_yaw:
        sim_cmd.append("camera_yaw:=" + a.camera_yaw)
    if a.hw:
        sim_cmd.append("hardware:=" + os.path.abspath(a.hw))
    camera_config.parse_resolution(a.camera_res)

    procs = Procs(out)
    rclpy.init()
    ok = False
    try:
        print("evaluation of %d drone(s), detector %s, camera %.1f m, tag %.0f mm -> %s" % (a.count, a.detector, a.camera_height, tag_size * 1000, out), flush=True)
        procs.start("sim", sim_cmd)
        print("simulation starting (log: %s/sim.log) ..." % out, flush=True)
        if not wait_ready(names, a.ready_timeout, procs):
            tail = ""
            try:
                tail = "".join(open(os.path.join(out, "sim.log")).readlines()[-12:])
            except OSError:
                pass
            raise SystemExit("the simulation did not come up with camera odometry for every drone within %.0f s "
                             "(is a tag in view of the camera? is the GPU available for the Isaac detector: use --detector cpu?)\n"
                             "last lines of sim.log:\n%s" % (a.ready_timeout, tail))
        print("simulation ready: every FCU connected, camera odometry on /droneK/odom", flush=True)
        for n in names:
            procs.start("controller_" + n, ["ros2", "launch", "magis_control", "control.launch.py", "namespace:=" + n, "use_sim_time:=true"])
        time.sleep(4.0)
        procs.start("recorder", ["ros2", "run", "magis_apriltag", "eval_record", "--ros-args", "-p", "count:=%d" % a.count, "-p", "output:=" + out,
                                 "-p", "use_sim_time:=true", "-p", "camera_xyz:=[%s, %s, %s]" % (cam_xy[0], cam_xy[1], a.camera_height),
                                 "-p", "detector:=" + a.detector, "-p", "camera_res:=" + a.camera_res, "-p", "tag_size:=%s" % tag_size]
                    + (["-p", "note:=" + a.note] if a.note else []))      # rcl cannot parse an empty override
        time.sleep(2.0)
        if procs.p["recorder"].poll() is not None:                          # never fly a test that records nothing
            raise SystemExit("the recorder died at start-up, nothing would be recorded:\n%s"
                             % "".join(open(os.path.join(out, "recorder.log")).readlines()[-8:]))
        print("flying: %d lap(s) of a %.2f m square at %.1f m ..." % (a.laps, 2 * a.amplitude, a.altitude), flush=True)
        fl = procs.start("flight", ["ros2", "run", "magis_apriltag", "eval_flight", "--ros-args", "-p", "count:=%d" % a.count,
                                    "-p", "use_sim_time:=true", "-p", "laps:=%d" % a.laps, "-p", "amplitude:=%s" % a.amplitude,
                                    "-p", "altitude:=%s" % a.altitude, "-p", "dwell:=%s" % a.dwell])
        try:
            fl.wait(timeout=900)
        except subprocess.TimeoutExpired:
            print("the flight took too long, stopping", flush=True)
        ok = fl.returncode == 0
        print("flight %s" % ("finished" if ok else "FAILED (see flight.log)"), flush=True)
        time.sleep(1.0)
        procs.stop("recorder", wait=30.0)
    finally:
        procs.stop_all()
        if rclpy.ok():
            rclpy.shutdown()
    if not a.no_report:
        if not os.path.isfile(os.path.join(out, "est.csv")):
            raise SystemExit("no est.csv in %s: the recorder wrote nothing (see recorder.log)" % out)
        s = evaluation.report(out)
        print()
        print(evaluation.markdown(s))
        if a.check:
            rows = evaluation.check(s)
            md = evaluation.check_markdown(rows)
            with open(os.path.join(out, "check.md"), "w") as f:
                f.write(md)
            print("## Acceptance (camera odometry, flying samples)\n\n" + md)
            ok = ok and all(r[4] for r in rows)
        print("report: %s  (summary.md, summary.json, *.png)" % out)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
