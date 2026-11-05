#!/usr/bin/env python3
"""
Closed-loop SITL flight test: magis_sitl (lockstep) + json_physics.py.

Flies the way a Pluto is flown (alt hold always on, as pluto_ros2_package
does): arm with throttle low, push throttle above 1500 to climb (this also
clears the firmware's takeoff interlock, see applyMultirotorAltHold), centre the
stick to hold. Checks against physics ground truth that the vehicle stays
upright, does not spin, holds altitude, and that the firmware's altitude
estimate tracks the truth.

  tools/sitl_flight_test.py            # exits 0 on pass
"""
import argparse
import csv
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from msp_client import MspClient  # noqa: E402

ROOT = os.path.dirname(HERE)
SITL = os.path.join(ROOT, "Build", "SITL", "magis_sitl")

# Rx_ESP AUX mapping (API-Src/RxConfig.cpp): AUX1 1800 (no MAG/HEADFREE),
# AUX2 1000 (dev mode off), AUX3 BARO (alt hold), AUX4 ARM + ANGLE.
AUX_DISARMED = (1800, 1000, 1500, 1000)
AUX_ARMED = (1800, 1000, 1500, 1500)


def hold_rc(msp, seconds, throttle, aux, rate=50.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        msp.set_rc(throttle=throttle, aux=aux)
        time.sleep(1.0 / rate)


def load_truth(path):
    with open(path) as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--climb-throttle", type=int, default=1750)
    ap.add_argument("--climb-time", type=float, default=4.0)
    ap.add_argument("--hold-time", type=float, default=10.0)
    ap.add_argument("-I", "--instance", type=int, default=0, help="SITL instance (ports 5761+10N, 9002+10N)")
    ap.add_argument("--thrust-max", type=float, default=None, help="pass to json_physics.py")
    ap.add_argument("--keep", action="store_true", help="keep temp files")
    args = ap.parse_args()

    tmp = tempfile.mkdtemp(prefix="magis_flight_")
    truth_csv = os.path.join(tmp, "truth.csv")
    phys_cmd = [sys.executable, "-I", os.path.join(HERE, "json_physics.py"), "--log", truth_csv,
                "-I", str(args.instance)]
    if args.thrust_max:
        phys_cmd += ["--thrust-max", str(args.thrust_max)]
    phys = subprocess.Popen(phys_cmd,
                            stderr=open(os.path.join(tmp, "physics.log"), "w"))
    time.sleep(0.5)
    if phys.poll() is not None:
        print("FAIL: json_physics.py exited:\n" + open(os.path.join(tmp, "physics.log")).read())
        return 1
    sitl = subprocess.Popen([SITL, "-I", str(args.instance), "--sim", "json", "--eeprom", os.path.join(tmp, "eeprom.bin"), "--status", "1"],
                            stderr=open(os.path.join(tmp, "sitl.log"), "w"))
    failures = []
    try:
        msp = MspClient(port=5761 + 10 * args.instance)
        hold_rc(msp, 3.0, 1000, AUX_DISARMED)          # RX link up, calibration finishes
        hold_rc(msp, 1.5, 1000, AUX_ARMED)             # arm, throttle low
        hold_rc(msp, args.climb_time, args.climb_throttle, AUX_ARMED)   # climb
        hold_rc(msp, args.hold_time, 1500, AUX_ARMED)  # stick centred: hold
        est_alt, est_vario = msp.altitude()
        att = msp.attitude()
        hold_rc(msp, 0.5, 1500, AUX_DISARMED)          # disarm in the air (motors stop)
        msp.close()
        print("firmware: estimated altitude %.2f m (vario %.2f m/s), attitude %s" % (est_alt, est_vario, att))
    finally:
        sitl.terminate()
        sitl.wait(5)
        phys.terminate()
        phys.wait(5)

    truth = load_truth(truth_csv)
    if not truth:
        print("FAIL: no ground truth logged")
        return 1
    flying = [r for r in truth if r["z_u"] > 0.05]
    max_alt = max(r["z_u"] for r in truth)
    max_tilt = max(max(abs(r["roll_deg"]), abs(r["pitch_deg"])) for r in flying) if flying else 0.0
    yaws = [r["yaw_deg"] for r in flying]
    yaw_span = (max(yaws) - min(yaws)) if yaws else 0.0
    t_end = truth[-1]["t"]
    hold_rows = [r for r in truth if t_end - 4.0 <= r["t"] <= t_end - 1.0]   # last part of alt hold
    hold_alts = [r["z_u"] for r in hold_rows]
    hold_span = (max(hold_alts) - min(hold_alts)) if hold_alts else float("nan")

    print("truth: max altitude %.2f m, max tilt in flight %.1f deg, yaw span %.1f deg, "
          "alt-hold drift %.2f m over %.1f s" % (max_alt, max_tilt, yaw_span, hold_span,
                                                 (hold_rows[-1]["t"] - hold_rows[0]["t"]) if hold_rows else 0))

    if max_alt < 0.3:
        failures.append("did not take off (max altitude %.2f m)" % max_alt)
    if max_tilt > 30.0:
        failures.append("unstable attitude (max tilt %.1f deg)" % max_tilt)
    if yaw_span > 45.0:
        failures.append("uncommanded yaw (%.1f deg)" % yaw_span)
    if not (hold_span < 0.3):
        failures.append("altitude hold drifted %.2f m" % hold_span)
    if hold_rows and abs(est_alt - hold_rows[-1]["z_u"]) > 0.3:
        failures.append("altitude estimate %.2f m vs truth %.2f m" % (est_alt, hold_rows[-1]["z_u"]))

    if args.keep or failures:
        print("logs kept in", tmp)
    for f in failures:
        print("FAIL:", f)
    if not failures:
        print("PASS")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
