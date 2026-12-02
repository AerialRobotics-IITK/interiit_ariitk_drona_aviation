#!/usr/bin/env python3
"""
Launch MagisV2 SITL instances, in the style of ArduPilot's sim_vehicle.py.

Each instance N gets:
  MSP / UART1   tcp://127.0.0.1:5761+10N   (magisros fcu_url, msp_rc.py --port)
  UART2         tcp://127.0.0.1:5762+10N
  JSON physics  udp://127.0.0.1:9002+10N   (Gazebo MagisPlugin or json_physics.py)
  eeprom        <run-dir>/I<N>/eeprom.bin

Examples:
  tools/sim_magis.py                         # 1 instance + built-in test physics
  tools/sim_magis.py --physics gazebo        # wait for Gazebo's MagisPlugin
  tools/sim_magis.py -I 0 --count 3          # instances 0,1,2 (swarm)
  tools/sim_magis.py --physics none          # standalone, no physics (real-time, static sensors)
"""
import argparse
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SITL = os.path.join(ROOT, "Build", "SITL", "magis_sitl")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-I", "--instance", type=int, default=0, help="first instance number")
    ap.add_argument("-n", "--count", type=int, default=1, help="number of instances")
    ap.add_argument("--physics", choices=["builtin", "gazebo", "none"], default="builtin",
                    help="builtin: tools/json_physics.py; gazebo: external JSON backend; none: standalone")
    ap.add_argument("--speed", type=float, default=1.0, help="builtin physics real-time factor")
    ap.add_argument("--run-dir", default=os.path.expanduser("~/.magis/sitl"))
    ap.add_argument("--wipe", action="store_true", help="delete stored config (eeprom) first")
    ap.add_argument("--no-build", action="store_true", help="do not run make TARGET=SITL")
    args = ap.parse_args()

    if not args.no_build:
        subprocess.check_call(["make", "-s", "TARGET=SITL", "-j%d" % (os.cpu_count() or 2)], cwd=ROOT,
                              stdout=subprocess.DEVNULL)

    procs = []

    def stop(*_):
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
        sys.exit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    for n in range(args.instance, args.instance + args.count):
        inst_dir = os.path.join(args.run_dir, "I%d" % n)
        os.makedirs(inst_dir, exist_ok=True)
        eeprom = os.path.join(inst_dir, "eeprom.bin")
        if args.wipe and os.path.exists(eeprom):
            os.remove(eeprom)

        if args.physics == "builtin":
            procs.append(subprocess.Popen([sys.executable, "-I", os.path.join(HERE, "json_physics.py"),
                                           "-I", str(n), "--speed", str(args.speed)]))
            time.sleep(0.2)

        cmd = [SITL, "-I", str(n), "--eeprom", eeprom]
        if args.physics != "none":
            cmd += ["--sim", "json"]
        procs.append(subprocess.Popen(cmd, cwd=inst_dir))
        print("instance %d: MSP tcp://127.0.0.1:%d  physics udp://127.0.0.1:%d  dir %s" % (
            n, 5761 + 10 * n, 9002 + 10 * n, inst_dir), flush=True)

    while all(p.poll() is None for p in procs):
        time.sleep(0.5)
    stop()


if __name__ == "__main__":
    main()
