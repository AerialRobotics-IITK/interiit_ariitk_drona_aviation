#!/usr/bin/env python3
"""Records one test into <run>/bag with `ros2 bag record`, and makes sure no topic is missed (started by `make _record_run`).

Why: Foxy's `ros2 bag record` finds the topics that appear after its start in a background thread, and that thread can stop for good
without a word. It happened on 28 Nov 2026 (three real_mocap runs in a row): the bag got the mocap of its first 2 s and /rosout, but
never /droneK/* or /swarm/command, so analyze.sh had nothing to plot.

What this does: it runs the recorder and reads its "Subscribed to topic" lines. Every CHECK_S seconds it lists the topics that exist
(`ros2 topic list`, a new participant each time). A wanted topic that exists but is not recorded for GRACE_S seconds is recorded by an
extra `ros2 bag record` into <run>/bag/late_<n>/ (a WARN line here says which). bag_reader.py reads those too, on the same time axis.

  record_run.py --out bag --qos <bag_qos.yaml> -- <topics...>      the listed topics
  record_run.py --out bag --qos <bag_qos.yaml> -- -a                everything
Stop with Ctrl-C / SIGINT (swarm_up.sh stop sends it to every `ros2 bag` process): every recorder closes its bag cleanly.
"""
import argparse
import os
import re
import signal
import subprocess
import sys
import threading
import time

CHECK_S = 5.0        # s between two looks at the topic list
GRACE_S = 8.0        # s a wanted topic may exist without being recorded (normal discovery takes 0.1 s)
RETRY_S = 20.0       # s an extra recorder gets to subscribe its topics, then they are tried again
MAX_EXTRA = 10       # extra recorders at most
ALWAYS = {"/rosout", "/parameter_events"}
SUBSCRIBED = re.compile(r"Subscribed to topic '([^']+)'")


def log(msg):
    print("[record_run] %s" % msg, flush=True)


class Recorder:
    """one `ros2 bag record` process; its output is passed through and its subscriptions are collected"""

    def __init__(self, out, qos, topics, subscribed, lock):
        cmd = ["ros2", "bag", "record", "-o", out] + (["--qos-profile-overrides-path", qos] if qos else []) + topics
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        self.out = out
        threading.Thread(target=self._read, args=(subscribed, lock), daemon=True).start()

    def _read(self, subscribed, lock):
        for line in self.proc.stdout:
            sys.stdout.write(line)
            sys.stdout.flush()
            m = SUBSCRIBED.search(line)
            if m:
                with lock:
                    subscribed.add(m.group(1))

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)


def present_topics():
    """the topics that exist now (a fresh participant, so a stale view of the recorder does not matter); None = could not list"""
    try:
        r = subprocess.run(["ros2", "topic", "list", "--no-daemon", "--spin-time", "2"], stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, text=True, timeout=20)
    except (subprocess.TimeoutExpired, OSError):
        return None
    return {t.strip() for t in r.stdout.splitlines() if t.strip().startswith("/")}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="bag")
    ap.add_argument("--qos", default="")
    ap.add_argument("topics", nargs="*")
    a = ap.parse_args()
    all_mode = "-a" in a.topics
    listed = set(t for t in a.topics if t.startswith("/"))

    subscribed, lock = set(), threading.Lock()
    main_rec = Recorder(a.out, a.qos, a.topics, subscribed, lock)
    extras = []
    stopping = threading.Event()

    def on_signal(signum, _frame):
        stopping.set()
        for r in [main_rec] + extras:
            r.stop()
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    missing_since, pending = {}, {}          # topic -> s first seen unrecorded; topic -> s given to an extra recorder
    while main_rec.proc.poll() is None and not stopping.is_set():
        time.sleep(CHECK_S)
        if stopping.is_set() or main_rec.proc.poll() is not None:
            break
        present = present_topics()
        if present is None:
            continue
        now = time.monotonic()
        wanted = (present if all_mode else present & listed) - ALWAYS
        with lock:
            done = set(subscribed)
        for t in list(pending):
            if t in done or now - pending[t] > RETRY_S:
                pending.pop(t)
        late = []
        for t in sorted(wanted - done - set(pending)):
            missing_since.setdefault(t, now)
            if now - missing_since[t] >= GRACE_S:
                late.append(t)
        for t in list(missing_since):
            if t in done:
                missing_since.pop(t)
        if late and len(extras) < MAX_EXTRA:
            out = os.path.join(a.out, "late_%d" % (len(extras) + 1))
            log("WARN the recorder missed %d topic(s) for %.0f s (Foxy rosbag2 discovery stopped): recording them into %s: %s"
                % (len(late), GRACE_S, out, " ".join(late)))
            extras.append(Recorder(out, a.qos, late, subscribed, lock))
            for t in late:
                pending[t] = now
        elif late and len(extras) == MAX_EXTRA:
            log("WARN %d topic(s) not recorded and no extra recorder left (%d): %s" % (len(late), MAX_EXTRA, " ".join(late)))
            extras.append(None)          # say it once
    for r in extras:
        if r:
            r.stop()
    main_rec.stop()
    code = main_rec.proc.wait()
    for r in extras:
        if r:
            r.proc.wait()
    if extras:
        log("%d extra recorder(s) wrote into %s/late_*; analyze.sh reads them with the main bag" % (len([r for r in extras if r]), a.out))
    sys.exit(code)


if __name__ == "__main__":
    main()
