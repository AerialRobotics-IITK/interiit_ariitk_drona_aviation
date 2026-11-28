#!/usr/bin/env python3
"""make start: one tmux session for the chosen profile, the steps started one by one, each only after the previous one proved itself.

  panes: [step 1] [step 2] ... [topic checklist (live)] [controller]     tmux session `magis`, logs in ~/.magis/logs/<time>/

A step is started (its `make <step>` typed into its pane), then the GATE of that step is waited for (the topics it must publish, see
start_gates.py, checked in a container by start_ros.py). Gate failed -> nothing after it is started, the status line (bottom) turns red
and says which topics are missing; the panes stay open to read the error. The controller is started last; send commands from a new terminal.
Runs on the host (python3 + tmux + make); the ROS side runs in the containers.
"""
import argparse
import os
import shlex
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import start_gates as g                                         # noqa: E402

SESSION = "magis"
SETTLE_S = 2.0


def tmux(*args, check=True):
    return subprocess.run(["tmux", *args], check=check, capture_output=True, text=True)


def session_alive():
    return tmux("has-session", "-t", SESSION, check=False).returncode == 0


def status(text, color="yellow"):
    if session_alive():
        tmux("set-option", "-t", SESSION, "status-style", "bg=%s,fg=black" % color, check=False)
        tmux("set-option", "-t", SESSION, "status-left-length", "200", check=False)
        tmux("set-option", "-t", SESSION, "status-left", " " + text.replace("#", "##") + " ", check=False)


def make_cmd(a, target, extra=""):
    if a.camera_test:                                      # no use case: the profile name camera-test only tells the gate / checklist what to look at
        extra = ("PROFILE=camera-test CAMERA_TEST=1 CAMERA_ENV=%s " % a.env) + extra
    return "make --no-print-directory %s %s %s" % (target, a.overrides, extra)


def build(a, pipeline, has_ctrl, logdir):
    """Create the session with its panes; returns {name: pane_id}."""
    names = list(pipeline) + ["topics"] + (["controller"] if has_ctrl else [])
    tmux("kill-session", "-t", SESSION, check=False)
    tmux("new-session", "-d", "-s", SESSION, "-x", "220", "-y", "55", "-c", a.ws)
    panes = {}
    first = tmux("display-message", "-p", "-t", SESSION, "#{pane_id}").stdout.strip()
    panes[names[0]] = first
    for n in names[1:]:
        panes[n] = tmux("split-window", "-t", SESSION, "-c", a.ws, "-P", "-F", "#{pane_id}").stdout.strip()
        tmux("select-layout", "-t", SESSION, "tiled")
    tmux("select-layout", "-t", SESSION, "tiled")
    tmux("set-option", "-t", SESSION, "pane-border-status", "top")
    tmux("set-option", "-t", SESSION, "pane-border-format", " #{pane_title} ")
    tmux("set-option", "-t", SESSION, "mouse", "on")
    tmux("set-option", "-t", SESSION, "status-interval", "2")
    for n, pid in panes.items():
        tmux("select-pane", "-t", pid, "-T", {"topics": "topic checklist (live)", "camera": "camera + ArUco detector" if a.camera_test else "make camera"}.get(n, "make " + n))
        tmux("pipe-pane", "-t", pid, "-o", "cat >> %s" % shlex.quote(os.path.join(logdir, n + ".log")))
        if n != "topics":
            tmux("send-keys", "-t", pid, "echo 'waiting: not started yet (the steps start one by one)'", "Enter")
    return panes


def orchestrate(a, env, pipeline, has_ctrl, ids, bodies, panes, logdir):
    timeout = a.timeout or (120 if env == "gazebo" else 60)
    common = "--profile %s --ws %s --ids %s --bodies %s" % (a.profile, shlex.quote(a.ws), a.ids, shlex.quote(a.bodies))
    tmux("send-keys", "-t", panes["topics"], make_cmd(a, "_monitor"), "Enter")
    run_file = os.path.join(logdir, "analysis_run")
    if os.path.isfile(run_file):                           # every test is recorded by itself (analysis/<case>/<run>/bag), start-up included
        subprocess.Popen(make_cmd(a, "_record_run", "ANALYSIS_RUN=%s" % shlex.quote(open(run_file).read().strip())), shell=True, cwd=a.ws,
                         start_new_session=True, stdin=subprocess.DEVNULL, stdout=open(os.path.join(logdir, "bag.log"), "w"),
                         stderr=subprocess.STDOUT)
    time.sleep(SETTLE_S)
    for step in pipeline:
        if not session_alive():
            return 1
        status("starting %s (%d/%d)" % (step, pipeline.index(step) + 1, len(pipeline)))
        tmux("send-keys", "-t", panes[step], "clear", "Enter")
        tmux("send-keys", "-t", panes[step], make_cmd(a, "_%s_camera" % env if a.camera_test else step), "Enter")
        gate_cmd = make_cmd(a, "_gate", "GATE_STEP=%s GATE_TIMEOUT=%d" % (step, timeout))
        with open(os.path.join(logdir, "gate_%s.log" % step), "w") as log:
            proc = subprocess.Popen(gate_cmd, shell=True, cwd=a.ws, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            lines = []
            for line in proc.stdout:
                log.write(line)
                log.flush()
                lines.append(line.strip())
                if line.startswith(step + ":") or line.startswith("waiting"):
                    status(line.strip())
            proc.wait()
        if proc.returncode != 0:
            fail = [l for l in lines if l.startswith("FAILED") or l.startswith("look at")]
            msg = "STOPPED at '%s': %s | read the pane 'make %s' and %s" % (step, " ".join(fail) or "gate did not finish", step, os.path.join(logdir, "gate_%s.log" % step))
            status(msg, "red")
            open(os.path.join(logdir, "FAILED.txt"), "w").write(msg + "\n")
            return 1
        status("%s ok" % step, "green")
        if step == "camera":                               # the camera picture with the detected markers: its own window (minimise it, click to look)
            subprocess.Popen(make_cmd(a, "view", "VIEW_TOPIC=/%s/camera/debug_image" % env if a.camera_test else ""), shell=True, cwd=a.ws, start_new_session=True, stdin=subprocess.DEVNULL,
                             stdout=open(os.path.join(logdir, "view.log"), "w"), stderr=subprocess.STDOUT)
        time.sleep(SETTLE_S)
    if a.camera_test:
        status("ALL UP: camera and detector flow, the image window is open (minimise it, open it when you want to look). Stop: make stop", "green")
    elif has_ctrl:
        tmux("send-keys", "-t", panes["controller"], "clear", "Enter")
        tmux("send-keys", "-t", panes["controller"], make_cmd(a, "controller"), "Enter")
        status("ALL UP: every topic flows, the controller is starting. Commands: new terminal, see magis_swarm_control/README.md (ARM, TAKEOFF, LAND). Stop: make stop", "green")
    else:
        status("ALL UP: every topic flows. In a new terminal: make eval NAME=static_01 (one window per drone), make record NAME=static_01. Stop: make stop", "green")
    return 0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--profile", required=True)
    p.add_argument("--ws", required=True)
    p.add_argument("--ids", required=True)
    p.add_argument("--bodies", default="")
    p.add_argument("--timeout", type=int, default=0)
    p.add_argument("--overrides", default="")             # the make variables given on the command line (COUNT=2 ...), passed to every step
    p.add_argument("--logdir", default="")
    p.add_argument("--orchestrate", action="store_true")
    p.add_argument("--camera-test", action="store_true")  # make camera_test: the camera and the ArUco detector only, no use case
    p.add_argument("--env", default="real")               # real | gazebo (camera test only)
    a = p.parse_args()
    global SESSION
    if a.camera_test:
        SESSION = "magiscam"                              # its own tmux session: a running `make start` is left alone
        env, pipeline, has_ctrl, vision = a.env, ["camera"], False, False
    else:
        prof = g.load_profile(a.ws, a.profile)
        env, pipeline, has_ctrl = g.pipeline_of(prof)
        vision = g.is_vision(prof)
    ids, bodies = g.parse_ids(a.ids), g.parse_bodies(a.bodies)
    if a.orchestrate:                                      # background half: the session exists already
        panes = {}
        out = tmux("list-panes", "-t", SESSION, "-F", "#{pane_id} #{pane_title}").stdout.splitlines()
        names = list(pipeline) + ["topics"] + (["controller"] if has_ctrl else [])
        for n, line in zip(names, out):
            panes[n] = line.split()[0]
        return orchestrate(a, env, pipeline, has_ctrl, ids, bodies, panes, a.logdir)
    if not a.camera_test and (not pipeline or not (has_ctrl or vision)):
        sys.exit("make start has nothing to start for the profile %s" % a.profile)
    if subprocess.run(["which", "tmux"], capture_output=True).returncode != 0:
        sys.exit("tmux is not installed:  sudo apt install tmux")
    bad = "" if a.camera_test else (g.problems(env, pipeline, ids, bodies, vision) or g.missing_files(a.ws, prof))
    if bad:
        sys.exit("cannot start: " + bad)
    logdir = os.path.expanduser("~/.magis/logs/" + time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(logdir, exist_ok=True)
    if a.camera_test:                                      # only what this test uses: another use case that runs is left alone
        tmux("kill-session", "-t", SESSION, check=False)
        subprocess.run("docker stop magis-camera magis-gazebo magis-monitor magis-view >/dev/null 2>&1; docker ps -q --filter name=magis-gate- | xargs -r docker stop >/dev/null 2>&1; true",
                       shell=True, cwd=a.ws)
    else:
        subprocess.run("make --no-print-directory stop", shell=True, cwd=a.ws, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if not a.camera_test:
        case = {"real-mocap": "real_mocap", "real-camera": "real_camera", "gazebo-camera": "gazebo_camera",
                "real-mocap-camera": "real_mocap_camera"}.get(a.profile, "vision_test")
        run_dir = os.path.join(a.ws, "analysis", case, time.strftime("%Y%m%d_%H%M%S"))
        os.makedirs(run_dir, exist_ok=True)
        with open(os.path.join(run_dir, "run.txt"), "w") as f:
            f.write("case=%s\ndrones=%s\ndomain=%s\nprofile=%s\nstarted=%s\ncameras_file=%s\n" % (
                case, a.ids, os.environ.get("ROS_DOMAIN_ID", "0"), a.profile, time.strftime("%Y-%m-%dT%H:%M:%S"), prof.get("cameras_file", "")))
        with open(os.path.join(logdir, "analysis_run"), "w") as f:
            f.write(run_dir + "\n")
        print("recording this test (all topics) into analysis/%s/%s/bag  ->  ./analyze.sh %s" % (case, os.path.basename(run_dir), case))
    panes = build(a, pipeline, has_ctrl, logdir)
    status("preparing: %s, logs %s" % ("camera test (%s)" % env if a.camera_test else "profile %s, drones %s, steps %s" % (a.profile, a.ids, " -> ".join(pipeline + (["controller"] if has_ctrl else []))), logdir))
    argv = sys.argv[1:]
    if "--overrides" in argv:                              # the orchestrator gets the (possibly completed) overrides and ids
        argv[argv.index("--overrides") + 1] = a.overrides
        argv[argv.index("--ids") + 1] = a.ids
    cmd = [sys.executable, os.path.abspath(__file__), "--orchestrate", "--logdir", logdir] + argv
    subprocess.Popen(cmd, cwd=a.ws, start_new_session=True, stdout=open(os.path.join(logdir, "orchestrator.log"), "w"), stderr=subprocess.STDOUT)
    print("tmux session '%s': %s | logs %s | leave it with Ctrl-b d, stop everything with make stop" % (SESSION, " -> ".join(pipeline + (["controller"] if has_ctrl else [])), logdir))
    if os.environ.get("TMUX"):
        os.execvp("tmux", ["tmux", "switch-client", "-t", SESSION])
    os.execvp("tmux", ["tmux", "attach-session", "-t", SESSION])


if __name__ == "__main__":
    sys.exit(main())
