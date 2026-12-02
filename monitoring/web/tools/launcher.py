"""Starts and stops the swarm for the web page.

The drone repository's scripts run in the panes of the console's tmux session (tools/panes.sh); this module decides what
runs where, follows the progress and answers the page. Only fixed use cases and drone numbers 1 to 4 can be asked for:
nothing the page sends is used as a command.

    start     swarm_up pane: ./docker/scripts/swarm_up.sh        wait for its READY bar
              rosbridge + camera relay (run.sh _connect)
              controller pane: ./docker/scripts/swarm_controller.sh (vision test: ./docker/scripts/vision_compare.sh)
              commands pane:   ./docker/scripts/swarm_commands.sh
    connect   the same for a swarm that already runs (started by hand, or the console was restarted)
    stop      swarm_up pane: ./docker/scripts/swarm_up.sh stop. With real drones that script asks on the laptop first.
"""
import copy
import json
import os
import shlex
import subprocess
import threading
import time

MAX_DRONES = 4
USE_CASES = {
    "gazebo_camera": {"profile": "gazebo-camera", "simulated": True, "controller": True},
    "real_camera": {"profile": "real-camera", "simulated": False, "controller": True},
    "real_mocap": {"profile": "real-mocap", "simulated": False, "controller": True},
    "real_mocap_camera": {"profile": "real-mocap-camera", "simulated": False, "controller": True},
    "vision_test": {"profile": "real-vision-test", "simulated": False, "controller": False},
}
SWARM_CONTAINERS = ("magis-gazebo", "magis-camera", "magis-drones-sim", "magis-real", "magis-mocap",
                    "magis-ekf-fusion", "magis-controller")
STEPS = (("swarm", "Swarm (swarm_up.sh)"), ("link", "Page link (rosbridge)"),
         ("controller", "Controller (swarm_controller.sh)"), ("commands", "Command panes (swarm_commands.sh)"))
BUSY = ("starting", "stopping")
BOARD_CONTAINER = "drona-web2-topics"
BOARD_KEEP_S = 90  # s the topic checklist keeps running after a start failed (to see what is missing)


def check_request(data):
    """-> (use case, drone ids, gazebo window) from the page's request; ValueError with a message otherwise."""
    use_case = data.get("useCase")
    if not isinstance(use_case, str) or use_case not in USE_CASES:
        raise ValueError("unknown use case")
    ids = data.get("drones")
    if not isinstance(ids, list) or not ids or any(type(k) is not int or not 1 <= k <= MAX_DRONES for k in ids):
        raise ValueError("choose drones 1 to %d" % MAX_DRONES)
    if len(set(ids)) != len(ids):
        raise ValueError("a drone is listed twice")
    ids = sorted(ids)
    gui = data.get("gui", True)
    if not isinstance(gui, bool):
        raise ValueError("gui must be true or false")
    return use_case, ids, gui


def use_case_of(profile):
    return next((name for name, u in USE_CASES.items() if u["profile"] == profile), None)


class System:
    """Everything outside this process: tmux, docker, files. Tests replace it."""

    def __init__(self, here, repo, run_dir, session, env):
        self.here, self.repo, self.run_dir, self.session = here, repo, run_dir, session
        self.sessions = {"swarm": env.get("GZ_SESSION") or "swarm", "controller": env.get("GZ_CTL_SESSION") or "swarmctl",
                         "commands": env.get("GZ_CMD_SESSION") or "swarmcmd", "compare": env.get("GZ_CMP_SESSION") or "visioncmp"}

    def _run(self, *command, timeout=15):
        try:
            return subprocess.run(command, capture_output=True, text=True, timeout=timeout)
        except (OSError, subprocess.TimeoutExpired):
            return None

    def alive(self, name):
        out = self._run("tmux", "has-session", "-t", "=" + self.sessions[name])
        return bool(out) and out.returncode == 0

    def status_text(self):
        """the status bar of the swarm_up session: its progress"""
        out = self._run("tmux", "show-options", "-v", "-t", "=%s:" % self.sessions["swarm"], "status-left")
        return out.stdout.strip() if out and out.returncode == 0 else ""

    def containers(self):
        """names of the running containers, or None when docker does not answer"""
        out = self._run("docker", "ps", "--format", "{{.Names}}")
        return set(out.stdout.split()) if out and out.returncode == 0 else None

    def panes(self):
        out = self._run("tmux", "list-panes", "-s", "-t", "=%s:" % self.session, "-F", "#{@role} #{pane_id}")
        lines = out.stdout.splitlines() if out and out.returncode == 0 else []
        return dict(line.split() for line in lines if len(line.split()) == 2)

    def respawn(self, role, *args):
        """(re)starts panes.sh in the pane `role` (up, controller, commands)"""
        pane = self.panes().get(role)
        if not pane:
            raise RuntimeError("the tmux pane '%s' is missing: run ./run.sh stop, then ./run.sh" % role)
        command = " ".join(shlex.quote(a) for a in ["bash", os.path.join(self.here, "panes.sh"), *args])
        out = self._run("tmux", "respawn-pane", "-k", "-t", pane, command)
        if not out or out.returncode:
            raise RuntimeError("tmux could not start the pane '%s'" % role)

    def exit_code(self, name):
        try:
            with open(os.path.join(self.run_dir, name + ".exit")) as handle:
                return int(handle.read().strip())
        except (OSError, ValueError):
            return None

    def clear_exit(self, name):
        try:
            os.remove(os.path.join(self.run_dir, name + ".exit"))
        except OSError:
            pass

    def console(self, args, log):
        """run.sh <args>, its output into the log -> exit code"""
        process = subprocess.Popen(["bash", os.path.join(self.here, "..", "run.sh"), *args], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
                                   start_new_session=True)
        timer = threading.Timer(180, process.kill)
        timer.start()
        try:
            for line in process.stdout:
                if line.strip():
                    log(line.rstrip())
            return process.wait()
        finally:
            timer.cancel()

    def domain(self):
        return os.environ.get("ROS_DOMAIN_ID") or "21"  # as ./docker/scripts/swarm_up.sh

    def board_process(self, profile, ids):
        """the topic checklist of the swarm_up pane, as JSON lines (tools/topic_board.py) in a ROS container; None: cannot start"""
        image = os.environ.get("DRONA_IMAGE") or "drona-web4:foxy"
        self._run("docker", "rm", "-f", BOARD_CONTAINER)
        command = ["docker", "run", "--rm", "--init", "--name", BOARD_CONTAINER, "--network", "host", "--ipc", "host",
                   "--user", "%d:%d" % (os.getuid(), os.getgid()), "-e", "HOME=/tmp", "-e", "ROS_DOMAIN_ID=%s" % self.domain(),
                   "-e", "MAGIS_WS=%s" % self.repo, "-v", "%s:%s:ro" % (self.repo, self.repo),
                   "-v", "%s:/drona-web-tools:ro" % self.here, image, "python3", "/drona-web-tools/topic_board.py",
                   "--profile", profile, "--ws", self.repo, "--ids", ids]
        try:
            return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
        except OSError:
            return None

    def board_stop(self, process):
        self._run("docker", "stop", "-t", "2", BOARD_CONTAINER)
        try:
            process.terminate()
        except OSError:
            pass

    def profile(self):
        try:
            with open(os.path.join(self.repo, ".magis_profile")) as handle:
                return handle.read().strip()
        except OSError:
            return ""

    def setup(self):
        """use case, drones and domain of the page's setup.js"""
        try:
            with open(os.path.join(self.here, "..", "web", "js", "setup.js")) as handle:
                text = handle.read()
            data = json.JSONDecoder().raw_decode(text, text.index("{", text.index("DW.setup = ")))[0]
            return {key: data.get(key) for key in ("useCase", "drones", "domain")}
        except (OSError, ValueError):
            return None


class Launcher:
    def __init__(self, system, log, poll=1.0, limits=None):
        self.system, self.log, self.poll = system, log, poll
        # how long a step may take (s). swarm_up has no limit here: its own gates stop it, and a first build is long
        self.limits = {"controller": 180, "commands": 90, **(limits or {})}
        self.lock = threading.RLock()
        self.board = None  # the newest line of the topic checklist while a swarm starts: { ..., "at": time it came }
        self._board = None  # its process
        self.job = 0
        self.gone = 0
        self.state = {"phase": "idle", "message": "", "useCase": None, "drones": [], "gui": True, "linked": False,
                      "found": None, "steps": self._steps(), "board": None}

    # ------------------------------------------------------------ what the page reads

    @staticmethod
    def _steps():
        return [{"id": i, "label": label, "state": "pending", "detail": ""} for i, label in STEPS]

    def snapshot(self):
        with self.lock:
            out = copy.deepcopy(self.state)
        out["setup"] = self.system.setup() if out["linked"] else None
        if out.get("board"):
            out["board"]["age"] = round(time.time() - out["board"]["at"], 1)
        return out

    # ------------------------------------------------------------ requests (each returns '' or why not)

    def start(self, data):
        try:
            use_case, ids, gui = check_request(data)
        except ValueError as error:
            return str(error)
        with self.lock:
            if self.state["phase"] in BUSY:
                return "busy: " + self.state["phase"]
            if self._running():
                return "a swarm is already running: connect to it, or stop it first"
            job = self._new_job("starting", useCase=use_case, drones=ids, gui=gui)
        listed = ",".join(map(str, ids))
        self.log("start: %s, drones %s" % (use_case, listed))
        self._thread(job, self._bring_up, use_case, listed, gui)
        return ""

    def connect(self):
        with self.lock:
            if self.state["phase"] in BUSY:
                return "busy: " + self.state["phase"]
            if not self._running():
                return "no swarm is running"
            use_case = use_case_of(self.system.profile())
            if not use_case:
                return "cannot tell the use case of the running swarm (make use)"
            job = self._new_job("starting", useCase=use_case, drones=[], gui=True)
        self.log("connect to the running swarm: %s" % use_case)
        self._thread(job, self._bring_up, use_case, None, True)
        return ""

    def stop(self, data=None):
        data = data or {}
        with self.lock:
            if self.state["phase"] == "stopping":
                return "already stopping"
            before = self.state["phase"]
            # With real drones stopping the controller of a flying drone drops it. The page says that every drone is
            # disarmed; without that only a start that never reached the drones may be cancelled.
            use_case = self.state["useCase"] or use_case_of(self.system.profile())
            simulated = bool(use_case) and USE_CASES[use_case]["simulated"]
            cancelling = before in ("starting", "failed") and not self.state["linked"]  # nothing has reached the drones yet
            if not simulated and not cancelling and data.get("landed") is not True:
                return "refused: with real drones the page must report every drone disarmed first"
            job = self.job = self.job + 1  # ends a start that is under way
            self.state.update(phase="stopping", message="If real drones are linked, answer the question in the swarm_up pane")
        self.log("stop: ./docker/scripts/swarm_up.sh stop")
        self._board_stop()
        self._thread(job, self._bring_down, before)
        return ""

    # ------------------------------------------------------------ the watch (called every few seconds)

    def watch(self):
        containers = self.system.containers()
        if containers is None:
            return
        swarm = sorted(containers.intersection(SWARM_CONTAINERS))
        alive = bool(swarm) or self.system.alive("swarm")
        lost = False
        with self.lock:
            phase = self.state["phase"]
            self.state["found"] = None
            if phase in ("idle", "failed") and alive:
                self.state["found"] = {"useCase": use_case_of(self.system.profile()), "containers": swarm}
            self.gone = self.gone + 1 if phase == "running" and not alive else 0
            if self.gone >= 3:  # stopped by hand (./docker/scripts/swarm_up.sh stop)
                self.gone = 0
                self.job += 1
                self.state.update(phase="idle", message="The swarm was stopped outside the page", linked=False,
                                  steps=self._steps())
                lost = True
        if lost:
            self.log("the swarm was stopped outside the page")
            self.system.console(["stop", "console"], self.log)

    # ------------------------------------------------------------ jobs

    def _running(self):
        containers = self.system.containers() or set()
        return bool(containers.intersection(SWARM_CONTAINERS)) or self.system.alive("swarm")

    def _new_job(self, phase, **values):
        self.job += 1
        self.gone = 0
        self.state.update(phase=phase, message="", linked=False, found=None, steps=self._steps(), board=None, **values)
        return self.job

    # ------------------------------------------------------------ the topic checklist of the start screen

    def _board_start(self, use_case, listed):
        self._board_stop()
        process = self.system.board_process(USE_CASES[use_case]["profile"], listed)
        if process is None:
            return
        self._board = process

        def read():
            for line in process.stdout:
                try:
                    frame = json.loads(line)
                except ValueError:
                    continue
                frame["at"] = time.time()
                with self.lock:
                    if self._board is process:
                        self.state["board"] = frame

        threading.Thread(target=read, daemon=True).start()

    def _board_stop(self):
        process, self._board = self._board, None
        if process is not None:
            self.system.board_stop(process)

    def _board_stop_later(self, job):
        def later():
            if not self._current(job):
                return
            self._board_stop()
        timer = threading.Timer(BOARD_KEEP_S, later)
        timer.daemon = True
        timer.start()

    def close(self):
        self._board_stop()

    def _thread(self, job, work, *args):
        def run():
            try:
                work(job, *args)
            except Exception as error:  # the page must learn about it; the server keeps running
                self._fail(job, None, "%s: %s" % (type(error).__name__, error))
        threading.Thread(target=run, daemon=True).start()

    def _current(self, job):
        return job == self.job

    def _step(self, job, step_id, state, detail=""):
        with self.lock:
            if not self._current(job):
                return False
            step = next(s for s in self.state["steps"] if s["id"] == step_id)
            changed = (step["state"], step["detail"]) != (state, detail)
            step.update(state=state, detail=detail)
        if changed:
            self.log("%s: %s" % (step["label"], detail or state), "error" if state == "failed" else
                     "ok" if state == "done" else "info")
        return True

    def _fail(self, job, step_id, text):
        if step_id:
            self._step(job, step_id, "failed", text)
        else:
            self.log(text, "error")
        with self.lock:
            if self._current(job):
                self.state.update(phase="failed", message=text)
        self._board_stop_later(job)

    def _wait(self, job, seconds, check):
        """calls check() until it returns something, the job is replaced (None) or the time is up (False)"""
        end = None if seconds is None else time.monotonic() + seconds
        while self._current(job):
            found = check()
            if found:
                return found
            if end is not None and time.monotonic() > end:
                return False
            time.sleep(self.poll)
        return None

    def _bring_up(self, job, use_case, listed, gui):
        """listed: the drones to start, or None to connect to the running swarm"""
        if listed is not None:
            self._board_start(use_case, listed)  # what is flowing while the swarm starts
        if self._swarm(job, use_case, listed, gui) and self._link(job, use_case, listed) \
                and self._controller(job, USE_CASES[use_case]["controller"]):
            self._commands(job)
            with self.lock:
                if self._current(job):
                    self.state.update(phase="running", message="")
                    self.log("ready: open the pre-flight screen", "ok")
            self._board_stop()  # the swarm_up pane goes on showing it; the page has its own data from here

    def _swarm(self, job, use_case, listed, gui):
        starting = listed is not None
        if starting:
            self.system.clear_exit("up")
            window = str(gui).lower() if USE_CASES[use_case]["simulated"] else "-"
            self.system.respawn("up", "up", use_case, listed, window)
        elif self.system.alive("swarm"):
            self.system.respawn("up", "attach")
        else:
            return self._step(job, "swarm", "done", "runs without a swarm_up screen")
        self._step(job, "swarm", "active", "starting")
        seen = []

        def check():
            code = self.system.exit_code("up") if starting else None
            if code:
                return ("failed", "swarm_up.sh stopped with an error: read the swarm_up pane")
            if not self.system.alive("swarm"):
                if seen or code == 0:
                    return ("failed", "the swarm_up screen closed")
                self._step(job, "swarm", "active", "swarm_up.sh is checking the ROS domain and files")
                return None
            seen.append(True)
            text = self.system.status_text()
            if text.startswith("READY"):
                return ("done", text.split("|")[0].strip())
            if text.startswith("STOPPED"):
                return ("failed", text)
            if text.startswith(("step", "starting")):
                self._step(job, "swarm", "active", text)
            return None

        result = self._wait(job, None, check)
        if not result:
            return False
        if result[0] == "failed":
            self._fail(job, "swarm", result[1])
            return False
        return self._step(job, "swarm", "done", result[1])

    def _link(self, job, use_case, listed):
        if not self._step(job, "link", "active", "starting rosbridge"):
            return False
        args = ["_connect"] + ([use_case, listed] if listed is not None else [])
        if self.system.console(args, self.log):
            self._fail(job, "link", "rosbridge did not start: read the console pane")
            return False
        with self.lock:
            if not self._current(job):
                return False
            self.state["linked"] = True
            setup = self.system.setup()
            if setup:
                self.state["drones"] = setup.get("drones") or self.state["drones"]
        return self._step(job, "link", "done", "rosbridge runs")

    def _controller(self, job, flies):
        if not self._current(job):
            return False
        role, wanted = ("controller", "controller") if flies else ("compare", "comparison")
        containers = self.system.containers() or set()
        if flies and containers.intersection(("magis-controller", "magis-mon")) and not self.system.alive("controller"):
            # a one-drone controller lives in the pane itself: restarting the pane would stop it
            return self._step(job, "controller", "done", "already running: left as it is")
        self.system.clear_exit("controller")
        self.system.respawn("controller", role)
        self._step(job, "controller", "active", "starting the %s (answer there if it asks)" % wanted)

        def check():
            if self.system.exit_code("controller"):
                return ("failed", "the %s stopped with an error: read its pane" % wanted)
            if flies:
                up = "magis-controller" in (self.system.containers() or set())
            else:
                up = self.system.alive("compare")
            return ("done", "%s runs" % wanted) if up else None

        result = self._wait(job, self.limits["controller"], check)
        if result is None:
            return False
        if not result or result[0] == "failed":
            self._fail(job, "controller", result[1] if result else "the %s did not start: read its pane" % wanted)
            return False
        return self._step(job, "controller", "done", result[1])

    def _commands(self, job):
        """optional: the page sends the commands itself, so a failure here does not stop the start"""
        if not self._current(job):
            return
        self.system.clear_exit("commands")
        self.system.respawn("commands", "commands")
        self._step(job, "commands", "active", "opening")

        def check():
            if self.system.exit_code("commands"):
                return "failed"
            return "done" if self.system.alive("commands") else None

        result = self._wait(job, self.limits["commands"], check)
        if result == "done":
            self._step(job, "commands", "done", "open")
        elif result is not None:
            self._step(job, "commands", "failed", "not open: read its pane (the page can still send commands)")

    def _bring_down(self, job, before):
        self.system.clear_exit("stop")
        self.system.respawn("up", "stop")

        def check():
            code = self.system.exit_code("stop")
            return None if code is None else ("ok" if code == 0 else "refused")

        result = self._wait(job, None, check)
        if result is None:
            return
        if result == "refused":
            with self.lock:
                if self._current(job):
                    # a start that was cut off stays "failed"; a running swarm goes on running
                    self.state.update(phase="running" if before == "running" else "failed",
                                      message="Not stopped (see the swarm_up pane)")
            self.log("the swarm was not stopped", "error")
            return
        self.system.console(["stop", "console"], self.log)
        self.system.respawn("controller", "wait", "swarm_controller.sh")
        self.system.respawn("commands", "wait", "swarm_commands.sh")
        with self.lock:
            if self._current(job):
                self.state.update(phase="idle", message="Stopped", linked=False, found=None, steps=self._steps(), board=None)
        self.log("everything is stopped", "ok")
