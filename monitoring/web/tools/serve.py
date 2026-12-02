#!/usr/bin/env python3
"""The web server of the console. Tells the browser not to keep old files: setup.js changes with the use case.

    serve.py <port> <folder> [drone repository]
    serve.py --console <port> <folder> <drone repository>      the console pane of ./run.sh: links pinned on top, a log
                                                                underneath, and the page may start and stop the swarm

GET /api/link answers with the network link this computer uses to reach the drones (the Device and Band tiles of the
pre-flight screen): {"type": "simulation" | "wifi" | "wired" | "unknown", "device", "band", "freqMHz", "signal"}.
It only reads: the experiment in setup.js, the drone addresses in drones.yaml, `ip route get` and `nmcli`.

Console mode only (tools/launcher.py does the work):
    GET  /api/launch   what runs, the progress of a start
    POST /api/launch   {"action": "start" | "connect" | "stop", "useCase", "drones", "gui"}
POST starts and stops programs: it is answered to a browser on this computer that opened the page as localhost, and to a browser
on another PC of the network that sends the access code the console pane shows (X-Drona-Token), at the address of this laptop.
"""
import functools
import hmac
import http.server
import json
import os
import secrets
import socket
import subprocess
import sys
import threading
import time

import launcher as launching
import screen as screens

MAX_BODY = 4096
WATCH_S = 2.0
FAIL_LIMIT = 5  # wrong access codes from one address ...
FAIL_WINDOW_S = 60  # ... within this time lock it out

CACHE_S = 2.0
_cache = {"at": 0.0, "value": None}
_lock = threading.Lock()


def run(*command):
    return subprocess.run(command, capture_output=True, text=True, timeout=3, check=True).stdout


def read_setup(folder):
    with open(os.path.join(folder, "js", "setup.js")) as handle:
        text = handle.read()
    return json.JSONDecoder().raw_decode(text, text.index("{", text.index("DW.setup = ")))[0]


def drone_address(repo, ids):
    """the address of the first drone of the experiment that has one in drones.yaml"""
    import yaml

    with open(os.path.join(repo, "config", "drones.yaml")) as handle:
        listed = yaml.safe_load(handle).get("drones") or []
    found = {int(d.get("aruco_id", i + 1)): d.get("ip") for i, d in enumerate(listed)}
    return next((found[k] for k in ids if found.get(k)), None)


def band(mhz):
    return "2.4 GHz" if mhz < 3000 else "5 GHz" if mhz < 5925 else "6 GHz"


def wifi(device):
    """(frequency in MHz, signal in percent) of the network the adapter is joined to, None where unknown"""
    out = run("nmcli", "-t", "-f", "IN-USE,FREQ,SIGNAL", "device", "wifi", "list", "ifname", device, "--rescan", "no")
    for line in out.splitlines():
        parts = line.split(":")
        if len(parts) >= 3 and parts[0].strip() == "*":
            return int(parts[1].split()[0]), int(parts[2])
    return None, None


def link(folder, repo):
    try:
        setup = read_setup(folder)
        if setup.get("simulated"):
            return {"type": "simulation"}
        address = drone_address(repo, setup.get("drones") or []) if repo else None
        if address:
            route = json.loads(run("ip", "-j", "route", "get", address))
        else:
            route = json.loads(run("ip", "-j", "route", "show", "default"))
        if not route:
            return {"type": "unknown", "why": "No network route to the drones"}
        device = route[0]["dev"]
        if device == "lo":
            return {"type": "unknown", "why": "The drone address is this computer"}
        if not os.path.isdir("/sys/class/net/%s/wireless" % device):
            return {"type": "wired", "device": device}
        mhz, signal = wifi(device)
        return {"type": "wifi", "device": device, "freqMHz": mhz, "band": band(mhz) if mhz else None, "signal": signal}
    except Exception as error:  # the tiles show "unknown", the server keeps running
        return {"type": "unknown", "why": "Could not read the network link (%s)" % type(error).__name__}


def local_hosts(port):
    return {"localhost:%d" % port, "127.0.0.1:%d" % port}


def from_this_computer(client, headers, port):
    """the browser runs here and opened the page as localhost (another name could be a foreign site pointing here)"""
    return client in ("127.0.0.1", "::1") and headers.get("Host") in local_hosts(port)


def load_token(run_dir):
    """The access code of other PCs: made once, kept in a file only this user can read, shown in the console pane."""
    path = os.path.join(run_dir, "access_code")
    try:
        with open(path) as handle:
            code = handle.read().strip()
        if len(code) >= 6:
            return code
    except OSError:
        pass
    code = secrets.token_urlsafe(6)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as handle:
        handle.write(code + "\n")
    return code


def own_hosts(port, addresses_now):
    """the Host headers a browser uses for this laptop: its addresses and its names"""
    names = ["localhost", "127.0.0.1", socket.gethostname(), socket.gethostname() + ".local", *addresses_now]
    return {"%s:%d" % (n, port) for n in names}


def authorised(client, headers, port, token=None, hosts=()):
    """-> '' when this browser may control the swarm (start, stop), else why not. Another PC needs the access code and must
    use an address of this laptop (a name that points here from elsewhere is refused)."""
    if from_this_computer(client, headers, port):
        return ""
    if not token:
        return "Start and Stop work only on the laptop that runs ./run.sh, at http://localhost:%d" % port
    if headers.get("Host") not in hosts:
        return "use an address of the laptop that runs ./run.sh"
    if not hmac.compare_digest(str(headers.get("X-Drona-Token") or ""), token):
        return "wrong access code" if headers.get("X-Drona-Token") else "access code needed"
    return ""


def may_launch(client, headers, port, token=None, hosts=()):
    """-> '' or why a POST is refused. The own header makes the browser ask first when another web site tries this."""
    refused = authorised(client, headers, port, token, hosts)
    if refused:
        return refused
    here = {"http://" + h for h in (local_hosts(port) if from_this_computer(client, headers, port) else {headers.get("Host")})}
    origin = headers.get("Origin")
    if origin is not None and origin not in here:
        return "request from another web site"
    if headers.get("X-Drona-Console") != "1" or not str(headers.get("Content-Type")).startswith("application/json"):
        return "not a request of the console page"
    return ""


class Handler(http.server.SimpleHTTPRequestHandler):
    repo = None
    launcher = None  # console mode
    screen = None
    seen = set()  # addresses that opened the page
    token = None  # the access code of other PCs
    hosts = lambda self: set()  # noqa: E731  the Host headers of this laptop
    fails = {}  # address -> times of wrong access codes

    def locked_out(self):
        now = time.monotonic()
        recent = [t for t in self.fails.get(self.client_address[0], []) if now - t < FAIL_WINDOW_S]
        self.fails[self.client_address[0]] = recent
        return len(recent) >= FAIL_LIMIT

    def reply(self, status, value):
        body = json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/api/link":
            with _lock:
                if time.monotonic() - _cache["at"] > CACHE_S:
                    _cache.update(value=link(self.directory, self.repo), at=time.monotonic())
                value = _cache["value"]
            return self.reply(200, value)
        if path == "/api/launch":
            if not self.launcher:
                return self.reply(404, {"error": "this server does not start the swarm"})
            port = self.server.server_port
            local = from_this_computer(self.client_address[0], self.headers, port)
            control = authorised(self.client_address[0], self.headers, port, self.token, self.hosts()) == ""
            return self.reply(200, {**self.launcher.snapshot(), "local": local, "control": control})
        address = self.client_address[0]
        if self.screen and path in ("/", "/index.html") and address not in self.seen:
            self.seen.add(address)
            self.screen.log("page opened from %s" % ("this laptop" if address == "127.0.0.1" else address))
        return super().do_GET()

    def do_POST(self):
        if self.path != "/api/launch" or not self.launcher:
            return self.reply(404, {"error": "not found"})
        if self.locked_out():
            return self.reply(429, {"error": "too many wrong access codes: wait a minute"})
        refused = may_launch(self.client_address[0], self.headers, self.server.server_port, self.token, self.hosts())
        if refused:
            if refused == "wrong access code":
                self.fails.setdefault(self.client_address[0], []).append(time.monotonic())
            self.screen.log("refused a start / stop request from %s: %s" % (self.client_address[0], refused), "warn")
            return self.reply(403, {"error": refused})
        if not from_this_computer(self.client_address[0], self.headers, self.server.server_port):
            self.screen.log("request from %s: %s" % (self.client_address[0], self.path), "info")
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= MAX_BODY:
                raise ValueError
            data = json.loads(self.rfile.read(length))
            action = data["action"]
        except (ValueError, KeyError, TypeError):
            return self.reply(400, {"error": "bad request"})
        if action == "start":
            error = self.launcher.start(data)
        elif action == "connect":
            error = self.launcher.connect()
        elif action == "stop":
            error = self.launcher.stop(data)
        else:
            return self.reply(400, {"error": "unknown action"})
        return self.reply(409, {"error": error}) if error else self.reply(200, {"ok": True})

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_request(self, code="-", size="-"):
        if not self.screen:
            if "/api/" not in self.requestline:  # asked every second or so
                super().log_request(code, size)
        elif str(code).isdigit() and int(code) >= 400 and not any(p in self.requestline for p in ("/api/", "favicon")):
            self.screen.log("web server: %s -> %s" % (self.requestline, int(code)), "warn")

    def log_message(self, fmt, *args):
        if not self.screen:
            super().log_message(fmt, *args)


class Server(http.server.ThreadingHTTPServer):
    screen = None

    def handle_error(self, request, client_address):
        error = sys.exc_info()[1]
        if isinstance(error, (BrokenPipeError, ConnectionResetError)):
            return  # a page that was closed in the middle of an answer
        if self.screen:
            self.screen.log("web server: %s: %s" % (type(error).__name__, error), "error")
        else:
            super().handle_error(request, client_address)


def addresses():
    """the addresses of this computer that another PC can reach"""
    try:
        out = run("ip", "-4", "-o", "addr", "show", "scope", "global")
    except (OSError, subprocess.SubprocessError):
        return []
    lines = [line.split() for line in out.splitlines()]
    return [w[3].split("/")[0] for w in lines if len(w) > 3 and not w[1].startswith(("docker", "br-", "veth"))]


def header(port, bridge_port, launcher, log_file, token):
    """the pinned lines of the console pane; the network addresses are read once in a while"""
    found = {"at": -1e9, "list": []}

    def lines():
        if time.monotonic() - found["at"] > 10:
            found.update(at=time.monotonic(), list=addresses())
        state = launcher.snapshot()
        query = "" if bridge_port == 9090 else "?ros=ws://%s:%d"
        out = [("DRONA AVIATION CONSOLE v4", "\033[1;32m"),
               ("This laptop   http://localhost:%d/%s" % (port, query and query % ("localhost", bridge_port)), "\033[1m")]
        for ip in found["list"]:
            out.append(("Another PC    http://%s:%d/%s   (no Start / Stop)" % (ip, port, query and query % (ip, bridge_port)), ""))
        what = state["phase"]
        if state["useCase"] and what != "idle":
            what += "  %s  drones %s" % (state["useCase"], ",".join(map(str, state["drones"])) or "?")
        elif state["found"]:
            what = "a swarm is already running: connect to it on the web page"
        out.append(("Access code   %s   (another PC enters it on the start screen to start and stop)" % token, "\033[93m"))
        out.append(("Swarm         " + what, "\033[93m" if state["phase"] != "running" else "\033[32m"))
        out.append(("Ctrl-b z zoom a pane | Ctrl-b d leave, all keeps running | ./run.sh stop stops all", "\033[90m"))
        out.append(("Full log      " + log_file, "\033[90m"))
        return out

    return lines


def console(port, folder, repo):
    here = os.path.dirname(os.path.abspath(__file__))
    run_dir = os.environ.get("DRONA_RUN") or os.path.expanduser("~/.cache/drona-console")
    os.makedirs(run_dir, exist_ok=True)
    log_file = os.path.join(run_dir, "console.log")
    system = launching.System(here, repo, run_dir, os.environ.get("DRONA_SESSION") or "drona", os.environ)
    screen = screens.Screen(lambda: [], log_file)
    launcher = launching.Launcher(system, screen.log)
    token = load_token(run_dir)
    addr_cache = {"at": -1e9, "hosts": set()}

    def hosts():
        if time.monotonic() - addr_cache["at"] > 10:
            addr_cache.update(at=time.monotonic(), hosts=own_hosts(port, addresses()))
        return addr_cache["hosts"]

    screen.header = header(port, int(os.environ.get("ROSBRIDGE_PORT") or 9090), launcher, log_file, token)
    Handler.repo, Handler.launcher, Handler.screen = repo, launcher, screen
    Handler.token, Handler.hosts, Handler.fails = token, staticmethod(hosts), {}
    handler = functools.partial(Handler, directory=folder)
    stop = threading.Event()

    def watch():
        next_watch = 0.0
        while not stop.wait(0.5):
            try:
                if time.monotonic() >= next_watch:
                    launcher.watch()
                    next_watch = time.monotonic() + WATCH_S
                screen.draw(only_if_changed=True)  # also after the pane changed its size
            except Exception as error:  # keep watching
                screen.log("watch: %s: %s" % (type(error).__name__, error), "error")

    try:
        with Server(("0.0.0.0", port), handler) as server:
            server.screen = screen
            screen.log("web server on port %d" % port, "ok")
            screen.log("choose the use case and the drones on the web page, then press Start")
            threading.Thread(target=watch, daemon=True).start()
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        screen.close()
        sys.exit("web server: port %s: %s" % (port, error))
    finally:
        stop.set()
        launcher.close()
    screen.close()


def main(argv):
    if argv[:1] == ["--console"]:
        if len(argv) != 4:
            sys.exit(__doc__)
        return console(int(argv[1]), argv[2], argv[3])
    if len(argv) not in (2, 3):
        sys.exit(__doc__)
    Handler.repo = argv[2] if len(argv) == 3 else None
    handler = functools.partial(Handler, directory=argv[1])
    try:
        with Server(("0.0.0.0", int(argv[0])), handler) as server:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        sys.exit("web server: port %s: %s" % (argv[0], error))


if __name__ == "__main__":
    main(sys.argv[1:])
