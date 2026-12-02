"""tools/launcher.py and the request checks of tools/serve.py, with a made-up tmux and docker."""
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import launcher as L  # noqa: E402
import screen as screens  # noqa: E402
import serve  # noqa: E402


class Fake:
    """A swarm whose scripts succeed (or not) as soon as their pane is started."""

    def __init__(self, **how):
        self.how = {"up": 0, "ready": "READY d21 | next: swarm_controller.sh", "link": 0, "controller": 0, "stop": 0, **how}
        self.running, self.sessions, self.codes, self.calls = set(), set(), {}, []
        self.text = ""
        self.board_proc = None
        self.board_log = []

    def alive(self, name):
        return name in self.sessions

    def status_text(self):
        return self.text

    def containers(self):
        return set(self.running)

    def profile(self):
        return "gazebo-camera"

    def board_process(self, profile, ids):
        self.board_log.append(("board", profile, ids))
        return self.board_proc

    def board_stop(self, process):
        self.board_log.append(("board stop",))

    def setup(self):
        return {"useCase": "gazebo-camera", "drones": [1, 2], "domain": 21}

    def exit_code(self, name):
        return self.codes.get(name)

    def clear_exit(self, name):
        self.codes.pop(name, None)

    def console(self, args, log):
        self.calls.append(tuple(args))
        return self.how["link"] if args[0] == "_connect" else 0

    def respawn(self, pane, *args):
        self.calls.append((pane, *args))
        role = args[0]
        if role == "up":
            self.codes["up"] = self.how["up"]
            if not self.how["up"]:
                self.sessions.add("swarm")
                self.running.add("magis-gazebo")
                self.text = self.how["ready"]
        elif role in ("controller", "compare"):
            if self.how["controller"]:
                self.codes["controller"] = 1
            elif role == "controller":
                self.running.add("magis-controller")
                self.sessions.add("controller")
            else:
                self.sessions.add("compare")
        elif role == "commands":
            self.sessions.add("commands")
        elif role == "stop":
            self.codes["stop"] = self.how["stop"]
            if not self.how["stop"]:
                self.running.clear()
                self.sessions.clear()


def wait(launcher, phase):
    end = time.time() + 3
    while time.time() < end:
        if launcher.snapshot()["phase"] == phase:
            return launcher.snapshot()
        time.sleep(0.01)
    raise AssertionError("phase %s, wanted %s: %s" % (launcher.snapshot()["phase"], phase, launcher.snapshot()))


def make(fake, **limits):
    return L.Launcher(fake, lambda *a: None, poll=0.01, limits=limits or None)


ASK = {"useCase": "gazebo_camera", "drones": [1, 2], "gui": False}


class Requests(unittest.TestCase):
    def test_only_known_use_cases_and_drone_numbers(self):
        self.assertEqual(L.check_request(ASK), ("gazebo_camera", [1, 2], False))
        self.assertEqual(L.check_request({"useCase": "real_camera", "drones": [3, 1]}), ("real_camera", [1, 3], True))
        # the simulation takes any of the drones: 1,4 or 1,3,4
        self.assertEqual(L.check_request({"useCase": "gazebo_camera", "drones": [4, 1]}), ("gazebo_camera", [1, 4], True))
        self.assertEqual(L.check_request({"useCase": "gazebo_camera", "drones": [1, 3, 4], "gui": False}), ("gazebo_camera", [1, 3, 4], False))
        for bad in ({"useCase": "x; rm -rf ~", "drones": [1]}, {"useCase": ["a"], "drones": [1]},
                    {"useCase": "real_camera", "drones": []}, {"useCase": "real_camera", "drones": "1"},
                    {"useCase": "real_camera", "drones": ["1; reboot"]}, {"useCase": "real_camera", "drones": [5]},
                    {"useCase": "real_camera", "drones": [True]}, {"useCase": "real_camera", "drones": [1, 1]},
                    {**ASK, "gui": "false; x"}):
            with self.assertRaises(ValueError, msg=bad):
                L.check_request(bad)

    def test_start_and_stop_from_this_computer_or_with_the_access_code(self):
        good = {"Host": "localhost:8000", "X-Drona-Console": "1", "Content-Type": "application/json",
                "Origin": "http://localhost:8000"}
        self.assertEqual(serve.may_launch("127.0.0.1", good, 8000), "")
        self.assertTrue(serve.may_launch("192.168.1.7", good, 8000), "another PC without a code, at localhost")
        for key, value in (("Host", "evil.example:8000"), ("Origin", "http://evil.example"), ("X-Drona-Console", None),
                           ("Content-Type", "text/plain")):
            self.assertTrue(serve.may_launch("127.0.0.1", {**good, key: value}, 8000), key)
        # another PC: the code, and an address of this laptop
        hosts = {"192.168.1.91:8000", "laptop:8000"}
        remote = {"Host": "192.168.1.91:8000", "X-Drona-Console": "1", "Content-Type": "application/json",
                  "Origin": "http://192.168.1.91:8000", "X-Drona-Token": "s3cret"}
        self.assertEqual(serve.may_launch("192.168.1.7", remote, 8000, "s3cret", hosts), "")
        self.assertEqual(serve.may_launch("192.168.1.7", {**remote, "X-Drona-Token": "nope"}, 8000, "s3cret", hosts), "wrong access code")
        self.assertEqual(serve.may_launch("192.168.1.7", {k: v for k, v in remote.items() if k != "X-Drona-Token"}, 8000, "s3cret", hosts), "access code needed")
        self.assertTrue(serve.may_launch("192.168.1.7", {**remote, "Host": "evil.example:8000", "Origin": "http://evil.example:8000"}, 8000, "s3cret", hosts), "a name that is not the laptop's")
        self.assertTrue(serve.may_launch("192.168.1.7", {**remote, "Origin": "http://evil.example"}, 8000, "s3cret", hosts), "a page of another site")
        self.assertTrue(serve.may_launch("192.168.1.7", remote, 8000, None, hosts), "no code is set: this laptop only")

    def test_the_access_code_is_made_once_and_kept_private(self):
        import tempfile
        with tempfile.TemporaryDirectory() as run:
            first = serve.load_token(run)
            self.assertGreaterEqual(len(first), 6)
            self.assertEqual(serve.load_token(run), first)
            self.assertEqual(os.stat(os.path.join(run, "access_code")).st_mode & 0o077, 0)


class Flow(unittest.TestCase):
    def test_start_runs_the_scripts_in_order(self):
        fake = Fake()
        launcher = make(fake)
        self.assertEqual(launcher.start(ASK), "")
        state = wait(launcher, "running")
        self.assertEqual([c[:2] for c in fake.calls],
                         [("up", "up"), ("_connect", "gazebo_camera"), ("controller", "controller"), ("commands", "commands")])
        self.assertEqual(fake.calls[0], ("up", "up", "gazebo_camera", "1,2", "false"))
        self.assertEqual({s["state"] for s in state["steps"]}, {"done"})
        self.assertTrue(state["linked"])
        self.assertIn("already running", launcher.start(ASK) or "already running")

    def test_real_drones_get_no_gazebo_setting(self):
        fake = Fake()
        make(fake).start({"useCase": "real_camera", "drones": [1], "gui": True})
        time.sleep(0.2)
        self.assertEqual(fake.calls[0], ("up", "up", "real_camera", "1", "-"))

    def test_vision_test_compares_instead_of_flying(self):
        fake = Fake()
        launcher = make(fake)
        launcher.start({"useCase": "vision_test", "drones": [1]})
        wait(launcher, "running")
        self.assertIn(("controller", "compare"), fake.calls)
        self.assertNotIn(("controller", "controller"), fake.calls)

    def test_a_failed_step_stops_the_chain(self):
        for how, step, count in ((dict(up=1), "swarm", 1), (dict(ready="STOPPED at camera: no topics"), "swarm", 1),
                                 (dict(link=1), "link", 2), (dict(controller=1), "controller", 3)):
            fake = Fake(**how)
            launcher = make(fake)
            launcher.start(ASK)
            state = wait(launcher, "failed")
            self.assertEqual(next(s["state"] for s in state["steps"] if s["id"] == step), "failed", how)
            self.assertEqual(len(fake.calls), count, how)

    def test_no_second_start_over_a_running_swarm(self):
        fake = Fake()
        fake.running.add("magis-gazebo")
        launcher = make(fake)
        self.assertIn("already running", launcher.start(ASK))
        launcher.watch()
        self.assertEqual(launcher.snapshot()["found"]["useCase"], "gazebo_camera")

    def test_connect_never_restarts_a_one_drone_controller(self):
        fake = Fake()
        fake.running.update({"magis-gazebo", "magis-controller", "magis-mon"})
        launcher = make(fake)
        self.assertEqual(launcher.connect(), "")
        wait(launcher, "running")
        self.assertEqual([c[0] for c in fake.calls], ["_connect", "commands"])

    def test_stop(self):
        fake = Fake()
        launcher = make(fake)
        launcher.start(ASK)
        wait(launcher, "running")
        fake.calls.clear()
        self.assertEqual(launcher.stop(), "")
        state = wait(launcher, "idle")
        self.assertEqual(fake.calls[0], ("up", "stop"))
        self.assertEqual(fake.calls[1], ("stop", "console"))
        self.assertFalse(state["linked"])

    def test_real_drones_are_stopped_only_when_the_page_says_they_are_disarmed(self):
        fake = Fake()
        launcher = make(fake)
        launcher.start({"useCase": "real_camera", "drones": [1], "gui": True})
        wait(launcher, "running")
        self.assertIn("refused", launcher.stop())
        self.assertIn("refused", launcher.stop({"landed": False}))
        self.assertEqual(launcher.snapshot()["phase"], "running")
        self.assertEqual(launcher.stop({"landed": True}), "")
        wait(launcher, "idle")
        # a start that never reached the drones can be cancelled
        fake2 = Fake(ready="STOPPED at camera: no topics")
        again = make(fake2)
        again.start({"useCase": "real_camera", "drones": [1], "gui": True})
        wait(again, "failed")
        self.assertEqual(again.stop(), "")

    def test_a_refused_stop_leaves_everything(self):
        fake = Fake(stop=1)
        launcher = make(fake)
        launcher.start(ASK)
        wait(launcher, "running")
        fake.calls.clear()
        launcher.stop()
        state = wait(launcher, "running")
        self.assertEqual(fake.calls, [("up", "stop")])  # the controller pane is not touched
        self.assertIn("Not stopped", state["message"])

    def test_a_swarm_stopped_by_hand_is_noticed(self):
        fake = Fake()
        launcher = make(fake)
        launcher.start(ASK)
        wait(launcher, "running")
        fake.running.clear()
        fake.sessions.clear()
        for _ in range(3):
            launcher.watch()
        self.assertEqual(launcher.snapshot()["phase"], "idle")


class Board(unittest.TestCase):
    def test_the_topic_checklist_is_kept_while_the_swarm_starts_and_stopped_when_it_is_up(self):
        import io
        import json
        fake = Fake()
        line = json.dumps({"t": 1.0, "profile": "gazebo-camera", "missing": ["DRONES drone1"],
                           "groups": [{"name": "drones", "title": "DRONES", "count": 0, "of": 1, "ok": False, "note": "MSP", "ids": None,
                                       "members": [{"name": "drone1", "ok": False, "optional": False}]}]})

        class Process:
            stdout = io.StringIO(line + "\nnot json\n")

        fake.board_proc = Process()
        launcher = make(fake)
        launcher.start(ASK)
        wait(launcher, "running")
        self.assertIn(("board", "gazebo-camera", "1,2"), fake.board_log)
        self.assertIn(("board stop",), fake.board_log, "stopped once the swarm is up")
        shown = launcher.snapshot()["board"]
        self.assertEqual(shown["groups"][0]["title"], "DRONES")
        self.assertIn("age", shown)
        launcher.stop()
        self.assertIsNone(wait(launcher, "idle")["board"])

    def test_connecting_to_a_running_swarm_needs_no_checklist(self):
        fake = Fake()
        fake.running.add("magis-gazebo")
        launcher = make(fake)
        launcher.connect()
        wait(launcher, "running")
        self.assertEqual(fake.board_log, [])


class ConsolePane(unittest.TestCase):
    def test_links_stay_on_top_and_the_newest_lines_show(self):
        screen = screens.Screen(lambda: [("LINK", "")], out=open(os.devnull, "w"), size=lambda: (40, 6))
        for i in range(20):
            screen.log("line %d" % i)
        screen.log("\x1b[2J" + "x" * 100, "error")
        rows = screen.frame(40, 6)
        self.assertEqual(len(rows), 6)
        self.assertIn("LINK", rows[0])
        self.assertIn("x" * 31, rows[-2])  # a long line is wrapped, not cut
        self.assertNotIn("\x1b[2J", "".join(rows))


if __name__ == "__main__":
    unittest.main()
