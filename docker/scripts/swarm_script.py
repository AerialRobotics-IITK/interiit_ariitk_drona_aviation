"""Runs one whole flight from config/swarm/scripts.yaml: sends each step on /swarm/command and waits for its state.

    swarm_script.sh [line|circle|combined]        (inside the container; started by swarm_script.sh)
Ctrl-C stops the script (the drones keep what they do: use LAND or KILL in ./docker/scripts/swarm_commands.sh).
"""
import os
import re
import sys
import threading
import time

import rclpy
import yaml
from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

repo = os.environ["MAGIS_WS"]
with open(os.path.join(repo, "config", "swarm", "scripts.yaml")) as handle:
    spec = yaml.safe_load(handle)
name = (sys.argv[1] if len(sys.argv) > 1 else spec["default"]).lower()
if name not in spec["scripts"]:
    sys.exit("unknown script '%s' (choose: %s)" % (name, ", ".join(spec["scripts"])))
drones = [int(k) for k in os.environ.get("DRONES", "").split(",") if k] or None
script = spec["scripts"][name]


def paint(code, text):
    return "\033[%sm%s\033[0m" % (code, text)


rclpy.init()
node = rclpy.create_node("operator_script")
publisher = node.create_publisher(String, "/swarm/command", 10)
state = {"now": None, "refused": None}
seen_drones = set()
lock = threading.Lock()


def on_log(msg):
    if msg.name != "swarm_control_node":
        return
    found = re.match(r"^\[FSM\] ([A-Z_]+) -> ([A-Z_]+)", msg.msg) or re.match(r"^\[STATUS\] swarm ([A-Z_]+)()", msg.msg)
    listed = re.match(r"^\s+drone(\d+)\s", msg.msg)
    with lock:
        if listed:
            seen_drones.add(int(listed.group(1)))
        if found:
            state["now"] = found.group(2) or found.group(1)
        elif re.match(r"^(ERROR|WARN)|refused|usage", msg.msg):
            state["refused"] = msg.msg


node.create_subscription(Log, "/rosout", on_log, 200)
executor = SingleThreadedExecutor()
executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()


def get():
    with lock:
        return state["now"]


def wait_for(test, seconds):
    end = time.time() + seconds
    while time.time() < end:
        if test():
            return True
        time.sleep(0.1)
    return False


def die(text):
    print(paint("1;91", "script stopped: " + text))
    os._exit(1)


if not wait_for(lambda: "swarm_control_node" in node.get_node_names(), 5):
    die("no controller (ROS domain %s)" % os.environ.get("ROS_DOMAIN_ID", "0"))
publisher.publish(String(data="STATUS"))
if not wait_for(lambda: get() is not None, 5):
    die("the controller did not report its state")
time.sleep(1.0)  # the STATUS block lists every drone of the controller
count = len(drones) if drones else int(os.environ.get("N", "0")) or len(seen_drones) or None
if count is None and any("{n}" in s["send"] for s in script["steps"]):
    die("number of drones unknown: set N=<count> or DRONES=1,2,3")

print(paint("1;32", "%s: %s" % (script["title"], script["text"])))
steps = script["steps"]
try:
    for i, step in enumerate(steps, 1):
        line = step["send"].replace("{n}", str(count))
        before = get()
        with lock:
            state["refused"] = None
        print(paint("36", "[%d/%d] %s   (swarm %s)" % (i, len(steps), line, before)))
        publisher.publish(String(data=line))
        # the command is taken when the swarm leaves its state (a refusal is logged instead)
        moved = wait_for(lambda: get() != before or state["refused"], 10)
        if state["refused"] or not moved:
            if not (get() == step["done"] and before != step["done"]):
                die(state["refused"] or "the controller did not take '%s'" % line)
        if not wait_for(lambda: get() == step["done"], step.get("timeout", 120)):
            die("'%s' did not reach %s in %s s (swarm %s)" % (line, step["done"], step.get("timeout", 120), get()))
    print(paint("1;32", "script done"))
except KeyboardInterrupt:
    print(paint("93", "\nscript stopped by you; the drones keep what they do"))
os._exit(0)
