"""The lab PC sender (lab_pc/ros1_udp_sender_pose_velocity.py) against the receiver's packet decoder, with ROS 1 stubbed out."""
import importlib.util
import math
import os
import sys
import types

from magis_mocap_udp.protocol import decode

SENDER = os.path.join(os.path.dirname(__file__), "..", "lab_pc", "ros1_udp_sender_pose_velocity.py")


class Stamp(object):
    def __init__(self, t):
        self.t = t

    def to_sec(self):
        return self.t


def pose_msg(t, x, y, z, q=(0.0, 0.0, 0.0, 1.0)):
    m = types.SimpleNamespace(header=types.SimpleNamespace(stamp=Stamp(t), frame_id="odom"))
    m.pose = types.SimpleNamespace(position=types.SimpleNamespace(x=x, y=y, z=z),
                                   orientation=types.SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3]))
    return m


def vel_msg(t, lin, ang, frame="odom"):
    v = types.SimpleNamespace
    m = v(header=v(stamp=Stamp(t), frame_id=frame))
    m.twist = v(linear=v(x=lin[0], y=lin[1], z=lin[2]), angular=v(x=ang[0], y=ang[1], z=ang[2]))
    return m


def load_sender(params):
    """Import the sender with a fake rospy / geometry_msgs; returns (module, list of sent datagrams)."""
    sent = []
    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: params.get(name.lstrip("~"), default)
    rospy.Subscriber = lambda *a, **k: None
    rospy.Timer = lambda *a, **k: types.SimpleNamespace(shutdown=lambda: None)
    rospy.Duration = lambda s: s
    rospy.on_shutdown = lambda f: None
    for n in ("loginfo", "logwarn", "logerr", "logwarn_throttle", "logerr_throttle", "init_node", "spin"):
        setattr(rospy, n, lambda *a, **k: None)
    gm = types.ModuleType("geometry_msgs")
    gm_msg = types.ModuleType("geometry_msgs.msg")
    gm_msg.PoseStamped = gm_msg.TwistStamped = object
    sys.modules.update({"rospy": rospy, "geometry_msgs": gm, "geometry_msgs.msg": gm_msg})
    spec = importlib.util.spec_from_file_location("ros1_udp_sender_pose_velocity", SENDER)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod, sent


def make(params=None):
    mod, sent = load_sender(params or {})
    s = mod.UdpSender()
    s.sock = types.SimpleNamespace(sendto=lambda data, target: sent.append((data, target)), close=lambda: None)
    return s, sent


def test_pose_and_inertial_velocity_of_three_bodies_in_one_packet():
    s, sent = make({"target_ip": "10.0.0.5", "bodies": ["cam", "marker_1", "pluto_1"]})
    s._on_pose(pose_msg(100.0, 0.1, 0.2, 2.9), 0)
    s._on_velocity(vel_msg(100.001, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)), 0)
    s._on_pose(pose_msg(100.002, 1.0, 2.0, 0.5, (0.0, 0.0, 0.7071068, 0.7071068)), 2)
    s._on_velocity(vel_msg(100.003, (0.3, -0.2, 0.1), (0.0, 0.0, 0.5)), 2)
    s._send(None)
    data, target = sent[0]
    assert target == ("10.0.0.5", 5555) and len(data) == 364
    name, seq, bodies = decode(data)
    assert name == "lab 3-body" and seq == 0
    cam, plate, drone = bodies
    assert plate is None                                           # slot 2 never published: a NaN block
    assert cam["p"] == (0.1, 0.2, 2.9) and drone["p"] == (1.0, 2.0, 0.5)
    assert drone["q"][2] == 0.7071068 and drone["stamp"] == 100.002
    assert drone["vel_stamp"] == 100.003                           # the velocity keeps its own stamp
    assert drone["v"] == (0.3, -0.2, 0.1) and drone["w"] == (0.0, 0.0, 0.5)   # passed through, no rotation


def test_pose_without_velocity_has_a_nan_velocity_and_the_sequence_counts():
    s, sent = make()
    s._on_pose(pose_msg(5.0, 1.0, 1.0, 1.0), 0)
    s._send(None)
    s._send(None)
    first, second = decode(sent[0][0]), decode(sent[1][0])
    assert (first[1], second[1]) == (0, 1)
    body = first[2][0]
    assert body["p"] == (1.0, 1.0, 1.0) and math.isnan(body["vel_stamp"])


def test_nothing_is_sent_before_any_pose():
    s, sent = make()
    s._on_velocity(vel_msg(1.0, (1, 0, 0), (0, 0, 0)), 0)
    s._send(None)
    assert sent == []


def test_drones_of_the_experiment_keep_their_fixed_slots():
    """drones:=1,3 -> the six fixed slots camera, drone1, -, drone3, -, marker: drone K is ALWAYS slot K+1, whichever drones are listed."""
    mod, _ = load_sender({})
    assert mod.plan_bodies("1,3") == ["cam", "pluto_1", "-", "pluto_3", "-", "marker_1"]
    assert mod.plan_bodies(2, camera=False, marker=False) == ["-", "-", "pluto_2", "-", "-", "-"]
    assert mod.plan_bodies([4, 1]) == ["cam", "pluto_1", "-", "-", "pluto_4", "marker_1"]
    for bad in ("5", "1,1", "0"):
        try:
            mod.plan_bodies(bad)
        except ValueError:
            continue
        raise AssertionError("drones %s must be refused" % bad)


def test_listed_drones_are_sent_in_the_six_slot_packet():
    s, sent = make({"target_ip": "10.0.0.5", "drones": "1,3", "camera": True, "marker": False})
    assert s.bodies == ["cam", "pluto_1", "-", "pluto_3", "-", "-"]
    s._on_pose(pose_msg(100.0, 0.0, 0.0, 3.0), 0)                  # camera, slot 1
    s._on_pose(pose_msg(100.0, 1.0, 0.0, 1.0), 1)                  # pluto_1, slot 2
    s._on_pose(pose_msg(100.0, 3.0, 0.0, 1.0), 3)                  # pluto_3, slot 4
    s._send(None)
    data, _ = sent[0]
    assert len(data) == 724
    name, _, b = decode(data)
    assert name == "lab 6-body" and len(b) == 6
    assert b[0]["p"] == (0.0, 0.0, 3.0) and b[1]["p"] == (1.0, 0.0, 1.0) and b[3]["p"] == (3.0, 0.0, 1.0)
    assert b[2] is None and b[4] is None and b[5] is None          # drone2, drone4 not listed, the marker switched off
