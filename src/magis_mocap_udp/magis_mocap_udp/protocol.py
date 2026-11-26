"""UDP packet formats of the lab's ROS 1 -> ROS 2 mocap bridge (no ROS imports; also used by probe.py on a bare PC).

Body packets (lab_pc/ros1_udp_sender_pose_velocity.py), one "body block" = 15
doubles: the pose with its stamp and the (inertial) velocity with its own stamp (NaN while it has not arrived):
    pose_stamp, px, py, pz, qx, qy, qz, qw, vel_stamp, vx, vy, vz, wx, wy, wz
  "!I90d"  724 B  seq + 6 bodies          (swarm: 4 drones + camera + plate; sent when the sender lists more than 3 bodies)
  "!I45d"  364 B  seq + 3 bodies          (ros1_udp_sender_pose_velocity.py with up to 3 bodies)
  "!I30d"  244 B  seq + 2 bodies          (current lab format)
  "30d"    240 B  2 bodies, native order  (lab legacy)
  "!I15d"  124 B  seq + 1 body
  "15d"    120 B  1 body, native order
  "!I8d"    68 B  seq, stamp, px, py, pz, qx, qy, qz, qw   (old)
A body that the sender does not have is all NaN (our sender) and is skipped.
"""
import math
import struct

BLOCK = 15
FORMATS = [  # (name, struct, has_seq, n_bodies)
    ("lab 2-body", struct.Struct("!I30d"), True, 2),     # keep first: encode_two_body packs FORMATS[0]
    ("lab 3-body", struct.Struct("!I45d"), True, 3),
    ("lab 6-body", struct.Struct("!I90d"), True, 6),
    ("lab 2-body legacy", struct.Struct("30d"), False, 2),
    ("lab 1-body", struct.Struct("!I15d"), True, 1),
    ("lab 1-body legacy", struct.Struct("15d"), False, 1),
    ("pose-only", struct.Struct("!I8d"), True, 0),
]
BY_SIZE = {f[1].size: f for f in FORMATS}


def decode(data):
    """bytes -> (format name, seq or None, [body or None, ...]); body = dict(stamp, p, q, vel_stamp, v, w).
    Returns (None, None, []) for an unknown size."""
    f = BY_SIZE.get(len(data))
    if f is None:
        return None, None, []
    name, st, has_seq, n = f
    vals = st.unpack(data)
    seq = vals[0] if has_seq else None
    vals = vals[1:] if has_seq else vals
    if n == 0:                                            # pose-only
        return name, seq, [_body(vals[0], vals[1:4], vals[4:8], float("nan"), (0, 0, 0), (0, 0, 0))]
    bodies = []
    for k in range(n):
        b = vals[k * BLOCK:(k + 1) * BLOCK]
        bodies.append(_body(b[0], b[1:4], b[4:8], b[8], b[9:12], b[12:15]))
    return name, seq, bodies


def _body(stamp, p, q, vs, v, w):
    p, q = tuple(p), tuple(q)
    if not all(math.isfinite(x) for x in p + q + (stamp,)):
        return None                                       # not sent / lost by the mocap
    if sum(x * x for x in q) < 0.25:
        return None                                       # zero quaternion = never received
    return dict(stamp=stamp, p=p, q=q, vel_stamp=vs, v=tuple(v), w=tuple(w))


def encode_two_body(seq, bodies):
    """Lab "!I30d" packet from up to two body dicts (None = NaN block)."""
    vals = []
    for k in range(2):
        b = bodies[k] if k < len(bodies) else None
        if b is None:
            vals += [float("nan")] * BLOCK
        else:
            vals += [b["stamp"]] + list(b["p"]) + list(b["q"]) + [b.get("vel_stamp", b["stamp"])] + \
                list(b.get("v", (0, 0, 0))) + list(b.get("w", (0, 0, 0)))
    return FORMATS[0][1].pack(seq % 4294967296, *vals)
