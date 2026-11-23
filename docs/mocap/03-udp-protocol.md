# 03. UDP protocol and the lab scripts

Code: `src/magis_mocap_udp/magis_mocap_udp/protocol.py` (no ROS imports, also used by the probe on a bare PC).

## Packet formats

One **body block** is 15 doubles:

```
pose_stamp, px, py, pz, qx, qy, qz, qw, vel_stamp, vx, vy, vz, wx, wy, wz
```

Quaternion order is `x y z w` (ROS order). Stamps are seconds since the epoch on the sender's clock.

| Name | `struct` | Size | Layout | Source |
|---|---|---|---|---|
| lab 2-body | `!I30d` | 244 B | uint32 seq (network order) + body 1 + body 2 | current lab format (`ros1_udp_sender.py`, our sender) |
| lab 2-body legacy | `30d` | 240 B | body 1 + body 2, native order | older lab sender |
| lab 1-body | `!I15d` | 124 B | seq + body | |
| lab 1-body legacy | `15d` | 120 B | body | |
| pose-only | `!I8d` | 68 B | seq, stamp, px py pz, qx qy qz qw | `lab_pc/ros1_udp_sender2.py` (not used any more) |

The size alone identifies the format (`BY_SIZE`). An unknown size is reported by the probe and ignored by the receiver.

A body is **skipped** (`None`) when any of stamp/position/quaternion is not finite (our sender writes NaN for a body it
does not have) or when the quaternion is all zero (never received).

Python API:

```python
from magis_mocap_udp.protocol import decode, encode_two_body
name, seq, bodies = decode(datagram)      # bodies = [dict(stamp,p,q,vel_stamp,v,w) | None, ...]
pkt = encode_two_body(seq, [body1, body2])
```

## The lab's scripts in the repo root

| File | Runs on | What it does |
|---|---|---|
| `ros1_udp_sender.py` | lab PC | ROS 1 node `ros1_udp_sender`. Subscribes to 4 topics (body "mf" pose + velocity, body "ship" pose + velocity) plus an optional heave array. A 100 Hz timer sends the `!I30d` packet to `target_ip:body_port` (default `192.168.1.85:5555`); the heave array goes to `heave_port` (5556). **Sends nothing until all four body topics have published.** Repeats the last pose each tick, so receivers see repeated stamps. |
| `rishabh_ros1_udp_sender.py` | lab PC | The same sender with this setup's defaults: body 1 ("mf") = `/qualisys/cam`, body 2 ("ship") = `/qualisys/marker_1`. |
| `ros2_udp_receiver.py` | our PC | The lab's ROS 2 receiver. Reads the 2-body packets and republishes them as `PoseStamped` / `TwistStamped` on the qualisys-style names (`/qualisys/millennium_falcon/{pose,velocity}`, `/qualisys/ship_deck_platform/{pose,velocity}`, `frame_id: map`), and the heave stream on 5556 as `/heave_true_predicted` (`Float32MultiArray`). It accepts our sender's packets too. |
| `rishabh_inter_iit.launch` | lab PC | roslaunch: starts the Qualisys driver (`mocap_qualisys_node`, QTM at `qtm-pc.local:22222`) and the lab sender with `clear_params="true"`, `target_ip=192.168.1.219`, body 1 = `/qualisys/cam`, body 2 = `/qualisys/marker_1`. Edit `target_ip` for your PC. |

Parameters of the lab sender (all `~private`): `target_ip`, `body_port`, `heave_port`, `heave_len` (121), `mf_pose_topic`,
`mf_vel_topic`, `ship_pose_topic`, `ship_vel_topic`, `heave_topic`.

Parameters of `ros2_udp_receiver.py`: `bind_ip` (0.0.0.0), `body_port` (5555), `heave_port` (5556), `frame_id` (map),
`poll_period_s` (0.001), `heave_len` (121), and the four output topic names plus `heave_topic`.

```bash
python3 ros2_udp_receiver.py            # lab receiver (needs a sourced ROS 2)
```

Use either the lab receiver **or** `mocap_udp_receiver` (they share port 5555). For ground truth, calibration and accuracy
use `mocap_udp_receiver` ([05](05-receiver.md)): it adds de-duplication, clock mapping, health messages, rpy topics and
the drone-frame pose.

## Why we also have our own sender

The lab sender waits for all four of its topics. With only the plate tracked it waits forever ("Waiting for all 4 body
topics before sending."). It also repeats stale poses at a fixed 100 Hz. `lab_pc/ros1_udp_sender_mocap.py` needs only the
pose topics, sends one packet per new pose, and reports its rate. See [04](04-lab-pc-setup.md).
