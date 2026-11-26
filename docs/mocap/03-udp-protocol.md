# 03. UDP protocol and the lab sender

Code: `src/magis_mocap_udp/magis_mocap_udp/protocol.py` (no ROS imports, also used by the probe on a bare PC).

## The packet

One **body block** is 15 doubles: the pose with its stamp, and the velocity with its own stamp.

```
pose_stamp, px, py, pz, qx, qy, qz, qw, vel_stamp, vx, vy, vz, wx, wy, wz
```

Quaternion order is `x y z w` (ROS order). Stamps are seconds since the epoch on the sender's clock. **Pose and velocity are both
in the inertial (world) frame**: the velocity is the mocap driver's `/velocity` topic, never the twist of its `odom`, which is in
the body frame.

| Name | `struct` | Size | Layout |
|---|---|---|---|
| lab 3-body (**the format in use**) | `!I45d` | 364 B | uint32 seq (network order) + body 1 + body 2 + body 3 |

The receiver also decodes the older sizes (2-body `!I30d` 244 B, 2-body `30d`, 1-body `!I15d` / `15d`, pose-only `!I8d` 68 B). The
size alone identifies the format (`BY_SIZE`); an unknown size is reported by the probe and ignored by the receiver.

A body is **skipped** (`None`) when its stamp, position or quaternion is not finite (the sender writes NaN for a body it does not
have yet) or when the quaternion is all zero. A velocity stamp of NaN means "no velocity yet": the receiver then publishes only the
pose of that body.

```python
from magis_mocap_udp.protocol import decode
name, seq, bodies = decode(datagram)      # bodies = [dict(stamp,p,q,vel_stamp,v,w) | None, ...]
```

## The lab PC sender

`lab_pc/ros1_udp_sender_pose_velocity.py` (ROS 1 node `ros1_udp_sender`, Python 2 or 3):

* reads `/qualisys/<body>/pose` (`PoseStamped`) and `/qualisys/<body>/velocity` (`TwistStamped`) for each name in `bodies`
  (up to 6; default `[cam, pluto_1, pluto_2, pluto_3, pluto_4, marker_1]`, = packet slot 1 to 6);
* a 100 Hz timer sends the `!I45d` packet (up to 3 bodies) or the `!I90d` packet (4 to 6 bodies, 724 bytes) to `target_ip:body_port` (port 5555) as soon as ANY pose has arrived; a body without
  data is NaN. The last data repeats while nothing is new, the receiver drops the repeated stamps;
* parameters (`~private`): `target_ip`, `body_port`, `drones` (e.g. `1,2,3`: the drones of the experiment, 1 to 4), `camera`, `marker` (true / false), `camera_body`, `drone_prefix`, `marker_body` (the QTM names), `bodies` (the OLD explicit list, overrides the others), `pose_topic` and `velocity_topic` (patterns with `{body}`);
* logs the `frame_id` of every velocity, with a warning when it looks like a body frame.

`rishabh_inter_iit.launch` (repo root) starts the Qualisys driver (`mocap_qualisys_node`) and this sender with
`clear_params="true"`; **`target_ip:=<IP of our PC>` is required on the command line**. See [04](04-lab-pc-setup.md).

On our PC `mocap_udp_receiver` ([05](05-receiver.md)) reads the packet and publishes `/real/mocap/<body>/pose` and
`/real/mocap/<body>/velocity`.
