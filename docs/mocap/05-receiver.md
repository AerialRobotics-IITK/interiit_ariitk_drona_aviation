# 05. The receiver on our PC

Node `mocap_udp_receiver` (`magis_mocap_udp/udp_receiver_node.py`), started by `make mocap` through
`ros2 launch magis_mocap_udp mocap.launch.py config:=src/magis_bringup/config/real.yaml`: every option (port, body names,
topic prefix, world offset, ...) is the `mocap.receiver` section of that file; `MOCAP_PORT=...` etc. override one run.

## Step 1: raw UDP check (no ROS)

```bash
make mocap_probe          # python3 .../probe.py <MOCAP_PORT>; or: python3 -I src/magis_mocap_udp/magis_mocap_udp/probe.py 5555
```

```
listening on UDP 5555. This PC's IPs: 192.168.1.219 172.17.0.1  <- the lab sender's target_ip must be one of these
  port 5555: 118 pkt/s from 192.168.1.85, 244 B | lab 2-body seq 1520: body1 (0.040, 0.050, 2.930) t=1794.. body2 (0.143, -0.479, 1.000) t=1794..
```

| Probe shows | Meaning / fix |
|---|---|
| `nothing` | nothing reaches this PC: `target_ip` not in the printed list, different subnet, firewall (`sudo ufw allow 5555/udp`) |
| packets but `unknown format` | a different sender version: the size is printed |
| `body2 --` | packets arrive but body 2 (plate) is empty: mocap lost it or the sender has no plate topic |
| `body1` and `body2` identical | the sender reads the same topic twice ([04](04-lab-pc-setup.md): stale parameters) |
| `body2` changes when the plate moves | everything works |

The probe, the receiver and the recorder share the UDP port, so only one runs at a time (`make stop` clears leftovers).

## Step 2: the ROS 2 receiver

```bash
make mocap                                             # logs every 5 s
make run CMD="ros2 topic echo /real/mocap/aruco_marker1/pose"    # second terminal: lift the plate -> z must INCREASE
```

Healthy log:

```
lab 2-body from 192.168.1.73 | camera = body 1: 100 Hz at (0.040, 0.050, 2.930) | plate = body 2: 100 Hz at (0.120, -0.310, 0.950) | packets 500, lost 0, clock offset -24.585 s
```

Two **different** positions: the plate where you hold it, the camera near the ceiling. If the plate is the one near the
ceiling the bodies are swapped: `MOCAP_NAMES=camera,drone1,drone2,drone3,drone4,aruco_marker1`.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/real/mocap/camera/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 1: the camera's mocap rigid body |
| `/real/mocap/aruco_marker1/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 6: the ArUco plate's rigid body on its stand (what `mocap_extrinsics` uses) |
| `/real/mocap/drone1/pose` ... `drone4` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 2 to 5: the rigid body of drone K (QTM `pluto_K`) |

Nothing else is published by the receiver. Pose and velocity are BOTH in the inertial (world) frame (this repo's convention, which every consumer here assumes): `frame_id` mocap, the pose is the position and orientation of the body, the velocity is the linear and angular velocity in the world frame, as the sender sends it (the sender must send the mocap driver's inertial `/velocity`, not the twist of its `odom`, which is in the body frame). Pose and velocity are published independently, each only when its stamp is new; a body without a velocity gets only `pose`. If the QTM origin/axes are not the room frame (ENU, origin at the floor centre), set `MOCAP_WORLD=x,y,z` and `MOCAP_WORLD_YAW=deg` (p_room = Rz(yaw) p_mocap + offset; attitude and velocities rotated too). Roll / pitch / yaw: from the quaternion (e.g. plotjuggler's quaternion-to-rpy).

## Fly the drone on the mocap

`make mocap` (receiver) plus `make drones` in the real-mocap profile (config/real.yaml, `source: pose_velocity`): drone_odom_publisher combines
`/real/mocap/drone1/pose` and `/real/mocap/drone1/velocity` (both inertial) into `/drone1/odom` (frame `world`), which the swarm controller reads.
Position, quaternion and linear velocity are used, all world-frame; the angular velocity is not used.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `port` | 5555 | UDP port |
| `bind_ip` | 0.0.0.0 | interface |
| `body_names` | `camera,drone1,drone2,drone3,drone4,aruco_marker1` | name per packet slot 1 to 6 -> `/real/mocap/<name>/{pose,velocity}`; `-` skips a slot |
| `topic_prefix` | `/mocap` | |
| `frame_id` | `mocap` | |
| `stamp` | `auto` | `auto`, `receive` or `sender` (below) |
| `dedup` | true | drop repeated stamps (the lab sender re-sends the last pose at 100 Hz) |
| `y_up` | false | mocap world is Y-up: convert `x, y, z -> x, -z, y` |
| `world_offset` | [0, 0, 0] | m, mocap frame -> room frame translation (`MOCAP_WORLD=x,y,z`) |
| `world_yaw_deg` | 0 | yaw of the mocap frame in the room frame (`MOCAP_WORLD_YAW`) |
| `drift_ppm` | 100 | clock drift allowance of the `auto` mapping |

Make variables: `MOCAP_PORT`, `MOCAP_NAMES`, `MOCAP_STAMP`, `MOCAP_YUP`, `MOCAP_WORLD`, `MOCAP_WORLD_YAW`. The launch file takes
`port`, `body_names`, `stamp`, `y_up`, `world_offset`, `world_yaw_deg`, `frame_id` (all optional: they default to `mocap.receiver` of `config/real.yaml`, given with `config:=`).

## Time stamps

| `stamp` | Behaviour |
|---|---|
| `auto` (default) | sender stamp moved onto our clock: offset = running minimum of (receive - send), plus a small drift allowance. Keeps the mocap's own timing, needs no NTP. The minimum network delay (~1 ms) stays in. |
| `receive` | our clock at arrival: adds network and sender-timer jitter (up to 10 ms with the lab sender) |
| `sender` | the sender's stamp unchanged: only with chrony / NTP between both PCs |

The log line `clock offset -24.585 s` is the measured difference of the clocks (here 24.6 s); it is applied automatically.

## Health messages

The receiver reports every 5 s and explains failures: `NOTHING received on udp port ...`, `packets stopped N s ago`,
`packets arrive but have an unknown size`, `PROBLEM: body 1 and body 2 are IDENTICAL`, `plate pose not updating`. It refuses to
start if the port is taken ("is another receiver running? make stop"). The log also counts packets, lost packets (from the
sequence number), repeated stamps and empty bodies.

## Formats read

2-body `!I30d` (244 B), 2-body legacy `30d`, 1-body `!I15d` / `15d`, old pose-only `!I8d` (68 B). See [03](03-udp-protocol.md).

