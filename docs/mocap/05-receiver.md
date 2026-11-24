# 05. The receiver on our PC

Node `mocap_udp_receiver` (`magis_mocap_udp/udp_receiver_node.py`), started by `make mocap` / `make mocap_record` through
`ros2 launch magis_mocap_udp mocap.launch.py`, which also starts `aruco_rpy`.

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
make run CMD="ros2 topic echo /mocap/plate/rpy_deg"    # second terminal: lift the plate -> z must INCREASE
```

Healthy log:

```
lab 2-body from 192.168.1.73 | camera = body 1: 100 Hz at (0.040, 0.050, 2.930) | plate = body 2: 100 Hz at (0.120, -0.310, 0.950) | packets 500, lost 0, clock offset -24.585 s
```

Two **different** positions: the plate where you hold it, the camera near the ceiling. If the plate is the one near the
ceiling the bodies are swapped: `MOCAP_PLATE=1 MOCAP_CAMERA=2`.

## Topics

| Topic | Type | Content |
|---|---|---|
| `/mocap/plate/pose` | `PoseStamped` | plate / drone rigid body (packet body `plate_body`, default 2), frame `mocap` |
| `/mocap/plate/velocity` | `TwistStamped` | its velocity from the packet |
| `/mocap/plate/rpy_deg` | `Vector3Stamped` | roll, pitch, yaw in degrees (ZYX) |
| `/mocap/camera/{pose,velocity,rpy_deg}` | same | camera rigid body (packet body `camera_body`, default 1; 0 = none) |
| `/mocap/plate/drone_pose`, `/mocap/plate/drone_rpy_deg` | `PoseStamped`, `Vector3Stamped` | only with `extrinsics_file`: the plate moved to the point and axes `/drone1/odom_in` reports (marker centre - 32 mm, FLU, nose = marker top) |
| `/droneK/odom_in/rpy_deg` (`aruco_rpy`) | `Vector3Stamped` | rpy of the camera odometry (and `odom_filtered` if it exists) |

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `port` | 5555 | UDP port |
| `bind_ip` | 0.0.0.0 | interface |
| `plate_body` | 2 | packet body (1 or 2) that is the plate / drone |
| `camera_body` | 1 | packet body that is the camera (0 = none); must differ from `plate_body` |
| `topic_prefix` | `/mocap` | |
| `frame_id` | `mocap` | |
| `stamp` | `auto` | `auto`, `receive` or `sender` (below) |
| `dedup` | true | drop repeated stamps (the lab sender re-sends the last pose at 100 Hz) |
| `y_up` | false | mocap world is Y-up: convert `x, y, z -> x, -z, y` |
| `extrinsics_file` | "" | `cameras_mocap.yaml`: adds the `drone_*` topics |
| `drift_ppm` | 100 | clock drift allowance of the `auto` mapping |

Make variables: `MOCAP_PORT`, `MOCAP_PLATE`, `MOCAP_CAMERA`, `MOCAP_STAMP`, `MOCAP_YUP`, `MOCAP_FILE`. The launch file takes
`port`, `plate_body`, `camera_body`, `stamp`, `y_up`, `extrinsics_file`, `drones` (`drones:=3` = 1,2,3).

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

## The lab receiver instead

`python3 ros2_udp_receiver.py` (repo root) publishes the qualisys-style topics and the heave stream; it has none of the
checks above. Do not run it at the same time as `mocap_udp_receiver`.
