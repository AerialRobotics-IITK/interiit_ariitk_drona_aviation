# magis_mocap_udp: the lab's mocap in ROS 2

The lab's motion capture (Qualisys) runs on a **ROS 1** PC. This package brings it into ROS 2 over plain UDP (no `ros1_bridge`) and uses it as ground truth.
**Everything about it (lab PC, packet, receiver, calibration, accuracy test, troubleshooting) is in [docs/MOCAP_README.md](../../docs/MOCAP_README.md).**

```
 LAB PC (ROS 1)                                      OUR PC (ROS 2 Foxy, Docker)
 mocap driver /qualisys/<body>/{pose,velocity}
        |
 ros1_udp_sender_pose_velocity.py --- UDP :5555 ---> mocap_udp_receiver ---> /real/mocap/{camera,drone1..drone4,charuco}/{pose,velocity}
                                                          |                        |-> drone_odom_publisher -> /droneK/odom   (fly on the mocap)
                                                          |                        '-> make record -> mocap_extrinsics -> cameras_mocap.yaml
                                                          '-> localization_eval (make eval, report, replay): raw detection vs EKF vs mocap
```

| What | Command | Details |
|---|---|---|
| raw UDP check (no ROS) | `make mocap_probe` | docs/MOCAP_README.md 4.2 |
| check the receiver | `make mocap_check` (the receiver is the `mocap` step of every experiment; options: `config/real.yaml`) | 4.3 to 4.5 |
| camera pose in the mocap frame | `make mocap_extrinsics RUN=calib_...` | 7 |
| fly on the mocap | `./docker/scripts/swarm_up.sh real_mocap 1,2,3`, `./docker/scripts/swarm_controller.sh`, `./docker/scripts/swarm_commands.sh` | 6 |

| File | What |
|---|---|
| `magis_mocap_udp/protocol.py` | the packet formats (`decode`; no ROS) |
| `magis_mocap_udp/udp_receiver_node.py` | `mocap_udp_receiver` |
| `magis_mocap_udp/probe.py` | raw UDP probe |
| `magis_mocap_udp/extrinsics.py`, `common.py`, `se3.py` | `mocap_extrinsics`: hand-eye fit + time offset; bag reading; SE(3) helpers |
| `launch/mocap.launch.py` | the receiver |
| `lab_pc/` | the files for the lab PC: the sender, a UDP test sender, README.txt (the launch file is `localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch` in the repo root) |
| `test/` | `make run CMD="cd localization/magis_mocap_udp && python3 -m pytest -q test"` (or on the host with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`) |
