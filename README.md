# magis_ws: Pluto / MagisV2 drone swarm simulation and ROS 2 control

Simulate **1 to 10 Pluto drones** in Gazebo, running the real MagisV2 flight firmware
(software in the loop), and control them from ROS 2. Real Plutos use the same ROS
topics, so the same code flies real drones.

```bash
git clone --recursive git@github.com:rubikscube05/magis_ws.git ~/magis_ws
cd ~/magis_ws
make docker && make build     # once (needs only Docker)
make sim 4                    # terminal 1: Gazebo + 4 drones
make dev                      # terminal 2: ROS 2 shell
ros2 run magis_bringup example_square.py --count 4
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

| Folder | What |
|---|---|
| [`src/MagisV2`](src/MagisV2) | MagisV2 flight firmware (branch `feature/sitl`): builds for the Pluto and as SITL for your PC |
| [`src/magis_gazebo`](src/magis_gazebo) | Gazebo plugin, Pluto 1.2 model, worlds |
| [`src/magisros`](src/magisros) | MAVROS-like ROS 2 ⇄ MSP bridge, mocap odometry bridge |
| [`src/magis_bringup`](src/magis_bringup) | launch files, Docker image, Makefile, tests, examples |
| [`src/pluto_ros2_package`](https://github.com/rubikscube05/pluto_ros2_package) | existing Pluto teleop (submodule) |
