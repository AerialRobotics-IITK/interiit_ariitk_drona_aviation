# 1. Network connectivity

**Purpose.** All drones join the common network smoothly, and their ROS topics reach the machine that runs the controller.
Do this first, with propellers off (real drones) or the sim running (sim).

## Setup
* Real: every drone's FCU link up, `make drones FCU=...` running (one `magisros` node per drone, plus the odometry source).
  All machines on the same ROS domain (`echo $ROS_DOMAIN_ID`) and the same Wi-Fi. Sim: the steps of `make use gazebo-camera` with `ROS_DOMAIN_ID=37`.
* A foreign ROS domain on the same LAN shows up as duplicate nodes or a second `/clock`: use a private `ROS_DOMAIN_ID`.
* Start the controller: `ros2 launch magis_swarm_control swarm_control.launch.py count:=N [use_sim_time:=true]`.

## Steps
1. **Nodes and topics exist.** `ros2 node list` shows one `magisros` per drone, the odometry node and `swarm_control_node`, each once.
   `ros2 topic list | grep drone` shows for each K: `/droneK/odom`, `/droneK/magisros/state`, `/droneK/rpty`, `/droneK/controller/tracking`.
2. **Rates.** For each drone: `ros2 topic hz /droneK/odom` (expect the odometry rate, steady) and `ros2 topic hz /droneK/magisros/state`.
   Note the mean, min and max period; a spread of more than a few times the mean means a lossy link.
3. **Content.** `ros2 topic echo --once /droneK/magisros/state`: `connected: true`, `ok_to_arm: true`, `armed: false`,
   `low_battery`, `crash`, `signal_loss` all false. `ros2 topic echo --once /droneK/odom`: position inside the arena.
4. **The controller sees everyone.** In the launch log every drone goes `DISCONNECTED -> NOT_READY -> READY_DISARMED`, then
   `[FSM] INIT -> PREFLIGHT (every drone connected)`. Type `STATUS` to print all drones.
5. **Soak.** Leave it 5 minutes without commands: no drone flaps between `READY_DISARMED` and `NOT_READY`, no `LINK_LOST` or
   `ODOMETRY_LOST`. (Flapping is the symptom of two sims or two controllers on one domain.)
6. **Reconnect.** Power-cycle one drone: it goes to `DISCONNECTED`, then comes back to `READY_DISARMED` on its own without
   restarting the controller.

## Record
Per drone: topic rates (mean / min / max), time from power-on to `READY_DISARMED`, number of state flaps in 5 min.

## Pass criteria (proposed, adjust)
* every drone reaches `READY_DISARMED` and stays there for 5 minutes;
* odometry and state rates steady, no gap longer than `odometry_lost.timeout` (0.3 s) or `link_lost.timeout` (1.0 s) in `safety.yaml`;
* a power-cycled drone rejoins without a controller restart.

## If it fails
Wrong `ROS_DOMAIN_ID`, firewall or Wi-Fi power saving, two controllers, stale `/dev/shm/fastrtps_*` files (clear them with nothing
running). Do not sniff the network.
