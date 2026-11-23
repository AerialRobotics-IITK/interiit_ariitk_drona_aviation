# 1. Overview

Camera-based indoor tracking of Pluto/Magis drones: a ceiling camera sees an ArUco marker on each drone, and an EKF turns the per-frame pose into a smooth odometry the controller flies on.

## The setup (competition: one camera)

- Room 3 x 3 x 3 m. World frame ENU, origin at floor centre, z up.
- One Logitech C920x on the roof, looking down, 1920x1080 MJPG 30 fps, fixed focus.
- Markers: 5 cm custom 3x3 dictionary (`MARKER_DICT=3x3`; 4x4 also works). Drone K carries marker id K.
- Flight at about 1.0 m. The footprint at height h below the camera is x +-0.70 h, y +-0.40 h.
- The yellow 3x3 m floor outline in the sim is a visual-only boundary; keep drones inside.

## Data flow

```
camera (real C920x, or Gazebo)
   |  /cam1/image_raw (or /compressed), /cam1/camera_info
   v
detector_node  -> 8 corner pixels per marker, PnP
   |  /droneK/odom_in            raw per-frame pose
   v
ekf_node       -> /droneK/odom_filtered   (feeds mocap -> /droneK/odom)
   v
magis_control  -> flight controller
```

Topics per drone K (namespace `/droneK`): `odom` (what control uses), `odom_in` (raw PnP), `odom_filtered` (EKF).

## Packages

| package | role |
|---|---|
| `magis_aruco` | detection, EKF, flight/formation checks |
| `magis_bringup` | launch files, Docker, the Makefile |
| `magis_gazebo` | models (`magis_x2`, `c920_camera`), worlds (`aruco_room`) |
| `magis_control`, `magisros` | controllers, per-drone MSP bridge |
| `magis_mocap_udp` | lab mocap over UDP: ground truth for camera accuracy |
| `calibration/` | lens and roof-pose calibration |
| `ekf_analysis/`, `bag_analysis/`, `evaluations/` | offline analysis and reports |

## The calibrated camera

The nominal lens (fx 1360.9) is 4 % short of the lens fitted on the mocap recordings (fx 1415.7, cx 966.6, cy 509.9). The calibrated roof pose of the real room is 6 deg off vertical at z 3.05 m. The simulation uses this lens and pose by default, or the intrinsics and extrinsics of your own ChArUco or mocap calibration (`CAMERAS_FILE=`). See [04-camera-model.md](04-camera-model.md). The ROS nodes and topics are in [09-ros-architecture.md](09-ros-architecture.md).

One consequence: the camera sees only part of the room. At 1 m flight height it sees y > -0.45 m, so the default spawn / pattern centre is `(-0.08, 0.23)`.
