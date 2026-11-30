# 01. Camera pose calibration and mocap alignment for the Jetson pole camera

| | |
|---|---|
| Date | 2026-11-30 |
| Area | `calibration/`, `tmp/` |
| Type | feature |
| Status | tested on the live Jetson stream and on a stored calibration session; not part of a flight |

## Summary
`calibration/locate_roof_camera.py` can now take its pictures from the Jetson pole camera (UDP frames over Ethernet) with `--jetson`, and a
script fits the camera pose in the mocap frame from recorded flights, for the case that no board session with the mocap exists.

## Motivation
The camera pose tool opened only V4L2 devices, so it could not calibrate the pole camera that is now the flying camera. The old
`cameras_mocap.yaml` was the C920's, so every EKF-versus-mocap comparison of a Jetson flight used a wrong transform (errors of 0.5 to 0.9 m
and 5 to 7 degrees in roll and pitch that were not flight errors).

## Changes
| File | Change |
|---|---|
| `calibration/calib_common.py` | `UdpCapture`: a minimal `cv2.VideoCapture` over the PCAM UDP frames, using the receiver of `camera_driver` (`udp_frames.py`). `open_camera("udp[:port[:host]]")` returns it; focus, exposure and gain are the Jetson's and are not touched. |
| `calibration/calibrate_environment.py` | `INTRINSICS_FILE` selects the lens file name (`cam%d_c920.yaml` by default). |
| `calibration/locate_roof_camera.py` | `--jetson`: device `udp:5600` and the lens file `cam%d_pole.yaml`; also for `--solve-only`. |
| `tmp/mocap_align_from_flights.py` | Fits the camera pose in the mocap frame from flights and writes `calibration/output/cameras_mocap.yaml`. |

## How to use
Camera pose, with the board as the world (stop `make camera` first: one receiver per UDP port 5600):
```bash
docker run -it --rm --network host --user $(id -u):$(id -g) -e HOME=/tmp \
  -v $PWD:$PWD -v $HOME/.magis:/tmp/.magis -w $PWD/calibration magis-sim:foxy \
  python3 -I locate_roof_camera.py --jetson --board-is-world --board boards/charuco_8x6_85mm_A1.yaml --square-mm <measured>
```
Mocap alignment from flights (dry run without `--write`):
```bash
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v $PWD:$PWD -w $PWD magis-sim:foxy bash -c \
  "source /opt/ros/foxy/setup.bash && source install/setup.bash && python3 tmp/mocap_align_from_flights.py [--write]"
```
The fit works in the camera's world W and the mocap frame M, which are both gravity aligned, so `p_M = Rz(psi) p_W + t`. It fits `psi`, `tx`, `ty`
on the drone's xy track while it is in the air (mocap z above 0.35 m). `tz` is not fitted: the 10 cm z difference is the mocap body origin
against the point the EKF reports, which a flying drone cannot separate from a floor offset. Runs with fewer than 1000 airborne samples are left out.

## Verification
* Live stream: 1920 x 1080 greyscale frames received through `UdpCapture`, mean grey 55/255 at the dimmed exposure.
* Board session `roof_20261129_184425` (8 x 6 ChArUco, 85 mm, five placements): 148 corners, reprojection 0.266 px, camera at
  (-0.222, -0.292, 3.262) m, 5.7 degrees from straight down. With the wrong board file (7 x 5) the fit error was 140 px: the board file must match the print.
* Alignment fit over seven drone-runs: yaw -89.02 degrees (spread 0.48), shift (1.505, -0.421) m, residual 1.7 cm. The camera lands 4 cm from the mocap camera body.
  Re-analysing run `20261130_005542` with it: EKF versus mocap 1.2 cm in xy instead of 0.5 to 0.9 m.

## Limitations
* The board world needs `scipy`, which the Docker image does not contain (use a temporary `pip install --target`).
* The square size of the board (85 mm) was assumed, not measured; every height scales with it.
* All placements of the stored session were on the floor; a raised placement would check the scale at flight height.
* The alignment is fitted from the same flights it is used to judge. The independent part is the camera-body check; redo it with `mocap_board_align.py` when a board session with the mocap exists.
