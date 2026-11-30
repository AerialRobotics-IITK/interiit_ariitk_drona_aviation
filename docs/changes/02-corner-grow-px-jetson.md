# 02. `corner_grow_px` 1.06 for the Jetson camera

| | |
|---|---|
| Date | 2026-11-30 |
| Area | `src/magis_bringup/profiles/` |
| Type | configuration |
| Status | value taken from a board session; to be checked against the mocap height in the next flight |

## Summary
`corner_grow_px` is set to **1.06** in the profiles `real-camera` and `real-mocap-camera` (was 1.52, the C920 value).

## Motivation
The ArUco detector finds the corners of a marker slightly inside the true black square. `corner_grow_px` moves every corner outward along its
diagonal until each edge is that many pixels longer, which corrects the marker's apparent size and so its depth (a drone's height). At the flight
distance a 6 cm marker is only about 30 px wide, so 1 px is about 3 % of its size. The value depends on the camera, its lens and its picture;
the Jetson pole camera is a different camera from the C920 the old value was measured for. Flights of 30 Nov still ran with 1.52.

## Changes
| File | Change |
|---|---|
| `src/magis_bringup/profiles/real-camera.yaml` | `corner_grow_px: 1.52` -> `1.06`, comment names the Jetson session |
| `src/magis_bringup/profiles/real-mocap-camera.yaml` | the same |

`real-vision-test.yaml` keeps its 3.2: that value was fitted against the mocap for the C920 and nothing re-fitted it for the Jetson.

## How to use
Nothing to do. The value is printed at the start of `make camera`/`make aruco` (`corner_grow_px:=1.06`) and saved with every run
(`params/ekf_*/info.txt`, `started_with=... corner_grow_px=1.06`).

## Verification
Source: board session `roof_20261129_184425` (`environment_report.txt`): `corner_grow_px = 1.06` from one test marker, ranges 3.3 to 3.8 m.
The same report warns that 0 to 1 px is the usual range. In the flights before this change the EKF-versus-mocap height error was 4 to 7 cm rms in the analysis (after the body offset).

## Limitations
* One test marker, assumed to be exactly 49.5 mm, measured at one set of distances: treat 1.06 as a first estimate.
* The Jetson picture was made darker after that session; a darker picture can shift the detected edge.
* Check it in the next flight: if the EKF height is still consistently off by more than a few centimetres against the mocap, refit it from the flight data.
