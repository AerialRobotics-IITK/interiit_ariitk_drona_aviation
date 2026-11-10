# external_tracking_ekf

Design study for tracking the Pluto drones with two cameras and ArUco markers, and the simulation behind it.

| File | What |
|---|---|
| [`report.md`](report.md) | the design report: hardware facts, simulation results, recommended setup, implementation plan, and (section 9) what was built and what Gazebo showed |
| [`ekf_sim.py`](ekf_sim.py) | the offline simulation (numpy + OpenCV; matplotlib for plots): geometry, coverage, measurement model, four filters, Monte-Carlo, ablation, marker-size study |
| [`results/`](results/) | graphs and logs quoted in the report. `results/orientation/`: the camera orientation study and its Gazebo graphs (report section 10). The other folders were produced with the wall layout |

```bash
python3 ekf_sim.py --marker 0.05 --mc 6      # 5 cm marker, 6 Monte-Carlo runs, plots into results/
python3 ekf_sim.py --study 3                 # marker size x layout study
python3 ekf_sim.py --orient 1 --marker 0.05  # previous wall vs new ceiling layout: coverage, stationary, moving graphs
```

The implementation is in `src/magis_aruco` (run it: [`src/magis_aruco/README.md`](../src/magis_aruco/README.md)).
`magis_aruco/ekf_core.py` is a port of the TIGHT+X filter of `ekf_sim.py`; `make test` replays one measurement
stream through both and requires the same estimates (1e-9). Change the filter in `ekf_sim.py` first, port it to
`ekf_core.py`, and the test tells you if they drifted apart.

Use a virtual environment for the simulation (numpy / matplotlib of the system Python may not match):
`python3 -m venv .venv && .venv/bin/pip install numpy opencv-python matplotlib`.
