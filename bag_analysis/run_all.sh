#!/usr/bin/env bash
# Re-creates csv/, stats/ and figs/ from the rosbag. Needs: python3 -m venv v && v/bin/pip install numpy pandas matplotlib scipy
# (the system numpy 2 breaks the system matplotlib on this machine, hence the venv). extract.py only needs the stdlib.
set -e; cd "$(dirname "$0")"; mkdir -p csv stats figs
PY=${PY:-python3}
python3 extract.py                # db3 -> csv/ (own CDR parser, no ROS needed)
$PY a1_stats_regimes.py           # stats/descriptive_stats.csv
$PY a2_plots.py                   # figs 01-11 + stats/summary_stats.json
$PY a3_events.py                  # figs 12-14 circles / z-step / spikes
$PY a4_filter.py                  # fig 15 + stats/filter_stats.json
