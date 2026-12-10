# DTPA

MATLAB simulation of disturbance-inferred terrain perception and avoidance
for a four-vehicle formation of unmanned ground vehicles.

## Simulation video

[![Four-vehicle DTPA simulation](DTPA_simulation_preview.jpg)](https://cdn.jsdelivr.net/gh/guoshanqi/DTPA-Disturbance-Inferred-Terrain-Perception-and-Avoidance-for-formation-of-unmanned-ground-vehicles@4210f1651084f803c1cc3904ef6b67a6d7c4b4c6/DTPA_simulation.mp4)

[Watch the DTPA simulation (1 min 40 s)](https://cdn.jsdelivr.net/gh/guoshanqi/DTPA-Disturbance-Inferred-Terrain-Perception-and-Avoidance-for-formation-of-unmanned-ground-vehicles@4210f1651084f803c1cc3904ef6b67a6d7c4b4c6/DTPA_simulation.mp4)

## Experiment video

[![1112 experiment recording](1112-experiment-preview.jpg)](https://cdn.jsdelivr.net/gh/guoshanqi/DTPA-Disturbance-Inferred-Terrain-Perception-and-Avoidance-for-formation-of-unmanned-ground-vehicles@954b56fb9a1c1c681af910508734ec5be759b520/1112-experiment.mp4)

[Watch the 1112 experiment (3 min 47 s)](https://cdn.jsdelivr.net/gh/guoshanqi/DTPA-Disturbance-Inferred-Terrain-Perception-and-Avoidance-for-formation-of-unmanned-ground-vehicles@954b56fb9a1c1c681af910508734ec5be759b520/1112-experiment.mp4)

## Run the simulation

Open MATLAB in this folder and run `main`. The virtual-leader controllers
require Optimization Toolbox (`quadprog`). After a run, execute
`plot_figure` in the same workspace to view detailed simulation plots.

Set `switch_control` in `main.m` to select a mode. Run the script once per
mode to regenerate the data for `plot_mat`.

| Value | Controller configuration | Output |
| --- | --- | --- |
| 0 | Current-sample leader benchmark | `simulation_data_CBF_nohistory.mat` |
| 1 | Exponential-memory leader and proposed follower controller (default) | `simulation_data_ROBUSTCBF.mat` |
| 2 | Exponential-memory leader and switching follower controller | `simulation_data_CBF_switchcontrol.mat` |
| 3 | Exponential-memory leader and adaptive follower controller | `simulation_data_CBF_adaptive.mat` |

`simulation_data_nonavoidance.mat` supplies the separate non-avoidance
baseline for `plot_mat`.

`plot_experiment` and `plot_disturbance_live` use ROS Toolbox and separate
ROS 2 recordings in `rosbag_records/`.
