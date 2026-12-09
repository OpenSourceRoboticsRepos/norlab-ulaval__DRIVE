# CLAUDE.md

## What this is

DRIVE (Data-driven Robot Input Vector Exploration, Baril et al., ICRA 2024) is a protocol that automatically drives an
uncrewed ground vehicle (UGV) to gather a training dataset for its motion model: the operator draws a geofence by
teleoperation, then DRIVE samples random (v, omega) commands uniformly over the robot's input space, runs each one
for a fixed step (6 s), and records poses, steps and state transitions as CSV. When the robot leaves the geofence a
goal at its centroid is sent to the navigation stack; a deadman switch pauses the protocol.

The default branch (`humble`) is a 2025-2026 rewrite of the paper code: a ROS-independent Python core (`src/DRIVE`) plus
a thin ROS 2 Humble package (`ros/`, `drive_ros`) and a point-mass simulator. The paper's code (ROS 2 node with
`norlab_controllers_msgs`, slip-based Bayesian linear regression (BLR) motion model training) is on the tag
`DRIVE-article` (commit 1468010), not on the default branch. The paper's datasets (six pandas dataframes: Husky
tile/snow, HD2 tile/snow, Warthog gravel/ice) are linked from the Norlab wiki page "DRIVE-datasets".

## Layout

- `src/DRIVE/`: Python core (installed with `pip install -e .`, package `DRIVE`)
  - `drive.py`: `Drive` state machine (waiting -> geofence_creation -> ready -> running <-> paused / back_to_geofence)
  - `sampling.py`, `input_space.py`: command sampling strategies (`diff_drive` uniform in wheel-speed space, ...)
  - `robot.py`: robot interface (pose / deadman / goal-reached callbacks, command and goal functions)
  - `dataset_recorder.py`, `writing.py`: CSV writers (positions, velocities, accelerations, steps, geofence, state transitions)
  - `analysis.py`: reads a dataset, saves overview figures (`figs/`) when a drive stops
- `ros/` (ament_cmake package `drive_ros`): `drive_ros_bridge.py` (ROS 2 node wrapping `Drive`; services
  `drive/next_state`, `drive/skip_step`, `drive/stop_drive`, `drive/restart_geofence`; topics `pose`, `pause_drive`,
  `goal_reached`, `cmd_drive`, `goal`, `drive/viz/*`), `point_mass_sim.py`, `p_controller.py`, `keyboard_teleop.py`;
  launch files per robot (`sim_demo`, `warthog`, `husky`, `castor`, `robot` template) and `config/<robot>/*.yaml`
- `scripts/`: ad-hoc analysis scripts with hard-coded dataset paths (not used by the demo)
- `.devcontainer/Dockerfile` (stages `dev`, `prod`), `docker-compose.yml`, `entrypoint.bash`, `.env.template`:
  upstream container (launches `ros2 launch drive_ros $DRIVE_ROBOT_NAME.launch.py`)
- `foxglove/DRIVE.json`: Foxglove layout used as the operator UI (buttons call the services above)

## Build / run (upstream)

`cp .env.template .env` (set ROS_DISTRO=humble etc.), `docker compose build`, `docker compose up -d`; or open in the VS Code
dev container and run the task "launch: Drive ROS Simulation Demo" and connect Foxglove to `localhost:8765`.

## Docker (replication)

```
docker build --target prod --build-arg ROS_DISTRO=humble --build-arg RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  --build-arg USERNAME=drive -f .devcontainer/Dockerfile -t osrr/norlab-ulaval__drive:upstream .
docker build -f docker/Dockerfile.demo -t osrr/norlab-ulaval__drive:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=436 --name osrr_drive osrr/norlab-ulaval__drive:demo   # [all|eval|sim]
```

- `docker/Dockerfile.demo`: layered on the unmodified upstream image; adds the `DRIVE-article` tag
  (`/home/ws/drive_article`, on PYTHONPATH), the six paper dataframes (`docker/fetch_datasets.sh`, ~38 MB, https),
  `docker/fastdds.xml` (domainIDGain=100 so ROS_DOMAIN_ID > 232 works) and the entry point `docker/run_demo.bash`.
- Part A `eval` (`docker/eval/evaluate_paper_models.py`): splits each dataset in halves, trains the authors'
  `SlipBLRTrainer` on the training half and reports the median 2-s multi-step RMSE (translation / rotation) of the
  naive, powertrain-aware and slip-BLR models, plus slip-BLR error versus training driving time (paper Fig. 6/7).
- Part B `sim` (`docker/demo/run_sim_demo.bash`, `docker/demo/drive_operator.py`): runs `sim_demo.launch.py` and a
  scripted operator that holds the deadman switch, teleoperates a 6 m-radius geofence, starts the drive and waits until
  the 15 steps are completed; checks `steps.csv`, `positions.csv` and the `figs/` written by the node.
- Gotchas: state names on `drive/viz/current_state` end in `_state`; `point_mass_sim` integrates one 0.1 s step
  per received `cmd_vel` message, so teleop must be published at exactly 10 Hz; a geofence polygon that crosses itself
  is invalid and the robot is then never "inside" (DRIVE flips between running and back_to_geofence).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/norlab-ulaval__drive:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/norlab-ulaval__drive:demo osrr/norlab-ulaval__drive:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
