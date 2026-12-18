# CLAUDE.md

## What this is

CM-LIUW-Odometry (IROS 2025, Hu et al., CUMT): tightly coupled LiDAR-IMU-UWB-wheel odometry
for long, feature-poor coal-mine tunnels. It extends FAST-LIO2's iterated error-state Kalman
filter (IKFoM, 36-dim state) with:

- UWB range residuals to known anchors (`uwb/anchor_*`), with a Ceres triangulation that
  initialises the global position from the first UWB message;
- wheel forward-speed residuals with non-holonomic constraints (NHC) and a lever arm;
- optional GNSS (unused in the paper);
- a translation observability matrix `A_p` (point-to-plane Jacobians) published as
  `/observability_vector` and eigen-vector markers (degeneracy visualisation).

UWB updates are switched off once the robot is more than `uwb/N_distance` times the largest
anchor spacing from its UWB-initialised start position.

## Layout

- `src/cm_liuw_odometry/` - the estimator (`cm_liuw_slam`), configs, launch files
  - `src/laserMapping.cpp` - main node: callbacks, `sync_packages`, `h_share_model`
    (GNSS / wheel / UWB / LiDAR measurement models), main loop
  - `src/IMU_Processing.hpp` - IMU init, forward propagation; the wheel and UWB updates
    are applied between IMU samples inside `UndistortPcl`
  - `src/uwb_localization/` - UWB mobile/anchor bookkeeping and Ceres initialisation
  - `src/paloc/` - optional PALoc pose-graph node (`-DBUILD_PGO=ON`, needs GTSAM + Open3D)
  - `config/geode_alpha_mid360.yaml` - the coal-mine configuration (Mid-360, 4 anchors)
- `src/common_msgs/` - UWB (`UWB_FullNeighborDatabase`) and navigation messages
- `src/livox_ros_driver/` - git submodule (Livox `CustomMsg`); fetched by the Dockerfile
- `docs/`, `doc/` - project page and README figures

## Build (native)

Ubuntu 20.04 + ROS Noetic, `catkin_tools`; apt deps listed in the README plus
`ros-noetic-sophus` (included by `include/uwb_process/eigen_types.h`) and Livox-SDK for the
driver submodule.

```bash
catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_PGO=OFF
catkin build common_msgs livox_ros_driver cm_liuw_odometry
```

## Run

```bash
roslaunch cm_liuw_odometry geode_alpha_mid360.launch   # starts RViz too
rosbag play <sequence>.bag
```

Outputs: `/Odometry_ori`, `/path_ori`, `/cloud_registered_ori`, `/Laser_map_ori`.
Debug files are written to `src/cm_liuw_odometry/Log/` (compile-time `ROOT_DIR`).

## Docker (replication)

- `Dockerfile` - `ros:noetic-perception-focal`; switches apt from snapshots.ros.org (403)
  to packages.ros.org, adds Sophus and Livox-SDK v2.3.0, clones the pinned
  `livox_ros_driver` commit, builds with `catkin build -j3 -p1`, runs as user `liuw`.
- `docker/run_demo.sh` (default CMD) - generates a synthetic tunnel bag, runs the
  estimator in LIO / LIU / LIW / LIUW modes, evaluates against ground truth, prints
  `[demo] RESULT: PASS|FAIL`. `DEMO_OUT` keeps outputs, `DEMO_MODES` selects modes.
- `docker/sim_tunnel_bag.py` - simulator: 120 m box tunnel (degenerate along its axis),
  32-ring LiDAR with per-point time, 200 Hz IMU with biases, 50 Hz wheel speed, 10 Hz UWB
  ranges to 4 anchors covering the first ~36 m.
- `docker/synthetic_tunnel.yaml` - parameters for that bag (derived from the coal-mine config).
- `docker/demo.launch` - headless launch with `use_wheel` / `use_uwb` / `config` args.
- `docker/record_odometry.py`, `docker/evaluate.py` - trajectory recorder and metrics.

```bash
docker build -t cm-liuw-odometry .
docker run --rm cm-liuw-odometry
```

## Notes

- The paper's coal-mine bag is only on Baidu Netdisk (account/client needed).
- `UWB_Mobile_ESKF::m_least_anchor_num` is never initialised (used in `uwb_cbk`).
- `runtime_pos_log_output` runs in a detached thread while the main loop appends to the
  same vectors; the demo config sets `uwb/is_runtime_output: false`.
