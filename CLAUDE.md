# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Working-style rules (code style, workflow, "do not commit") are in AGENTS.md and apply in full:

@AGENTS.md

`.github/copilot-instructions.md` is the authoritative, detailed per-package reference (class behaviour, parameters, message semantics). Read the relevant package section there before changing a package, and keep it in sync with behaviour changes. Some packages have their own `src/<package>/.github/copilot-instructions.md` (`horizon_detection`, `ifc_tools`, `calibration_manager`).

## What this is

ROS 2 **lyrical** colcon workspace (C++20, OpenCV 4.10, Eigen, Ceres, GDAL) for in-flight camera calibration of a UAV from the camera stream and PX4 autopilot telemetry only. It estimates, in dependency order: (1) the stream-to-telemetry delay, (2) camera mount rotation, intrinsics and lens distortion, jointly. Design, message contracts and the time model `t_ap = regularized_timestamp + delay` are in `docs/ARCHITECTURE.md`; the node/topic graph is in `docs/DIAGRAM.md`.

## Repository layout

- This repo is only the workspace root: `config.yaml`, scripts, docs, and `src/ifc` (the launch file `src/ifc/launch/launch.py`, which starts every node; add new nodes there, and the PyQt5 `calibration_panel` in `src/ifc/scripts/`).
- Every other package in `src/` is a **git submodule** with its own repo in `github.com/in-flight-calibration` (see `.gitmodules`). Package changes are committed inside the submodule first, then the submodule pointer here. `src/PlotJuggler` and `src/plotjuggler_msgs` are git-ignored local checkouts.
- `ifc_msgs` picks up every `msg/*.msg` via `file(GLOB)`; re-run colcon after adding one.
- New packages: follow `.github/skills/ros2_pkg_create/SKILL.md` (creates the package, its GitHub repo and the submodule).

## Commands

Always run from the workspace root. `./setup.sh` installs non-ROS deps (Eigen, Ceres, GDAL, pyproj) and, with `rosdep`, the ROS deps declared in the packages' `package.xml`. `src/PlotJuggler` needs both `COLCON_IGNORE` and `CATKIN_IGNORE` (rosdep only honours the latter).

```bash
source /opt/ros/lyrical/setup.bash
colcon build                                        # all packages
colcon build --packages-up-to horizon_detection     # one package + deps
colcon build --packages-select ifc_tools            # just one package
colcon build --packages-up-to delay_estimator --cmake-args -DBUILD_TESTING=ON   # with tests
source install/setup.bash

# tests (CTest executables printing PASS/FAIL)
colcon test --packages-select calibration_manager camera_estimator delay_estimator feature_tracker ifc_tools mavlink_bridge terrain_model
colcon test --packages-select delay_estimator --ctest-args -R '^delay_estimator_core$'   # single test
colcon test-result --verbose

# headless synthetic horizon test (nonzero exit below 90% detection / 1° theta RMSE / 0.01 rho RMSE)
ros2 run horizon_detection synthetic_horizon --ros-args -p horizon_detection.debug_view:=false -p duration:=30.0

# run
./ifc.sh                         # build everything and launch all nodes with config.yaml
./replay.sh records/<bag>        # start rmw_zenohd and loop a recorded bag
./record.sh [output]             # record every IFC topic into records/<date>
ros2 run delay_estimator delay_estimator --ros-args --params-file config.yaml   # one node by hand
```

All nodes must use the same RMW: export `RMW_IMPLEMENTATION=rmw_zenoh_cpp` (with an `rmw_zenohd` router running) when running nodes by hand. No linters are configured; builds must be warning-free under `-Wall -Wextra -Wpedantic`.

## Architecture (big picture)

Per-frame pipeline (FlightGear publishes `/flightgear/image`; consumers use the `compressed` transport):

1. `stream_telemetry` (role 1, `Info`) publishes `StreamInfo` (frame time, size, `reset` when time goes backwards) for every frame.
2. `horizon_detection` publishes `Horizon` per frame (empty detection = `confidence 0`, NaN fields; consumers skip it). `feature_tracker` waits for the frame's horizon, masks to the ground and publishes `Features` (ORB matches, inlier flags, affine map).
3. `delay_estimator` fits horizon↔attitude and feature-flow↔relative-motion over a grid search of delays and publishes one `Delay` per method.
4. `calibration_manager` combines both in a Kalman filter (delay plus one slowly varying error per method) and republishes the latest `CameraInfo` with a validity decided from its sds into `CalibrationResults`.
5. `telemetry_synchronizer` is the **only** place the accepted delay is applied: on each `StreamInfo` it interpolates PX4 attitude/position at `image_timestamp + delay` into `AutopilotTelemetry`.
6. `stream_telemetry` (role 2) bundles `StreamInfo`, `AutopilotTelemetry`, `Horizon` and `Features` into `StreamTelemetry`, always exactly one frame late.
7. `terrain_model` builds a local NED terrain grid from offline DTM tiles around the vehicle; `camera_estimator` consumes `StreamTelemetry` in batches (horizon batches first, then feature batches ray-cast on the terrain) and publishes `CameraInfo` (mount rotation, focal, principal point, division-model distortion with sds).

Cross-cutting conventions:

- Shared code lives in header-only `ifc_tools` (`ImageReceiver`, `BufferedReceiver`, `RingBuffer`, `Interpolator`, `KalmanFilter<N>`, `TerrainGrid`, and `msg/<message>.hpp` converters with `<Name>Receiver`/`<Name>Utils`).
- Nodes that own child nodes expose them via `std::vector<rclcpp::Node::SharedPtr> children() const`; `main.cpp` adds the node and every child to an executor.
- Root `config.yaml` uses the `/**` selector so parameters reach every separately constructed node; header defaults must equal it.
- Timestamps are `int64_t` ns; frame time is preserved as `image_timestamp`, while `header.stamp` is publication time.
- Image geometry frames differ: `Horizon` uses a centred, v-up frame scaled by half the image diagonal (`-u·sin θ + v·cos θ = ρ`; use `HorizonUtils`), while `Features` match coordinates are normalized per axis by half the image size with y down.
- New dependencies go into both `CMakeLists.txt` (`find_package`, link, `ament_export_dependencies`) and `package.xml`.
