# IFC – in-flight camera calibration

ROS 2 (lyrical) system that calibrates a UAV camera in flight from the video stream and PX4 telemetry only: the stream-to-telemetry delay, then the camera mount rotation, focal length, principal point and lens distortion.

Authors: Wojciech Gajda, Katarzyna Kijania, Paweł Czernic.

## Documentation

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) – design, message contracts, time model.
- [docs/DIAGRAM.md](docs/DIAGRAM.md) – node and topic graph.
- [.github/copilot-instructions.md](.github/copilot-instructions.md) – detailed per-package reference.

## Packages

Every package in `src/` except `ifc` is a submodule from [github.com/in-flight-calibration](https://github.com/in-flight-calibration):

```bash
git clone --recurse-submodules <this repository>
```

## Build and run

```bash
./setup.sh                                   # non-ROS dependencies (Eigen, Ceres, GDAL, pyproj), ROS ones via rosdep
source /opt/ros/lyrical/setup.bash
colcon build && source install/setup.bash
./ifc.sh                                     # build and launch all nodes with config.yaml
./replay.sh records/<bag>                    # replay a recorded flight
./record.sh [output]                         # record every topic published by the IFC nodes
```

All nodes use `rmw_zenoh_cpp`; when running nodes by hand export `RMW_IMPLEMENTATION=rmw_zenoh_cpp` with `rmw_zenohd` running. Terrain tiles (GUGiK NMT) are fetched offline with `src/terrain_model/dtm.py lat lon`.

## Tests

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select camera_estimator delay_estimator feature_tracker ifc_tools mavlink_bridge terrain_model
colcon test-result --verbose
```
