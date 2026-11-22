# Phase 3 – camera_estimator

## Problem

v1.0 estimates delay and publishes synchronized `StreamTelemetry`. Next: estimate the camera mount rotation (3 DoF) and intrinsics fx, fy, cx, cy (4 DoF) from **all** data since the last reset. Mount and FOV are constant; delay is not, which is why delay uses a window and this does not.

## Validated prototype

`src/camera_estimator/prototype/` (Python + SciPy, not built) implements the method below; `journal.md` holds the runs. Both bags start from the fixed initial guess and use the `Terrain` recorded in `records/1.1` (same NED origin as 1.0).

| Bag | Ground truth | Estimate (all frames) |
|---|---|---|
| records/1.0 | HFOV 75°, roll/pitch/yaw 0/0/0°, cx = cy = 0 | HFOV 75.05°, 0.01/0.01/0.01°, cx/cy < 1 px |
| records/1.1 | HFOV 65°, roll/pitch/yaw +2/−5/−1°, cx = cy = 0 | HFOV 65.02°, +1.98/−5.00/−0.94°, cx/cy < 0.5 px |

- Repeatability (seeds, thirds of the flight, 3000 frames): ±0.1° HFOV, ±0.1° mount, ±2 px cx/cy; median residual 0.8–1.1 px.
- The start does not matter: HFOV 40°, 60°, 100° and a 20° pitch / 10° yaw error end in the identical minimum after 3–5 outer passes; the first pass hits the terrain with ≈ 80 % of the rays, the second with 99 %.
- fy/fx comes out 0.1 % below W/H in both bags (square pixels in the ground truth); acceptable, fx and fy stay free.
- Formal covariance is 2–4× optimistic against the run-to-run spread.
- Fast rotation is not biased once depth comes from the terrain (1.1: > 1.5 °/frame → 65.33 ± 0.2°); the earlier 1.0 bias was caused by the flat-ground model.
- Ignoring translation (rotation-only) biases cy by 40–50 px and pitch by 2.5° in both bags.
- Huber scale (0.002–0.02) and `max_range` (1000–3000 m) change the result by ≤ 0.1°.
- SciPy needs 2–3 s per outer pass for 120k residuals; Ceres in C++ is expected to be well below that.

## Decisions

- **Depth:** per-match ray-cast on the `terrain_model` grid; no processing until a `Terrain` is received.
- **Initial guess:** from the configuration (`camera_estimator.initial.*`, default HFOV 60°, square pixels, cx = cy = 0, `R_m = I`) with a large sd, then `horizon_batches` horizon batches.
- **Estimator:** batches of all complete frames since the previous batch (≥ `batch_size`), each solved with Ceres with the current estimate as an 8-D prior residual (information fusion, full covariance), a few re-linearized passes per batch; process noise on the covariance. No particle filter (degenerates on static 7D parameters, costly ray-casts per particle).
- **Frame selection:** every complete frame and every inlier; no reservoir or bucketing.
- **Fast rotation:** no rotation-rate gate; Huber alone (validated on 1.1).
- **Intrinsics:** fx, fy, cx, cy free plus the division-model distortion λ (3 + 5 parameters); λ is observed only by feature batches.
- **Relative motion:** both absolute attitudes `q₁`, `q₂` and positions from the synchronized telemetry, not the instantaneous angular velocity.
- **Autopilot errors:** accepted as an unavoidable small error; an IMU-to-body misalignment is absorbed into the mount, which is correct relative to the autopilot.

## Implemented

`src/camera_estimator` (submodule `in-flight-calibration/camera_estimator`) publishes `ifc_msgs/CameraInfo` (with `stage`); details in `.github/copilot-instructions.md`.

- `CameraInfo` carries per-parameter sds (diagonal of the fused covariance) instead of the 8×8 covariance.
- `valid` = every sd below `valid_sd.*`.
- CTest `camera_estimator_estimation`: synthetic sloped terrain with a hill, 900 frames in batches of 100 (3 horizon with 0.5°/0.005 noise, then features with 1 px noise), recovers HFOV/mount within 0.2° and the principal point within 0.005 from the configuration start.
- records/1.1 through ROS (bag replay, batches of ~120 frames every ~4 s, 0.6 s per feature batch): horizon batches give roll ±0.1°, pitch biased by ~2.5° (skyline), HFOV 55–60°; after ~10 feature batches HFOV 65.0°, roll/pitch/yaw +1.95/−5.00/−0.88°, c within 2 px, sd ~0.04°.

## Remaining

- The first feature batch after the horizon stage is overconfident (pitch −3.6° ± 0.13° on 1.1, valid too early); revisit validity (e.g. sd hysteresis or a minimum number of feature batches).
- `calibration_manager` `CameraSubmanager`: takes the latest valid `CameraInfo`; validity by sd hysteresis like delay.
- Refactor `CalibrationResults` into a facade like `StreamTelemetry`: `header`, `ifc_msgs/Delay delay`, `ifc_msgs/CameraInfo camera_info` (replaces the status enums and the wrong fx/fy comments); update `DelaySubmanager` and `telemetry_synchronizer`.
- Validate on records/1.0 through ROS (old `StreamTelemetry` schema; needs re-recording or conversion).
- Delete `PLAN.md` once done.

## Notes

- **Prototype usage:** `extract.py <bag> <pkl>` (current schema, needs the sourced overlay), `extract_mcap.py <mcap> <pkl>` (older bags, schema from the MCAP), `solve.py [--data] [--frames] [--hfov] [--rotation-only] [--rate lo,hi] [--part k/n]`, `batch.sh` for the robustness runs. It stitches all recorded `Terrain` grids into one mosaic and ray-casts by 4 m marching plus bisection.
- **Delay sanity check:** a delay nuisance fitted together with the flat-ground model on 1.0 gave 3.4 ms, so `StreamTelemetry` synchronization is correct.
- **Epipolar fails:** the baseline is about 0.58 m at about 120 m altitude, so the essential matrix is ill-conditioned; depth from terrain is required.
- **Vertical datums:** PX4 AMSL (EGM96 via GNSS) vs. NMT heights (PL-EVRF2007-NH) differ by well under the tolerance; no correction (confirmed by both bags).
- **Simulator terrain:** FlightGear scenery vs. LiDAR NMT showed no visible effect at this accuracy.
- **DTM for Poland:** GUGiK NMT from geoportal.gov.pl ("Dane do pobrania" → NMT), 1 m grid, EPSG:2180, GeoTIFF. Global fallback: Copernicus GLO-30.
- **Delay revisions:** a delay jump changes the meaning of earlier samples; `calibration_manager` already plans to pause camera updates. v1 clears only on reset — revisit later.
