# IFC architecture

In-flight calibration of the camera from the camera stream and autopilot telemetry only. Initial estimates become available in dependency order:

1. delay between camera stream in respect to autopilot telemetry,
2. camera orientation, intrinsics and lens distortion, estimated jointly.

Calibration is continuous and iterative: accepted estimates are updated throughout flight, including delay when stream latency changes. Lens distortion is a one-parameter division model for modest distortion; large-distortion camera models are outside the primary scope.

Node and topic graph: [DIAGRAM.md](DIAGRAM.md).

Inputs (not nodes of the system):

- **Camera stream** – video from the camera rigidly mounted on the UAV, typically at 30 Hz. Capture, rendering, GStreamer and other processing make it arrive later than autopilot telemetry; observed relative latency is about 50–300 ms. Camera orientation on the UAV, intrinsics and distortion are unknown at start.
- **Autopilot telemetry** – sensor data (angular velocity) and navigation results (attitude, local and global position); every sample stamped with its sample time. Attitude is available at about 200 Hz; position topics may have different rates. `mavlink_bridge` publishes it from MAVLink (PX4 or ArduPilot); `telemetry_synchronizer` and `delay_estimator` read its topics.
- **Time contract** – preserve the source frame timestamp and identify whether it denotes capture or a later pipeline stage. Arrival latency is not automatically a timestamp offset: correctly capture-stamped frames on the same clock need buffering, not a second latency correction. The implemented alignment model is `t_ap = t_reg + delay`, where `t_reg` is the frame timestamp regularized to the periodic frame clock (`StreamInfo.regularized_timestamp`) and `delay` is the signed correction estimated from motion, searched in `[−max_delay, 0]` (default 500 ms). Camera and autopilot share one clock domain (`mavlink_bridge` puts autopilot samples on the ROS clock). The sign depends on timestamp semantics, not on arrival order.

## Messages

| Message | Package | Description |
|---------|---------|-------------|
| `Image` | `sensor_msgs` | Frame and its source timestamp, interpreted according to the time contract. |
| `AutopilotAttitude` | `ifc_msgs` | Quaternion (x, y, z, w) body FRD → local NED and body angular velocity [rad/s], stamped with the sample time on the ROS clock by `mavlink_bridge`. |
| `AutopilotLocalPosition` | `ifc_msgs` | Position and velocity in local NED [m, m/s] with the NED origin `ref_lat`, `ref_lon` [deg], `ref_alt` [m AMSL] (NaN until the autopilot reported it). |
| `AutopilotGlobalPosition` | `ifc_msgs` | Latitude, longitude [deg] and altitude [m AMSL]. |
| `AutopilotStatus` | `ifc_msgs` | Autopilot link: time of the last heartbeat, the clock offset `t_ros − t_autopilot` [ns] used for stamping and `armed`. |
| `Horizon` | `ifc_msgs` | Horizon line (angle θ, distance ρ) in the normalized image frame, their standard deviations, confidence and source image time. |
| `Features` | `ifc_msgs` | Matches (`Match`: normalized coordinates x1 y1 x2 y2, `inlier` flag, quality) between two subsequent frames, the fundamental matrix `F` (3×3, normalized coordinates; NaN when not reliably fitted), the affine map `x₂ = A·x₁ + t` (NaN when not reliable), `frozen` (the source repeated the previous picture) and both frame times. |
| `Delay` | `ifc_msgs` | Delay and its standard deviation [ns, `float64`, NaN when invalid], the `overlap` (fraction of its samples shared with the previous estimate) and the `window` (time span of its samples [ns]), with a `status` (`ifc_msgs/Status`: `INVALID=0`, `VALID=1`); header stamp is the publication time. |
| `AutopilotTelemetry` | `ifc_msgs` | `attitude` (`AutopilotAttitude`: body attitude and angular velocity), `local_position` (`AutopilotLocalPosition`: vehicle reference-point position and velocity with its NED origin) and `global_position` (`AutopilotGlobalPosition`) interpolated for a source frame using the current accepted delay, keyed by the frame's `image_timestamp`; components that cannot be interpolated are NaN. |
| `StreamInfo` | `ifc_msgs` | Per frame, without the image: `header` (publication time), `image_timestamp` (source frame time, matching key), `regularized_timestamp` (source frame time fitted to the periodic frame clock, used for telemetry interpolation), `uint32[2] size` (width, height [px]) and `bool reset` (true on the first frame after the source time went backwards). |
| `StreamTelemetry` | `ifc_msgs` | Per frame: its `StreamInfo` (frame time, size, reset), interpolated attitude, local and global position, horizon and feature matches. |
| `CameraInfo` | `ifc_msgs` | Rotation body → camera (quaternion), focal length and principal point (normalized), division-model distortion λ, each with its standard deviation, plus estimation stage and status. |
| `Terrain` | `ifc_msgs` | Terrain grid in the local NED frame: NED origin (`ref_lat`, `ref_lon`, `ref_alt`), north (`x`) and east (`y`) axes as `start:step:stop` and NED down `z` [m], NaN without data. |
| `CalibrationResults` | `ifc_msgs` | The filtered `Delay` and the latest `CameraInfo`, each with its standard deviations and a validity `status` decided by `calibration_manager`. Validity permits use, not permanent freezing. |


## Nodes

| Node | Description |
|------|-------------|
| `mavlink_bridge` | Connects to the autopilot (PX4 or ArduPilot) over MAVLink 2 (UDP, serial or TCP), keeps its clock synchronized to ROS time with the MAVLink `TIMESYNC` service, also in flight, and republishes attitude, local and global position stamped on the ROS clock, plus the link status. Disabled by default (`mavlink_bridge.enabled`), e.g. for bag replays. |
| `horizon_detection` | Detects the horizon line in every frame from the image only, so it works before any calibration. Publishes the line in a normalized image frame with its uncertainty and confidence; frames without a horizon are published as invalid. |
| `feature_tracker` | Detects ORB features below the horizon and matches them with the previous frame from the images alone, so it works before delay acceptance. RANSAC on the fundamental matrix flags outliers without requiring intrinsics; also detects frozen (repeated) frames and fits an affine map of the image motion. Publishes normalized matches with persistent ids, inlier flags and quality. |
| `delay_estimator` | Continuously estimates camera-to-telemetry time alignment, treating delay as approximately constant within each fitting window. Searches one delay over `[−500, 0]` ms and compares horizon motion with attitude, or the frame-to-frame affine image motion with relative attitude and translation over the same interval. Fits unknown camera-dependent mappings without requiring prior calibration, and rejects windows with insufficient excitation or ambiguous delay minima. |
| `telemetry_synchronizer` | Buffers autopilot telemetry and interpolates attitude, local and global position at each frame's target autopilot time using the current accepted delay from `CalibrationResults`. Publishes `AutopilotTelemetry`; it is the only place where accepted delay is applied to downstream data. |
| `stream_telemetry` | Has two roles per frame. **1. Stream info**: as soon as the frame arrives, publishes `StreamInfo` (frame time, size, reset). **2. Stream telemetry**: once all data of the frame have arrived, bundles that `StreamInfo` with the already interpolated `AutopilotTelemetry`, horizon and feature matches into one `StreamTelemetry` used by later stages. Does not apply delay or interpolate telemetry again. |
| `camera_estimator` | Jointly estimates the camera orientation relative to the UAV body and the intrinsics (focal length, i.e. FOV, principal point and one-parameter division-model distortion) from all frames since the last reset. Each inlier of frame 1 is ray-cast on the terrain and reprojected into frame 2 with the synchronized poses; a robust (Huber) batch least squares fits rotation and intrinsics. Publishes `CameraInfo`. |
| `terrain_model` | Builds a local terrain grid in the NED frame around the vehicle from its local position, the NED origin and offline DTM files. Gives `camera_estimator` the ground geometry, so feature depths come from a ray-cast instead of long feature tracks. |
| `calibration_manager` | Governs continuous, iterative calibration. Bootstraps delay, then orientation, intrinsics and distortion; subsequently updates all stages as data permit. Filters the delay with a Kalman filter, decides the validity of delay and camera from their standard deviations and publishes both in `CalibrationResults`. |

## Node details

### mavlink_bridge

- Three child nodes wired by `mavlink_bridge`: `mavlink_connection` owns the link (UDP, serial or TCP through `libmavconn`), drops other senders and tracks the heartbeat; `mavlink_timesync` synchronizes the clocks; `mavlink_telemetry` converts the MAVLink messages and publishes `/mavlink_bridge/attitude`, `local_position`, `global_position` and `status`.
- Requests no stream rates: the autopilot streams as configured. PX4 uses the MAVLink mode `ifc` (attitude, local and global position on every estimator update, with default IMU settings 200 Hz and 100 Hz, as in SITL); ArduPilot uses the `SRx_` rates of its port. Only `GPS_GLOBAL_ORIGIN`, which autopilots send on change or on request, is requested once a second until it arrives.
- Time sync: a `TIMESYNC` request every 100 ms; per 1 s slice the reply with the lowest round-trip time is kept, and a least-squares line `offset(t) = a + b·t` (b = clock drift) is fitted over the last 10 s. It runs continuously, so it follows the drift of a real autopilot crystal (about 0.01–0.05 ms/s) and of an overloaded SITL. Every sample is stamped `time_boot_ms·10⁶ + offset(arrival time)`; `time_boot_ms` limits the resolution to 1 ms.
- In SITL the offset scatters about 0.3 ms (sd) around its line, and samples arrive 2–3 ms after their stamp.

### horizon_detection

- The line is given in a normalized, image-centred frame: `u` right, `v` up, distances divided by half the image diagonal. The line is `-u·sin θ + v·cos θ = ρ`.
- The alpha implementation of the pipeline is: prefilter → Canny → morphological closing → Hough segments → line grouping → horizon estimation with temporal tracking.
- Keeps the source image time in `Horizon`, so later nodes can pair it with telemetry.
- When there is no detection, publishes `confidence = 0.0`
- The calibration flight plan is designed to keep the horizon visible, including during excitation manoeuvres. This is an operating assumption, not a guarantee of detection in every frame.
- Supplies the ground mask for the tracker, a motion signal for delay estimation and the rough camera stage (roll, pitch, focal length). At approximately constant altitude, a small, stable horizon offset is less problematic for temporal alignment than a changing skyline; it is therefore only a starting point for the feature-based camera fit, not an exact gravity constraint.

### feature_tracker

- Detects ORB features in every frame (`ORB::detectAndCompute`) and matches them with the previous frame (brute-force Hamming, k = 2, Lowe ratio test).
- Detects keypoints only below the horizon: the ground mask is passed to ORB, so the image is not cut and the descriptors near the horizon see real pixels instead of a black edge. Sky and clouds give no reliable, static features.
- Works on the images alone; no telemetry is used.
- Marks the frame `frozen` when more than half of the inlier matches moved less than `feature_tracker.frozen_displacement` (the source repeated the picture under a new timestamp); consumers skip such frames.
- Fits the affine map of the matches (`estimateAffine2D`, RANSAC), NaN with too few matches or insufficient spread; it is the image-motion summary used by the delay flow method.
- Flags outliers with RANSAC on the fundamental matrix `F`. This needs no intrinsics. A degenerate or unreliable fit is marked invalid rather than presented as reliable geometry.
- Publishes inlier matches in normalized image coordinates (origin at the centre, x right, y down, scaled to [-1, 1] per axis). Fundamental matrix `F` is published in the same `Features` message and is NaN when the fit is degenerate or unreliable.

### delay_estimator

- Continuously estimates the signed residual delay in the time contract. Delay is approximately constant within a fitting window, not necessarily throughout flight; windows spanning a latency change must be rejected or shortened.
- Requires no camera orientation or intrinsics.
- **Method 1 – horizon ↔ attitude.**
  - Uses the ideal gravity horizon model: the horizon line is the image of the plane orthogonal to gravity `g_c = M⁻¹ q⁻¹(t_ap) e_z`, where `t_ap = t_frame + Δt`.
  - The unknown camera mount rotation `M = Exp(m)` and the log-focal length `f` (4 parameters) absorb the unknown intrinsics and camera orientation; they are assumed constant within the window.
  - For each candidate `Δt`, `(m, f)` is fitted robustly (Huber) to the detected `(θ, ρ)`, and the `Δt` whose constant transform explains the data best is selected.
  - Approximately constant altitude limits changes in horizon offset. A stable offset need not prevent delay estimation, but is not in general absorbed exactly by the projective model; changing terrain silhouettes or altitude can bias the fit.
  - Longer windows help only while delay remains approximately constant and motion supplies independent information.

- **Method 2 – frame motion ↔ relative attitude.**
  - For each candidate delay, interpolate the roughly 200 Hz `AutopilotAttitude` samples at the two shifted timestamps of a roughly 30 Hz frame pair. Interpolate on rotations, not quaternion components.
  - Compare image motion over that pair with the relative rotation between those attitudes. Integrated angular velocity over the same interval is an alternative; do not compare frame displacement directly with an instantaneous gyro sample.
  - The camera-centre translation in frame-1 body axes is `q₁⁻¹(p₂ − p₁) + (q₁⁻¹q₂ − I)·r_b` with `r_b = camera.offset`.
  - An unknown linear transition matrix `Θ` (4×6) relates the affine image-motion summary `s = (b_x, b_y, A₀₁, A₁₀)` to the relative rotation `Log(q₁⁻¹q₂)` and translation. It is a local approximation whose validity depends on motion and feature distribution; depth variation remains a nuisance term.
  - Search delay using buffered raw telemetry, independently of the currently accepted delay. The synchronizer provides interpolation for downstream consumers, not the candidate-dependent alignment used during this search.
- **Observability and acceptance.**
  - Mere motion is insufficient: regular single-axis or periodic motion can let the fitted camera mapping absorb a time shift or produce several delay minima.
  - Multi-axis excitation with varying frequency reduces temporal ambiguity, but does not replace observability checks.
  - Requires sufficient excitation, a parabolic minimum inside the search window and a low normalized fit cost at that minimum. Low residuals or stable repeated estimates alone do not establish correctness.
- Search: coarse-to-fine grid (20, 5, 1 ms) plus ±5 finest steps around the minimum. Each method yields a normalized robust cost `J(Δt)`; a window is rejected with too few samples, insufficient excitation or `J_min > 0.5`. The delay is the vertex of a parabola fitted to `J` around the minimum, its sd `√(J_min/(dof·c))`, which describes only the window's random noise. Consecutive updates share most of their samples, so each method also gives its `overlap`, the fraction of its samples the previous update also had (counted by the sample synchronizer).
- Publishes one `Delay` per method (`/delay_estimator/flow`, `/delay_estimator/horizon`) in nanoseconds with its standard deviation, overlap and window (time from the first to the last sample of the method's buffer); `status = INVALID` when the window is rejected. The methods are not combined here.

### telemetry_synchronizer

- Subscribes to frame timestamps from the camera stream (`StreamInfo`), `AutopilotAttitude` (with the angular velocity), `AutopilotLocalPosition`, `AutopilotGlobalPosition` and `CalibrationResults`.
- Buffers each telemetry topic at its native rate. For every frame, evaluates `t_ap = regularized_timestamp + accepted_delay` and interpolates attitude (slerp), angular velocity, local and global position (linear) at that time, keeping a part of older samples so a drifting delay can still be interpolated.
- Publishes positions of the telemetry position reference point (the vehicle), not of the camera; attitude remains body-to-world. It does not apply the camera lever arm.
- The known camera position is the configuration `camera.offset`: a lever arm `r_b` in metres, expressed in body FRD axes from the telemetry position reference point to the camera optical centre. It is not estimated by calibration. Every module that uses autopilot position loads it and applies `p_camera = p_reference + R_wb · r_b` itself (for the global position through the corresponding local navigation frame).
- AP telemetry usually arrives ahead of the corresponding image, so bracketing samples are normally already available. There is no extrapolation: components that cannot be interpolated are NaN.
- Publishes `AutopilotTelemetry` keyed by the original frame timestamp.
- Is the only place where accepted delay is applied to downstream data. Until the delay is valid it does not publish; the image-only tracker and delay estimator remain operational.
- Applies revised delay estimates to subsequent frame outputs without retiming previous outputs.

### stream_telemetry

The package has two roles for every frame, in this order. Each role is its own node (`Info`, `Telemetry`), spun in parallel by one `MultiThreadedExecutor`; `Info` passes every `StreamInfo` to `Telemetry` through a callback.

**1. Stream info – fast, per frame**

- The simulator publisher cannot be changed, so no `CameraInfo` is available; the frame is received once here and the small `StreamInfo` is published for the other nodes.
- Receives `camera.topic` with `camera.transport` through `ifc_tools::ImageReceiver`; the size is the decoded frame's width and height. Reading the stamp and size from the serialized message without decoding is a possible optimization.
- Publishes `StreamInfo` immediately. `reset = true` on the first frame whose `image_timestamp` is older than the previous one (simulation restart or bag loop).
- Consumers that need only frame times and size use `StreamInfo` instead of the video: `telemetry_synchronizer`, `calibration_manager` and role 2. On `reset` they clear their time-indexed buffers and filters.

**2. Stream telemetry – complete, per frame**

- Each new `StreamInfo` starts a new `StreamTelemetry` containing it; `prev_*` fields are copied from the previous frame (left empty after `reset`).
- Buffers the last few `AutopilotTelemetry`, `Features` and `Horizon` messages, so parts arriving before their frame's `StreamInfo` are still matched by image timestamp.
- Is published, synchronized, when the next frame's `StreamInfo` arrives (one frame late): from each buffer, samples older than the frame are dropped and the one with the frame's image timestamp is taken (features must match both the previous and the current frame); a missing part keeps default values with a zero image timestamp and `complete` is false; it is also false when the previous frame or its autopilot telemetry or horizon is missing (e.g. first frame or after `reset`). An incomplete frame after a present one is logged as a throttled warning naming the missing parts: frame processing slower than the frame rate would otherwise leave every frame incomplete without notice.
- Joins already interpolated `AutopilotTelemetry` by source frame timestamp; does not repeat interpolation or delay correction.
- Adds the horizon and feature matches of the same frame.
- Is the single source of per-frame data for all later stages.

### camera_estimator

- Jointly estimates the rotation of the camera FRD frame in the body FRD frame and the intrinsics (focal length per axis, i.e. FOV, principal point and the division-model distortion λ, `undistorted = (u, v) / (1 + λ(u² + v²))` on `(u, v) = ((x, y) − c)/f`, invertible in closed form); they are coupled and are fitted together.
- With `fixed_principal_point` the principal point c stays at the image centre and only the other 6 parameters are fitted: over the ground part of the image a shift of c is almost the same as a mount rotation, so the two are hardly separable, and the estimated rotation absorbs a small offset of the true principal point (it then describes the optical axis rather than the mechanical mount).
- Collects complete `StreamTelemetry` frames and processes them in batches (at least 100 frames, checked every second); each batch is fused with the current estimate, which is kept with its full 8×8 covariance.
- Stages: the initial guess from the configuration (with a large sd), then horizon batches until a horizon step is shorter than `horizon.convergence` sds (the detected horizon against the gravity horizon gives roll, pitch and focal length roughly; yaw, principal point and λ stay at the initial guess; it only gives the feature stage its starting point, the sd restarts from the initial guess), then feature batches: every inlier of frame 1 is ray-cast on the current `Terrain` with the current estimate (depth) and, with the depth fixed, reprojected into frame 2 (Ceres, Huber loss), repeated (ray-cast again) up to two passes per batch while a pass still moves the estimate by at least one sd. Only the feature batches observe λ (it starts at 0); the horizon line is fitted as straight.
- Fusion: the current estimate enters each batch solve as a prior residual, so the solution is the fused estimate and a batch with few or poor samples moves it little. One error per frame, whitened by a fixed sd per method; a frame's matches share its pose and terrain errors, so their stacked residuals are scaled by 1/√n and the frame counts as one measurement (Huber per frame); process noise lets old batches fade.
- Translation between frames matters: a rotation-only model biases the principal point and pitch; a flat-ground model biases the FOV under fast rotation.
- `valid` when every sd is below its threshold. Re-initializes on `reset`. Publishes `CameraInfo` with the stage after every successful batch.

### terrain_model

- Uses the NED origin (`ref_*`) and local position from `StreamTelemetry` to build a 10 m grid (±5 km) around the vehicle in the local NED frame.
- The elevation source is a DTM in GeoTIFF files (GUGiK NMT, 1 m averaged server-side to `--resolution`, default 10 m, fetched offline by `src/terrain_model/dtm.py` into `src/terrain_model/dtm`), reprojected with GDAL into PX4's azimuthal equidistant projection of the origin.
- Loads the whole grid (about 60–80 ms for 1001×1001 at 10 m on one core) on a new origin, a reset or a jump beyond the grid; on a move of at least the hysteresis (100 m) from its centre it shifts the matrix and loads only the uncovered strips (about 15–25 ms); the DTM mosaic is opened once at startup.
- Exists because the terrain is not planar.
- Warns (throttled) when it has no terrain: no finite position or NED origin, or no DTM tiles around the vehicle. `camera_estimator` warns when a batch gives no errors (e.g. no terrain for the feature stage).
- Publishes `Terrain` with `transient_local` QoS (depth 1), so late subscribers get the current grid. Consumers use `ifc_tools::TerrainReceiver::grid()` (`z(x, y)`, `raycast(p, v)`) and ignore a grid whose origin differs from the NED origin of their telemetry.

### calibration_manager

- Governs the process in dependency order: 1. delay; 2. orientation, intrinsics and distortion. Refinement is continuous: validity never freezes a parameter, and delay can change during flight.
- `DelaySubmanager` combines the flow and horizon `Delay` estimates in a 3-state Kalman filter: the delay (random walk sized by the slew rate: within one estimator window T, carried in `Delay.window`, the delay changes by at most `slew_rate`·T = 4.2 ms/s · 10 s as a 3σ bound) and one slow error per method (zero-mean Gauss–Markov: flow 3 ms / 1000 s, horizon 6 ms / 300 s). The per-window sd covers only random noise (`R = delay_sd² / (1 − overlap)`, so overlapping estimates are not counted twice; an estimate with `overlap ≥ 1` is skipped), while each method also has an error lasting minutes: the horizon line follows the visible skyline, which lies 0.5–1.3° below the true horizon with an azimuth-dependent shape, and in a coordinated swing heading follows roll a quarter period later, so a heading-dependent line error looks like a delay. Changes seen by both methods go into the delay, slow disagreement into the error states, and the delay sd stays honest (about 3.5–4 ms with both methods). The filter rejects outliers with an innovation gate and resets after consecutive rejections of either method with no accepted measurement in between (latency jump) and publishes `delay`, `delay_sd` and a hysteresis-gated `delay_status` in `CalibrationResults`.
- `CameraSubmanager` republishes the latest `CameraInfo` from `camera_estimator` (which estimates continuously) and decides its `status`: valid when every sd is below `calibration_manager.camera.valid_sd.*`.
- `CalibrationResults` is the only feedback path: `telemetry_synchronizer` uses the delay.
