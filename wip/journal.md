# camera_estimator journal

## 2026-11-17 – blind estimate on records/1.1

### Data

- `records/1.1`: 11944 `StreamTelemetry` (9839 `complete`, no reset), 36 `Terrain` grids (10 m, 1001×1001, shifting with the vehicle), 1280×720, 30 fps (dt 33.3 ms).
- 408–598 inlier matches per frame (5–95 %), AGL 75–187 m, body rotation median 34 °/s (≈ 1.1 °/frame), roll ±50°.
- Telemetry sanity: relative attitude `q₁⁻¹q₂` vs. angular velocity correlation 0.999 on all axes; yaw vs. course ±1.8°.
- `records/1.0` has the same NED origin (within 6 cm), so the 1.1 terrain covers it too. Its `StreamTelemetry` uses the older schema (no `ref_*`), so `rosbag2_py` cannot decode it; `extract_mcap.py` reads it with the schema stored in the MCAP.

### Method (`src/camera_estimator/prototype/`, Python + SciPy)

The PLAN.md design:
- 40 inliers per frame spread over a 4×4 bucket grid, uniform frame sample.
- Per match: ray-cast `x1` from `c₁` on the stitched terrain mosaic (4 m march + bisection, `max_range` 3000 m) → fixed depth; residual `π(K·C·R₂ᵀ·(X − c₂)) − x2` in normalized coordinates.
- 7 parameters (mount rotation vector, fx, fy, cx, cy), Huber 0.005 (≈ 1.6 px), outer loop ray-cast → solve until the change is < 1e-5.
- Fixed start: HFOV 60°, square pixels, cx = cy = 0, `R_m = I`.
- Mount angles below are roll/pitch/yaw (ZYX) of `R_m` in body FRD: pitch < 0 = camera tilted down, roll > 0 = rotated clockwise as seen from behind, yaw < 0 = to the left.

### Validation on records/1.0 (ground truth R_m = I, HFOV 75°)

| | HFOV | fy/fx | cx, cy [px] | roll, pitch, yaw [°] |
|---|---|---|---|---|
| Terrain, all 8751 frames | **75.05°** | 1.7760 (W/H 1.7778) | −0.9, −0.7 | −0.01, −0.01, +0.01 |
| Rotation only (no terrain) | 75.57° | 1.7963 | +0.3, −41.5 | −0.01, +2.35, +0.07 |

→ The terrain ray-cast removes the translation bias completely (earlier flat-ground homography: 75.09°, ≤ 0.15°, 2 px). No horizon needed.

### Result on records/1.1 (all 9839 frames, 393560 matches)

| | Value |
|---|---|
| HFOV / VFOV | **65.02° / 39.49°** |
| fx, fy (normalized) | 1.5689, 2.7862 → 1004.1 px, 1003.0 px (square pixels within 0.1 %) |
| cx, cy | +0.0 px, −0.3 px |
| Mount roll, pitch, yaw | **+1.98°, −5.00°, −0.94°** |
| Mount quaternion (x, y, z, w) | (0.0169, −0.0438, −0.0074, 0.9989) |
| Median residual | 0.84 px |

Formal sd (all frames): rotation 0.006/0.019/0.014°, fx 0.0003, cx/cy 0.3 px.

### Robustness (3000 frames each unless noted)

| Run | HFOV | cx, cy [px] | roll, pitch, yaw [°] |
|---|---|---|---|
| seeds 0–4 | 64.92–65.07 | −0.5…+2.4, −0.5…+0.1 | 1.93–2.02, −4.96…−5.05, −0.80…−1.01 |
| thirds 0/1/2 of the flight | 65.04 / 64.95 / 64.85 | −1.4…+2.2, −1.4…+0.7 | 1.91–2.05, −4.96…−5.03, −0.80…−1.02 |
| start HFOV 40° / 100° / pitch −20°, yaw 10° | 65.07 (identical) | identical | identical |
| Huber 0.002 / 0.02 | 65.13 / 65.04 | | pitch −4.92 / −4.97 |
| `max_range` 1000 m | 65.07 | | |
| rotation < 0.7 °/frame (3311 frames) | 64.96 | −0.3, +1.0 | 2.11, −4.70, −0.99 |
| 0.7–1.5 °/frame (5907) | 65.03 | +0.2, +0.2 | 1.97, −5.06, −0.91 |
| > 1.5 °/frame (621) | 65.33 | +2.4, −0.6 | 1.96, −5.02, −0.81 |
| rotation only (no terrain) | 65.34 | +0.4, **−49.1** | 2.01, **−2.48**, −0.81 |

### Observations

- **Cold start works:** from HFOV 40°, 60° or 100° and a 20° pitch / 10° yaw error the solve ends in the identical minimum. The first pass hits the terrain with 78 % of rays, the second with 99 %; it converges in 3–5 outer passes. A horizon initial guess is not needed.
- **Formal sd is optimistic about 2–4×:** spread between seeds/thirds is ≈ 0.1° HFOV, 0.05° rotation, 1.5 px cx, vs. formal 0.03°, 0.02–0.04°, 0.5 px → `covariance_inflation` ≈ 3.
- **Rate cut not needed:** unlike the 1.0 flat-ground prototype (73.8° for > 1.5 °/frame), fast frames here are unbiased within their sd (65.33 ± 0.2°). The bias in 1.0 came from the flat-ground model, not from fast rotation. Huber alone is enough.
- **Slow frames only** constrain pitch and fy poorly (sd ×3); excitation check is needed.
- **Rotation only** biases cy (−41…−49 px) and pitch (2.5°) in both bags, consistent with translation being absorbed; it is a usable rough start but not needed.
- **Huber scale and `max_range`** barely matter (≤ 0.1°).
- **Speed:** SciPy TRF takes 2–3 s per outer pass for 120k residuals, 7 s for 350k; Ceres in C++ should be well below that.
- **Vertical datum / FlightGear scenery vs. NMT:** no visible effect at this accuracy (1.0 recovered to 0.05°).

### Ground truth for 1.1

Simulator: 1280×720, 30 fps, HFOV 65.0°, roll 2.0°, pitch −5.0°, yaw −1.0° (fx 1.5697, fy 2.7905, cx = cy = 0).

| | Ground truth | Estimate | Error |
|---|---|---|---|
| HFOV | 65.0° | 65.02° | +0.02° |
| roll, pitch, yaw | 2.0, −5.0, −1.0° | 1.98, −5.00, −0.94° | −0.02, 0.00, +0.06° |
| fx, fy | 1.5697, 2.7905 | 1.5689, 2.7862 | −0.05 %, −0.15 % |
| cx, cy | 0, 0 | 0.0, −0.3 px | < 0.5 px |

- The mount ZYX roll/pitch/yaw of `R_m` in body FRD matches the simulator's `camera.roll/pitch/yaw` convention.
- The blind estimate is within the run-to-run spread; the fy bias of −0.15 % (also −0.2 % on 1.0) is the only systematic deviation.

## C++ node on records/1.1 (bag replay)

- Waits for 300 frames, then converges within 3 updates (first update 54 % hits, then 100 %); solving before that on ~200 frames diverged (HFOV ≈ 160°), hence no solve before `min_frames`.
- At 3000 frames: HFOV 65.03–65.12°, roll/pitch/yaw +1.95…+1.97 / −5.02…−5.08 / −0.90…−0.94°, cx/cy within 1 px, fy/fx 1.777 (W/H 1.778); sd 0.03/0.10/0.07° — matches the prototype and the ground truth.
- 0.4 s per update for 120k matches (Ceres, all cores) vs 2–3 s per pass in SciPy.
- Synthetic test: a weakly excited flight (≈10 °/s) biases yaw/cx and pitch/cy by ≈0.3°; at ≈40 °/s the bias disappears — rotation excitation is what separates the mount from the principal point.

## Batch fusion on records/1.1 (bag replay)

Reservoir replaced by batches (≥ 100 complete frames, ~120 every ~4 s) fused through a 7-D prior residual in Ceres; residuals whitened by their robust sd × `sd_inflation`.

- **Horizon stage (3 batches):** roll ±0.1°, but pitch −2.1…−2.9° (truth −5°) and HFOV 55–61°: the detected skyline lies above the gravity horizon, which the fit absorbs into pitch/fy. On noise-free synthetic data the horizon alone even recovers yaw (attitude varies), so the bias is from the detector, not the method.
- **sd_inflation 3, no process noise:** the first feature batch (3 passes, started from the biased horizon) claims pitch −3.2° ± 0.15° and the prior then locks it in; pitch reaches −5.0° only after ~25 batches. 10 passes reach −4.5° in the first batch but stall at −4.7° ± 0.04°.
- **sd_inflation 10:** honest sd (pitch ±0.3°) but slow; −4.3…−4.9° after 120 s, never valid.
- **sd_inflation 3 + process noise 1e-7/s:** −5.00° after ~10 feature batches (≈ 40 s), then HFOV 64.96–65.09°, roll/pitch/yaw +1.93…+2.00 / −4.96…−5.08 / −0.84…−1.05°, sd ~0.04°. The first feature batch is still flagged valid too early (−3.6° ± 0.13°).
- 0.6 s per feature batch (3 passes × ~60k residuals).

## Distortion λ (division model) on records/1.0 and 1.1

One-parameter Fitzgibbon division model on `d = (x − c)/f`: `u = d/(1 + λ‖d‖²)`, `d = 2u/(1 + √(1 − 4λ‖u‖²))`; prior λ = 0 ± 0.1, only feature residuals depend on λ. Both simulator bags are pinhole (expected λ = 0).

| Run | λ | Other parameters |
|---|---|---|
| Synthetic, truth λ = 0 | −0.003 ± 0.007 | unchanged, test passes |
| Synthetic, truth λ = −0.08 | −0.081 ± 0.007 | pitch −4.77° (truth −5°), cy off by 0.013 — also with λ fixed at the truth, so from the weak pitch/cy excitation, not from λ |
| 1.1, C++ node (bag replay, ~40 batches) | −0.002…+0.000 ± 0.0011 | HFOV 64.95–65.09°, roll/pitch/yaw +1.92…+1.99 / −4.99…−5.09 / −0.85…−1.03°, c within 1 px — as without λ |
| 1.1, prototype (3000 frames) | −0.0039 ± 0.0009 | HFOV 65.02°, +2.00/−5.03/−1.01°, c < 1 px — as without λ |
| 1.0, prototype (3000 frames) | −0.0066 ± 0.0014 | HFOV 74.90°, pitch −0.21° (was +0.01°), cy +2.4 px (was < 1 px) |

- λ ≈ −0.004…−0.007 moves the image corner by ≈ 3 px; formally 4–5 sd from 0, but the formal sd is 2–4× optimistic. It probably absorbs another small systematic error (cf. the −0.15 % fy bias).
- Freeing λ costs ≈ 0.2° pitch and 2 px cy on 1.0 (λ correlates with pitch/cy because features lie only below the horizon).
- The first feature batch on 1.1 already has λ sd 0.003 < `valid_sd.distortion` 0.01.


## Stage state machine, per-frame errors on records/1.2 (2026-11-30)

`Calibration` became a state machine (horizon until a step is shorter than `horizon.convergence` sds, fitting only roll, pitch, fx, fy; then features), the solver a generic `solve<N>` with the prior as a `Fit`, one thread. Ground truth 1.2: FOV 62°, roll/pitch/yaw +2/−6/−1°, c = (0.0063, −0.0083), fy/fx 1.7778, λ −0.1825.

- **Robust sd × `sd_inflation` 3, one error per match (old):** first feature batch already VALID; steady pitch −5.45 ± 0.07°, cy −0.04 ± 0.003 (≈ 10 sd off). ~60k matches per batch counted as independent, but the matches of a frame share its telemetry and terrain error, so the sd was ≈ √(matches per frame) too small. 1.3 s per batch single-threaded (0.6 s multi-threaded).
- **sd collapse to 0.00 on some batches:** an artefact of two bag playbacks publishing at once (batches every 2 s instead of 4 s), not of the estimator.
- **Horizon as prior:** it holds yaw, c and λ fixed and the skyline biases it, yet its sd was tight (synthetic: roll 12 sd off), so the feature stage started from a confident wrong prior. Now the horizon only gives the starting model; the feature stage starts with the initial sd.
- **One error per frame, fixed sd, Huber per frame:** stacked reprojection errors × 1/(`feature.sd`·√n). `horizon.sd` 0.02 never converged (46 horizon batches, FOV 73–75°); 0.1 converges after 2 batches. With `feature.sd` 0.002 after 140 s: FOV 62.06°, roll/pitch/yaw +2.00 ± 0.10 / −5.74 ± 0.35 / −0.99 ± 0.23°, c (0.0046 ± 0.007, −0.024 ± 0.017), fy/fx 1.7760, λ −0.1837 ± 0.005 — every error < 1 sd. First feature batch INVALID (pitch sd 0.93°); not VALID after 140 s (pitch sd 0.35° > 0.3°, cy sd 0.017 > 0.01: pitch and cy are nearly one direction). 0.9 s per batch (120 residual blocks instead of 60k).
- **Passes:** after the first feature batch passes 2–3 stopped after one iteration with an unchanged cost; now at most 2 passes, stopping when a pass moves less than `feature.convergence` sds.
- **Full-flight sd curve pending:** ifc_msgs 641d009 moved `Features.frozen` before `f`, but records/1.2/pipeline_final has it after `affine`; since ifc_msgs was rebuilt it decodes as garbage (no complete frames, stalled playback). Needs re-recording.

## sd curve and `valid_sd` on the re-recorded records/1.2 (2026-11-30)

`../simulator/records/1.2` played once through `ifc.sh`, ifc topics recorded in `records/1.2/pipeline_20261130` (replaces `pipeline_final`, which predates the `Features.frozen` field order). First feature batch at 70 s, last `CameraInfo` at 340 s (none in the final descent, not investigated).

| t | roll / pitch / yaw sd (°) | FOV sd (°) | fx / fy sd | cx / cy sd | λ sd |
|---|---|---|---|---|---|
| 70 s | 0.46 / 0.93 / 1.34 | 0.54 | 0.018 / 0.026 | 0.038 / 0.047 | 0.029 |
| 93 s | 0.12 / 0.61 / 0.46 | 0.20 | 0.006 / 0.008 | 0.014 / 0.031 | 0.010 |
| 157 s | 0.10 / 0.40 / 0.26 | 0.11 | 0.004 / 0.005 | 0.008 / 0.020 | 0.006 |
| 254 s | 0.10 / 0.31 / 0.20 | 0.08 | 0.003 / 0.004 | 0.006 / 0.015 | 0.004 |
| 340 s | 0.13 / 0.30 / 0.22 | 0.07 | 0.002 / 0.003 | 0.006 / 0.014 | 0.004 |

- Final error vs ground truth: FOV +0.07°, roll −0.01°, pitch +0.19°, yaw +0.11°, c (+0.0023, −0.013), fy/fx 1.7761 (1.7778), λ −0.0007 — all ≤ 1 sd.
- The sds level off from ~260 s (process noise balances the data); roll sd rises again 0.10 → 0.14° after 265 s.
- `valid_sd` rotation 0.4°, focal 0.005, principal point 0.015, λ 0.005 would be valid from 254 s (cy last); 0.5° / 0.01 / 0.025 / 0.01 (chosen) from 117 s, 47 s of features, with errors FOV +0.02°, pitch +0.15°, cy −0.012 at that moment; 0.6° / 0.008 / 0.03 / 0.01 from 97 s; the old 0.3° / 0.01 never.
