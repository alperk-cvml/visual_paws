# stereo_depth

Simulated ZED 2i depth for Gazebo, plus a generic depth evaluator. Stereo pipeline Step 2.

The ZED SDK only accepts real cameras, SVO files and Isaac Sim streams, not Gazebo images. In simulation this module stands in for it and publishes the same **output contract** the ZED driver will (remapped) on hardware:

| Topic | Content |
|---|---|
| `/depth/image_raw` | 32FC1 metres, registered to the left camera (`zed_left_camera_frame_optical`). `NaN` = not measured (occlusion, left border, edge), `-inf` = closer than `min_depth`, `+inf` = beyond `max_depth` |
| `/depth/confidence` | 32FC1, ZED scale 1..100, **higher = less confident**; 100 wherever depth is not finite |
| `/depth/camera_info` | Intrinsics of the published depth, same stamp |

## Backends

| `backend` | What | Bias |
|---|---|---|
| `gt_noise` (default) | Gazebo ground-truth depth through a ZED-like error model (`zed_model.py`) | Optimistic: no texture or matching failures |
| `sgbm` | OpenCV SGBM on the rendered left/right pair (`sgbm.py`) | Pessimistic: holes, edge bleed, no learned fill |

Real ZED depth should fall between the two.

The `gt_noise` model, all in disparity space (`d = f·B/Z`):

- **Noise:** additive disparity noise of std `disparity_noise_px` (0.25 px), low-pass filtered (`noise_correlation_px`) and renormalised, so `σ_Z ≈ Z²·σ_d/(f·B)`.
- **Occlusion:** left pixels whose right-image match is hidden, or falls outside the image, are `NaN`.
- **Edges:** an edge is a neighbour disparity jump above `edge_disparity_jump_px`. Pixels within `edge_invalid_px` of one are `NaN`, and noise rises towards edges by up to `edge_noise_gain`. Disparity rather than relative depth matters here: flat ground keeps a constant disparity step (B/h px per row) at every range.
- **Confidence:** `confidence_base · s`, where `s` is the local noise multiplier. A consumer can therefore recover the per-pixel disparity std as `σ_d · confidence / confidence_base`.

**Every parameter is an assumption until fitted to real ZED SVO2 recordings (stereo Step 5).**

`publish_downscale` mirrors the ZED wrapper's `pub_downscale_factor`. `gt_noise` runs the model directly at the published resolution (~30 ms per frame at 640×360). Pixel parameters stay in full-resolution pixels and are rescaled internally, so the depth statistics don't change.

## depth_evaluation

`depth_evaluation` scores any 32FC1 metric depth topics against a reference by exact stamp, per range bin of the *reference* depth. It reports completeness, bias, MAE, RMSE and AbsRel; an estimate may be an integer factor smaller than the reference. It logs a table every `report_period` seconds, publishes JSON on `~/summary`, and writes `summary_path` on shutdown. It is not stereo-specific: point `estimate_topics` at monocular channels to score those too.

Headless check (2026-11-19, textured `v0_geometry`, robot walking the easy lane, 48 frames):

| range | `gt_noise` RMSE | model σ_Z at bin mid | completeness | `sgbm` RMSE | completeness |
|---|---|---|---|---|---|
| 0.3–1 m | 1.6 mm | 1.7 mm | 0.89 | 4.2 mm | 0.82 |
| 1–2 m | 9.5 mm | 8.9 mm | 0.95 | 35 mm | 0.82 |
| 2–3 m | 32 mm | 25 mm | 0.93 | 98 mm | 0.87 |
| 3–5 m | 89 mm | 63 mm | 0.89 | 317 mm | 0.98 |
| 5–10 m | 394 mm | 222 mm | 0.78 | 814 mm | 1.00 |

`gt_noise` bias is ≤ 2 cm out to 10 m. `sgbm` has a positive bias that grows with range (+8 cm at 3–5 m, +22 cm at 5–10 m).

### Limits

`config/thresholds.json` holds separate limits for `gt_noise` and `sgbm`, per range bin out to 5 m. The launch file checks each topic against the limits of the backend that produced it. The summary then carries `backend`, `passed` and `failures`, and the log ends with PASS or FAIL. A limited bin that was never scored counts as a failure, so a run must see depth out to 5 m to pass.

The limits come from headless runs on 2026-12-29 (walking the moderate lane, and Nav2 around the easy passage). `gt_noise`: the worst of two runs plus about 25 % on RMSE. `sgbm` varies much more between runs, so its limits are the worst of ten runs plus about 25 % on RMSE and bias, where that is wider than the first two-run limits. The `sgbm` limits at 2–3 m and the bias limit at 3–5 m come from one run in which the robot stood still for a minute, so they only catch large regressions there. All limits are for simulation. They say nothing about real ZED depth.

| range | `gt_noise` RMSE, measured → limit | `sgbm` RMSE, measured → limit |
|---|---|---|
| 0.3–1 m | 1.7 → 2.2 mm | 46 → 58 mm |
| 1–2 m | 9.4 → 12 mm | 66 → 83 mm |
| 2–3 m | 33 → 40 mm | 209 → 260 mm |
| 3–5 m | 102 → 130 mm | 490 → 610 mm |

## Run

Part of the stereo simulation profile: `docker compose --env-file stereo-sim.env -f docker-compose-stereo-sim.yaml up -d --build`. `gt_noise` is the source by default. For the stress run, where `sgbm` publishes `/depth/image_raw` and feeds the elevation map, add `--env-file sgbm-stress.env` after `stereo-sim.env`. To only score SGBM side by side, set `STEREO_DEPTH_COMPARE_BACKEND=sgbm`; it publishes under `/stereo_depth/sgbm/` only, and nothing downstream reads it.

Not included in the root `docker-compose.yaml`: that stack runs `monocular_depth`, which publishes `/depth/image_raw` too, and two publishers on one depth topic is exactly the conflict to avoid.
