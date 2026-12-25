---
description: Detect cubes with the head camera and grasp and place them with the D1 arm and hand; grasp_cube picks the cube up and puts it back at its original position in one call.
---

# cube_grasp — cube detection and grasping (D1 EDU)

Detects cubes on the table with the head's left-eye camera, converts them to base-frame coordinates through the calibration, and drives the D1 head-arm and six-axis dexterous hand to grasp and place the cubes. The skill exposes 6 MCP tools, one capability contract per tool, called directly by tool name.

The alignment parameters were calibrated at one position in the middle of the table only; the farther the target is from that position, the larger the placement error. Before grasping, re-check the target position with `detect`/`verify`; do not run any motion when the result is uncertain.

`grasp_cube` / `pick_cube` / `show_cubes` turn the head to the viewing pose themselves (they can be called right after start-up, while the head is still in its initial pose); `detect` and `verify` do not turn the head and require it to be already within the view, otherwise they return `unknown` (`head outside calibration view`) — use `show_cubes` then.

## Tool overview

| Tool         | What it does                                                                                                                                                                               | Motion           |
| ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ---------------- |
| `grasp_cube` | Turn to the viewing pose → detect → grasp → put back at the original position → retreat, in one call. **Default chat entry**                                                               | Yes (head + arm) |
| `pick_cube`  | Pick up and stay holding, without putting down (turns the head first)                                                                                                                      | Yes              |
| `place_cube` | Put the cube held by `pick_cube` back at its original position and retreat; releases the device when done                                                                                  | Yes              |
| `detect`     | List the position and orientation of every cube in view                                                                                                                                    | No               |
| `verify`     | Capture again and tell whether a cube is present near a position                                                                                                                           | No               |
| `show_cubes` | **Use this for "open the camera and recognize the cubes"**: turn to the viewing pose and open a live view on the robot desktop (camera image + each cube's box and base-frame coordinates) | Head only        |

## Requests and responses

Each tool has its own request message; the response is always:

| Response field      | Meaning                                                                                                        |
| ------------------- | -------------------------------------------------------------------------------------------------------------- |
| `task_id` / `stage` | Task number and current stage (`blocked` means the call failed)                                                |
| `result`            | `detected` / `verified` / `not_verified` / `complete_unverified` / `viewing` / `unknown` / `unavailable`, etc. |
| `reason`            | Result description or failure reason                                                                           |
| `detail_json`       | JSON: detection list, candidate preview, measured data on failure                                              |

Request fields:

| Tool                    | Request fields                                                                                                                              |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------- |
| `grasp_cube`            | `task_id` may be empty (generated and returned automatically)                                                                               |
| `pick_cube`             | `task_id` may be empty; to put the cube back later, call `place_cube` with the returned `task_id`                                           |
| `place_cube`            | `task_id` = the task number returned by that pick                                                                                           |
| `detect` / `show_cubes` | No fields                                                                                                                                   |
| `verify`                | `position_xy` ("x,y", base-frame metres, a fullwidth comma is accepted), `expect_present` (bool), `match_radius_m` (optional, default 0.05) |

## Tool details

### `grasp_cube` — grasp in one call (the default for chat)

**Leave `task_id` empty; one call does everything.** The skill detects the cube, picks it up, puts it back at its original position and retreats the arm to where it was before the grasp, clearing the camera view.

Confirm before calling:

- There is exactly **one** cube on the table (more than one is refused; the skill does not guess which one to grasp).
- Nobody and nothing that must not be touched is within the arm's reach — there is no collision detection.
- Someone is watching the robot. When the result is `unknown`, someone must check on site before calling again.

Returns:

| `result`                    | Meaning                                                                                                | Next step                                                                                                                                       |
| --------------------------- | ------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `complete_unverified`       | Every stage was dispatched and passed its arrival check                                                | Report completion to the user; whether the cube was really held and really put back is unverified, so ask the user to confirm                   |
| `unknown` + `stage=blocked` | A stage failed and the state is uncertain                                                              | **Stop; do not call any motion again**; pass `reason` and the `failure` in `detail_json` to the user unchanged; a person must handle it on site |
| Other `unknown`             | The request was refused or errored (see `reason`, e.g. wrong number of cubes, head away from the view) | Tell the user the `reason`; when it is a site condition, the call can be retried after fixing it                                                |
| `unavailable`               | The skill's device switch is off                                                                       | Tell the user it has to be enabled on site                                                                                                      |

### `show_cubes` — open the camera and recognize the cubes

Call it when the user says "open the camera and recognize the cubes / see where the cubes are". The skill first turns the head to the viewing pose (not when already there), then opens the live view and **returns at once**: `result=viewing`, `detail_json` is the first frame's detection result (same as `detect`), plus `head` (`already at the calibration view` or `turned to the calibration view`) and `note`.

Report to the user: the view is open on the robot desktop, how many cubes are currently seen and each one's coordinates (metres, base frame). **Do not close the view before or during a grasp**: the view stays open for the whole grasp (it only reads the camera and does not interfere with motion), and the user watches the arm approach, descend, close the hand and put back in this window. `detect` and any grasp action can be called while the view is running. When the head is turned away from the view, the view shows `head outside calibration view` and no coordinates.

### `detect`

Captures one photo and computes only; it moves nothing and takes no device lock. `detail_json`:

```json
{"count": 1,
 "cubes": [{"pixel_xy": [446.9, 183.8], "confidence": 0.95,
            "position_xyz_m": [0.27, -0.05, 0.137],
            "z_source": "calibrated_table_plane",
            "yaw_deg": 12.3, "yaw_offset_deg": -3.4}],
 "reference_yaw_deg": 15.7,
 "frame_time_unix_s": 1760000000.0, "note": "..."}
```

- `position_xyz_m`: base-frame coordinates (metres) of the cube centre on the **calibrated table plane**; z is the table height, not the cube's top face. Without the height correction it lies about 2–3 cm farther back than the actual grasp point. To predict the grasp position, use `hover_xyz_m` from the preview returned by `pick_cube`/`grasp_cube`.
- `yaw_deg`: angle of the cube's edge relative to the base X axis (0–90°; a square repeats every 90°).
- `yaw_offset_deg`: how far the cube is rotated relative to its orientation at alignment (−45–45°). The hand closes in a fixed direction, so the larger this is, the more likely only an edge is caught; the range that is reliable has not been measured.
- Sorted by confidence, highest first; when nothing is detected `cubes` is an empty list, not an error.
- Requires the head to be at the calibration view (deviation ≤1°), otherwise `result=unknown` with the `reason` `head outside calibration view`.

### `verify`

Parameters: `position_xy` (base-frame "x,y", metres), `expect_present` (true = a cube should be there, e.g. after putting back; false = there should be none, e.g. after picking up), `match_radius_m` (optional, default 0.05). Detects again and tells whether a cube is present near that position. It is a visual re-check of one photo, not proof of a firm grasp, and it cannot see outside the camera view.

### `pick_cube` / `place_cube`

Use these two instead of `grasp_cube` when the cube has to be picked up and held first:

1. `pick_cube` (`task_id` empty) → note the returned `task_id`. Stages: approach → descend → close → lift.
2. `place_cube` (with that `task_id`) → put back → open hand → lift → retreat. Disconnects automatically on success.

After `pick_cube` the device is released at once (per-call lock) and the session is kept waiting for `place_cube`. To put the cube back, call `place_cube` with the same `task_id` — it only puts the cube back at the position recorded by that `pick_cube` and cannot be given a new position; the session ends when the place completes or fails. Calling `pick_cube` again takes over the session (the previous cube may still be held; the caller decides whether to `place_cube` first). Pick sessions do not survive a restart of the skill process.

## Device lock and failures

The device lock is a **per-call** arm-control permission: acquired when a motion call starts and released as soon as the call ends (success or failure); it is never held between calls. On failure the response still carries the measured `failure` evidence and the next call can start at once — but **confirm the site is safe from the failure reason before deciding to retry**. Only a skill-process crash mid-call (a leftover lock marker) needs the on-site `python -m cube_grasp.recover_lock`.

## Measured data on failure

A failure at any stage (dispatch exception or arrival-check timeout) ends the call as `blocked`, with a `failure` object in `detail_json`:

```json
{"stage": "lift",
 "head": {"error_deg": 0.0, "expected_deg": [-13.1, -51.4]},
 "arm": {"position_m": [0.279, -0.077, 0.194], "target_m": [0.2799, -0.0767, 0.2196],
         "position_error_mm": 25.6, "orientation_error_deg": 1.2,
         "joints_deg": [-16.3, 14.2, -16.1, 7.1, 77.2, -23.0],
         "speed_deg_s": [0.0, 0.2, 0.0, 0.0, 0.5, 0.0],
         "joint_tracking_error_deg": [0.0, 0.5, 0.0, 0.0, 1.3, 0.0],
         "model_sag_mm": 7.3}}
```

The `arm` section (arm stages) puts the measurements next to that stage's target: `position_error_mm` is how far the wrist is from the target, `joint_tracking_error_deg` is "dispatched angle minus measured angle" per joint, and `model_sag_mm` is the sag the model estimates at that position. The `hand` section (`close`/`release` stages) holds the measured finger positions, the targets and the maximum deviation. Items that cannot be read are written as `{"error": "..."}`.

When reporting a failure, state `stage`, `position_error_mm` and `reason` together.

## Errors and mutual exclusion

- `task_id` empty (where required), already used, or clashing with a running task → refused.
- The number of detected cubes is not exactly one → `pick_cube`/`grasp_cube` refuse and release the device; that task number is void.
- Calling `detect`/`verify` while a motion call is running → refused (`motion task active`).
- Calling `pick_cube`/`grasp_cube` again after a `pick_cube` completed → allowed; the new task takes over the old session (the previous cube may still be held; to put it back first, call `place_cube` with the old `task_id`).
- Disabling the skill while a motion call is running is refused; disabling between calls is allowed.

## Hardware limits

- **No general collision detection, table-clearance detection or software e-stop.**
- The current detection model was trained for red cubes only; cubes of other colours are not recognized.
- **Dispatched ≠ arrived; hand closed ≠ grasped.** `complete_unverified` means the per-stage arrival checks passed; the holding and the release themselves are unverified.
- A detection outside the calibrated sample area is an extrapolation with unknown accuracy.
- Head feedback time is when the program obtained the feedback; hand feedback may be cached.
- At load the skill checks the fingerprints of the calibration, alignment offset and hand-pose records, and the file hash of the deployed URDF and the camera device path; a mismatch is refused.

Prerequisites: `D1_GRASP_LIVE=1` (device master switch), `D1_EDU_URDF` and `D1_CAMERA_DEVICE` consistent with the deployment; the packaged calibration `models/handeye_calib.npz` with its alignment offset and hand-pose records (overridable through the instance config or env vars such as `D1_EDU_CALIB`); YOLO weights downloaded to `rbnx-build/assets/best.pt` by this package's `scripts/fetch_assets.sh` (`D1_YOLO_WEIGHTS` overrides), and an inference env with ultralytics (`D1_YOLO_PYTHON` selects the interpreter; the worker and detection logic ship in `core/yolo_worker/`); device lock `~/d1_edu_deploy/d1_grasp.lock`.

## Staged manual confirmation flow (local terminal only, not exposed over MCP)

`warmup` → `prepare` (returns a candidate token, confirmation window ≤20 s) → `confirm` → `approach` → `descend` → `close` → `lift` → `place` → `release` → `finish`; each step needs `APPROVE <action>` typed in the skill process's terminal. A skill process started by Robonix has no terminal, so this flow returns `unavailable` by design. It keeps the device lock across steps until `finish`.
