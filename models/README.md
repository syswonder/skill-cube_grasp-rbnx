# cube_grasp models

This directory holds the robot calibration and operator records the skill needs at run time. The files are bound to one robot (camera mounting, table height, operator's hand poses); after changing the robot or remounting the camera they must be re-calibrated or re-recorded and cannot be reused.

## Packaged files (this robot's data)

| File                                            | What it is                                                                      | How it was made                                                             |
| ----------------------------------------------- | ------------------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| `handeye_calib.npz`                             | Hand-eye calibration: camera→base homography, saved head angles, recorded plane | Fitted on this robot from chessboard click points                           |
| `handeye_calib.head.json`                       | Head yaw/pitch saved at calibration                                             | Written by the calibration tool next to the npz                             |
| `grasp_offsets/20261130_165328_503503.json`     | Operator alignment record (embeds the npz SHA-256 fingerprint)                  | Saved with the P key of the grasp script; a fingerprint mismatch is refused |
| `hand_pose_records/20261130_144106_345087.json` | Grasp hand pose (six axes, normalized [0,1])                                    | Recorded on site                                                            |

The plane stored in `handeye_calib.npz` is the table used at calibration; after remounting the camera, changing the table height or switching to another calibration file, the two json records must be re-recorded on this robot.

## YOLO OBB weights — hosted on Robonix Hub, downloaded at build time

`best.pt` (YOLO-OBB cube-detection weights, about 113 MB) is not in git. It is published as the immutable Hub `ai_weights` asset `beingbeyond-d1-edu-cube-yolo` v1 (file `beingbeyond-d1-edu-cube-yolo-v1.pt`):

| Asset                          | Kind         | Version | URL                                                                                                                          | SHA-256                                                            |
| ------------------------------ | ------------ | ------- | ---------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------ |
| `beingbeyond-d1-edu-cube-yolo` | `ai_weights` | v1      | `https://hub.robonix.cn/download/robot-assets/ai_weights/beingbeyond-d1-edu-cube-yolo/v1/beingbeyond-d1-edu-cube-yolo-v1.pt` | `fd5b27fea999a515610f844f2a24ec98801101d087ab83fe85ce830d0bf94d73` |

- `scripts/fetch_assets.sh` downloads the file into `rbnx-build/assets/best.pt` and verifies its SHA-256, both after a download and for an existing copy; the download is cached under `~/.cache/robonix/assets`.
- The run-time weight path is the instance config `yolo_weights` (env `D1_YOLO_WEIGHTS`), which defaults to that file; the worker script ships in `core/yolo_worker/`.
- The inference env (ultralytics/torch) is created by `scripts/build.sh` under `rbnx-build/yolo-venv` and selected through the instance config `yolo_python` (env `D1_YOLO_PYTHON`). Setting `D1_YOLO_PYTHON` points the skill at your own interpreter instead. The device defaults to GPU 0 (`D1_YOLO_DEVICE` overrides).
