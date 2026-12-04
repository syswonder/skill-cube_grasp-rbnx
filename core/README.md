# core — vendored grasp & kinematics modules

*[中文版](./README_CN.md)*

This directory vendors, unmodified, the bench-calibrated grasp/kinematics modules
that the skill's runtime imports (`cube_grasp/main.py` puts this directory on
`sys.path` and imports `d1_one_space_stage7`). **Deleting or editing these files
changes how the robot moves** — the whole detect→IK→plan→execute→feedback chain
runs through them.

| Module | Runtime role |
|---|---|
| `red_cube_stage7_descent_diagnostic.py` | grasp motion core: path planning (`goto_plan`/`vertical_plan`), gravity-sag compensation, arrival checks — used as `legacy.motion` |
| `edu_arm.py` | EDU SDK kinematics wrapper: URDF loading, FK/IK model (`model()`), joint limits |
| `preparation.py` | numeric IK, lift/wrist preparation path pre-check |
| `d1_one_space_stage7.py` | grasp flow: loads calibration / alignment offset / hand-pose records with SHA-256 fingerprint checks, computes grasp targets |
| `geometry.py` | hand-eye homography load, pixel→base projection |
| `calibrate_handeye.py` | serial/camera device constants and the calibration entry point |
| `hand_saved_pose_custom.py` / `hand_pose_step.py` | grasp hand-pose definition, transitions and CAN checks |
| `offline_pixel_map.py` / `test_click_goto.py` / `camera.py` | pixel mapping, hover validation, camera capture (referenced by the modules above) |

The `legacy` parameter name you will see in `cube_grasp` code refers to this
module bundle (imported as `import d1_one_space_stage7 as legacy`); it is the
project's previous-generation standalone scripts, vendored here so the skill is
self-contained. The data these modules load lives in [`../models/`](../models/README.md).

## License

MulanPSL-2.0
