# core — vendored grasp and kinematics modules

_[Chinese](./README_zh.md)_

This directory vendors the bench-calibrated grasp/kinematics modules that the skill's runtime imports (`cube_grasp/main.py` puts this directory on `sys.path` and imports `d1_one_space_stage7`). **Deleting or editing these files changes how the robot moves** — the whole detect→IK→plan→execute→feedback chain runs through them.

| Module                                                      | Runtime role                                                                                                                       |
| ----------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| `red_cube_stage7_descent_diagnostic.py`                     | grasp motion core: path planning (`goto_plan`/`vertical_plan`), gravity-sag compensation, arrival checks — used as `legacy.motion` |
| `edu_arm.py`                                                | EDU SDK kinematics wrapper: URDF loading, FK/IK model (`model()`), joint limits                                                    |
| `preparation.py`                                            | numeric IK, lift/wrist preparation path pre-check                                                                                  |
| `d1_one_space_stage7.py`                                    | grasp flow: loads calibration / alignment offset / hand-pose records with SHA-256 fingerprint checks, computes grasp targets       |
| `geometry.py`                                               | hand-eye homography load, pixel→base projection                                                                                    |
| `calibrate_handeye.py`                                      | device paths from the environment (`D1_ARM_DEVICE` / `D1_CAMERA_DEVICE`) and the calibration entry point                           |
| `hand_saved_pose_custom.py` / `hand_pose_step.py`           | grasp hand-pose definition, transitions and CAN checks                                                                             |
| `offline_pixel_map.py` / `test_click_goto.py` / `camera.py` | pixel mapping, hover validation, camera capture (referenced by the modules above)                                                  |
| `yolo_worker/`                                              | the single-frame YOLO worker run by `yolo_python` and its shared drawing code                                                      |

The `legacy` parameter name you will see in `cube_grasp` code refers to this module bundle (imported as `import d1_one_space_stage7 as legacy`); it is the project's previous-generation standalone scripts, vendored here so the skill is self-contained. The data these modules load lives in [`../models/`](../models/README.md).

Compared with the original standalone scripts, only path constants were changed so that nothing depends on one developer's home directory: the device paths come from the environment, the inference interpreter is `D1_YOLO_PYTHON` (else the running interpreter) with the packaged `yolo_worker/`, and the default records are the packaged copies in `../models/`. New records are still written under `~/yolo_obb_demo/`.

## License

MulanPSL-2.0
