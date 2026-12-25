# Instance config accepted by cube_grasp's on_init. Each key falls back to the
# matching environment variable, then to the package default. Relative paths
# resolve against the package root. Unknown keys are ignored.
# on_init only resolves and stores the config (the skill must stay
# registerable when disabled); missing files and unset urdf_path / camera_device
# fail the first backend build with a locateable error instead of CMD_INIT.
config:
  # string, default: ./models/handeye_calib.npz (env: D1_EDU_CALIB).
  # Hand-eye calibration (camera->base homography, head pose, recorded plane).
  # Robot-specific; re-generate by recalibrating after remounting the camera or
  # moving the table. The grasp alignment record below embeds this file's
  # SHA-256 and is refused on mismatch.
  calib_path: ""

  # string, default: ./models/grasp_offsets/20261130_165328_503503.json
  # (env: D1_EDU_ALIGNMENT).
  # Operator alignment record for the grasp point; fingerprint-checked against
  # calib_path. Must be re-recorded on this robot after recalibration.
  alignment_path: ""

  # string, default: ./models/hand_pose_records/20261130_144106_345087.json
  # (env: D1_EDU_HAND_RECORD).
  # Saved grasp hand pose (six axes, normalized [0,1]); recorded on this robot.
  hand_record_path: ""

  # string, no default (env: D1_EDU_URDF).
  # URDF of the deployed arm provider. Must be byte-identical to the URDF the
  # calibration was fitted against; a hash mismatch fails the backend build.
  # Required (config or env); init fails when empty.
  urdf_path: ""

  # string, no default (env: D1_CAMERA_DEVICE).
  # Camera device of the deployed camera provider; must match the device stored
  # in the calibration record. Required (config or env); init fails when empty.
  camera_device: ""

  # string, default: <package>/rbnx-build/yolo-venv/bin/python (env: D1_YOLO_PYTHON).
  # Python interpreter of the YOLO inference environment (needs ultralytics).
  # scripts/build.sh creates it; when D1_YOLO_PYTHON is set, that interpreter
  # is used instead and the packaged one is not built. See models/README.md.
  yolo_python: ""

  # string, default: <package>/core/yolo_worker/yolo_stream_worker.py
  # (env: D1_YOLO_WORKER).
  # Single-frame YOLO worker script run by yolo_python; ships with the package.
  yolo_worker: ""

  # string, default: <package>/rbnx-build/assets/best.pt (env: D1_YOLO_WEIGHTS).
  # YOLO OBB weights downloaded by scripts/fetch_assets.sh from Robonix Hub;
  # overridable for personal model variants.
  yolo_weights: ""
