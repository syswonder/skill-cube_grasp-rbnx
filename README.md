# skill-cube_grasp-rbnx

*[中文版](./README_CN.md)*

`robonix.skill.beingbeyond.d1_edu.cube_grasp-rbnx` — cube grasp-and-place skill for the D1 EDU desktop
robot: detect cubes with the head left-eye camera, convert to base-frame
coordinates through the hand-eye calibration, and drive the D1 head-arm and
six-axis dexterous hand to **grasp and place cubes** (`grasp_cube` picks the cube up
and puts it back at its original position in one call). The
skill is a pure Robonix consumer: it discovers the primitives through Atlas and
drives them over gRPC, never opening serial, CAN or the camera itself.

Device access is gated by `D1_GRASP_LIVE=1` (disabled by default); the automatic
actions need no terminal, the staged confirm flow needs an interactive operator
terminal. Call semantics, parameters and failure data are in
[`CAPABILITY.md`](./CAPABILITY.md) (read by the Robonix chat planner).

## Capabilities

Six MCP tools, called by name (`robonix/skill/cube_grasp/<tool>`):

| Tool | What it does |
|---|---|
| `grasp_cube` | one call: detect → pick → put back → retreat (`task_id` optional). **Chat default entry** |
| `pick_cube` | pick the cube up and hold it (head turns first); a valid end state on its own — to put it back later, call `place_cube` with the returned `task_id` |
| `place_cube` | put the picked cube back at its pick position and retreat; releases the device on completion |
| `detect` | read-only: base-frame positions and orientations of all cubes, no head motion |
| `verify` | re-capture and check whether a cube is present at a position (`position_xy` + `expect_present`) |
| `show_cubes` | turn the head to the viewing pose and open a live window on the robot desktop (each cube's box and base-frame position); returns at once |

The device lock is a **per-call** arm-control permission: every motion call
acquires it at entry and releases it when the call ends — done or blocked; it is
never held between calls. A failed call ends as `blocked` with failure evidence
(measured vs target deviations); confirm the scene is safe from the failure
reason before retrying. Only a skill-process crash mid-call leaves the lock
latched, requiring on-site `python -m cube_grasp.recover_lock`.

## Configuration

Fields, defaults and fallback env vars are in `config.spec`: `calib_path`,
`alignment_path`, `hand_record_path`, `urdf_path`, `camera_device`,
`yolo_python`, `yolo_worker`. Resolution order: config → env → package default;
relative paths anchor on the package root.

The calibration, alignment and hand-pose records ship in `models/` (robot-specific,
fingerprint-bound); the YOLO OBB detection weights (`best.pt`, ~113 MB) are NOT
stored in git — they ship via this repo's GitHub Release (tag `weights-v1`) and
`scripts/build.sh` downloads them into `models/best.pt` with a SHA256 check
(`D1_YOLO_WEIGHTS_URL` selects an alternative asset). The worker and detection
logic ship in `core/yolo_worker/`; only the inference interpreter (ultralytics
env) is machine-local — see [`models/README.md`](./models/README.md).

## Dependencies and permissions

Fresh-machine setup (conda env `d1_edu_env`, pip dependencies and the BeingBeyond SDK
wheel) is centralized in the deployment repo
[robot-beingbeyond-d1_edu](https://github.com/syswonder/robot-beingbeyond-d1_edu):
follow its README (Environment setup); this package's `scripts/build.sh` only locates that env.

- Python **3.10**; the deployment env needs `robonix_api`, the YOLO inference
  environment etc. (pinned in the deployment repo's `requirements.txt`; `robonix_api` comes from
  `rbnx path robonix-api`).
- Uses the `beingbeyond/d1_edu` arm, standard hand and camera primitives through
  Atlas.
- `scripts/build.sh` / `start.sh` default to
  `$HOME/miniconda3/envs/d1_edu_env/bin/python3`; override with `D1_EDU_PYTHON`.

## Build and run

```bash
bash scripts/build.sh      # rbnx codegen --mcp
bash scripts/start.sh      # or let rbnx boot start it from a deployment manifest
rbnx caps -v | grep cube_grasp
```

## Layout

```
package_manifest.yaml   config.spec   LICENSE
CAPABILITY.md   README.md   README_CN.md
capabilities/            # the six tool contracts (skill/cube_grasp/*)
core/                    # vendored calibration & kinematics modules (see core/README.md)
models/                  # this robot's calibration & operator records (see models/README.md)
scripts/{build.sh, start.sh}
cube_grasp/              # the skill Python package
├── main.py              # MCP entry, config resolution, backend assembly
├── runtime.py           # task orchestration (staged + automatic)
├── auto_actions.py  cycle_controller.py  cycle_actions.py
├── device_lock.py  recover_lock.py
├── robot/               # primitive RPC, motion/hand execution, feedback
└── vision/              # detection and the live view
```

## Safety

- Do read-only checks (`detect` / `verify`) before motion; a sent command is not
  an arrived position, and closing the hand or tactile contact is not a grasp.
- The alignment parameters were calibrated for one table position only; the
  farther the target is from it, the larger the placement error — re-check with
  `detect`/`verify` before grasping.
- No collision planner or table-contact detection; keep an operator present with
  a real stop condition available during motion.

## License

MulanPSL-2.0
