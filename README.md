# BeingBeyond D1 EDU cube grasp-and-place skill

_[Chinese](./README_zh.md)_

`robonix.skill.beingbeyond.d1_edu.cube_grasp-rbnx` — cube grasp-and-place skill for the D1 EDU desktop robot: detect cubes with the head left-eye camera, convert to base-frame coordinates through the hand-eye calibration, and drive the D1 head-arm and six-axis dexterous hand to **grasp and place cubes** (`grasp_cube` picks the cube up and puts it back at its original position in one call). The skill is a pure Robonix consumer: it discovers the primitives through Atlas and drives them over gRPC, never opening serial, CAN or the camera itself.

Device access is gated by `D1_GRASP_LIVE=1` (disabled by default); the automatic actions need no terminal, the staged confirm flow needs an interactive operator terminal. Call semantics, parameters and failure data are in [`CAPABILITY.md`](./CAPABILITY.md) (read by the Robonix chat planner).

## Capabilities

Six MCP tools, called by name (`robonix/skill/cube_grasp/<tool>`):

| Tool         | What it does                                                                                                                                        |
| ------------ | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `grasp_cube` | one call: detect → pick → put back → retreat (`task_id` optional). **Chat default entry**                                                           |
| `pick_cube`  | pick the cube up and hold it (head turns first); a valid end state on its own — to put it back later, call `place_cube` with the returned `task_id` |
| `place_cube` | put the picked cube back at its pick position and retreat; releases the device on completion                                                        |
| `detect`     | read-only: base-frame positions and orientations of all cubes, no head motion                                                                       |
| `verify`     | re-capture and check whether a cube is present at a position (`position_xy` + `expect_present`)                                                     |
| `show_cubes` | turn the head to the viewing pose and open a live window on the robot desktop (each cube's box and base-frame position); returns at once            |

The device lock is a **per-call** arm-control permission: every motion call acquires it at entry and releases it when the call ends — done or blocked; it is never held between calls. A failed call ends as `blocked` with failure evidence (measured vs target deviations); confirm the scene is safe from the failure reason before retrying. Only a skill-process crash mid-call leaves the lock latched, requiring on-site `python -m cube_grasp.recover_lock`.

## Deployment

Reference the package from a robot deployment manifest by `url` and `branch`; `rbnx` clones it into the deployment's `rbnx-boot/cache/` and builds it there:

```yaml
skill:
  - name: cube_grasp
    url: https://github.com/syswonder/skill-cube_grasp-rbnx
    branch: main
    config:
      urdf_path: ${D1_EDU_URDF}
      camera_device: ${D1_CAMERA_DEVICE}
```

The skill reads the deployed arm URDF and camera device from the instance config or from the `D1_EDU_URDF` and `D1_CAMERA_DEVICE` environment variables, which the robot's deployment scripts export.

## Configuration

Fields, defaults and fallback env vars are in `config.spec`: `calib_path`, `alignment_path`, `hand_record_path`, `urdf_path`, `camera_device`, `yolo_python`, `yolo_worker`, `yolo_weights`. Resolution order: config → env → package default; relative paths anchor on the package root.

The calibration, alignment and hand-pose records ship in `models/` (robot-specific, fingerprint-bound). The YOLO OBB detection weights and the inference env are prepared by the build, see below.

## Assets and environments

| What                                      | Where it comes from                                                                                                                                                                                             |
| ----------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| YOLO OBB weights `best.pt` (about 113 MB) | Robonix Hub asset `beingbeyond-d1-edu-cube-yolo` v1 (`ai_weights`), downloaded by `scripts/fetch_assets.sh` into `rbnx-build/assets/best.pt` with a SHA-256 check; see [`models/README.md`](./models/README.md) |
| Skill runtime env                         | `rbnx-build/venv`, created by `scripts/build.sh` with uv: the vendor SDK, `robonix-api` and `requirements.txt`                                                                                                  |
| YOLO inference env                        | `rbnx-build/yolo-venv`, created by `scripts/build.sh` with uv: `requirements-yolo.txt` (torch and torchvision are NVIDIA's JetPack 6 / CUDA 12.6 builds, pinned by URL and SHA-256)                             |
| BeingBeyond D1 EDU SDK 0.2.0 (MIT)        | Downloaded by `scripts/fetch_sdk.sh` from [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx), pinned to commit `e6e75b6` and verified by SHA-256; never committed        |

Downloads go straight to GitHub and the Hub and honour the usual `HTTPS_PROXY` environment variable. The SDK files and weights are cached under `~/.cache/robonix/assets` and reused by later builds.

To use your own inference env instead of the packaged one, set `D1_YOLO_PYTHON` to its interpreter; the build then skips `rbnx-build/yolo-venv`. When the packaged env cannot be built (for example on another JetPack or CUDA generation), the build prints a warning and continues, and detection reports the missing env at first use.

## Build and run

- An aarch64 host running Linux with Python 3.10, `uv` on `PATH`, and Robonix installed with this clone registered (`rbnx setup`). The SDK ships only as a cp310 aarch64 wheel, so the build stops with an error on any other host.
- `scripts/build.sh` creates the environment from `python3.10`; set `CUBE_GRASP_PYTHON` to another 3.10 interpreter.

```bash
bash scripts/build.sh      # fetch the SDK and weights, create the two envs, generate MCP and gRPC bindings, compile and import check
bash scripts/start.sh      # needs a running Atlas; normally started by rbnx boot from a deployment manifest
rbnx caps -v | grep cube_grasp
```

## Layout

```text
package_manifest.yaml   config.spec   requirements.txt   requirements-yolo.txt
CAPABILITY.md   README.md   README_zh.md
capabilities/            # the six tool contracts (skill/cube_grasp/*) and the IDL of the primitives the skill calls
core/                    # vendored calibration & kinematics modules (see core/README.md)
models/                  # this robot's calibration & operator records (see models/README.md)
scripts/{build.sh, start.sh, fetch_sdk.sh, fetch_assets.sh}
cube_grasp/              # the skill Python package
├── main.py              # MCP entry, config resolution, backend assembly
├── runtime.py           # task orchestration (staged + automatic)
├── auto_actions.py  cycle_controller.py  cycle_actions.py
├── device_lock.py  recover_lock.py
├── robot/               # primitive RPC, motion/hand execution, feedback
└── vision/              # detection and the live view
```

## Safety

- Do read-only checks (`detect` / `verify`) before motion; a sent command is not an arrived position, and closing the hand or tactile contact is not a grasp.
- The alignment parameters were calibrated for one table position only; the farther the target is from it, the larger the placement error — re-check with `detect`/`verify` before grasping.
- No collision planner or table-contact detection; keep an operator present with a real stop condition available during motion.

## License

MulanPSL-2.0
