# skill-cube_grasp-rbnx

*[English](./README.md)*

`robonix.skill.beingbeyond.d1_edu.cube_grasp-rbnx` — D1 EDU 桌面机器人的方块抓取与放置技能：用头部左眼相机检测桌面
方块，经标定换算到基座系坐标，驱动 D1 头臂与六轴灵巧手完成方块的抓取与放置
（`grasp_cube` 一次调用即可抓起并放回原位）。
技能是纯 Robonix 消费者：经 Atlas 发现原语并走 gRPC 驱动，自身不开串口、CAN 或相机。

设备调用总开关为环境变量 `D1_GRASP_LIVE=1`（默认关闭）；自动动作不需要终端，
分阶段确认流程需要操作员交互终端。调用语义、参数与失败数据见
[`CAPABILITY.md`](./CAPABILITY.md)（Robonix chat 的规划器会读取该文件）。

## 能力

6 个 MCP 工具，按工具名直接调用（`robonix/skill/cube_grasp/<工具>`）：

| 工具 | 作用 |
|---|---|
| `grasp_cube` | 单次调用完成检测 → 抓取 → 放回原位 → 退回（`task_id` 可省略）。**chat 默认入口** |
| `pick_cube` | 抓起并保持 holding（先转头）；本身即合法终态，之后如需放回，用返回的 `task_id` 调 `place_cube` |
| `place_cube` | 把 pick 抓着的方块放回原位并退回，完成后释放设备 |
| `detect` | 只读，返回桌面全部方块的基座系坐标与朝向，不转头 |
| `verify` | 按参数重拍判定某位置有无方块（`position_xy` + `expect_present`） |
| `show_cubes` | 头部转到观察视角，机器人桌面弹出实时画面（每个方块的框与基座系坐标）；调用立即返回 |

设备锁是调用级的机械臂控制权限：每次运动调用开始时获取，调用结束（成功或失败）立即释放，调用之间不持有。任何阶段失败该次调用以 `blocked` 结束并携带失败证据（实测与目标的偏差）；先根据失败原因确认现场安全，再决定是否重试。只有技能进程执行中崩溃留下锁标记时才需要现场 `python -m cube_grasp.recover_lock`。

## 配置

字段、默认值与回退环境变量见 `config.spec`：`calib_path`（标定）、`alignment_path`
（对准记录）、`hand_record_path`（手型记录）、`urdf_path`、`camera_device`、
`yolo_python`、`yolo_worker`。解析顺序为配置 → 环境变量 → 包内默认；相对路径以包根为基准。

标定、对准与手型记录随包放在 `models/`（本机专属，三者指纹绑定）；YOLO OBB 检测权重
（`best.pt`，约 113 MB）不进 git——随本仓 GitHub Release（tag `weights-v1`）分发，
`scripts/build.sh` 构建时下载到 `models/best.pt` 并校验 SHA256（`D1_YOLO_WEIGHTS_URL`
可选其他权重）；worker 与检测逻辑随包在 `core/yolo_worker/`；只有推理解释器
（ultralytics 环境）是本机配置——见 [`models/README.md`](./models/README.md)。

## 依赖与权限

全新机器的环境搭建（conda 环境 `d1_edu_env`、pip 依赖和 BeingBeyond SDK wheel）统一在
部署仓 [robot-beingbeyond-d1_edu](https://github.com/syswonder/robot-beingbeyond-d1_edu)
完成（见其 README"环境搭建"）；本仓的 `scripts/build.sh` 只负责找到该环境。

- Python **3.10**，部署环境需 `robonix_api`、YOLO 推理环境等（钉版见部署仓的 `requirements.txt`；
  `robonix_api` 来自 `rbnx path robonix-api`）。
- 通过 Atlas 使用 `beingbeyond/d1_edu` 的 arm、标准 hand 与 camera 原语。
- `scripts/build.sh` / `start.sh` 默认用 `$HOME/miniconda3/envs/d1_edu_env/bin/python3`，
  可用 `D1_EDU_PYTHON` 覆盖。

## 构建与运行

```bash
bash scripts/build.sh      # rbnx codegen --mcp
bash scripts/start.sh      # 或由部署清单经 rbnx boot 启动
rbnx caps -v | grep cube_grasp
```

## 结构

```
package_manifest.yaml   config.spec   LICENSE
CAPABILITY.md   README.md   README_CN.md
capabilities/            # 本包 6 个工具契约（skill/cube_grasp/*）
core/                    # vendored 标定与运动学模块（见 core/README.md）
models/                  # 本机标定与操作记录（见 models/README.md）
scripts/{build.sh, start.sh}
cube_grasp/              # 技能 Python 包
├── main.py              # MCP 入口、配置解析、后端装配
├── runtime.py           # 任务编排（分阶段 + 自动）
├── auto_actions.py  cycle_controller.py  cycle_actions.py
├── device_lock.py  recover_lock.py
├── robot/               # 原语 RPC、运动/手执行、反馈
└── vision/              # 检测与实时画面
```


## 安全

- 运动前先做只读检查（`detect` / `verify`）；发送成功不等于到位，闭手/接触不等于抓牢。
- 对准参数只在桌面中间一个位置校准过；目标偏离该位置越远，落点偏差越大，抓取前先复核。
- 无碰撞规划与桌面接触检测；运动期间须有操作员在场并保持真实停止手段可用。

## License

MulanPSL-2.0
