# BeingBeyond D1 EDU 方块抓取技能

_[English](./README.md)_

`robonix.skill.beingbeyond.d1_edu.cube_grasp-rbnx` — D1 EDU 桌面机器人的方块抓取与放置技能：用头部左眼相机检测方块，经手眼标定换算到基座系坐标，驱动 D1 头臂和六轴灵巧手**抓取并放置方块**（`grasp_cube` 一次调用抓起方块并放回原位）。技能是纯粹的 Robonix 消费者：通过 Atlas 发现原语，经 gRPC 驱动它们，自己从不打开串口、CAN 或相机。

设备调用总开关为环境变量 `D1_GRASP_LIVE=1`（默认关闭）；自动动作不需要终端，分阶段确认流程需要可交互的操作员终端。调用语义、参数和失败数据见 [`CAPABILITY.md`](./CAPABILITY.md)（由 Robonix chat 规划器读取）。

## 能力

六个 MCP 工具，按名字调用（`robonix/skill/cube_grasp/<工具>`）：

| 工具         | 作用                                                                                                   |
| ------------ | ------------------------------------------------------------------------------------------------------ |
| `grasp_cube` | 一次调用：检测 → 抓取 → 放回 → 退回（`task_id` 可留空）。**chat 默认入口**                             |
| `pick_cube`  | 抓起并保持 holding（先转头）；本身是一个合法的结束状态——之后要放回，用返回的 `task_id` 调 `place_cube` |
| `place_cube` | 把抓起的方块放回抓取位置并退回；完成后释放设备                                                         |
| `detect`     | 只读：画面里全部方块的基座系位置和朝向，不转头                                                         |
| `verify`     | 重拍一张，判断某位置是否有方块（`position_xy` + `expect_present`）                                     |
| `show_cubes` | 转到观察视角，在机器人桌面弹出实时画面（每个方块的框和基座系位置）；立即返回                           |

设备锁是**调用级**的机械臂控制权限：每次运动调用开始时获取，调用结束（成功或阻塞）即释放；调用之间从不持有。失败的调用以 `blocked` 结束并带失败证据（实测与目标的偏差）；先根据失败原因确认现场安全，再重试。只有技能进程在执行中崩溃才会留下锁标记，需要现场执行 `python -m cube_grasp.recover_lock`。

## 部署

在机器人部署清单里用 `url` 加 `branch` 引用本包；`rbnx` 会把它克隆到部署目录的 `rbnx-boot/cache/` 并在那里构建：

```yaml
skill:
  - name: cube_grasp
    url: https://github.com/syswonder/skill-cube_grasp-rbnx
    branch: main
    config:
      urdf_path: ${D1_EDU_URDF}
      camera_device: ${D1_CAMERA_DEVICE}
```

技能从实例配置或从 `D1_EDU_URDF`、`D1_CAMERA_DEVICE` 环境变量读取部署的机械臂 URDF 和相机设备，这两个变量由机器人的部署脚本导出。

## 配置

字段、默认值和回退环境变量见 `config.spec`：`calib_path`、`alignment_path`、`hand_record_path`、`urdf_path`、`camera_device`、`yolo_python`、`yolo_worker`、`yolo_weights`。解析顺序：配置 → 环境变量 → 包内默认值；相对路径以包根目录为基准。

标定、对准偏移和手型记录随包放在 `models/`（绑定本机，按指纹校验）。YOLO OBB 检测权重和推理环境由构建准备，见下文。

## 资产与环境

| 内容                                 | 来源                                                                                                                                                                                               |
| ------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| YOLO OBB 权重 `best.pt`（约 113 MB） | Robonix Hub 资产 `beingbeyond-d1-edu-cube-yolo` v1（`ai_weights`），由 `scripts/fetch_assets.sh` 下载到 `rbnx-build/assets/best.pt` 并做 SHA-256 校验；见 [`models/README.md`](./models/README.md) |
| 技能运行环境                         | `rbnx-build/venv`，由 `scripts/build.sh` 用 uv 创建：厂商 SDK、`robonix-api` 和 `requirements.txt`                                                                                                 |
| YOLO 推理环境                        | `rbnx-build/yolo-venv`，由 `scripts/build.sh` 用 uv 创建：`requirements-yolo.txt`（torch 和 torchvision 是 NVIDIA 的 JetPack 6 / CUDA 12.6 版本，按地址和 SHA-256 固定）                           |
| BeingBeyond D1 EDU SDK 0.2.0（MIT）  | 由 `scripts/fetch_sdk.sh` 从 [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx) 下载，固定到提交 `e6e75b6` 并做 SHA-256 校验；不进仓库                      |

下载直连 GitHub 和 Hub，认通用的 `HTTPS_PROXY` 环境变量。SDK 文件和权重缓存在 `~/.cache/robonix/assets`，之后的构建会复用。

想用自己的推理环境，把 `D1_YOLO_PYTHON` 设为它的解释器，构建时就会跳过 `rbnx-build/yolo-venv`。包内环境建不出来时（例如换了 JetPack 或 CUDA 版本），构建打印警告并继续，检测在首次使用时报告环境缺失。

## 构建与运行

- aarch64 Linux 主机，Python 3.10，`uv` 在 `PATH` 上，并已安装 Robonix、注册本源码树（`rbnx setup`）。SDK 只提供 cp310 aarch64 wheel，换到其他主机上构建会直接报错。
- `scripts/build.sh` 用 `python3.10` 创建环境；可用 `CUBE_GRASP_PYTHON` 指定另一个 3.10 解释器。

```bash
bash scripts/build.sh      # 下载 SDK 和权重、创建两个环境、生成 MCP 和 gRPC 绑定、编译和导入检查
bash scripts/start.sh      # 需要运行中的 Atlas；通常由部署清单经 rbnx boot 启动
rbnx caps -v | grep cube_grasp
```

## 目录结构

```text
package_manifest.yaml   config.spec   requirements.txt   requirements-yolo.txt
CAPABILITY.md   README.md   README_zh.md
capabilities/            # 六个工具契约（skill/cube_grasp/*）以及技能调用的原语的 IDL
core/                    # 内置的标定与运动学模块（见 core/README.md）
models/                  # 本机的标定与操作记录（见 models/README.md）
scripts/{build.sh, start.sh, fetch_sdk.sh, fetch_assets.sh}
cube_grasp/              # 技能的 Python 包
├── main.py              # MCP 入口、配置解析、后端装配
├── runtime.py           # 任务编排（分阶段 + 自动）
├── auto_actions.py  cycle_controller.py  cycle_actions.py
├── device_lock.py  recover_lock.py
├── robot/               # 原语 RPC、机械臂/手执行、反馈
└── vision/              # 检测与实时画面
```

## 安全

- 运动前先做只读检查（`detect` / `verify`）；命令下发不等于到位，闭手或触觉接触不等于抓牢。
- 对准参数只在桌面中间一个位置校准过；目标离该位置越远，落点偏差越大——抓取前用 `detect`/`verify` 复核。
- 没有碰撞规划，也没有桌面接触检测；运动期间必须有人在场，并有可用的真实停止手段。

## 许可证

MulanPSL-2.0
