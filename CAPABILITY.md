---
description: Detect cubes with the head camera and grasp and place them with the D1 arm and hand; grasp_cube picks the cube up and puts it back at its original position in one call.
---

# cube_grasp — 方块检测与抓取（D1 EDU）

用头部左眼相机检测桌面方块，经标定换算到基座系坐标，驱动 D1 头臂和六轴灵巧手完成方块的抓取与放置。技能暴露 6 个 MCP 工具，每个工具一个能力契约，直接按工具名调用。

对准参数只在桌面中间一个位置校准过；目标偏离该位置越远，落点偏差越大。抓取前应先用 `detect`/`verify` 复核目标位置，结果不确定时不要执行运动。

`grasp_cube` / `pick_cube` / `show_cubes` 会自己把头部转到观察视角（刚启动后头部在初始位置，也能直接调用）；`detect` 和 `verify` 不转头，要求头部已在视角内，否则返回 `unknown`（`head outside calibration view`），此时改用 `show_cubes`。

## 工具一览

| 工具 | 作用 | 运动 |
|---|---|---|
| `grasp_cube` | 转到观察视角 → 检测 → 抓取 → 放回原位 → 退回，一次完成。**chat 默认入口** | 是（头 + 臂） |
| `pick_cube` | 抓起并保持 holding，不放下（先转头） | 是 |
| `place_cube` | 把 `pick_cube` 抓着的方块放回原位并退回，完成后释放设备 | 是 |
| `detect` | 列出画面里全部方块的位置和朝向 | 否 |
| `verify` | 重拍一张，判断某位置附近有没有方块 | 否 |
| `show_cubes` | **"打开摄像头识别方块"用这个**：转到观察视角，在机器人桌面弹出实时画面（相机图像 + 每个方块的框和基座系坐标） | 只有头部转 |

## 请求与响应

每个工具有独立的请求消息；响应统一为：

| 响应字段 | 说明 |
|---|---|
| `task_id` / `stage` | 任务号与当前阶段（`blocked` 表示该次调用失败） |
| `result` | `detected` / `verified` / `not_verified` / `complete_unverified` / `viewing` / `unknown` / `unavailable` 等 |
| `reason` | 结果说明或失败原因 |
| `detail_json` | JSON：检测列表、候选预览、失败时的实测数据 |

请求字段：

| 工具 | 请求字段 |
|---|---|
| `grasp_cube` | `task_id` 可留空（自动生成并返回） |
| `pick_cube` | `task_id` 可留空；需要放回时用返回的 `task_id` 调 `place_cube` |
| `place_cube` | `task_id` = 该次 pick 返回的任务号 |
| `detect` / `show_cubes` | 无字段 |
| `verify` | `position_xy`（"x,y"，基座系米，全角逗号可）、`expect_present`（bool）、`match_radius_m`（可空，默认 0.05） |

## 各工具说明

### `grasp_cube` — 一句话抓取（chat 默认用这个）

**`task_id` 留空，一次调用完成。** 技能自己检测方块、抓起、放回原位、手臂退回抓取前的位置，让出相机视野。

调用前确认：

- 桌面上只有**一个**方块（多于一个会拒绝，不会猜抓哪个）。
- 手臂可达范围内没有人、没有怕碰的物品——没有碰撞检测。
- 有人看着机器人。结果 `unknown` 时必须有人到场检查后才能再调用。

返回：

| `result` | 含义 | 下一步 |
|---|---|---|
| `complete_unverified` | 每个阶段都已下发并过了到位检查 | 向用户报告完成；是否真抓牢、真放下未经证实，请用户确认 |
| `unknown` + `stage=blocked` | 某阶段失败，状态不确定 | **停止，不要再调用任何动作**；把 `reason` 和 `detail_json` 里的 `failure` 原样告诉用户，由人到现场处理 |
| 其他 `unknown` | 请求被拒绝或出错（见 `reason`，如方块数不对、头部偏离视角） | 把 `reason` 告诉用户；属于现场条件的问题，处理后可重试 |
| `unavailable` | 技能的设备开关未打开 | 告诉用户需要现场开启 |

### `show_cubes` — 打开摄像头识别方块

用户说"打开摄像头识别方块 / 看看方块在哪"时调用。技能先把头部转到观察视角（已在视角内则不转），然后打开实时画面并**立即返回**：`result=viewing`，`detail_json` 是第一帧的检测结果（同 `detect`），另带 `head`（`already at the calibration view` 或 `turned to the calibration view`）和 `note`。

向用户报告：画面已在机器人桌面打开、当前看到几个方块及各自坐标（米，基座系）。**不要在抓取前或抓取中关画面**：抓取全程画面保持打开（它只读相机，不干预运动），用户就在这个窗口里看机械臂靠近、下探、闭手和放回。画面运行期间可以调用 `detect` 和任何抓取动作。头部被转离视角时画面会提示 `head outside calibration view` 且不显示坐标。

### `detect`

只拍一张照片并计算，不动机器人、不取设备锁。返回 `detail_json`：

```json
{"count": 1,
 "cubes": [{"pixel_xy": [446.9, 183.8], "confidence": 0.95,
            "position_xyz_m": [0.27, -0.05, 0.137],
            "z_source": "calibrated_table_plane",
            "yaw_deg": 12.3, "yaw_offset_deg": -3.4}],
 "reference_yaw_deg": 15.7,
 "frame_time_unix_s": 1760000000.0, "note": "..."}
```

- `position_xyz_m`：方块中心在**标定桌面平面**上的基座系坐标（米），z 是桌面高度，不是方块顶面；因为不含高度修正，它比实际抓取点靠后约 2–3 cm。想预判抓取位置用 `pick_cube`/`grasp_cube` 返回预览里的 `hover_xyz_m`。
- `yaw_deg`：方块棱边相对基座 X 轴的角度（0–90°，正方形每 90° 重复一次）。
- `yaw_offset_deg`：相对"对准时方块朝向"转了多少度（−45–45°）。手的闭合方向是固定的，这个数越大越可能只夹到棱边；多少度以内可靠尚未测定。
- 按置信度从高到低排列；没检测到时 `cubes` 为空列表，不报错。
- 需要头部在标定视角（偏差 ≤1°），否则 `result=unknown`，`reason` 为 `head outside calibration view`。

### `verify`

参数：`position_xy`（基座系 "x,y"，米）、`expect_present`（true = 应该有方块，如放回后；false = 应该没有，如抓走后）、`match_radius_m`（可选，默认 0.05）。重新检测并判断该位置附近有没有方块。只是一张照片的视觉复核，不是抓牢证明，也看不到相机视野之外。

### `pick_cube` / `place_cube`

需要"抓起来先拿着"时用这两个代替 `grasp_cube`：

1. `pick_cube`（`task_id` 留空）→ 记下返回的 `task_id`。阶段：接近 → 下探 → 闭手 → 抬升。
2. `place_cube`（用刚才的 `task_id`）→ 放回 → 张手 → 抬升 → 退回。成功后自动断开连接。

`pick_cube` 之后设备立即释放（调用级锁），会话保留等待 `place_cube`。需要放回时用同一 `task_id` 调 `place_cube`——它只会放回本次 `pick_cube` 记录的位置，不能指定新位置；place 完成或失败后会话结束。再次调用 `pick_cube` 会接管会话（上一个方块可能仍被握着，由调用方决定是否需要先 `place_cube`）。技能进程重启后之前的 pick 会话失效。

## 设备锁与失败

设备锁是**调用级**的机械臂控制权限：每次运动调用开始时获取，调用结束（成功或失败）立即释放；调用之间不持有。失败时本次响应仍带 `failure` 实测证据，下一次调用可以立即开始——但**先根据失败原因确认现场安全，再决定是否重试**。只有技能进程在执行中崩溃（锁标记残留）才需要现场 `python -m cube_grasp.recover_lock` 人工清除。

## 失败时的实测数据

任何阶段失败（下发异常或到位检查超时）会使该次调用以 `blocked` 结束，`detail_json` 里带 `failure`：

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

`arm` 段（手臂阶段）把实测和该阶段目标放在一起：`position_error_mm` 是手腕离目标多远，`joint_tracking_error_deg` 是每个关节"下发的角度减实测角度"，`model_sag_mm` 是该位置模型估计的下沉量。`hand` 段（`close`/`release` 阶段）是手指实测位置、目标和最大偏差。读不到的项目会写成 `{"error": "..."}`。

向用户报告失败时把 `stage`、`position_error_mm` 和 `reason` 一起说出来。

## 错误与互斥

- `task_id` 为空（需要时）、已用过，或与进行中的任务冲突 → 拒绝。
- 检测到的方块不是恰好一个 → `pick_cube`/`grasp_cube` 拒绝并释放设备，该次任务号作废。
- 运动调用进行中调用 `detect`/`verify` → 拒绝（`motion task active`）。
- `pick_cube` 完成后再调 `pick_cube`/`grasp_cube` → 允许，新任务接管旧会话（上一个方块可能仍被握着；如需放回先用旧 `task_id` 调 `place_cube`）。
- 运动调用执行中停用技能会被拒绝；调用之间停用是允许的。

## 硬件边界

- **没有通用碰撞检测、桌面净空检测或软件急停。**
- 当前检测模型只针对红色方块训练；其他颜色的方块不在识别范围内。
- **下发成功 ≠ 到位；闭手 ≠ 抓牢。** `complete_unverified` 表示逐阶段到位检查通过，抓持与释放本身未经证实。
- 检测位置在标定采样区外属于外推，精度未知。
- 头部反馈时间是程序取得反馈的时间；手部反馈可能是缓存的。
- 技能加载时核对标定、对准偏移与手型记录的指纹，以及部署 URDF 的文件哈希和相机设备路径，不匹配即拒绝。

前置环境：`D1_GRASP_LIVE=1`（设备总开关）、`D1_EDU_URDF`、`D1_CAMERA_DEVICE` 与部署一致；包内标定 `models/handeye_calib.npz` 及配套对准偏移、手型记录（可用配置或 `D1_EDU_CALIB` 等环境变量覆盖）；YOLO 权重由本包 build.sh 从 GitHub Release 下载到 `models/best.pt`（`D1_YOLO_WEIGHTS` 可覆盖），推理环境需装有 ultralytics（`D1_YOLO_PYTHON` 指定解释器，worker 与检测逻辑已随包 `core/yolo_worker/`）；设备锁 `~/d1_edu_deploy/d1_grasp.lock`。

## 分阶段人工确认流程（仅现场终端，不经 MCP 暴露）

`warmup` → `prepare`（返回候选令牌，确认窗口 ≤20 s）→ `confirm` → `approach` → `descend` → `close` → `lift` → `place` → `release` → `finish`，每步需在技能进程的终端输入 `APPROVE <action>`。Robonix 托管启动的技能进程没有终端，该流程按设计返回 `unavailable`。此流程保持跨步持有设备锁直到 `finish`。
