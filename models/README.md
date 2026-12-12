# cube_grasp models

本目录存放技能运行所需的机器人标定与操作记录。这些文件绑定某一台机器人（相机安装、桌面高度、操作员手势），换机器人或重新安装相机后必须重新标定/录制，不能沿用。

## 随包文件（本机器人数据）

| 文件 | 是什么 | 怎么来的 |
| --- | --- | --- |
| `handeye_calib.npz` | 手眼标定：相机→基座单应、保存头角、记录平面 | 在本机上用棋盘格采点标定生成 |
| `handeye_calib.head.json` | 标定时保存的头 yaw/pitch | 标定工具随 npz 输出 |
| `grasp_offsets/20261130_165328_503503.json` | 操作员对准偏移记录（内嵌 npz 的 SHA-256 指纹） | 抓取脚本 P 键保存；指纹不匹配会被拒绝 |
| `hand_pose_records/20261130_144106_345087.json` | 抓取手型（六轴归一化 [0,1]） | 现场录制 |

`handeye_calib.npz` 记录的平面即标定时的桌面；相机重新安装、桌面高度变化或换用其他标定文件后，两个 json 记录须在本机重新录制。

## YOLO OBB 权重——随 Release 分发，构建时自动下载

`best.pt`（YOLO-OBB 方块检测权重，约 113 MB）不进 git（`.gitignore` 排除，且超过
GitHub 100 MB 推送限制），随本仓的 GitHub Release（tag `weights-v1`）分发：

- `scripts/build.sh` 在构建时检查 `models/best.pt`，缺失则从 Release 下载，
  并校验 SHA-256（`fd5b27fe…4d73`）；已存在的文件同样校验。换用其他权重时设
  `D1_YOLO_WEIGHTS_URL` 指向对应 Release asset。
- 运行时权重路径由实例配置 `yolo_weights`（环境变量 `D1_YOLO_WEIGHTS`）指定，
  默认即本目录的 `best.pt`；worker 脚本已随包（`core/yolo_worker/`）。
- 推理环境（ultralytics/torch）不随包分发：实例配置 `yolo_python`
  （环境变量 `D1_YOLO_PYTHON`）指向本机装有 ultralytics 的 Python 解释器
  （默认 `~/yolo_obb_demo/venv/bin/python`），设备默认 GPU 0（`D1_YOLO_DEVICE` 可覆盖）。
