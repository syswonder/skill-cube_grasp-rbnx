# core — 内置的抓取与运动学模块

_[English](./README.md)_

本目录收入技能运行所依赖的、经台面标定验证的抓取/运动学模块 （`cube_grasp/main.py` 把本目录加入 `sys.path` 并导入 `d1_one_space_stage7`）。 **删除或修改这些文件会直接改变机器人的运动行为**——检测→IK→规划→执行→反馈 整条链路都经过它们。

| 模块                                                        | 运行时作用                                                                                                   |
| ----------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `red_cube_stage7_descent_diagnostic.py`                     | 抓取运动核心：路径规划（`goto_plan`/`vertical_plan`）、重力下垂补偿、到位检查——以 `legacy.motion` 被大量调用 |
| `edu_arm.py`                                                | EDU SDK 运动学封装：URDF 加载、FK/IK 模型（model()）、关节限位                                               |
| `preparation.py`                                            | 数值 IK、抬升/转腕准备路径预检                                                                               |
| `d1_one_space_stage7.py`                                    | 抓取主流程：带 SHA-256 指纹校验地加载标定/对准偏移/手型记录，计算抓取目标                                    |
| `geometry.py`                                               | 手眼单应加载、像素→基座投影                                                                                  |
| `calibrate_handeye.py`                                      | 从环境变量读取设备路径（`D1_ARM_DEVICE` / `D1_CAMERA_DEVICE`），以及标定入口                                 |
| `hand_saved_pose_custom.py` / `hand_pose_step.py`           | 抓取手型定义、过渡与 CAN 检查                                                                                |
| `offline_pixel_map.py` / `test_click_goto.py` / `camera.py` | 像素映射、悬停验证、相机采集（被上述模块引用）                                                               |
| `yolo_worker/`                                              | 由 `yolo_python` 运行的单帧 YOLO worker 及共用的绘制代码                                                     |

`cube_grasp` 代码里的 `legacy` 参数名指的就是这批模块（以 `import d1_one_space_stage7 as legacy` 导入）：它们是项目上一代的独立脚本， 收进来使技能自包含。这些模块加载的数据在 [`../models/`](../models/README.md)。

与原始独立脚本相比，只改了路径常量，使它不再依赖某位开发者的主目录： 设备路径从环境变量读取；推理解释器取 `D1_YOLO_PYTHON`（未设则用当前解释器）， worker 用包内的 `yolo_worker/`；默认记录用 `../models/` 里的随包副本。新录制的 记录仍写到 `~/yolo_obb_demo/`。

## 许可证

MulanPSL-2.0
