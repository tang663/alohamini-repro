# AlohaMini 复现手册（蓝方块抓取 / 语音控制 / 飞镖自主抓取）

面向想在这台 AlohaMini（蓝方块抓取与飞镖自主抓取在 2 Pro 上，语音控制当时在 2edu 上）上把三条任务线重新跑起来的人。
内容来自 5 段 DeepSeek 对话记录和 3 个仓库的实际代码结构整理；**所有 IP、序列号、标定矩阵、关节角、像素目标都是当时现场的值，照搬前必须换成你自己的**。

> 阅读顺序建议：`01 系统与仓库` → `02 环境搭建` → `03 标定` → 按任务看 `04 / 05 / 06` → 出问题查 `07`。
> `reference/` 下是参考脚本，可直接作为起点；其中 `reference/dart/grasp_moveit_right.py` 为 2026-12-19 用户选定的实机最终版，其余脚本仍建议先核对再上机。

## 三条任务线与两套软件栈

| 任务 | 树莓派端 | PC 端 | 详细文档 |
|---|---|---|---|
| 蓝色方块抓取（升降 + 底盘视觉对准 + 夹取） | `liyiteng/lerobot_alohamini` 的 `alohamini_host`，加自写 ZMQ 图像服务 | `annncatto/alohamini_ros2`（ROS 2 Humble + MoveIt + bridge）+ `my_robot_control` | [docs/04-blue-cube-grasp.md](docs/04-blue-cube-grasp.md) |
| 语音控制（"举双手""拿酒瓶/方块"） | 同上，另外负责麦克风 `arecord` 与喇叭 `aplay` | `~/robot_agent`（DeepSeek 规划 → DSL → 子进程调视觉/举臂脚本） | [docs/05-voice-control.md](docs/05-voice-control.md) |
| 飞镖自主抓取（RealSense + YOLO + 手眼 + MoveIt） | `AlohaMini/alohamini-framework` 的 `alohamini host`（改 `camera.py` 接 D435i）+ `detect_3d_realsense.py` | `alohamini-framework` 的 ROS 2 栈 + `grasp_moveit_right.py` | [docs/06-dart-grasp.md](docs/06-dart-grasp.md) |

**硬件需求**

| 任务 | 摄像头 | 麦克风 |
|---|---|---|
| 蓝色方块抓取 | 只用原机 RGB 摄像头 | 不需要 |
| 语音控制 | 原机 RGB 摄像头 | **外接麦克风**（接树莓派） |
| 飞镖自主抓取 | **RealSense 摄像头（D435i）** | 不需要 |

**机型说明**：语音控制当时在 **AlohaMini 2edu** 上运行（Host 参数 `--robot_model alohamini2edu`）；蓝色方块抓取与飞镖自主抓取在 **AlohaMini 2 Pro** 上运行（`--robot_model alohamini2pro`）。如果机器型号不同，按实际型号替换参数。

## 目录

- [docs/01-architecture.md](docs/01-architecture.md) — 硬件拓扑、两套栈的关系、端口与服务一览
- [docs/02-environment.md](docs/02-environment.md) — 树莓派 / PC 环境搭建，Python 3.10 与 3.12 隔离规则
- [docs/03-calibration.md](docs/03-calibration.md) — 相机内参（ChArUco）与手眼标定完整步骤
- [docs/04-blue-cube-grasp.md](docs/04-blue-cube-grasp.md) — 蓝色方块抓取复现手册
- [docs/05-voice-control.md](docs/05-voice-control.md) — 语音控制复现手册
- [docs/06-dart-grasp.md](docs/06-dart-grasp.md) — 飞镖自主抓取复现手册
- [docs/07-troubleshooting.md](docs/07-troubleshooting.md) — 排错手册（按报错关键字查）
- [docs/08-file-inventory.md](docs/08-file-inventory.md) — 文件来源清单：哪些已找到、哪些需要从本机补齐
- [reference/](reference/README.md) — 从对话导出的参考脚本清单

## 仓库来源

| 仓库 | 用途 | 本项目对应栈 |
|---|---|---|
| <https://github.com/liyiteng/lerobot_alohamini> | 基于 LeRobot 的硬件运行时，树莓派 Host 独占舵机串口与执行 | 蓝方块 + 语音（树莓派） |
| <https://github.com/annncatto/alohamini_ros2> | ROS 2 Humble 描述 / TF / MoveIt / bridge / 标定 | 蓝方块 + 语音（PC） |
| <https://github.com/AlohaMini/alohamini-framework> | 官方一体化平台（Host + PC CLI + 自带 ROS 2 栈） | 飞镖自主抓取（树莓派 + PC） |

## 版本与状态说明

- 文档整理日期：2026-12-18（2026-12-19 更新飞镖抓取最终版）。仓库内容按 `main` 分支核对（`alohamini-framework` 最新提交 `e0e5c20`，`lerobot_alohamini` `92b05d1`，`alohamini_ros2` `8bd733c`）。
- 对话过程中的临时补丁（`camera.py`、`cli.py`、`startup.py`、`my_robot_control`、`robot_agent`、`grasp_moveit_right.py` 等）**不在上游仓库里**，需要按本手册手工应用或直接使用 `reference/` 的版本。
  - 2026-12-18 复核：当前 `alohamini-framework` 已原生支持 D435i（`--cameras forward_d435i --realsense-serial <SN>`、`--realsense-depth`），新版本不需要再手工改 `camera.py`；旧版本的改法见 06。
  - 文件逐一核对结果见 [docs/08-file-inventory.md](docs/08-file-inventory.md)；用户本机上传的三个完整源码包已整理到 `reference/packages/`（`my_robot_control`、`robot_agent`、`robot_agent_aliyun`）。
- 飞镖抓取已在实机调通竖直抓取、预抓取 5 cm + 垂直下落、夹爪开合与桌面防撞；`reference/dart/grasp_moveit_right.py` 为最终主用版（`OFFSET_X=0.07`、`OFFSET_Y=0.04`、`GRASP_TCP_Z=0.070`）。注意竖直抓取的角度限制较大（姿态容差约 17°、可达半径约 0.28 m），**飞镖必须放在靠近机器人本体的桌面位置**，细节与剩余标定项见 `docs/06-dart-grasp.md`。

## 安全须知

1. **上电与回零**：`alohamini` Host 启动会使能舵机并执行升降触底回零；先支撑双臂，清空升降下方空间。
2. **运动前先使能**：ROS 端必须先调用 `command_enable`，否则规划能成功但不会执行。
3. **API Key**：语音系统的 DeepSeek Key 曾在公开分享对话中明文出现，**复现前请吊销旧 Key 并重新生成**，改为环境变量读取，不要写进脚本。