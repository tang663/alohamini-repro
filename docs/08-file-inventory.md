# 08 文件来源清单（已找到 / 待本机补齐）

核对范围：3 个上游仓库（2026-12-18 拉取）、5 段 DeepSeek 分享对话、用户提供的 `语音控制手臂抬起_完整流程.md`。
GitHub 账号 `tang663` 目前公开仓库只有 `tang`，没有上述自定义文件。

## 1. 已经找到的

| 文件 | 在哪里 / 状态 |
|---|---|
| `camera.py` | 上游 `alohamini-framework/src/alohamini/hardware/camera.py`。**新版已原生支持 RealSense**（配套 `src/alohamini/hardware/realsense.py`），Host 直接 `--cameras forward_d435i --realsense-serial <SN> --realsense-depth`；当时手工改的完整文件不在仓库里，只有对话里的片段（改法见 `docs/06` 第 2 节） |
| `cli.py` | 上游 `alohamini-framework/src/alohamini/cli.py`（新版已内置 `--realsense-serial` / `--realsense-depth` / `--rgbd-fps` / `--realsense-imu` 参数与校验） |
| `startup.py` | 上游 `alohamini-framework/src/alohamini/runtime/startup.py`（对话里改它的目的也是补 RealSense 序列号；新版不需要） |
| `grasp_moveit_right.py` | 找到 2 个完整版本：`reference/dart/grasp_moveit_right.py`（原生 `/move_action`）、`reference/dart/grasp_moveit_right_pymoveit2.py` |
| `detect_3d_realsense.py` | 找到完整版：`reference/dart/detect_3d_realsense.py`（需按 `docs/03` 打坐标映射与 Z 补偿补丁） |
| `voice_agent.py` / `llm_planner.py` / `dsl_validator.py` / `remote_audio.py` / `raise_arms_action.py` / `move_lift_with_vision_5.py` | 找到（DeepSeek 版，`reference/voice/`） |
| `executor_ros.py` | 找到早期完整版：`reference/voice/executor_ros.py`；后续在对话里改过 `_pick_bottle`、`_raise_arms`（改为 `subprocess.run` 调脚本），但没有一次给出最终完整文件，需用本机版本覆盖 |
| `pi_audio_io.py` | 找到：`reference/raspberrypi/pi_audio_io.py`（早期 espeak 管道版；若你本机改过用 edge-tts 文件播放，以本机为准） |
| `simple_image_server.py` | 找到：`reference/raspberrypi/simple_image_server.py` |
| `capture_hand_eye.py` / `calculate_hand_eye.py` | 找到：`reference/calibration/` |
| 语音控制阿里云版完整流程 | 用户提供的 `reference/voice/语音控制手臂抬起_完整流程.md`（4 终端、排障表、参数备忘） |

## 2. 找不到、需要你从本机导出的

按优先级排列。**导出前删掉 `.env` 里的真实 Key**，压缩包里不要带 `.env`、`__pycache__`、`*.pyc`。

| # | 文件 / 目录 | 在哪台机器 | 为什么需要 |
|---|---|---|---|
| 1 | `~/alohamini_ros2/src/my_robot_control/` 整个包（或你实际安装位置下的 `my_robot_control`，如 `~/ros2_ws/src/my_robot_control`） | PC | 蓝方块任务的核心自建包：`hardware_control.py`、`move_lift.py`、`move_lift_via_moveit.py`、`move_lift_with_vision*.py`、`push_chair_with_zmq.py`、`debug_viewer*.py`、`zmq_camera_viewer.py`、`test_*.py`、`package.xml`、`setup.py` |
| 2 | `~/robot_agent/` 整个目录 | PC | DeepSeek 版语音：需要最终的 `executor_ros.py`、`voice_agent.py`、`llm_planner.py`、`dsl_validator.py`、`remote_audio.py` 及目录内其它脚本 |
| 3 | `~/robot_agent_aliyun_独立目录/robot_agent_aliyun/` 整个目录（去掉 `.env`） | PC | 最终在 2edu 上跑通的阿里云版：`voice_agent.py` 及配套文件 |
| 4 | 树莓派上旧的 `~/Alohamini/src/alohamini/hardware/camera.py`、`src/alohamini/cli.py`、`src/alohamini/runtime/startup.py` | 树莓派 | 如果你现在还在用 2026-11 的旧版且不想升级到原生 RealSense 版，需要当年改过的这三个文件；如果已经升级新版，可不传 |
| 5 | `~/Alohamini/ros2_ws/src/grasp/` 整个目录；`~/Alohamini/detection/` 里的 `best.pt`、数据集 `data.yaml`（可选） | PC / 树莓派 | 抓取脚本最终版与 YOLO 模型；`best.pt` 可能较大，可不入 git，只放网盘 |
| 6 | `~/hand_eye_forward/` 或 `camera_calibration_pc.npz`、`hand_eye_matrix.txt/.npy` | PC / 树莓派 | 标定结果文件（含现场参数，确认不涉密再传） |
| 7 | 其他你改过的文件：`start_camera_server.py`、`/etc/udev/rules.d/99-realsense-libusb.rules`、映射目录 `~/.config/alohamini/<PI_IP>` | 树莓派 / PC | 环境补丁，方便一次性复原 |

## 3. 打包命令（在自己机器上执行，然后上传压缩包）

PC 上（先确认 `my_robot_control` 的真实路径）：

```bash
cd ~
zip -r upload_pc.zip \
  robot_agent \
  robot_agent_aliyun_独立目录/robot_agent_aliyun \
  alohamini_ros2/src/my_robot_control \
  -x '*/.env' '*/__pycache__/*' '*.pyc' '*/.git/*'
```

树莓派上：

```bash
cd ~
zip -r upload_pi.zip \
  Alohamini/src/alohamini/hardware/camera.py \
  Alohamini/src/alohamini/cli.py \
  Alohamini/src/alohamini/runtime/startup.py \
  pi_audio_io.py simple_image_server.py \
  -x '*/__pycache__/*' '*.pyc'
```

上传后我会把文件放进 `reference/` 对应目录，并回填 `docs/04`、`docs/05`、`docs/06` 里“待补”的说明。