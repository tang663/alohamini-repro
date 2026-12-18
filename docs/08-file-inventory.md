# 08 文件来源清单（已找到 / 已收到 / 仍缺）

核对范围：3 个上游仓库（2026-12-18 拉取）、5 段 DeepSeek 分享对话、用户提供的 `语音控制手臂抬起_完整流程.md`，以及 2026-12-18 上传的三个本机压缩包（`my_robot_control.zip`、`robot_agent.zip`、`robot_agent_aliyun_独立目录.zip`）。

## 1. 上游仓库里有的

| 文件 | 位置 / 说明 |
|---|---|
| `camera.py` | `alohamini-framework/src/alohamini/hardware/camera.py`。**新版已原生支持 RealSense**（配套 `src/alohamini/hardware/realsense.py`）：`--cameras forward_d435i --realsense-serial <SN> --realsense-depth`。当年手工改的版本不在仓库/对话里（只有片段，旧版改法见 `docs/06` 第 2 节） |
| `cli.py` | `alohamini-framework/src/alohamini/cli.py`（已内置 `--realsense-serial` / `--realsense-depth` / `--rgbd-fps` / `--realsense-imu` 参数与校验） |
| `startup.py` | `alohamini-framework/src/alohamini/runtime/startup.py` |

## 2. 从对话导出、已在 `reference/` 的

- `reference/dart/grasp_moveit_right.py`、`grasp_moveit_right_pymoveit2.py`
- `reference/dart/detect_3d_realsense.py`
- `reference/calibration/capture_hand_eye.py`、`calculate_hand_eye.py`
- `reference/voice/`：`voice_agent.py`、`llm_planner.py`、`dsl_validator.py`、`remote_audio.py`、`raise_arms_action.py`、`move_lift_with_vision_5.py`、`executor_ros.py`（早期版）、`语音控制手臂抬起_完整流程.md`
- `reference/raspberrypi/`：`simple_image_server.py`、`pi_audio_io.py`

## 3. 你上传后已补齐的（`reference/packages/`）

| 目录 | 内容 | 说明 |
|---|---|---|
| `reference/packages/my_robot_control/` | 整个 ROS 2 功能包源码（33 个文件）：`hardware_control.py`、`move_lift.py`、`move_lift_with_vision{,_2,_3,_4,_5}.py`、`move_to_pose*.py`、`push_chair_*.py`、`debug_viewer*.py`、`zmq_*`、`launch/hardware_execution.launch.py`、`scripts/`、`src/`、`setup.py` 等 | 已剔除 `datasets/`、`runs/`、`weights/`、`*.pt`、`detection_debug/`、`venv/`、`__pycache__/`。**缺 `resource/my_robot_control` 文件**（`setup.py` 引用了它），编译前需创建 |
| `reference/packages/robot_agent/` | DeepSeek 版最终代码：`voice_agent.py`、`llm_planner.py`、`dsl_validator.py`、`executor_ros.py`（含 `PICK_BOTTLE`）、`remote_audio.py`、`raise_arms_action.py`、`move_lift_with_vision_5.py`、`debug_viewer.py`、`dsl_config.py`、`executor.py`、`capture_hand_eye_zmq.py`、`solve_hand_eye_zmq.py` | 未收录 `.env`（内含明文 `sk-...` Key，已丢弃；请在 DeepSeek 控制台吊销并重建） |
| `reference/packages/robot_agent_aliyun/` | 阿里云百炼版最终代码：`voice_agent.py`（含 `ARM_RAISE_KEYWORDS` 关键词直连）、`aliyun_speech.py`、`llm_planner.py`（qwen-plus）、`remote_audio.py`（`play_wav_on_pi`）、`dsl_validator.py`、`executor_ros.py`、`raise_arms_action.py`、`move_lift_with_vision_5.py`、`debug_viewer.py`、`requirements.txt`、`修改说明.md` | 未收录 `.env` 与 `venv/`；使用前在同目录建 `.env` 写 `DASHSCOPE_API_KEY=...` |

细节见 `reference/packages/README.md`。

## 4. 仍然没有的（可选，不影响复现主流程）

| 文件 | 在哪台机器 | 用途 |
|---|---|---|
| 旧版改过的 `camera.py` / `cli.py` / `startup.py` | 树莓派 `~/Alohamini/src/alohamini/...` | 只有当你还停留在 2026-11 旧版、且想原样复现手工 RealSense 补丁时才需要；新版上游已原生支持，可不传 |
| `~/Alohamini/ros2_ws/src/grasp/` 本地最终版 | PC | 对话里已有两个完整版本；若你本机改过偏移参数（`OFFSET_X/Y` 等），以本机为准 |
| `best.pt`、`datasets/`、`data.yaml` | 树莓派 / PC | YOLO 飞镖权重与数据集；体积大，适合放网盘或单独保存，不入 git |
| `camera_calibration_pc.npz`、`hand_eye_matrix.txt/.npy` | PC / 树莓派 | 标定结果；含现场参数，确认不涉密再传 |

## 5. 安全提醒

- `robot_agent.zip` 里的 `.env` 包含明文 DeepSeek `sk-...` Key，上传过程已暴露；**请到 <https://platform.deepseek.com/api_keys> 吊销旧 Key 并重新生成**。
- 阿里云百炼版使用 `DASHSCOPE_API_KEY`，同样只放本机 `.env` 或环境变量，泄露后到百炼控制台删除重建。