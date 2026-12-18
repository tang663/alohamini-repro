# reference/packages/ 用户本机源码包（2026-12-18 收到）

来源：用户上传的 `my_robot_control.zip`、`robot_agent.zip`、`robot_agent_aliyun_独立目录.zip`。
解压时已剔除：`venv/`、`__pycache__/`、`*.pyc`、`.env`、数据集图片/标签、训练输出与 `*.pt` 权重、调试截图。

## my_robot_control/（蓝方块抓取，PC）

ROS 2 功能包，原始位置 `~/alohamini_ros2/src/my_robot_control/`（或 `~/ros2_ws/src/`）。

- `package.xml`、`setup.py`、`CMakeLists.txt`（同时含 ament_python 与 ament_cmake 内容；`setup.py` 的 `data_files` 引用了 `resource/my_robot_control`，压缩包里没有 `resource/` 目录，编译前需补齐：`mkdir -p resource && touch resource/my_robot_control`）
- `launch/hardware_execution.launch.py`：本包自带的硬件执行 launch
- `my_robot_control/`：
  - 核心：`hardware_control.py`、`move_lift.py`、`move_to_pose.py`、`move_to_pose_full.py`
  - 视觉/升降：`move_lift_with_vision.py`、`_2.py`、`_3.py`、`_4.py`、`_5.py`（**最终版以这个包里的为准**；`robot_agent/` 与语音版另有副本）
  - 底盘/推椅子：`push_chair_with_zmq.py`、`push_chair_with_camera.py`、`push_chair_safe.py`、`push_chair_final.py`
  - 调试与工具：`debug_viewer.py`、`debug_viewer_nogui.py`、`zmq_camera_viewer.py`、`zmq_camera_client.py`、`zmq_test_v2.py`、`zmq_test_no_gui.py`、`test_blue_debug.py`、`test_zmq_stream.py`
  - 数据与检测：`detect_3d.py`、`capture_images.py`、`split_data.py`、`go50.py`
- `scripts/moveit2_python_control.py`、`src/wave_arm.cpp`、`src/test_single_joint.cpp`

未收录（体积大或非源码）：`datasets/`、`runs/`、`weights/`、`yolov8n.pt`、`detection_debug/`、`imagedataset/`。如需训练/复现 YOLO，请单独向用户索取 `best.pt` 与 `data.yaml`。

## robot_agent/（DeepSeek 版语音，PC `~/robot_agent/`）

完整最终版（比对话里导出的更新）：`voice_agent.py`、`llm_planner.py`、`dsl_validator.py`、`executor_ros.py`（含 `PICK_BOTTLE` 子进程调用）、`remote_audio.py`、`raise_arms_action.py`、`move_lift_with_vision_5.py`、`debug_viewer.py`、`dsl_config.py`、`executor.py`、`capture_hand_eye_zmq.py`、`solve_hand_eye_zmq.py`。

**未收录**：`.env`（里面是明文 `sk-...` Key，已丢弃；请到 DeepSeek 控制台吊销重建，使用 `export DEEPSEEK_API_KEY=...` 或自建 `.env`）。

## robot_agent_aliyun/（阿里云百炼版语音，PC `~/robot_agent_aliyun_独立目录/robot_agent_aliyun/`）

最终在 AlohaMini 2edu 上跑通的版本：

- `voice_agent.py`：移除 FunASR/speech_recognition；STT 调 `aliyun_speech.asr()`，TTS 调 `aliyun_speech.tts()` + `remote_audio.play_wav_on_pi()`；含“举手臂”关键词直连 `ARM_RAISE_KEYWORDS`（举双手/举手/手臂抬起来/抬起手臂/手臂举起来/胳膊抬/举起手臂/把手举起来/双手举起/raise arms）
- 新增 `aliyun_speech.py`：Qwen3-ASR-Flash + CosyVoice 封装，读取 `.env` 的 `DASHSCOPE_API_KEY`（或环境变量）
- `llm_planner.py`：改为百炼 OpenAI 兼容接口 `https://dashscope.aliyuncs.com/compatible-mode/v1`，模型 `qwen-plus`
- `remote_audio.py`：新增 `play_wav_on_pi()`（scp wav → 树莓派 `aplay -q /home/pi5/say.wav`）
- `requirements.txt`：`openai>=1.30.0`、`requests>=2.25.0`
- `修改说明.md`：原作者的改动说明（含 param 可调项）
- 其它：`dsl_validator.py`、`executor_ros.py`、`raise_arms_action.py`、`move_lift_with_vision_5.py`、`debug_viewer.py` 等与 DeepSeek 版同源

**使用前**：在同目录新建 `.env`，写 `DASHSCOPE_API_KEY=<你的阿里云百炼Key>`；`.env` 不入库。**未收录** `venv/`。

## 仍未收到的（可选）

- 旧版 `alohamini-framework` 改过的 `camera.py` / `cli.py` / `startup.py`（新版上游已原生支持 D435i，可不传）
- `~/Alohamini/ros2_ws/src/grasp/grasp_moveit_right.py` 的本地最终版（对话里已有两个完整版）
- `best.pt` / 数据集 / 标定结果文件（`camera_calibration_pc.npz`、`hand_eye_matrix.txt/.npy`）