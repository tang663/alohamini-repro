# reference/ 参考脚本清单

这些脚本是从对话记录中导出的**最终/接近最终版本**，用于对照和起步。使用前注意：

- 路径（`/home/pi5/...`、`~/Alohamini/...`、`~/robot_agent/...`）、IP（`192.168.8.121`、`192.168.3.70`）、序列号、目标像素、关节角、偏移量都是当时现场值，**必须按你的设备修改**；
- 未在本次文档生成时上机验证；预算、标定矩阵、安全阈值（`MIN_SAFE_Z` 等）请先在低速/空载下确认；
- 代码风格与注释保留原样（含 emoji），仅去掉了对话里的 `cat > ... <<'PYEOF'` 与运行说明。

| 文件 | 对应对话消息 | 说明 |
|---|---|---|
| `voice/voice_agent.py` | pnwnw3 #161 | 语音助手主循环；依赖同目录 `dsl_validator.py`、`executor_ros.py`、`llm_planner.py`、`remote_audio.py` |
| `voice/llm_planner.py` | pnwnw3 #149 | DeepSeek 规划器 + `SYSTEM_PROMPT`（含 `PICK_BOTTLE`、`blue_block`） |
| `voice/dsl_validator.py` | pnwnw3 #73 | DSL 校验器 |
| `voice/executor_ros.py` | survey #139 | 执行器早期完整版（缺 `PICK_BOTTLE`，后续片段见 `docs/05`） |
| `voice/语音控制手臂抬起_完整流程.md` | 用户提供 | 阿里云百炼版（ASR/LLM/TTS）最终跑通流程，适用于 AlohaMini 2edu |
| `voice/remote_audio.py` | pnwnw3 #173 | SSH 远程 `arecord`（静音 1.5 s 停止）+ `aplay` 播报 |
| `voice/raise_arms_action.py` | pnwnw3 #169 | MoveIt 双臂并行举起到目标关节角 |
| `voice/move_lift_with_vision_5.py` | pnwnw3 #165 | 蓝方块视觉 + 底盘伺服 + 升降 + 右臂夹取（无 GUI 版本） |
| `calibration/capture_hand_eye.py` | p2ei6 #191 | 采集手眼样本（ZMQ 图 + TF 位姿，按 `s` 保存） |
| `calibration/calculate_hand_eye.py` | p2ei6 #109 | Tsai 法求解手眼矩阵，输出 `hand_eye_matrix.txt` |
| `dart/detect_3d_realsense.py` | wa554k #129 | 树莓派 YOLO + D435i + 手眼 → ZMQ PUB 5558（**需按 03/06 打坐标映射与 Z 补偿补丁**） |
| `dart/grasp_moveit_right.py` | wa554k #367 | PC 原生 `/move_action` 抓取（含 `right_gripper` 组） |
| `dart/grasp_moveit_right_pymoveit2.py` | wa554k #369 | PC pymoveit2 版本抓取 |
| `raspberrypi/simple_image_server.py` | pnwnw3 #131 | ZMQ 5556 极简图像服务（OpenCV 设备 6，REP 回 JPEG） |
| `raspberrypi/pi_audio_io.py` | pnwnw3 #69 | 树莓派端 base64 文本 → espeak 管道 → aplay 播放 |

## 用户本机上传的完整源码包（`reference/packages/`）

2026-12-18 收到并整理（剔除 `venv/`、`__pycache__/`、`.env`、数据集与权重）：

- `packages/my_robot_control/` — 蓝方块抓取 ROS 2 功能包完整源码（最终 `move_lift_with_vision_5.py` 在这里）
- `packages/robot_agent/` — DeepSeek 版语音最终代码（含完整 `executor_ros.py`）
- `packages/robot_agent_aliyun/` — 阿里云百炼版语音最终代码（含 `aliyun_speech.py`、`修改说明.md`、`requirements.txt`）

说明见 `packages/README.md`。仍未收到的可选文件见 `docs/08-file-inventory.md`。