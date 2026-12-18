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
| `voice/remote_audio.py` | pnwnw3 #173 | SSH 远程 `arecord`（静音 1.5 s 停止）+ `aplay` 播报 |
| `voice/raise_arms_action.py` | pnwnw3 #169 | MoveIt 双臂并行举起到目标关节角 |
| `voice/move_lift_with_vision_5.py` | pnwnw3 #165 | 蓝方块视觉 + 底盘伺服 + 升降 + 右臂夹取（无 GUI 版本） |
| `calibration/capture_hand_eye.py` | p2ei6 #191 | 采集手眼样本（ZMQ 图 + TF 位姿，按 `s` 保存） |
| `calibration/calculate_hand_eye.py` | p2ei6 #109 | Tsai 法求解手眼矩阵，输出 `hand_eye_matrix.txt` |
| `dart/detect_3d_realsense.py` | wa554k #129 | 树莓派 YOLO + D435i + 手眼 → ZMQ PUB 5558（**需按 03/06 打坐标映射与 Z 补偿补丁**） |
| `dart/grasp_moveit_right.py` | wa554k #367 | PC 原生 `/move_action` 抓取（含 `right_gripper` 组） |
| `dart/grasp_moveit_right_pymoveit2.py` | wa554k #369 | PC pymoveit2 版本抓取 |
| `raspberrypi/simple_image_server.py` | pnwnw3 #131 | ZMQ 5556 极简图像服务（OpenCV 设备 6，REP 回 JPEG） |

未收录但必须存在的文件：

- `~/robot_agent/executor_ros.py`：把 DSL 分派到动作的子进程执行器（对话里只给出修改片段，需配合你本机原文件）；
- `~/robot_agent/pi_audio_io.py`（树莓派）：`remote_audio.py` 播放时 SSH 调用的脚本；
- `camera.py` 的 RealSense 改造：对话给的是片段，合成补丁步骤见 `docs/06-dart-grasp.md` 第 2 节。