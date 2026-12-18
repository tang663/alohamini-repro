# 04 蓝色方块抓取（栈 A：lerobot_alohamini + alohamini_ros2）

目标流程：**PC 识别方块 → 底盘移动到目标像素 → 升降轴升到抓取高度 → 右臂到预抓取位 → 夹爪闭合 → 回零**。所有动作由 PC 的 ROS 2 节点发起，树莓派 Host 执行。

## 1. 前置条件

- **硬件**：只需原机 RGB 摄像头（不需要 RealSense，也不需要麦克风）；
- 树莓派：`alohamini_host` 已启动；`simple_image_server.py` 已在 5556 提供图像；
- PC：`alohamini_ros2` 已编译并启动 `hardware_execution.launch.py`（或新版的 `alohamini_bringup hardware.launch.py`）；`command_enable` 返回 `success=True`；
- 终端环境：系统 Python 3.10 + `source /opt/ros/humble/setup.bash` + `unset PYTHONPATH` + `source ~/alohamini_ros2/install/setup.bash`；
- Python 依赖：`pyzmq`、`opencv-python`（4.x 稳定版）、`numpy<2`（旧 cv2 在 NumPy 2 下会报 `compiled using NumPy 1.x cannot be run in NumPy 2`）、`scipy`、`moveit_msgs`、`control_msgs`。

## 2. 启动顺序（每条命令标明机器）

**【树莓派】1. 启动 Host**

```bash
conda activate lerobot_alohamini
cd ~/lerobot_alohamini
python -m lerobot.robots.alohamini.alohamini_host --robot_model alohamini2pro
```

等升降轴回零完成（`Lift axis homed to 0mm`）。

**【树莓派】2. 启动图像服务**（若 lerobot 自带 ImageServer 卡死）

```bash
# 先确认视频节点号：ls /dev/video*，对话里前摄是 /dev/video6
python3 ~/simple_image_server.py     # 监听 0.0.0.0:5556，REP，回 [b"reply", b"0", jpeg]
```

**【PC】3. 启动 MoveIt / bridge**

```bash
source /opt/ros/humble/setup.bash
unset PYTHONPATH
source ~/alohamini_ros2/install/setup.bash
ros2 launch alohamini_moveit_config hardware_execution.launch.py \
  host:=<PI_IP> \
  arm_mapping_dir:=$HOME/.config/alohamini/<PI_IP>
```

**【PC】4. 使能指令**

```bash
ros2 service call /alohamini_lerobot_bridge/command_enable std_srvs/srv/SetBool '{data: true}'
```

若提示 `Disable commands before enabling a new command epoch`，说明上一个 epoch 没关闭：重启 bridge 或 launch 后再调用一次。服务名用 `ros2 service list | grep command` 核对。

**【PC】5. 验证关节状态与图像**

```bash
ros2 topic echo /alohamini_lerobot_bridge/measured_joint_states --once   # 15 个关节
# 另开终端跑一个临时客户端确认 5556 有图（或用 debug_viewer.py）
```

## 3. 运行抓取

```bash
cd ~/alohamini_ros2/install/alohamini_ros2/lib/...   # 或你把脚本放的目录
python3 reference/voice/move_lift_with_vision_5.py
```

运行前先改脚本参数（见下表）。

### 3.1 脚本关键参数（`reference/voice/move_lift_with_vision_5.py`）

| 参数 | 对话值 | 说明 |
|---|---|---|
| `host` | `"192.168.8.121"` | 改成你的 `<PI_IP>` |
| `self.target_pixel_x / y` | `340 / 233` | 目标像素；早期是 `(340, 213)`，后改 `(340, 240)`、`(340, 233)` |
| `execute(target_mm, timeout)` | `80, 60.0` | 升降目标高度 80 mm（历史：58 → 68 → 80 mm） |
| `self.initial_height_m` | `-0.3` | 升降初始/回零位置（m） |
| `self.vy_sign / vx_sign` | `-1.0 / -1.0` | 像素误差 → 底盘速度方向；方向反了就调这里 |
| `self.fine_tolerance` | `20` | 精调容差（像素）；粗调阈值 250/150/100 |
| `self.step_duration` | `0.3` | 每步发送速度时长（秒） |
| `right_target_1` | `pan 2, lift -102, elbow 97, wrist -7, yaw -60, roll 2`（度） | 右臂预抓取关节角（对照 URDF 限位） |
| `right_target_2` | `pan -21, lift -130, elbow 140, wrist 12, yaw -23, roll 23`（度） | 右臂目标位 |
| 夹爪 | `-80°` 张开、`-2°` 闭合 | 通过 `/right_gripper_controller/gripper_cmd`（GripperCommand）发送 |

> 关节角来自当时的 URDF/MoveIt 模型，换机器人或重新标定后需重新试教。`move_right_arm()` 会先查关节状态再发 `/move_action`（`group_name`），默认 `speed_scaling` 可在脚本里调。

### 3.2 动作顺序（脚本 `execute()`）

1. 升降轴回 `-0.3 m` 初始位；
2. 循环取图检测方块，直到出现；
3. **底盘视觉伺服** `adjust_chassis_to_target()`：按 `dx = cx - 340`、`dy = cy - 233` 计算 `vx/vy`，速度分段平滑，发送到 ZMQ 5555；连续 5 步误差在 ±20 px 内判成功；
4. 升降轴升到 `target_mm`；
5. 右臂到 `right_target_1` → 夹爪 `-80°`；
6. 右臂中间过渡位 → 右臂到 `right_target_2` → 夹爪 `-2°` 闭合；
7. 右臂回安全角 → 升降轴回 `-0.3 m`。

### 3.3 分步验证（建议先拆开跑）

- **只测图像**：写个临时脚本 `zmq.REQ` 连 5556，`recv_multipart` 保存 JPEG，确认画面正常。
- **只测检测**：在画面里叠框显示方块中心与目标十字，确认颜色阈值命中（脚本内 `detect_red_square` 用 HSV 红色两段阈值：`[0,80,60]–[10,255,255]` 与 `[170,80,60]–[180,255,255]`）。
  - 名字叫 `detect_red_square` 是历史原因：当时相机输出 BGR/RGB 顺序问题导致“蓝色方块看成红色”，最后按红色阈值跑通。**若你实物为蓝色**，把 HSV 区间换成蓝色（约 H 100–130，S≥80，V≥60），或先用 `debug_viewer` 看实际画面再定。
- **只测底盘**：发一组固定 `vx/vy` 持续 0.5 s，观察是前进、左移还是右移/旋转；确认 `vx_sign`、`vy_sign` 后再闭环。
- **只测升降/手臂**：单独调用 `_move_lift_impl()` / `move_right_arm()`，先小角度验证。

## 4. 已知坑（这一栈几乎都踩过）

| 现象 | 原因 | 处理 |
|---|---|---|
| 识别颜色总反 | OpenCV 是 BGR，代码按 RGB 判断 | 统一 BGR 或 HSV，用 `debug_viewer` 确认 |
| 蓝色看成红色 / 红色看成蓝色 | 摄像头输出格式或通道顺序不同 | 以实际画面为准调阈值；不要改流水线时忘了改检测 |
| 底盘方向反、越跑越远 | `vx_sign`/`vy_sign` 符号错；`vy` 对应左右、`vx` 对应前后 | 单步测量后改符号，不要盲调 |
| 底盘右移时同时旋转 | 差速底盘指令里 `wz` 非零，或左右轮速不匹配 | 指令固定 `wz=0.0`，检查 Host 轮速标定 |
| 底盘卡顿、每步停几秒 | 每步发一次速度后等待过长 / ZMQ 重连 / 网络 | 以 30 Hz 连续发速度并平滑；确认 5555 连接不复位 |
| 到 34 步自己停 | 无进展计数/超时触发 | 看 `no_progress_limit`、`max_adjust_timeout`；或图像流卡住 |
| `move_lift_with_vision.py` 报 NumPy 错误 | numpy 2.x 与旧 cv2 不匹配 | `pip install "numpy<2"`（并确保装到运行 ROS 的 python3.10） |
| 夹爪不动 | `/right_gripper_controller/gripper_cmd` 不存在或名字不对 | `ros2 action list | grep gripper` 核对；旧版可用 `right_gripper` 规划组或 FollowJointTrajectory |
| 规划成功但不动 | 没 `command_enable`，或 Host `command_enabled=false` | 调服务；`ros2 param get` 查桥状态 |
| `Skipping invalid start state (invalid bounds)` | 某个关节略超 URDF 限位（如左 `shoulder_lift` 0.0307 > 0.0184） | 手动/零点校准回到合法范围，或在 RViz 拖动后 Update |

## 5. 对话里出现过的版本差异

| 版本 | target pixel | 高度 | 说明 |
|---|---|---|---|
| `move_lift_with_vision.py` | — | 58 mm | 最初只做“识别颜色 → 升降” |
| `move_lift_with_vision_5.py` | (340,213) → (340,240) | 68 → 80 mm | 加底盘视觉伺服、夹爪、右臂两步动作 |
| 语音融合版（reference 使用） | (340,233) | 80 mm | 去掉了 GUI 可视化避免子进程卡死；支持被 `voice_agent.py` 子进程调用 |

## 6. 完成判定

- 终端出现 `✅ 检测成功! 位置: (cx, cy)`、`步骤 3.5 底盘微调` 收敛到 `|dx|<=20 且 |dy|<=20`、`右臂 -> 目标位置` / `夹爪` 动作均成功；
- 实物方块被夹起并随升降轴抬起，脚本最后回到 `-0.3 m` 与安全角；
- 全流程可重复 3 次无卡死、无撞桌。