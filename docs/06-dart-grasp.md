# 06 飞镖自主抓取（栈 B：alohamini-framework + RealSense D435i）

目标流程：**树莓派 D435i 采图 → YOLO 识别飞镖 → 深度反投影 + 手眼矩阵得到 `right_Base` 坐标 → ZMQ(5558) 发布 → PC 锁定坐标 → MoveIt 悬停 → 下降 → 夹爪闭合**。

> 状态说明：截至对话结束，视觉坐标已与 TCP 对齐到 2 mm 内，MoveIt 能规划执行；但 `-4`（IK 无解/碰撞）与夹爪开合时序仍在反复调试。本文如实写出两条已知能走通的路径与剩余问题，不承诺一次成功。

## 1. 前置条件

- **硬件**：RealSense 摄像头 D435i（USB 接树莓派），原机 RGB 摄像头不参与本任务；不需要麦克风；
- 树莓派 `alohamini_host` 环境（`alohamini-framework` 安装完成）；
- 树莓派已装 `pyrealsense2`、`ultralytics`、`opencv-python`、`pyzmq`；
- YOLO 权重 `best.pt`（自己训练的飞镖数据集，放在 `~/Alohamini/detection/best.pt`）；
- 手眼矩阵 `hand_eye_matrix.npy`（按 03 生成，4×4 float64）；
- PC 已能运行 `alohamini_bringup hardware.launch.py`（见 02 第 4 节）；
- 两端 `alohamini-framework` 提交一致（对话里是 `786f11d10cc8`）。

## 2. 树莓派：把 Host 的前摄改成 RealSense

`alohamini-framework` 原生相机类只走 OpenCV V4L2；D435i 不走 V4L2，需要改三处（对话中的做法，供参考，改前备份）：

### 2.1 `hardware/camera.py`

1. 顶部加 `import pyrealsense2 as rs`；
2. 追加 `RealSenseCamera` 类（`__init__(serial_number, width=640, height=480, fps=30)`，`rs.pipeline` + `config.enable_device(serial)` + `enable_stream(rs.stream.color, ...)`；`read()` 返回 `(ok, bgr_frame)`；`release()` 停 pipeline）；
3. `CameraConfig` 增加 `realsense_serial: str | None = None`，`__post_init__` 里当 `realsense_serial` 非空时跳过 `/dev/` 校验并禁止 `mjpeg=True`；
4. `_capture()` 增加分支：有序列号时用 `RealSenseCamera`，否则走原来的 `cv2.VideoCapture(config.device, cv2.CAP_V4L2)`；
5. 注意别把变量定义在 `if` 分支里：`cv2` 的 import、`preview_stride`、`timing`、`failures` 必须在函数开头或两个分支之前定义，否则报 `UnboundLocalError` / `NameError`；
6. `try/except` 结构保持完整，改代码时容易丢掉 `except/finally` 导致 `SyntaxError`。

### 2.2 `cli.py` 与 `runtime/startup.py`

对话里有多个相机配置入口（`--cameras forward` 走 `cli.py`，不传 `--cameras` 时走 `startup.py`），两处都要给相机配置补 `realsense_serial="<SDK 序列号>"`（对话中为 `262522074228`）。

### 2.3 验证 Host

```bash
conda activate alohamini_host
alohamini host --robot_model alohamini2pro --cameras forward
```

出现 `Lift axis homed to 0mm` / `Waiting for commands...` 且无 `Camera stream forward unavailable` 即成功。若报 `RealSense backend requires a serial number`，就是某处配置没填序列号。

> D435i 在这个栈里只能被一个进程打开：Host 用 `--cameras forward` 时，独立运行的 `detect_3d_realsense.py` 若也打开相机会冲突。对话中两种做法：① 调试检测脚本时 Host 加 `--cameras`（不开相机）；② Host 开相机、检测脚本另外运行但二者需协调。最稳妥是让检测脚本单独占相机、Host 不启用相机（需确认你的版本容忍无相机启动）。

## 3. 树莓派：检测脚本 `detect_3d_realsense.py`

参考文件：`reference/dart/detect_3d_realsense.py`。运行前改：

```python
MODEL_PATH = "/home/pi5/Alohamini/detection/best.pt"          # 你的 YOLO 权重
HAND_EYE_PATH = "/home/pi5/Alohamini/detection/hand_eye_matrix.npy"
ZMQ_BIND = "tcp://*:5558"
CONF_THRESHOLD = 0.5
PUBLISH_INTERVAL_S = 0.1
```

**必须打的两个补丁**（对话中实测）：

1. **坐标轴映射**（见 03 第 4 节）：
   ```python
   p_cam = np.array([z_cam, -x_cam, -y_cam, 1.0], dtype=np.float64)
   p_base = hand_eye @ p_cam
   ```
2. **Z 固定补偿**（按你实测的 TCP 差值改，对话里是 0.188 m）：
   ```python
   z_b -= 0.188
   ```

脚本逻辑：RealSense 同时开彩色/深度 640×480@30，`rs.align(rs.stream.color)` 对齐；YOLO `conf=0.5`；取 bbox 中心 `(u,v)`，在深度图中心 21×21 ROI 取非零中位数乘 `depth_scale` 得 `z_cam`，`x_cam=(u-cx)*z/fx`、`y_cam=(v-cy)*z/fy`；乘手眼矩阵得 `right_Base` 坐标；JSON 发 PUB。

### 3.1 运行与验证

```bash
cd ~/Alohamini/detection
python3 detect_3d_realsense.py
# 期望持续打印：[PUB] base=(0.2xx, -0.4xx, 0.0xx)m conf=0.xx
```

用 03 第 3.4 节的 `tf2_echo right_Base right_tcp` 对照；不一致回到 03 重查。

## 4. PC：抓取脚本

参考文件有两个版本，都来自对话：

| 文件 | 思路 | 适用 |
|---|---|---|
| `reference/dart/grasp_moveit_right.py` | 原生 `/move_action`：`right_arm` 组做位姿约束（位置球 0.02m + 姿态容差 0.3），`right_gripper` 组做关节约束 | 当前被推荐为“统一走 MoveIt”的版本 |
| `reference/dart/grasp_moveit_right_pymoveit2.py` | `pymoveit2.MoveIt2` + `MultiThreadedExecutor` 后台线程；只控 `right_arm`，夹爪另议 | 走 pymoveit2 的替代版，需装对该库版本 |

运行前改顶部：

```python
ZMQ_CONNECT = "tcp://<PI_IP>:5558"
BASE_FRAME = "right_Base"
TCP_LINK = "right_tcp"
PRE_GRASP_OFFSET_Z = 0.05
OFFSET_X = 0.0          # 实测前后偏移（米），对话中曾试 0.05/0.10
OFFSET_Y = 0.0          # 实测左右偏移（米）
MIN_SAFE_Z = 0.12       # 低于此值强制抬到安全高度，防止扎桌
```

流程：等第一帧 ZMQ 坐标并锁死 → 张开夹爪（`-0.80`）→ 悬停点 `(x+dx, y+dy, max(z,0.12)+0.05)` → 下降到 `(x+dx, y+dy, max(z,0.12))` → 闭合夹爪（`0.32`）→ 结束。**每次只读一帧坐标，不追踪移动目标。**

### 4.1 启动与运行

```bash
# PC 终端 1
conda activate alohamini
source /opt/ros/humble/setup.bash
unset PYTHONPATH
source ~/Alohamini/ros2/install/setup.bash
ros2 launch alohamini_bringup hardware.launch.py host:=<PI_IP> robot_model:=alohamini2pro

# PC 终端 2
source /opt/ros/humble/setup.bash
unset PYTHONPATH
source ~/Alohamini/ros2/install/setup.bash
ros2 service call /alohamini_bridge/command_enable std_srvs/srv/SetBool '{data: true}'

# PC 终端 3（确认有 15 关节、约 50Hz）
ros2 topic hz /joint_states
ros2 topic echo /joint_states --once

# PC 终端 4：运行抓取
python3 ~/Alohamini/ros2_ws/src/grasp/grasp_moveit_right.py
```

> 注意：`grasp` 脚本里用的是 `#!/usr/bin/env python3` 与系统 ROS 的 `rclpy`，**不要**在 `(alohamini)` conda 里跑；对话中多次因此报 `No module named rclpy` 或 `_rclpy_pybind11.so`。如果你必须用 conda 环境，只能 `conda activate alohamini` 后用 `python3` 并确保 `PYTHONPATH` 干净、`rclpy` 来自 `/opt/ros/humble`。

## 5. 调试顺序（按依赖分层，不要跳）

1. **D435i 能被 SDK 打开**：`pyrealsense2` 列出序列号；`pipeline.start()` 成功；
2. **YOLO 能测到飞镖**：在树莓派用一帧彩色图跑 `model(img)`，看 bbox 和类别、置信度；
3. **深度值合理**：飞镖中心 ROI 深度 ≈ 0.4–0.6 m；
4. **手眼坐标对得上**：`[PUB] base` 与 `tf2_echo right_Base right_tcp` 对比（X/Y 误差 < 2 cm，Z 符号为正）；
5. **MoveIt 能到悬停点**：只跑悬停（目标 Z 抬高 5–10 cm），确认 `-4` 不出现；
6. **能到抓取点并夹爪动作**：再跑完整流程；若 `-4` 复现，优先看 07 的 `-4` 排查。

## 6. 本任务线的已知未解问题

| 问题 | 现象 | 对话中的结论 |
|---|---|---|
| MoveIt `-4` | `move_group` 返回错误码 `-4`（`FAILURE`），日志 `Unable to sample any valid states` / IK 无解 | 姿态约束过死（四元数 x=1 要求工具垂直）或目标点在右臂极限外，或 `right_gripper` 组参与规划引发碰撞；放宽姿态容差、限制在可达范围、先悬停再下降 |
| 夹爪不闭合 | `/move_action` 的 `right_gripper` 组规划失败被忽略，或 `/right_gripper_controller/gripper_cmd` 超时 | 用 `ros2 action list | grep gripper` 确认接口；两种接口的 Action 类型不同，不要混用 |
| 坐标偏移（偏左/偏后） | 夹爪物理位置 ≠ `right_tcp` 手腕点（手眼标定时拆过夹爪） | 用 `OFFSET_X / OFFSET_Y / GRIPPER_LENGTH_Z` 补偿；对话中试过 X +0.05/+0.10、Y ±0.05，最终建议改为夹爪垂直向下接近，但需验证 IK |
| 相机偶发掉线 | `No device connected`、`lsusb` 看不到设备、`failed to set power state` | 供电不足/未共地；启动机器人时升降轴电流冲击导致，给相机单独供电并检查 USB 口 |
| Host 升降轴掉线 | `missing=['lift_axis']`，`transport=-6` | 升降轴高负载时供电不足，保持固定高度减少大幅升降，检查 12V 共地 |
| `/joint_states` 收不到 | `pymoveit2` 主循环阻塞 / QoS 不匹配 | `MultiThreadedExecutor` 后台线程或直接用原生 Action；确认 `ros2 topic hz /joint_states` 约 50 Hz |
| 版本不一致 | `PC/Host code mismatch`，`ROS commands are disabled` | 两端同步到同一提交并重启 launch |

## 7. 完成判定

- 树莓派 `[PUB]` 的 `(x,y,z)` 与 `tf2_echo` 的 TCP 一致（2 cm 内，Z 为正）；
- PC 锁定坐标后机械臂依次到达悬停点与抓取点，夹爪张开/闭合动作可见，飞镖被夹起；
- 重复 3 次无 `-4`、无撞桌（`MIN_SAFE_Z=0.12` 生效）。