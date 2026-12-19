# 06 飞镖自主抓取（栈 B：alohamini-framework + RealSense D435i）

目标流程：**树莓派 D435i 采图 → YOLO 识别飞镖 → 深度反投影 + 手眼矩阵得到 `right_Base` 坐标 → ZMQ(5558) 发布 → PC 锁定坐标 → 升降到 0.100 m → 到飞镖正上方 5 cm → 垂直下落 → 夹爪闭合**。

> 状态说明（2026-12-19）：`reference/dart/grasp_moveit_right.py` 已经实机调通到“竖直朝下、先预抓取再垂直下落、夹爪能正常张开/闭合”的版本，用户选定为**最终版**。视觉 Z 仍会抖动，落点与高度在不同摆放/机台下仍可能有厘米级偏差，顶部 `OFFSET_X / OFFSET_Y / GRASP_TCP_Z` 是按实机反馈校准的可调常量，换机或换位置后需要重新核对。本文不承诺一次成功。
>
> **摆放要求（重要）**：飞镖抓取的姿态角度限制较大——夹爪必须保持竖直朝下（手指 -Z，姿态容差 `ORIENT_TOL=0.30 rad` 约 17°），右臂在预抓取高度 `z≈0.12 m` 时的可达半径只有约 **0.28 m**（推荐 `r≈0.25 m`）。因此**必须把飞镖放在靠近机器人本体的桌面位置**，放在桌面外侧/远处会因腕关节顶限位而规划失败或报 `-4`。
>
> **当前实机运行方式**：Host 启动**不启用相机**（`alohamini host --robot_model alohamini2pro`），D435i 由树莓派 2 的 `detect_3d_realsense.py` 独占；脚本运行前会先用 MoveIt 把 `lift` 升到 `0.100 m`。第 2 节改 `camera.py` 是旧版让 Host 开 RealSense 的历史做法，仅在你需要 Host 出图时参考，正常抓取流程不用改。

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
| `reference/dart/grasp_moveit_right.py` | 原生 `/move_action`：先 `lift` 组 `vertical_move=0.100`，再取 ZMQ 坐标；`right_arm` 组走**竖直朝下**姿态（TCP +X → -Z），先到正上方 5 cm 预抓取点再垂直下落；`right_gripper` 组做关节约束（张开 -0.80 / 闭合 0.32，候选角度回退）；全程 TF 监控 `right_tcp` 防撞桌面 | **最终主用版**（2026-12-19 用户选定） |
| `reference/dart/grasp_moveit_right_pymoveit2.py` | `pymoveit2.MoveIt2` + `MultiThreadedExecutor` 后台线程；只控 `right_arm`，夹爪另议 | 走 pymoveit2 的替代版，需装对该库版本 |

运行前按实机改顶部常量（最终版默认值）：

```python
ZMQ_CONNECT = "tcp://192.168.3.70:5558"
BASE_FRAME = "right_Base"
TCP_LINK = "right_tcp"

OFFSET_X = 0.07          # 实测偏右 7 cm，+X 为往机身左侧
OFFSET_Y = 0.04          # 实测偏前 2 cm，+Y 为往后
TIP_BELOW_TCP = 0.004    # 指尖比 right_tcp 低约 4 mm
GRASP_TCP_Z = 0.070      # 抓取时 right_tcp 目标高度（m）
EMERGENCY_MIN_TCP_Z = 0.0655  # 运动中低于此值立即取消（防撞桌面）
PRE_GRASP_HEIGHT = 0.05  # 预抓取点在抓取点正上方 5 cm
GRIPPER_YAW_DEG = 0.0    # 0 = 开口左右开；90 = 前后开
ORIENT_TOL = 0.30        # 竖直姿态容差（rad）；0.2 太严会规划失败
MAX_VERTICAL_RADIUS = 0.28  # 竖直姿态可达半径上限；角度限制大，飞镖必须放近机身，超过直接提示挪近
RECOMMENDED_RADIUS = 0.25

GRIPPER_QUAT = _vertical_quat(GRIPPER_YAW_DEG)  # yaw=0 时 xyzw=(0.707, 0, -0.707, 0)

LIFT_GROUP = "lift"
LIFT_JOINT = "vertical_move"
LIFT_START_POS = 0.100
LIFT_SETTLE_S = 1.5

ARM_GOAL_SPHERE = 0.012  # 位置约束球半径
ARM_VEL_SCALE = 0.15     # 速度缩放
ARM_ACCEPT_TOL = 0.020   # 报错但 TCP 已在 20 mm 内视为到位
REFINE_TOL = 0.005       # 闭环微调目标误差 5 mm
```

最终版流程（`grasp_moveit_right.py`）：

1. 连接 `/move_action`；**不自动调用 `command_enable`**，按流程在 PC2 手动使能；
2. **先 `move_lift(0.100)`**（`lift` 组 `vertical_move`，超时 60 s，失败重试一次），等待 `LIFT_SETTLE_S` 让相机稳定；
3. 连 ZMQ 5558，`CONFLATE=1` 只留最新帧；连续取 **7 帧**坐标取中位数，偏离中位数超过 5 cm 打印抖动告警；
4. 计算 `target_x = x + OFFSET_X`、`target_y = y + OFFSET_Y`，目标高度**固定用 `GRASP_TCP_Z`**（不跟随会飘的视觉 Z）；若水平半径 `r > MAX_VERTICAL_RADIUS` 直接报错并提示把飞镖挪到 `r≈0.25 m`（竖直姿态在腕关节限位附近会报 `-4`）；
5. 张开夹爪：MoveGroup `right_gripper` 组 + `JointConstraint`（容差 ±0.1），目标 `-0.80`；若桥接以 `Target is outside calibrated position limits` 拒绝，依次回退到 `-0.70 … -0.20`。闭合目标 `0.32`，回退 `0.30 … 0.05`。**不要**改走 `/right_gripper_controller/gripper_cmd`，实测会被 bridge 拒；
6. 到预抓取点 `(target_x, target_y, GRASP_TCP_Z + 0.05)`（四元数竖直向下，姿态容差 0.30，位置球 12 mm，速度 0.15），规划失败时自动放宽到容差 0.35 / 球 15 mm / 速度 0.12；控制器报 `-4` 但 TCP 已在 20 mm 内视为到位；
7. 保持 x/y 不变**垂直下落到 `GRASP_TCP_Z`**；执行中通过 TF 实时监控 `right_tcp`，实际高度低于 `EMERGENCY_MIN_TCP_Z` 立即取消目标（错误码 -1000），随后保持安全高度只做水平平移对准，不再往桌里压；
8. 到位后做最多 3 次闭环微调（位置球 8 mm、容差 5 mm），把 1~2 cm 稳态偏差补掉；触发防撞则停止微调；
9. 闭合夹爪（`0.32`）。

> 夹爪姿态约定：`right_tcp` 的 **+X 是手指伸出方向**、**+Y 是两指开合方向**。竖直朝下就是让 TCP +X 指向 `right_Base -Z`，默认 yaw=0 时四元数为 `xyzw=(0.70710678, 0, -0.70710678, 0)`。该竖直姿态的角度限制较大：容差从 0.30 收紧到 0.2 rad 就可能规划失败，`yaw` 也基本不能偏转，所以摆放时飞镖要留在机身近侧桌面，不要放到臂展边缘或斜侧太远的位置。

> 为什么先升降再识别：D435i 装在升降机构上，升降会改变相机到 `right_Base` 的外参高度；先到位再取坐标，避免用移动前的旧坐标去抓。

**运行中“到一半就断”的常见原因**：旧脚本 `future.result()` 没判空、没有超时，`/move_action` 一次拒绝或桥重启就抛异常退出；另外 ZMQ 里可能残留升降前的旧目标。最终版所有 action 等待都带超时（goal 接受 5 s、升降 60 s、手臂 30 s、夹爪 15 s），ZMQ 用 `CONFLATE=1` 清旧帧，超时会取消目标而不是卡死。

### 4.1 五个终端启动顺序（实机验证）

**树莓派 1（Host）**

```bash
conda activate alohamini_host
cd ~/Alohamini
alohamini host --robot_model alohamini2pro
```

**树莓派 2（RealSense + YOLO 检测，独占 D435i）**

```bash
cd ~/Alohamini/detection
python3 detect_3d_realsense.py
```

**PC 1（ROS 2 + MoveIt + RViz）**——先退出所有 conda 环境

```bash
conda deactivate
conda deactivate

ls ~/Alohamini/ros2/install/setup.bash

source /opt/ros/humble/setup.bash
source ~/Alohamini/ros2/install/setup.bash

ros2 pkg prefix alohamini_bringup

ros2 launch alohamini_bringup hardware.launch.py \
  host:=192.168.3.70 \
  robot_model:=alohamini2pro \
  enable_moveit:=true \
  use_rviz:=true
```

**PC 2（使能）**

```bash
conda deactivate
conda deactivate

ls ~/Alohamini/ros2/install/setup.bash

source /opt/ros/humble/setup.bash
source ~/Alohamini/ros2/install/setup.bash

ros2 service call /alohamini_bridge/command_enable std_srvs/srv/SetBool '{data: true}'
```

**PC 3（抓取，脚本自己会先抬升到 0.100 m）**

```bash
conda deactivate
conda deactivate
source /opt/ros/humble/setup.bash
source ~/Alohamini/ros2/install/setup.bash
python3 ~/Alohamini/ros2_ws/src/grasp/grasp_moveit_right.py
```

> 注意：`grasp` 脚本用的是系统 ROS 的 `rclpy`，**不要**在 conda 环境里跑；否则报 `No module named rclpy` 或 `_rclpy_pybind11.so`。把本仓库的 `reference/dart/grasp_moveit_right.py` 覆盖到 `~/Alohamini/ros2_ws/src/grasp/grasp_moveit_right.py` 即可，改完无需重新 `colcon build`（直接 `python3` 运行）。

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
| MoveIt `99999` / `-4` | `99999`：`Unable to sample any valid states`，规划失败；`-4`：控制器执行中止，常见于腕关节顶限位或稳态误差 | 竖直姿态在预抓取高度 `z≈0.12 m` 时 `r>0.28~0.31 m` 会顶 `right_wrist_flex` 限位；`MAX_VERTICAL_RADIUS=0.28` 已提前拦截。脚本会自动放宽容差/球/速度重试，`-4` 时若 TCP 已在 20 mm 内视为到位；规划失败先检查是否放得太远 |
| 夹爪不张开 / 不闭合 | PC1 日志 `Rejected right_gripper goal: Target is outside calibrated position limits`，随后 MoveIt `Goal was rejected by server` | 夹爪仍走 `right_gripper` 组；最终版已加候选角度回退（张开 -0.80…-0.20，闭合 0.32…0.05）。若全部被拒，在 PC2 重新 `command_enable` 或重启 PC1 / 树莓派 Host 恢复标定保护 |
| 坐标偏移（偏左/右/前/后） | 夹爪物理位置 ≠ `right_tcp` 手腕点（手眼标定时拆过夹爪）；视觉 Z 会飘 | 用顶部 `OFFSET_X / OFFSET_Y / GRASP_TCP_Z` 按实机落点校准；最终版默认 `OFFSET_X=0.07`（左移 7 cm）、`OFFSET_Y=0.04`（后移 4 cm）、`GRASP_TCP_Z=0.070`。抓取高度固定不跟视觉 Z，避免只停在飞镖顶 |
| 相机偶发掉线 | `No device connected`、`lsusb` 看不到设备、`failed to set power state` | 供电不足/未共地；启动机器人时升降轴电流冲击导致，给相机单独供电并检查 USB 口 |
| Host 升降轴掉线 | `missing=['lift_axis']`，`transport=-6` | 升降轴高负载时供电不足，保持固定高度减少大幅升降，检查 12V 共地 |
| `/joint_states` 收不到 | `pymoveit2` 主循环阻塞 / QoS 不匹配 | `MultiThreadedExecutor` 后台线程或直接用原生 Action；确认 `ros2 topic hz /joint_states` 约 50 Hz |
| 版本不一致 | `PC/Host code mismatch`，`ROS commands are disabled` | 两端同步到同一提交并重启 launch |

## 7. 完成判定

- 树莓派 `[PUB]` 的 `(x,y,z)` 与 `tf2_echo` 的 TCP 一致（2 cm 内，Z 为正）；
- 日志出现 `夹爪完成`（张开/闭合均成功）；若出现回退提示，检查 PC2 是否已重新使能；
- PC 锁定坐标后机械臂先到飞镖正上方 5 cm 的预抓取点，再垂直下落，日志显示 `预抓取点已到，开始垂直下落 ...` 与 `抓取流程完成！`；
- 全程无撞桌：实际 TCP z 不低于 `EMERGENCY_MIN_TCP_Z = 0.0655`，触发防撞时应看到 `保持 z=... 左右平移` 而不是继续下压；
- 重复 3 次落点稳定在夹爪可夹范围；若整体偏左/右/前/后或偏高，按实测方向微调 `OFFSET_X / OFFSET_Y / GRASP_TCP_Z`。