# 01 系统架构与仓库分工

## 1. 硬件拓扑

| 设备 | 说明 |
|---|---|
| 树莓派 5 | 跑 Host：独占舵机串口、升降轴、底盘、相机、麦克风/喇叭；提供 ZMQ 接口 |
| PC（Ubuntu 22.04） | 跑 ROS 2 Humble、MoveIt、视觉算法、语音大模型；经局域网与树莓派相连 |
| AlohaMini 机型 | 蓝方块抓取与飞镖自主抓取在 **AlohaMini 2 Pro**；语音控制在 **AlohaMini 2edu**（Host 分别用 `--robot_model alohamini2pro` / `alohamini2edu`）。双臂各 6 关节 + 左右夹爪，1 个升降轴（`vertical_move`），差速移动底盘 |
| 相机 | 蓝色方块抓取与语音控制只用**原机 RGB 摄像头**（对话里是 `/dev/video6`）；飞镖自主抓取用 **RealSense 摄像头 D435i**（序列号以 SDK 返回为准），不用原机 RGB 摄像头 |
| 麦克风 / 喇叭 | 语音控制需要**一个外接麦克风**接在树莓派上（另有喇叭用于播报）；蓝方块与飞镖任务不需要麦克风。PC 通过 SSH 调 `arecord` / `aplay` 使用 |

网络示例：树莓派曾出现 `192.168.3.70`、`192.168.8.108`、`192.168.8.121`、`192.168.3.112` 等地址；PC `192.168.43.4`。本文统一写 `<PI_IP>`，按 `ip addr` 实际替换。两端需在同一局域网或网线直连且互通（`ping <PI_IP>`）。

## 2. 两套软件栈

### 栈 A：lerobot_alohamini（树莓派） + alohamini_ros2（PC）——蓝方块 + 语音

```
┌──────────────── 树莓派 5 ────────────────┐          ┌──────────────── PC ────────────────┐
│ alohamini_host（lerobot_alohamini, 3.12）│          │ alohamini_ros2（Humble, 3.10）      │
│  ├─ 舵机/升降轴/底盘串口                   │◄─ZMQ───►│  ├─ alohamini_lerobot_bridge       │
│  └─ 相机（OpenCV）                        │ 5555指令 │  ├─ MoveIt / move_group              │
│ simple_image_server.py（ZMQ 5556 图像）   │◄────────►│  ├─ my_robot_control（自建脚本）     │
│ pi_audio_io.py + arecord/aplay（SSH）     │◄────────►│  └─ robot_agent（语音 + 视觉流程）   │
└──────────────────────────────────────────┘          └─────────────────────────────────────┘
```

- **树莓派是硬件唯一的执行者**；PC 的 bridge 把 ROS 服务/Action 转成 ZMQ 帧发给 Host。
- 两个 Python 大版本不同（LeRobot 3.12 / ROS 2 Humble 3.10），中间只能走 ZMQ，不要在 conda 里直接 `import rclpy`。
- 图像有两条路：lerobot 自带 `ImageServer`（对话里出现“端口监听但拿不到图”的问题），以及自写 `simple_image_server.py`（OpenCV 直接读 `/dev/video6`，REQ/REP，发 multipart `[b"reply", b"0", jpeg]`）。实际跑通的是后者。

### 栈 B：alohamini-framework——飞镖自主抓取

```
┌──────────────── 树莓派 5（conda: alohamini_host）────┐   ┌──────────── PC（conda: alohamini + 系统 ROS）────┐
│ alohamini host --robot_model alohamini2pro            │   │ alohamini_bringup/hardware.launch.py              │
│   └─ camera.py 已改 RealSense 分支                     │   │   ├─ move_group / 控制器                           │
│ detect_3d_realsense.py：D435i + YOLO + 手眼 → ZMQ PUB │──►│   ├─ alohamini_bridge                              │
│   （tcp://*:5558）                                     │   │   └─ /alohamini_bridge/command_enable              │
└───────────────────────────────────────────────────────┘   │ grasp_moveit_right.py（ZMQ SUB + MoveIt 抓取）      │
                                                            └───────────────────────────────────────────────────┘
```

- 两端都是官方 `alohamini-framework`（树莓派 Host + PC 自己的 ROS 2 工作空间），代码版本必须一致，否则 bridge 报 `PC/Host code mismatch` 并拒绝执行。
- 这一栈里相机由 Host 的 `camera.py` 接管（`--cameras forward`），`detect_3d_realsense.py` 是独立脚本；两者**不能同时独占同一台 D435i**，调试时注意停掉其中一个。

## 3. 仓库结构与关键文件

### lerobot_alohamini

- `src/lerobot/robots/alohamini/alohamini_host.py`：树莓派入口，`--robot_model alohamini2pro`
- `config_alohamini.py`：相机与机器人配置（改前摄设备、RealSense 配置都在这里）
- `src/lerobot/cameras/`：`opencv`、`realsense`、`zmq/image_server.py`
- 对话中的本地改动：`config_alohamini.py`（RealSense / 摄像头号）、`simple_image_server.py`、`pi_audio_io.py`

### alohamini_ros2

上游包：`alohamini_description`、`alohamini_moveit_config`、`alohamini_lerobot_bridge`、`alohamini_bringup`、`alohamini_calibration`、`alohamini_camera`、`alohamini_gazebo`、`alohamini_joycon_teleop`、`alohamini_validation`。

对话里新增（本地，不在上游）：
- `src/my_robot_control/my_robot_control/`：`hardware_control.py`、`move_lift.py`、`move_lift_via_moveit.py`、`move_lift_with_vision*.py`、`push_chair_with_zmq.py`、`zmq_camera_viewer.py`、`debug_viewer*.py`、`test_blue_detection_v2.py` 等
- `src/alohamini_control/`：早期 `wave_demo.py`、`arm_control.py`
- `~/robot_agent/`：语音与视觉流程（见 05）

### alohamini-framework

- `src/`、`deploy/`、`env/`、`ros2/`、`docs/`、`models/`、`examples/`、`simulation/`
- `ros2/src/`：`alohamini_bridge`、`alohamini_core`、`alohamini_bringup`、`alohamini_moveit_config`、`alohamini_description`、`alohamini_camera`、`alohamini_calibration`、`alohamini_navigation`、`alohamini_rplidar_c1`、`alohamini_imu`、`alohamini_sensors`、`alohamini_joycon_teleop`
- 对话里的本地改动：`hardware/camera.py`（RealSense 类与分支）、`cli.py` / `runtime/startup.py`（`realsense_serial`）、`~/Alohamini/ros2_ws/src/grasp/grasp_moveit_right.py`、`~/Alohamini/detection/detect_3d_realsense.py`

## 4. 接口速查

| 接口 | 位置 | 说明 |
|---|---|---|
| ZMQ 5555 | 栈 A | PC → 树莓派 Host，JSON action（关节角、底盘 `vx/vy/wz` 等） |
| ZMQ 5556 | 栈 A | 图像/状态请求-应答；`simple_image_server.py` 用 REP 回 multipart |
| ZMQ 5558 | 栈 B | `detect_3d_realsense.py` PUB → `grasp_moveit_right.py` SUB，JSON：`x,y,z,confidence,pixel,cam_xyz,timestamp` |
| `/alohamini_lerobot_bridge/command_enable` | 栈 A | `std_srvs/srv/SetBool`，使能 ROS 指令 |
| `/alohamini_bridge/command_enable` | 栈 B | 同上，服务名随 framework 版本而定 |
| `/move_action` | 栈 A/B | MoveIt 原生 Action；夹爪 Action 为 `/right_gripper_controller/gripper_cmd` |
| `/joint_states` 或 `/alohamini_lerobot_bridge/measured_joint_states` | 栈 A | 15 个关节（左 6 + 右 6 + 2 夹爪 + `vertical_move`） |

## 5. 版本与提交

- 栈 B 在对话后期 PC 与树莓派统一到提交 `786f11d10cc8`；两端的 `alohamini-framework` 版本不一致是最常见的“能规划不能执行”原因之一。
- 栈 A 的 `alohamini_ros2` 在对话期间执行过 `git pull`，服务名从 `/alohamini_lerobot_bridge/...` 随版本调整，务必以 `ros2 service list | grep command` 实际输出为准。