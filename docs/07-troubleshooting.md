# 07 排错手册

按“报错关键字 / 现象”查。每条给原因与处理。适用于栈 A（lerobot_alohamini + alohamini_ros2）和栈 B（alohamini-framework）。

## 1. Python 环境与 ROS 冲突（出现频率最高）

| 关键字 / 现象 | 原因 | 处理 |
|---|---|---|
| `ModuleNotFoundError: No module named 'rclpy'` | 在 conda（Python 3.12）里跑 `ros2` / `python3`，或没 `source /opt/ros/humble/setup.bash` | `conda deactivate`；`source /opt/ros/humble/setup.bash`；`which python3` 应为 `/usr/bin/python3` |
| `ImportError: ... _rclpy_pybind11.so: undefined symbol: PyType_FromMetaclass` | 同上：Python 3.12 加载了 3.10 编译的 rclpy | 不要在 `(alohamini)` 环境里跑 ROS 节点 |
| `ModuleNotFoundError: No module named 'ament_package'` / `catkin_pkg` | `colcon build` 调用了 conda 的 Python 3.12 | `unset PYTHONPATH`；`colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`；必要时 `pip install ros-ament-package catkin_pkg` 到系统 Python |
| `PYTHONPATH` 里混着 `/opt/ros/humble`（3.10）与 conda（3.12） | conda 激活时把系统 ROS 路径带进来了 | `echo $PYTHONPATH` 逐段清理；必要时在终端手动 `unset PYTHONPATH` 后只保留 `source install/setup.bash` |
| `pkg_resources is deprecated` / `httpx` 报错 | `openai` 1.x 与旧 `httpx` 不兼容 | `pip install "httpx==0.27.2"` |
| `A module compiled using NumPy 1.x cannot be run in NumPy 2.x` | `pip install pymoveit2` 时把 numpy 升到 2.x | `python3 -m pip install "numpy<2"`（确认装进运行 ROS 的 python3.10）；不要在 `alohamini` 环境里乱升级 numpy |
| `cv2` 的 `CharucoBoard` API 报 `AttributeError` | OpenCV 版本不同（4.5 vs 5.x） | 按 `cv2.__version__` 选 API：5.x 用 `CharucoBoard((9,7), sq, mk, dict, ids=...)` + `setLegacyPattern(False)`；4.5 用旧接口 |

**终端自检**：

```bash
echo "CONDA=$CONDA_DEFAULT_ENV"; which python3; python3 --version; echo "PYTHONPATH=$PYTHONPATH"
```

## 2. 桥与执行使能

| 关键字 | 原因 | 处理 |
|---|---|---|
| `Waiting for service to become available...`（`command_enable`） | 服务名不对或硬件 launch 没起 | `ros2 service list | grep -i command`；栈 A 是 `/alohamini_lerobot_bridge/command_enable`，栈 B 是 `/alohamini_bridge/command_enable` |
| `command_enable` 返回 `success=false`，`message: "Disable commands before enabling a new command epoch"` | 上一个 command epoch 未关闭 | 重启 bridge/launch 后立即调用一次；或先调一次 `data: false`（若存在） |
| 返回 `success=true` 但 `every control resource remains unarmed` | 只打开 ROS 指令通道，底层执行器未武装 | 继续下一步动作；若机械臂完全不动，查 Host 侧扭矩使能（`enable_torque`） |
| `Goal request accepted!` 但不动 / `Goal was rejected by server` | 控制器拒收轨迹；或 Host 未使能 | 看 bridge 日志有没有 `ROS commands are disabled`；确认使能 |
| `PC/Host code mismatch`、`ROS commands are disabled` | 两端 framework 版本不一致 | `git rev-parse --short HEAD` 对齐两端（对话里切到 `786f11d10cc8`），重启 launch |
| `Fresh Host feedback is required` | bridge 没收到实时 `/joint_states` | 查树莓派 Host 是否在发状态；`ros2 topic echo /alohamini_lerobot_bridge/measured_joint_states --once`；等待 Host 稳定后再使能 |
| `joint states are not available yet`（pymoveit2） | 主线程死等 ZMQ 导致 ROS 回调不转 | 加 `MultiThreadedExecutor` 后台线程；或改用原生 `/move_action` |

## 3. MoveIt 规划 / 执行

| 关键字 | 原因 | 处理 |
|---|---|---|
| 错误码 `-4`（`FAILURE`）或 `99999` | 竖直姿态角度限制大导致 IK 无解/规划失败；目标点超出竖直可达半径；碰撞 | 姿态容差用 0.3 rad 级别并确认目标在竖直可达半径 0.28 m 内（**飞镖必须放在靠近机器人本体的桌面位置**）；抓取下限用 `EMERGENCY_MIN_TCP_Z=0.0655`；夹爪仍走 `right_gripper` 组（候选角度回退），不要改走 `/right_gripper_controller/gripper_cmd` |
| 错误码 `-1`/`-31` 等非 1 | 规划或执行失败 | 看 `move_group` 日志；先悬停点再目标点分步规划，减小单步跨度 |
| `Skipping invalid start state (invalid bounds)` / `joint ... outside bounds` | 关节当前角超出 URDF limit（如左 `shoulder_lift` 0.0307 > 0.0184） | 手动/零位校准把关节移回范围；RViz `Start State → Update`；或临时勾选 `Allow initial state outside bounds`（不推荐长期） |
| `Unable to sample any valid states` | 起始状态越界或目标不可达 | 同上 |
| 规划成功但机械臂不动 | 没 `command_enable`；控制器未武装；轨迹被拒 | 见第 2 节 |
| 夹爪不动 / 卡在“等待夹爪服务” | Action 名或类型不对（`FollowJointTrajectory` vs `GripperCommand`） | `ros2 action list | grep gripper`、`ros2 action info <name>`；栈 A 用 `/right_gripper_controller/gripper_cmd`，等不到时加超时不要死等 |
| `pymoveit2` 报 `set_target_pose`/`set_pose_target`/`sync` 不存在 | pymoveit2 版本 API 变动 | 先 `python3 -c "from pymoveit2 import MoveIt2; print(dir(MoveIt2))"` 看实际方法；或直接用 `/move_action`（推荐） |
| 报 `No module named 'moveit_commander'` | 在 conda 或错误 PYTHONPATH 下跑 | 用系统 python3.10 + `source /opt/ros/humble/setup.bash`；或改用 `pymoveit2`/原生 Action |

## 4. RealSense / 相机

| 关键字 | 原因 | 处理 |
|---|---|---|
| `No module named 'pyrealsense2'`（树莓派） | ARM 上 pip 装的轮子不存在或安装失败 | 用 `pyrealsense2-extended` 或源码编译 librealsense，确认装进了当前 conda 环境 |
| `RuntimeError: failed to set power state` / `No device connected` | USB 权限、供电不稳、相机被别的进程占用 | 装 udev 规则；`lsusb` 确认 `8086:0b3a`；给相机单独供电；确认没有第二个进程打开它 |
| `lsusb` 看不到设备 | 掉线/供电不足 | 换 USB 口/外接供电 Hub；`rs-enumerate-devices` 复位；`hardware_reset()` 重试 |
| 序列号不一致 | sysfs 的 iSerial ≠ SDK 的序列号 | **以 SDK `camera_info.serial_number` 为准**（对话里是 `262522074228`） |
| SDK 能读设备但打不开 | USB 供电/权限 | udev 规则 + `sudo udevadm trigger`；检查 `ls -l /dev/video*` 权限组（`plugdev`/`video`） |
| 摄像头图像全黑 | 打开了错误设备（笔记本摄像头）或未启动 Host | 核对 `/dev/video*` 与设备号（对话里前摄是 `/dev/video6`）；用 RealSense SDK 指定序列号 |
| 相机掉线引发 Host 崩溃 | Host `camera.py` 里 `cv2`/`timing`/`preview_stride` 只在某一分支定义 | 按 06 第 2 节把这些变量提到分支外 |
| lerobot `ImageServer` 卡在“端口 LISTEN 但没图” | 内置 ZMQ 封装问题 | 用 `reference/raspberrypi/simple_image_server.py`（OpenCV 直接读 `/dev/video6`，REP 发 JPEG） |

## 5. 语音链路

| 关键字 | 原因 | 处理 |
|---|---|---|
| `DEEPSEEK_API_KEY 未设置` | 没导出环境变量 | `export DEEPSEEK_API_KEY='sk-...'` |
| `未知 DSL 类型: RAISE_ARMS` / `PICK_BOTTLE` | `dsl_validator.py` 旧版 | 用 `reference/voice/dsl_validator.py` 覆盖 |
| `FunASR 未就绪，回退到 Google STT` | funasr 没装成功 | 可用则忽略；Google STT 需要外网 |
| `Full dictionary is not installed for 'zh'` | 树莓派 espeak 缺中文 | 忽略（用的是 edge-tts + aplay），或安装中文 espeak 包 |
| `aplay: audio open error: Unknown error 524` | 音频设备被占用/未释放 | `fuser -k /dev/snd/*` 或重启；播放脚本前先清理 |
| 网络错误 / `gnutls_handshake() failed` / 代理问题 | `ALL_PROXY` 等代理变量拦了外网 | `unset ALL_PROXY http_proxy https_proxy`；检查 DNS |
| 语音指令识别成错误颜色 | 检测脚本的 HSV 阈值与实物颜色不一致（对话里因 BGR/RGB 混乱把蓝色设成红色阈值） | 用 `debug_viewer` 看实际画面再改阈值 |
| 子进程卡住不返回 | 视觉脚本里的 `cv2.imshow` 在无 GUI/子进程里阻塞 | 用去掉 GUI 的 `move_lift_with_vision_5.py`（reference 版本已去掉） |

## 6. 相机与手眼标定

| 关键字 | 原因 | 处理 |
|---|---|---|
| `角点太少或未检测到` | 标定板太小/太斜/反光/被遮挡 | 让棋盘覆盖画面四角+中心，拍 25–30 张，保持平整 |
| `too few corners`、看不到绿色十字 | `legacyPattern` 或 IDs 不匹配 | 确认板参数（9×7、26 mm、18.7 mm、IDs 300–330、DICT_5X5_1000） |
| 手眼矩阵结果怪（Z 为负、X 反号） | 光学系 `(X右,Y下,Z前)` 直接乘了按 ROS 系标定的矩阵 | 反投影后改为 `p_cam = [z_cam, -x_cam, -y_cam, 1]` 再乘矩阵（见 03） |
| 视觉 Z 与 TCP 差固定值 | 标定板/夹爪高度基准不同（拆装夹爪引入 10–19 cm） | 用 `tf2_echo` 实测差值后固定补偿；换装配必重标 |
| 取逆矩阵后更乱 | 标定输出已经是 `T_cam2base`，取逆变成反向 | 还原，不要取逆；按坐标轴映射处理 |
| `No space left on device`（安装时） | 树莓派 SD 卡空间不足，PyTorch 约 484 MB | 清理 `~/librealsense/build`、pip 缓存、conda 包缓存；扩展 `/tmp`（`tmpfs` 仅 1G 会先满） |
| `dpkg` 被中断 / fdisk 改分区后 SSH 断开 | 系统检测分区变化重启 | 等待重启；尽量别动 SD 卡分区表 |

## 7. 树莓派音频 / 系统

| 关键字 | 处理 |
|---|---|
| `vcgencmd: Can't open device file: /dev/vcio` | 加 udev 规则或 `newgrp` 重新登录；必要时手动 `mknod /dev/vcio c 100 0` 并持久化 |
| `throttled` 非 0 | 供电不足；换 5V/5A 电源、短粗线、避免 USB 过载 |
| 升降轴 `transport=-6` | 供电/共地；减少连续大幅升降，检查动力电源负载 |
| USB 相机/RealSense 启动就掉 | 升降轴回零电流尖峰拖垮共地电源；给相机单独供电、检查地线 |

## 8. 快速定位流程

1. `echo $CONDA_DEFAULT_ENV; which python3` → 是不是环境混了；
2. `ros2 node list` / `ros2 topic hz /joint_states` → 链路是否活着；
3. `ros2 service list | grep command` → 桥服务名；
4. `ros2 action list | grep -E "move_action|gripper"` → 规划与夹爪接口；
5. 看 `bridge` 与 `move_group` 的终端日志，关键字 `mismatch / disabled / stale / rejected / bounds`；
6. 再回到对应的 04/05/06 章节。