# 02 环境搭建

## 0. 前置检查

```bash
# PC 与树莓派互通
ping -c 3 <PI_IP>
nc -zv <PI_IP> 5555      # 栈 A：指令通道
nc -zv <PI_IP> 5556      # 栈 A：图像通道
nc -zv <PI_IP> 5558      # 栈 B：飞镖检测 PUB
```

确认 ROS 2 Humble 已装（`ls /opt/ros/humble/setup.bash`）。栈 A 与栈 B 都要求 PC 是 Ubuntu 22.04 + ROS 2 Humble（系统 Python 3.10）。

---

## 1. 树莓派：栈 A（蓝方块 + 语音）环境

```bash
# 克隆（对话中位置为 /home/pi5/lerobot_alohamini，用户名可能是 pi5）
cd ~
git clone https://github.com/liyiteng/lerobot_alohamini.git
cd lerobot_alohamini

# conda 环境（对话里环境名就是 lerobot_alohamini，Python 3.12）
conda create -n lerobot_alohamini python=3.12 -y
conda activate lerobot_alohamini
pip install -e ".[aloha]"      # 如无此 extra，按仓库 docs/alohamini/install.md 安装
```

依赖与串口权限按仓库文档 `docs/alohamini/install.md` 配置（串口权限、Hugging Face 登录等）。

**USB 摄像头确认**（接前摄）：

```bash
ls /dev/video*
v4l2-ctl --list-devices
# 直接验证取图（把 6 换成实际节点）
python3 -c "import cv2; cap=cv2.VideoCapture(6); ret, f=cap.read(); print(ret, None if f is None else f.shape); cap.release()"
```

对话里前摄最终走的是 `/dev/video6`（OpenCV 直接能读到画面），lerobot 自带 `ImageServer` 封装卡死时，用 `reference/raspberrypi/simple_image_server.py` 替代。

**音频工具**：

```bash
which arecord aplay
arecord -l          # 确认麦克风卡，对话里是 plughw:CARD=amcameraforward,DEV=0
aplay -l
```

---

## 2. 树莓派：栈 B（飞镖）环境

按 `alohamini-framework` 官方文档安装（仓库 `docs/zh-CN/install.md`），要点：

```bash
conda create -n alohamini_host --file env/host-linux-aarch64.lock   # 或按 env/README.md
conda activate alohamini_host
# 仓库根目录可编辑安装
pip install -e .
```

### 2.1 RealSense D435i 在树莓派上的安装（栈 B 需要）

> 2026-12-18 复核：当前 `alohamini-framework` 已原生集成 D435i（`alohamini/hardware/realsense.py` 与 `camera.py` 里的 `realsense_serial` 支持），Host 直接加 `--cameras forward_d435i --realsense-serial <SDK序列号>`、按需加 `--realsense-depth` 即可，**不需要再按下面 06 的手工改码步骤**。下面内容保留给使用 2026-11 旧版本的情况。

PyPI 的 `pyrealsense2` 轮子主要面向 x86，树莓派 ARM 上直接 `pip install pyrealsense2` 会失败。对话里可行的路线：

1. **Ubuntu 22.04 虚拟环境**（对话里的树莓派实际是 Ubuntu 22.04，非 Raspberry Pi OS）：
   ```bash
   # 在 ~/librealsense 下按官方脚本编译；或安装 Intel 的扩展包
   pip install pyrealsense2-extended   # 对话里最终用的包名，ARM 上可装
   ```
2. **源码编译 librealsense**（早期在 Raspberry Pi OS 上尝试，耗时很长）：
   ```bash
   git clone https://github.com/IntelRealSense/librealsense.git
   cd librealsense
   ./scripts/libuvc_installation.sh
   mkdir build && cd build
   cmake .. -DBUILD_PYTHON_BINDINGS=ON -DPYTHON_EXECUTABLE=$(which python)
   make -j2
   sudo make install
   ```
3. **udev 权限**（否则 SDK 报无权限 / `No device connected`）：
   ```bash
   # 下载 Intel 官方 udev 规则
   sudo curl -o /etc/udev/rules.d/99-realsense-libusb.rules \
     https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```
4. **验证**：
   ```bash
   python3 -c "import pyrealsense2 as rs; ctx=rs.context(); print([d.get_info(rs.camera_info.serial_number) for d in ctx.query_devices()])"
   ```

> 序列号以 SDK 返回为准。对话里 sysfs 读到 `262723060113`，SDK 实际返回 `262522074228`，最终全部改用后者。

### 2.2 树莓派供电排查（相机/升降轴掉线必查）

```bash
vcgencmd get_throttled          # 0x0 表示无欠压/限流
vcgencmd measure_volts core
# 打开 USB 最大电流
sudo sed -i 's/#usb_max_current_enable=1/usb_max_current_enable=1/' /boot/firmware/config.txt
# 重启后确认
vcgencmd get_config int | grep usb_max
```

若启动机器人（升降轴回零）时 D435i 掉线：给相机单独供电（带外接电源的 USB 3.0 Hub），或把相机数据线换到其他 USB 口；同时检查 12V 动力电源与树莓派是否共地。

---

## 3. PC：ROS 2 工作空间（栈 A：alohamini_ros2）

```bash
cd ~
git clone https://github.com/annncatto/alohamini_ros2.git
cd alohamini_ros2

source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

**必须用系统 Python 3.10 编译**，不要在 conda 环境里执行 `colcon build`。如果终端默认激活了 `(base)` 或 `(alohamini)`，先 `conda deactivate`，再确认：

```bash
which python3          # 应为 /usr/bin/python3
python3 --version      # 应为 Python 3.10.x
echo $PYTHONPATH       # 不应包含 conda 的 site-packages
```

`alohamini_lerobot_bridge` 依赖 `pyzmq` 等：

```bash
python3 -c "import zmq; print(zmq.__version__)"
```

`pymoveit2` 在对话里由 `pip` 装到了 conda 环境，后续出现 NumPy 被升级到 2.x、破坏 mplib/robotwin 的连锁问题；**栈 A/B 中都不建议把 `pymoveit2` 装进主 conda 环境**，优先用原生 `/move_action`（见 04、06）。

### 3.1 启动栈 A（PC）

```bash
# 终端 A（PC）：启动 MoveIt + bridge + 控制器
source /opt/ros/humble/setup.bash
unset PYTHONPATH
source ~/alohamini_ros2/install/setup.bash
ros2 launch alohamini_moveit_config hardware_execution.launch.py \
  host:=<PI_IP> \
  arm_mapping_dir:=$HOME/.config/alohamini/<PI_IP>

# 终端 B（PC）：使能指令通道
ros2 service call /alohamini_lerobot_bridge/command_enable std_srvs/srv/SetBool '{data: true}'
```

> 对话后期（`alohamini_ros2` README）推荐的新入口是 `ros2 launch alohamini_bringup hardware.launch.py host:=<PI_IP> arm_mapping_dir:=... enable_moveit:=true use_rviz:=true`；如果你仓库里存在该 launch，优先用它。`hardware_execution.launch.py` 在新版里已标记 deprecated（仅启动 MoveIt，不连硬件），以你的仓库实际为准，用 `ros2 launch alohamini_moveit_config hardware_execution.launch.py --show-args` 核对。

#### 树莓派侧（栈 A）

```bash
conda activate lerobot_alohamini
cd ~/lerobot_alohamini
# 语音控制（AlohaMini 2edu）
python -m lerobot.robots.alohamini.alohamini_host --robot_model alohamini2edu
# 蓝色方块抓取（AlohaMini 2 Pro）
# python -m lerobot.robots.alohamini.alohamini_host --robot_model alohamini2pro
```

等日志出现 `Lift axis homed to 0mm` 且不再刷错，再启动图像服务（如果 PC 脚本需要 5556）：

```bash
# 终端（树莓派）：确认视频节点号后再启动
python3 ~/simple_image_server.py
```

---

## 4. PC：alohamini-framework 的 ROS 2 栈（栈 B：飞镖）

PC 的 framework 目录在 `~/Alohamini`，ROS 2 工作空间安装目录在 `~/Alohamini/ros2/install`。**PC 端必须先退出所有 conda 环境**，再用系统 ROS 2 Humble（不要 `conda activate alohamini`）：

```bash
# PC 终端 1：启动 launch
conda deactivate
conda deactivate
source /opt/ros/humble/setup.bash
source ~/Alohamini/ros2/install/setup.bash
ros2 launch alohamini_bringup hardware.launch.py \
  host:=<PI_IP> \
  robot_model:=alohamini2pro \
  enable_moveit:=true \
  use_rviz:=true

# PC 终端 2：确认 RViz 姿态与实物一致后使能
conda deactivate
conda deactivate
source /opt/ros/humble/setup.bash
source ~/Alohamini/ros2/install/setup.bash
ros2 service call /alohamini_bridge/command_enable std_srvs/srv/SetBool '{data: true}'
```

> 服务名以你当前安装为准：实机用到的是 `/alohamini_bridge/command_enable`；部分上游版本是 `/alohamini_lerobot_bridge/command_enable`，用 `ros2 service list | grep command_enable` 核对。

**编译（如改了 bridge 等源码）**：

```bash
cd ~/Alohamini/ros2_ws      # 或你的 framework ros2 工作空间
unset PYTHONPATH
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

如果 `colcon build` 报 `ament_package` / `catkin_pkg` 找不到，是 CMake 调到了 conda 的 Python 3.12：确认 `-DPython3_EXECUTABLE=/usr/bin/python3` 且 `unset PYTHONPATH`；若系统 Python 确实缺包，用 pip 给它装：

```bash
pip install ros-ament-package catkin_pkg      # 视报错补装；注意装进对的环境
```

### 4.1 树莓派侧（栈 B）

```bash
conda activate alohamini_host
cd ~/Alohamini
alohamini host --robot_model alohamini2pro
```

- 飞镖任务中 RealSense D435i 由树莓派检测脚本 `detect_3d_realsense.py` 独占打开，Host 不要再加 `--cameras forward`。
- 等 `Lift axis homed to 0mm` 与 `Waiting for commands...`，再在 PC 启动 launch。
- **两端 Git 提交一致**：PC 和树莓派都 `git rev-parse --short HEAD`，不一致就同步（对话中统一切到 `786f11d10cc8`）。

---

## 5. 两条铁律

1. **不要把 conda 激活进 ROS 终端**
   - 系统 ROS 2 Humble：Python 3.10，`/opt/ros/humble`
   - `alohamini` / `lerobot_alohamini` / `alohamini_host`：Python 3.12
   - 错误做法：在 `(alohamini)` 提示符下跑 `ros2 ...` 或 `colcon build` → `No module named rclpy`、`undefined symbol: PyType_FromMetaclass`、`_rclpy_pybind11.so` 加载失败。
   - 终端环境自检：`echo $CONDA_DEFAULT_ENV; which python3; echo $PYTHONPATH`。

2. **PC 与树莓派版本同步后再联调**
   - 任一端 `git pull` 后另一端同步并重新 `colcon build`；
   - 启动硬件 launch 后先调用一次 `command_enable`，再执行动作。

---

## 6. 环境验收清单

| 检查 | 命令 | 期望 |
|---|---|---|
| 树莓派 Host | `alohamini host --robot_model alohamini2pro` | 出现 `Lift axis homed to 0mm`，不刷错 |
| 栈 A 图像 | `python3 simple_image_server.py` | 5556 能返回 JPEG，PC `debug_viewer.py` 出画面 |
| 栈 A 桥使能 | `ros2 service call /alohamini_lerobot_bridge/command_enable ...` | 返回 `success=True` |
| ROS 节点状态 | `ros2 topic echo /alohamini_lerobot_bridge/measured_joint_states --once` | 15 个关节名与数值 |
| 栈 B RealSense | `python3 -c "import pyrealsense2..."` | 列出序列号 |
| 栈 B 检测 | `python3 detect_3d_realsense.py` | 打印 `[PUB] base=(...)` |
| 栈 B 抓取 | `python3 grasp_moveit_right.py` | 接收到坐标并规划执行 |