# 03 相机标定与手眼标定

两条任务线都需要：**相机内参**（像素 → 相机系射线）与**手眼矩阵**（相机系 → 机器人基座系）。飞镖栈用的是 D435i + `right_Base`；蓝方块栈的视觉只做 2D 像素对准，不依赖手眼矩阵，但相机内参同样建议标一次。

## 1. 标定板规格

| 项 | 值 |
|---|---|
| 类型 | ChArUco（OpenCV `DICT_5X5_1000`） |
| 棋盘 | 9 × 7 格 |
| 方格边长 | 26 mm（0.026 m） |
| 标记边长 | 18.7 mm（0.0187 m） |
| ID 范围 | 300–330 |
| legacyPattern | `False` |

OpenCV 4.5 与 5.x 的 aruco API 不同：旧版是 `cv2.aruco.CharucoBoard_create(...)` + `board.ids = ...`；5.x 是 `cv2.aruco.CharucoBoard((9,7), sq, mk, dict, ids=np.arange(300,331))` + `board.setLegacyPattern(False)` + `board.generateImage(...)`。脚本报 `AttributeError` 时先看这一条。

## 2. 相机内参标定

**采集**（在 PC 上，D435i 直连电脑时最方便；树莓派上同理）：

- 写一个 `capture.py`：`cv2.VideoCapture` 打开相机，按 `s` 保存当前帧到 `charuco_images_pc/`，画面里棋盘要覆盖四角 + 中心，至少 25–30 张有效图。
- 注意别把笔记本自带摄像头当成 D435i 打开（对话里踩过：相机编号选错）。确认 `ls /dev/video*` 和 `v4l2-ctl --list-devices`，或用 RealSense SDK 指定序列号。

**计算**（`calibrate.py` 流程）：

- 对每张图 `detectMarkers` → `interpolateCornersCharuco`，有效角点 < 8 的图丢弃；
- `cv2.calibrateCamera(objPoints, imgPoints, gray.shape[::-1], None, None)`；
- 输出重投影误差与内参矩阵；保存为 `camera_calibration_pc.npz`，里面要有 `mtx`、`dist` 两个键（`calculate_hand_eye.py` 按这个文件名和键名读取）。

**验收**：对话里 30 张有效图，重投影误差 **0.2008 px**，评价为优秀；一般 < 0.5 px 可用。

```python
np.savez("camera_calibration_pc.npz", mtx=camera_matrix, dist=dist_coeffs)
```

## 3. 手眼标定（Eye-to-Hand：相机固定在头部，标定板夹在右夹爪）

### 3.1 原理与约定

- 待求：`T_cam2base`（4×4），把相机坐标系的点变换到 `right_Base`。
- 方程 AX = XB 的 OpenCV 形式：`cv2.calibrateHandEye(R_gripper2base, t_gripper2base, R_target2cam, t_target2cam, method=CALIB_HAND_EYE_TSAI)`。
- 位姿来源：ROS 2 TF，`right_Base → right_Fixed_Jaw`（标定板固定在夹爪上）；图像来源：树莓派 ZMQ 5556（`simple_image_server.py`）。

> 对话里做过一次“拆掉夹爪再装回”的改动，结果手眼矩阵把夹爪长度差算进了 Z，导致视觉 Z 比 TCP 高 18.8 cm，后来用固定补偿 `z_b -= 0.188` 修正。**建议标定时保持夹爪安装状态不变**；如果必须拆，记录下拆装前后的长度差。

### 3.2 采集步骤

1. 树莓派启动 Host 与图像服务（5556）；PC 启动 MoveIt launch 并 `command_enable`。
2. 把 ChArUco 板固定在右夹爪末端（夹住或贴牢），保持平面大致朝向相机。
3. 在 PC（已 `source /opt/ros/humble/setup.bash`）运行 `reference/calibration/capture_hand_eye.py`，先改文件顶部：
   ```python
   HOST = "<PI_IP>"                 # 树莓派 IP
   ZMQ_PORT = 5556
   BASE_FRAME = "right_Base"
   GRIPPER_FRAME = "right_Fixed_Jaw"
   SAVE_DIR = os.path.expanduser("~/hand_eye_forward")
   ```
4. 用 MoveIt / RViz 拖动右臂，让标定板出现在不同位置与倾角；看到绿色十字并显示 `READY` 时按 `s` 保存一组（图 + 位姿 JSON）；至少 15 组，建议 20–30 组，位姿要分散（不要只平移）。
5. 脚本支持断点续采（按已有 `0001.jpg` 编号继续）。

### 3.3 求解

把 `camera_calibration_pc.npz` 放到与 `calculate_hand_eye.py` 同目录，然后：

```bash
python3 reference/calibration/calculate_hand_eye.py
# 输出 hand_eye_matrix.txt（4×4，空格分隔）
```

`detect_3d_realsense.py` 读的是 `.npy`，转换一下：

```python
import numpy as np
T = np.loadtxt("hand_eye_matrix.txt")
np.save("hand_eye_matrix.npy", T)
```

把 `hand_eye_matrix.npy` 放到树莓派 `~/Alohamini/detection/`（或改脚本里的 `HAND_EYE_PATH`）。

### 3.4 验证（必做）

在 PC 上：

```bash
ros2 run tf2_ros tf2_echo right_Base right_tcp
```

把飞镖放在桌面某点，同时看 `detect_3d_realsense.py` 打印的 `[PUB] base=(x,y,z)` 与 `tf2_echo` 的 TCP 平移：

| 轴 | 期望 |
|---|---|
| X（前后） | 误差 1–2 cm 内 |
| Y（左右） | 误差 1–2 cm 内 |
| Z（上下） | 桌面物体应为小正值（约 +0.03 ~ +0.06 m） |

对话实测：修正坐标映射后视觉 `(0.238, -0.410, ...)` vs TCP `(0.237, -0.408, 0.038)`，X/Y 误差 1–2 mm，Z 固定差 0.188 m，补偿后对齐。

## 4. 坐标系修正（飞镖栈最关键的一步）

RealSense 光学系：**X 右、Y 下、Z 前**；ROS 手眼标定矩阵按 **X 前、Y 左、Z 上** 求解。直接把 `[x_cam, y_cam, z_cam]` 塞进矩阵会出现 X/Z 反号、Z 变负。修正方法（`detect_3d_realsense.py`）：

```python
# 反投影后、乘手眼矩阵前
p_cam = np.array([z_cam, -x_cam, -y_cam, 1.0], dtype=np.float64)
p_base = hand_eye @ np.array([x_cam, y_cam, z_cam, 1.0])   # 原始写法（错）
# 正确：
p_base = hand_eye @ p_cam
x_b, y_b, z_b = p_base[:3].tolist()
z_b -= 0.188     # 仅当你的标定/夹爪状态与对话一致时使用，按实测 TF 重新确定
```

注意：`z_b -= 0.188` 是当时特定装配下的经验补偿，**不是通用常数**；换机器人、换夹爪、重标定后必须重新用 `tf2_echo` 测一次。

## 5. 2D 视觉对齐（蓝方块栈）不需要手眼矩阵

蓝方块栈的目标是“让方块像素坐标落在画面 `(u*, v*)`”，通过底盘前后/左右移动把 `dx, dy` 收敛到容差内，不涉及 3D 反投影。需要的是：

- 相机画面（ZMQ 5556）；
- 颜色阈值函数找方块包围盒中心（BGR 下判断 `blue > red` 等）；
- `dx = u - u*`、`dy = v - v*` 与底盘 `vx/vy` 的方向映射（必须实测方向，不能照抄符号）。