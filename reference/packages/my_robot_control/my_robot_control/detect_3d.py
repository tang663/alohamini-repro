import cv2
import numpy as np
import pyrealsense2 as rs
from ultralytics import YOLO

# ================= 配置区 =================
# 替换为你刚刚训练出的 best.pt 的绝对路径
MODEL_PATH = "/home/a/alohamini_ros2/src/my_robot_control/my_robot_control/runs/detect/train-2/weights/best.pt"
# ==========================================

# 1. 初始化 D435i
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

print("正在启动相机...")
profile = pipeline.start(config)

# 获取深度比例（将深度图原始单位转为米）
depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()

# 对齐深度图到彩色图
align_to = rs.stream.color
align = rs.align(align_to)

# 获取彩色相机内参
color_intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
fx, fy = color_intrinsics.fx, color_intrinsics.fy
cx, cy = color_intrinsics.ppx, color_intrinsics.ppy

# 2. 加载 YOLO 模型
print("正在加载 YOLO 模型...")
model = YOLO(MODEL_PATH)
print("模型加载完成！开始检测，按 'Q' 退出。")

try:
    while True:
        # 等待对齐后的帧
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)
        depth_frame = aligned_frames.get_depth_frame()
        color_frame = aligned_frames.get_color_frame()

        if not depth_frame or not color_frame:
            continue

        # 转换为 numpy 数组
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())

        # 3. YOLO 推理（只检测 confidence > 0.5 的框）
        results = model(color_image, conf=0.5, verbose=False)

        # 4. 处理检测结果并计算 3D 坐标
        for box in results[0].boxes:
            # 获取边界框坐标
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            conf = float(box.conf[0])

            # 获取框的中心点像素坐标
            u = int((x1 + x2) / 2)
            v = int((y1 + y2) / 2)

            # 取中心点附近 10x10 像素区域的有效深度中值，抗干扰
            roi_size = 10
            y_start, y_end = max(0, v - roi_size), min(depth_image.shape[0], v + roi_size)
            x_start, x_end = max(0, u - roi_size), min(depth_image.shape[1], u + roi_size)
            roi = depth_image[y_start:y_end, x_start:x_end]
            valid_depths = roi[roi > 0]

            if len(valid_depths) == 0:
                # 如果没有有效深度，在画面上提示
                cv2.putText(color_image, "No Depth", (x1, y1 - 10), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                continue

            # 计算深度（米）
            depth_m = np.median(valid_depths) * depth_scale

            # 5. 反投影到相机坐标系 (X, Y, Z) - 单位：米
            X = (u - cx) * depth_m / fx
            Y = (v - cy) * depth_m / fy
            Z = depth_m

            # 绘制结果
            cv2.rectangle(color_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.circle(color_image, (u, v), 4, (0, 0, 255), -1)
            
            # 在画面上显示坐标信息
            text = f"X:{X:.3f} Y:{Y:.3f} Z:{Z:.3f} m"
            cv2.putText(color_image, text, (x1, y1 - 10), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            print(f"检测到飞镖: X={X:.3f}m, Y={Y:.3f}m, Z={Z:.3f}m, 置信度={conf:.2f}")

        # 显示画面
        cv2.imshow("Dart 3D Detection", color_image)
        
        # 按 Q 退出
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    print("程序已退出。")
