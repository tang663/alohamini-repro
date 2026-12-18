import cv2
import pyrealsense2 as rs
import numpy as np
import os

# 你的目标保存路径
SAVE_DIR = "/home/a/alohamini_ros2/src/my_robot_control/my_robot_control/imagedataset"
os.makedirs(SAVE_DIR, exist_ok=True)

# 初始化相机
pipeline = rs.pipeline()
config = rs.config()
# 只开彩色流，分辨率设为 640x480（YOLO 训练最常用的尺寸）
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

print("正在启动相机...")
pipeline.start(config)

count = 200
print("\n=== 采集说明 ===")
print("按 'S' 键保存当前画面")
print("按 'Q' 键退出")
print("================\n")

try:
    while True:
        # 等待彩色帧
        frames = pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            continue

        # 转换为 OpenCV 格式
        image = np.asanyarray(color_frame.get_data())

        # 在画面上显示当前已保存的数量
        display_img = image.copy()
        cv2.putText(display_img, f"Saved: {count}", (20, 40), 
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        
        cv2.imshow("D435i Capture (Press 'S' to Save, 'Q' to Quit)", display_img)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('s') or key == ord('S'):
            # 保存图片
            filename = os.path.join(SAVE_DIR, f"dart_{count:04d}.jpg")
            cv2.imwrite(filename, image)
            print(f"已保存: {filename}")
            count += 1
        elif key == ord('q') or key == ord('Q'):
            break

finally:
    pipeline.stop()
    cv2.destroyAllWindows()
    print(f"\n采集结束，共保存了 {count} 张图片到 {SAVE_DIR}")
