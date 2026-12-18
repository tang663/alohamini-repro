#!/usr/bin/env python3
import cv2
import numpy as np
import zmq
import os
import time
import json
import threading
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
import glob
import gc  # 🌟 新增：垃圾回收

# 🌟 核心修复：强制使用 xcb，防止 Wayland 下 OpenCV 弹窗导致内存崩溃
os.environ["QT_QPA_PLATFORM"] = "xcb"

# ============ 配置 ============
HOST = "192.168.43.4"
ZMQ_PORT = 5556
CAMERA_NAME = "forward"
SAVE_DIR = os.path.expanduser("~/hand_eye_forward")
BASE_FRAME = "right_Base"     
GRIPPER_FRAME = "right_Fixed_Jaw" 

SQUARE_LENGTH = 0.026     
MARKER_LENGTH = 0.0187    
MIN_CORNERS_TO_SAVE = 8   

os.makedirs(os.path.join(SAVE_DIR, "images"), exist_ok=True)
os.makedirs(os.path.join(SAVE_DIR, "poses"), exist_ok=True)

# 初始化标定板检测器
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
custom_ids = np.arange(300, 331)
board = cv2.aruco.CharucoBoard((9, 7), SQUARE_LENGTH, MARKER_LENGTH, aruco_dict, ids=custom_ids)
board.setLegacyPattern(False)

# 🌟 限制 OpenCV 线程，降低内存和 CPU 消耗
cv2.setNumThreads(1)

# ============ ZMQ ============
ctx = zmq.Context()
sock = ctx.socket(zmq.REQ)
sock.setsockopt(zmq.RCVTIMEO, 1000)
sock.setsockopt(zmq.SNDTIMEO, 1000)
sock.setsockopt(zmq.LINGER, 0)
sock.connect(f"tcp://{HOST}:{ZMQ_PORT}")

def get_image(target):
    try:
        sock.send(b"")
        resp = sock.recv_multipart()
        idx = 1
        while idx + 1 < len(resp):
            try:
                name = resp[idx].decode().strip()
            except:
                idx += 2
                continue
            if name == target:
                nparr = np.frombuffer(resp[idx+1], np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                return img
            idx += 2
        return None
    except:
        return None

# ============ ROS 2 TF ============
class TFNode(Node):
    def __init__(self):
        super().__init__('tf_grab')
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

    def get(self):
        try:
            return self.buf.lookup_transform(
                BASE_FRAME, GRIPPER_FRAME, rclpy.time.Time())
        except:
            return None

def main():
    rclpy.init()
    node = TFNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    existing_imgs = glob.glob(os.path.join(SAVE_DIR, "images", "*.jpg"))
    count = len(existing_imgs) 
    print(f"✅ 发现已有 {count} 组数据，将从第 {count} 组继续采集。")

    print(f"尝试连接相机 ZMQ: tcp://{HOST}:{ZMQ_PORT}")
    
    img_ready = False
    for i in range(10):
        img = get_image(CAMERA_NAME)
        if img is not None:
            print(f"✅ ZMQ 图像连接成功! 尺寸: {img.shape}")
            img_ready = True
            break
        print(f"  等待图像... ({i+1}/10)")
        time.sleep(1)
    
    if not img_ready:
        print("❌ 错误: 无法获取图像。")
        return

    print("正在等待 ROS2 TF...")
    tf_ready = False
    for i in range(10):
        if node.get() is not None:
            print("✅ TF 树已就绪")
            tf_ready = True
            break
        print(f"  等待 TF... ({i+1}/10)")
        time.sleep(1)

    print("\n=== 操作说明 ===")
    print("1. 移动机械臂，让标定板在画面中倾斜、旋转。")
    print("2. 看到画面出现绿色十字并显示 READY 时，按 's' 保存。")
    print("3. 按 'q' 退出。")

    loop_count = 0
    while True:
        img = get_image(CAMERA_NAME)
        if img is None:
            time.sleep(0.05)
            continue
        
        pose = node.get()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        disp = img.copy()

        corners, ids, rejected = cv2.aruco.detectMarkers(gray, aruco_dict)
        is_ready = False
        num_corners = 0

        if ids is not None and len(corners) > 0:
            cv2.aruco.drawDetectedMarkers(disp, corners, ids)
            retval, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
                corners, ids, gray, board, minMarkers=0
            )
            num_corners = len(charuco_corners) if charuco_corners is not None else 0
            
            if num_corners >= MIN_CORNERS_TO_SAVE:
                is_ready = True
                cv2.aruco.drawDetectedCornersCharuco(disp, charuco_corners, charuco_ids, (0, 255, 0))
                cv2.putText(disp, f"READY! {num_corners}", (20, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 3)
            else:
                cv2.putText(disp, f"Too Few: {num_corners}", (20, 40),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 165, 255), 2)
        else:
            cv2.putText(disp, "Searching...", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)

        if pose is not None:
            t = pose.transform.translation
            cv2.putText(disp, f"T({t.x:.3f},{t.y:.3f},{t.z:.3f})", (20, 80),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
        else:
            cv2.putText(disp, "NO TF", (20, 80),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            is_ready = False 

        cv2.putText(disp, f"Count: {count}", (20, 110),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("Hand-Eye Capture", disp)
        k = cv2.waitKey(1) & 0xFF

        if k == ord('s'):
            if not is_ready:
                print("❌ 保存失败：标定板未识别完整，或 TF 未就绪！")
                continue
            
            img_name = os.path.join(SAVE_DIR, "images", f"{count:04d}.jpg")
            cv2.imwrite(img_name, img)
            
            t = pose.transform.translation
            r = pose.transform.rotation
            with open(os.path.join(SAVE_DIR, "poses", f"{count:04d}.json"), 'w') as f:
                json.dump({
                    "base_frame": BASE_FRAME,
                    "gripper_frame": GRIPPER_FRAME,
                    "translation": {"x": t.x, "y": t.y, "z": t.z},
                    "rotation": {"x": r.x, "y": r.y, "z": r.z, "w": r.w},
                }, f, indent=2)
                
            print(f"✅ 已保存第 {count} 组: T({t.x:.3f},{t.y:.3f},{t.z:.3f}), 角点 {num_corners}")
            count += 1
            cv2.waitKey(300)

        elif k == ord('q'):
            break
            
        # 🌟 每 50 帧强制清理一次内存
        loop_count += 1
        if loop_count % 50 == 0:
            gc.collect()

    print(f"\n采集结束，共保存 {count} 组有效数据。")
    sock.close(); ctx.term(); cv2.destroyAllWindows()
    node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
