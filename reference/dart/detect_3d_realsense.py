#!/usr/bin/env python3
"""
树莓派端：RealSense D435i + YOLO 检测飞镖，反投影到 3D，
经手眼矩阵变换到 right_Base，通过 ZMQ 发布。
"""

import time
import json
import numpy as np
import cv2
import pyrealsense2 as rs
import zmq
from ultralytics import YOLO

# ================= 配置区 =================
MODEL_PATH = "/home/pi5/Alohamini/detection/best.pt"
HAND_EYE_PATH = "/home/pi5/Alohamini/detection/hand_eye_matrix.npy"
ZMQ_BIND = "tcp://*:5558"          # 树莓派监听，PC 端 connect
CONF_THRESHOLD = 0.5
PUBLISH_INTERVAL_S = 0.1            # 每 100ms 最多发一次，避免刷屏
# ==========================================

def main():
    # 加载手眼矩阵
    hand_eye = np.load(HAND_EYE_PATH).astype(np.float64)
    assert hand_eye.shape == (4, 4), "手眼矩阵必须是 4x4"
    print(f"Hand-eye matrix loaded from {HAND_EYE_PATH}")

    # ZMQ PUB
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind(ZMQ_BIND)
    print(f"ZMQ PUB bound to {ZMQ_BIND}")

    # RealSense
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    profile = pipeline.start(config)

    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()

    align = rs.align(rs.stream.color)
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    fx, fy, cx, cy = intr.fx, intr.fy, intr.ppx, intr.ppy
    print(f"Intrinsics: fx={fx:.2f} fy={fy:.2f} cx={cx:.2f} cy={cy:.2f}")

    # YOLO
    model = YOLO(MODEL_PATH)
    print("YOLO model loaded, starting loop...")

    last_pub = 0.0
    try:
        while True:
            frames = pipeline.wait_for_frames()
            aligned = align.process(frames)
            depth_frame = aligned.get_depth_frame()
            color_frame = aligned.get_color_frame()
            if not depth_frame or not color_frame:
                continue

            color = np.asanyarray(color_frame.get_data())
            depth = np.asanyarray(depth_frame.get_data())

            results = model(color, conf=CONF_THRESHOLD, verbose=False)

            if time.monotonic() - last_pub < PUBLISH_INTERVAL_S:
                continue

            for box in results[0].boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                conf = float(box.conf[0])
                u, v = (x1 + x2) // 2, (y1 + y2) // 2

                roi = 10
                ys, ye = max(0, v - roi), min(depth.shape[0], v + roi)
                xs, xe = max(0, u - roi), min(depth.shape[1], u + roi)
                valid = depth[ys:ye, xs:xe]
                valid = valid[valid > 0]
                if len(valid) == 0:
                    continue

                z_cam = float(np.median(valid) * depth_scale)
                x_cam = (u - cx) * z_cam / fx
                y_cam = (v - cy) * z_cam / fy

                # 手眼变换：相机坐标系 → right_Base
                p_cam = np.array([x_cam, y_cam, z_cam, 1.0], dtype=np.float64)
                p_base = hand_eye @ p_cam
                x_b, y_b, z_b = p_base[:3].tolist()

                payload = {
                    "x": x_b, "y": y_b, "z": z_b,
                    "confidence": conf,
                    "pixel": [u, v],
                    "cam_xyz": [x_cam, y_cam, z_cam],
                    "timestamp": time.time(),
                }
                pub.send_string(json.dumps(payload))
                last_pub = time.monotonic()
                print(f"[PUB] base=({x_b:.3f},{y_b:.3f},{z_b:.3f})m conf={conf:.2f}")

            # 调试预览（可选，树莓派上无头运行时注释掉）
            # cv2.imshow("Dart", color); cv2.waitKey(1)

    except KeyboardInterrupt:
        print("Stopped by user")
    finally:
        pipeline.stop()
        pub.close(0)
        ctx.term()


if __name__ == "__main__":
    main()
