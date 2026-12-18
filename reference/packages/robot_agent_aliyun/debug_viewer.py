#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
实时查看树莓派图像 + 红色方块检测结果 (带动态调参 UI)
"""

import zmq
import cv2
import numpy as np
import time

# ========== 配置 ==========
HOST = "192.168.8.121"
PORT = 5556
TARGET_PIXEL_X = 340
TARGET_PIXEL_Y = 240
IMAGE_TIMEOUT_MS = 1000

def order_points(pts):
    rect = np.zeros((4, 2), dtype=np.float32)
    s = pts.sum(axis=1)
    rect[0] = pts[np.argmin(s)]
    rect[2] = pts[np.argmax(s)]
    diff = np.diff(pts, axis=1)
    rect[1] = pts[np.argmin(diff)]
    rect[3] = pts[np.argmax(diff)]
    return rect

def is_rectangular(approx, angle_tol):
    if len(approx) != 4:
        return False
    pts = approx.reshape(4, 2).astype(np.float32)
    pts = order_points(pts)
    for i in range(4):
        p1 = pts[i]
        p2 = pts[(i + 1) % 4]
        p3 = pts[(i + 2) % 4]
        v1 = p1 - p2
        v2 = p3 - p2
        n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
        if n1 < 1e-6 or n2 < 1e-6:
            return False
        cos_a = np.dot(v1, v2) / (n1 * n2)
        cos_a = np.clip(cos_a, -1.0, 1.0)
        angle = np.degrees(np.arccos(cos_a))
        if abs(angle - 90) > angle_tol:
            return False
    return True

def empty_callback(x):
    pass

def main():
    print(f"📷 连接 {HOST}:{PORT} (红色方块检测模式)")
    
    # 创建窗口
    cv2.namedWindow('Debug Viewer', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('Debug Viewer', 800, 600)
    cv2.namedWindow('Mask (调参)', cv2.WINDOW_NORMAL)
    cv2.resizeWindow('Mask (调参)', 400, 300)

    # 创建滑动条 (红色需要两段 HSV 范围，跨越 0 轴)
    cv2.createTrackbar('H_min1', 'Mask (调参)', 0, 180, empty_callback)
    cv2.createTrackbar('H_max1', 'Mask (调参)', 10, 180, empty_callback)
    cv2.createTrackbar('H_min2', 'Mask (调参)', 170, 180, empty_callback)
    cv2.createTrackbar('H_max2', 'Mask (调参)', 180, 180, empty_callback)
    
    cv2.createTrackbar('S_min', 'Mask (调参)', 80, 255, empty_callback)
    cv2.createTrackbar('V_min', 'Mask (调参)', 60, 255, empty_callback)
    
    # 创建滑动条 (形状过滤)
    cv2.createTrackbar('Min_Area', 'Mask (调参)', 200, 5000, empty_callback)
    cv2.createTrackbar('Min_Fill (%)', 'Mask (调参)', 65, 100, empty_callback)

    ctx = zmq.Context()
    sock = ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.RCVTIMEO, IMAGE_TIMEOUT_MS)
    sock.setsockopt(zmq.SNDTIMEO, IMAGE_TIMEOUT_MS)
    sock.setsockopt(zmq.LINGER, 0)
    sock.connect(f"tcp://{HOST}:{PORT}")

    frame_count = 0
    fail_count = 0

    while True:
        try:
            sock.send(b"")
            response = sock.recv_multipart()

            if len(response) < 3:
                continue

            img_data = response[2]
            nparr = np.frombuffer(img_data, np.uint8)
            img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

            if img is None:
                continue

            frame_count += 1
            display = img.copy()
            h, w = display.shape[:2]

            # ========== 1. 获取滑动条参数 ==========
            h_min1 = cv2.getTrackbarPos('H_min1', 'Mask (调参)')
            h_max1 = cv2.getTrackbarPos('H_max1', 'Mask (调参)')
            h_min2 = cv2.getTrackbarPos('H_min2', 'Mask (调参)')
            h_max2 = cv2.getTrackbarPos('H_max2', 'Mask (调参)')
            s_min = cv2.getTrackbarPos('S_min', 'Mask (调参)')
            v_min = cv2.getTrackbarPos('V_min', 'Mask (调参)')
            
            min_area = cv2.getTrackbarPos('Min_Area', 'Mask (调参)')
            min_fill_ratio = cv2.getTrackbarPos('Min_Fill (%)', 'Mask (调参)') / 100.0

            # ========== 2. 生成 Mask (红色) ==========
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            
            lower_red1 = np.array([h_min1, s_min, v_min])
            upper_red1 = np.array([h_max1, 255, 255])
            mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
            
            lower_red2 = np.array([h_min2, s_min, v_min])
            upper_red2 = np.array([h_max2, 255, 255])
            mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

            mask = cv2.bitwise_or(mask1, mask2)

            # 形态学操作去噪
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

            # ========== 3. 寻找轮廓 ==========
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            best = None

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < min_area or area > 200000:
                    continue

                peri = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
                if len(approx) != 4:
                    continue
                if not is_rectangular(approx, 35):
                    continue

                x, y, ww, hh = cv2.boundingRect(approx)
                if hh == 0:
                    continue
                aspect_ratio = float(ww) / hh
                if aspect_ratio < 0.4 or aspect_ratio > 2.5:
                    continue
                
                fill_ratio = area / (ww * hh)
                if fill_ratio < min_fill_ratio:
                    continue

                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    score = area * fill_ratio
                    
                    if best is None or score > best['score']:
                        best = {
                            'center': (cx, cy),
                            'area': area,
                            'score': score,
                            'contour': contour
                        }

            # ========== 4. 绘图 ==========
            cv2.drawMarker(display, (TARGET_PIXEL_X, TARGET_PIXEL_Y),
                           (0, 255, 255), cv2.MARKER_CROSS, 30, 2)
            cv2.circle(display, (TARGET_PIXEL_X, TARGET_PIXEL_Y), 50, (0, 255, 255), 1)

            if best is not None:
                cx, cy = best['center']
                x, y, ww, hh = cv2.boundingRect(best['contour'])
                
                cv2.rectangle(display, (x, y), (x + ww, y + hh), (0, 255, 0), 2)
                cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
                cv2.arrowedLine(display, (cx, cy), (TARGET_PIXEL_X, TARGET_PIXEL_Y), (255, 0, 255), 2, tipLength=0.05)
                
                info = f'Found ({cx},{cy}) Area:{int(best["area"])}'
                cv2.putText(display, info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            else:
                cv2.putText(display, 'No Red Block Detected', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            cv2.putText(display, f'Frame: {frame_count} Fail: {fail_count}', (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

            cv2.imshow('Debug Viewer', display)
            cv2.imshow('Mask (调参)', mask)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:
                break

        except zmq.Again:
            fail_count += 1
            print(f'⚠️ 超时 (#{fail_count})')
            sock.close()
            sock = ctx.socket(zmq.REQ)
            sock.setsockopt(zmq.RCVTIMEO, IMAGE_TIMEOUT_MS)
            sock.setsockopt(zmq.SNDTIMEO, IMAGE_TIMEOUT_MS)
            sock.setsockopt(zmq.LINGER, 0)
            sock.connect(f"tcp://{HOST}:{PORT}")
            time.sleep(0.2)
            
        except KeyboardInterrupt:
            break

    cv2.destroyAllWindows()
    sock.close()
    ctx.term()
    print('⏹️ 退出')

if __name__ == '__main__':
    main()
