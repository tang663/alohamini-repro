#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
实时查看树莓派图像（无GUI版本，保存图片到文件）
- 每 N 帧保存一张 JPG 到 debug_images/
- 用图片查看器打开该目录
"""

import zmq
import cv2
import numpy as np
import time
import os

# ========== 配置 ==========
HOST = "192.168.8.108"
TARGET_PIXEL_X = 340
TARGET_PIXEL_Y = 213
IMAGE_TIMEOUT_MS = 1000
SAVE_EVERY_N = 3           # 每 3 帧保存一张
OUTPUT_DIR = "debug_images"

os.makedirs(OUTPUT_DIR, exist_ok=True)

# 红色检测参数
MIN_AREA = 200
MAX_AREA = 200000
MIN_FILL_RATIO = 0.65
ASPECT_RANGE = (0.4, 2.5)
ANGLE_TOLERANCE = 35


def order_points(pts):
    rect = np.zeros((4, 2), dtype=np.float32)
    s = pts.sum(axis=1)
    rect[0] = pts[np.argmin(s)]
    rect[2] = pts[np.argmax(s)]
    diff = np.diff(pts, axis=1)
    rect[1] = pts[np.argmin(diff)]
    rect[3] = pts[np.argmax(diff)]
    return rect


def is_rectangular(approx, angle_tol=35):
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


def detect_red_square(image):
    if image is None:
        return None, None, []

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    lower_red1 = np.array([0, 80, 60])
    upper_red1 = np.array([10, 255, 255])
    lower_red2 = np.array([170, 80, 60])
    upper_red2 = np.array([180, 255, 255])

    mask = cv2.bitwise_or(
        cv2.inRange(hsv, lower_red1, upper_red1),
        cv2.inRange(hsv, lower_red2, upper_red2)
    )

    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    candidates = []
    all_contours = []

    for contour in contours:
        area = cv2.contourArea(contour)
        M = cv2.moments(contour)
        if M['m00'] != 0:
            cx_all = int(M['m10'] / M['m00'])
            cy_all = int(M['m01'] / M['m00'])
            all_contours.append({
                'center': (cx_all, cy_all),
                'area': area,
            })

        if area < MIN_AREA or area > MAX_AREA:
            continue

        peri = cv2.arcLength(contour, True)
        approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
        if len(approx) != 4:
            continue
        if not is_rectangular(approx, ANGLE_TOLERANCE):
            continue

        x, y, w, h = cv2.boundingRect(approx)
        if h == 0:
            continue
        aspect_ratio = float(w) / h
        if aspect_ratio < ASPECT_RANGE[0] or aspect_ratio > ASPECT_RANGE[1]:
            continue
        fill_ratio = area / (w * h)
        if fill_ratio < MIN_FILL_RATIO:
            continue

        if M['m00'] != 0:
            cx = int(M['m10'] / M['m00'])
            cy = int(M['m01'] / M['m00'])
            candidates.append({
                'center': (cx, cy),
                'area': area,
                'score': area * fill_ratio,
            })

    if not candidates:
        return None, mask, all_contours

    return max(candidates, key=lambda c: c['score']), mask, all_contours


def create_socket():
    ctx = zmq.Context()
    sock = ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.RCVTIMEO, IMAGE_TIMEOUT_MS)
    sock.setsockopt(zmq.SNDTIMEO, IMAGE_TIMEOUT_MS)
    sock.setsockopt(zmq.LINGER, 0)
    sock.connect(f"tcp://{HOST}:5556")
    return ctx, sock


def main():
    print(f"📷 连接 {HOST}:5556")
    print(f"🎯 目标位置: ({TARGET_PIXEL_X}, {TARGET_PIXEL_Y})")
    print(f"💾 保存到: {OUTPUT_DIR}/")
    print("按 Ctrl+C 退出\n")

    ctx, sock = create_socket()

    frame_count = 0
    fail_count = 0

    try:
        while True:
            try:
                sock.send(b"")
                response = sock.recv_multipart()

                if len(response) < 3:
                    fail_count += 1
                    continue

                img_data = response[2]
                nparr = np.frombuffer(img_data, np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)

                if img is None:
                    fail_count += 1
                    continue

                frame_count += 1
                display = img.copy()

                # 画目标位置
                cv2.drawMarker(display, (TARGET_PIXEL_X, TARGET_PIXEL_Y),
                               (0, 255, 255), cv2.MARKER_CROSS, 30, 2)
                cv2.circle(display, (TARGET_PIXEL_X, TARGET_PIXEL_Y),
                           50, (0, 255, 255), 1)
                cv2.putText(display, f'Target ({TARGET_PIXEL_X},{TARGET_PIXEL_Y})',
                            (TARGET_PIXEL_X - 80, TARGET_PIXEL_Y - 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

                # 检测
                best, mask, all_contours = detect_red_square(img)

                # 所有轮廓
                for c in all_contours:
                    cx, cy = c['center']
                    area = c['area']
                    cv2.circle(display, (cx, cy), 3, (128, 128, 128), -1)
                    cv2.putText(display, f'a={int(area)}',
                                (cx + 5, cy - 5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)

                # 最佳检测
                if best is not None:
                    cx, cy = best['center']
                    area = best['area']

                    # 画矩形
                    rect_pts = best.get('contour')
                    if rect_pts is not None:
                        x, y, ww, hh = cv2.boundingRect(rect_pts)
                        cv2.rectangle(display, (x, y), (x + ww, y + hh), (0, 255, 0), 2)

                    cv2.drawMarker(display, (cx, cy), (0, 0, 255),
                                   cv2.MARKER_CROSS, 20, 2)
                    cv2.circle(display, (cx, cy), 5, (0, 255, 0), -1)

                    err_x = cx - TARGET_PIXEL_X
                    err_y = cy - TARGET_PIXEL_Y
                    info = f'Detected: ({cx},{cy}) area={int(area)} dx={err_x:+d} dy={err_y:+d}'
                    cv2.putText(display, info, (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

                    cv2.arrowedLine(display, (cx, cy),
                                    (TARGET_PIXEL_X, TARGET_PIXEL_Y),
                                    (255, 0, 255), 2, tipLength=0.05)

                    print(f'📷 帧 {frame_count}: 检测到 ({cx},{cy}) '
                          f'area={int(area)} dx={err_x:+d} dy={err_y:+d}')

                else:
                    cv2.putText(display, 'No target detected', (10, 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                    print(f'📷 帧 {frame_count}: 未检测到方块')

                # 保存
                if frame_count % SAVE_EVERY_N == 0:
                    filename = os.path.join(OUTPUT_DIR, f'frame_{frame_count:06d}.jpg')
                    cv2.imwrite(filename, display)
                    # 保存 mask
                    mask_filename = os.path.join(OUTPUT_DIR, f'mask_{frame_count:06d}.jpg')
                    cv2.imwrite(mask_filename, mask)

                    # 只保留最近 20 张
                    files = sorted([f for f in os.listdir(OUTPUT_DIR) if f.startswith('frame_')])
                    if len(files) > 20:
                        for f in files[:-20]:
                            os.remove(os.path.join(OUTPUT_DIR, f))

                time.sleep(0.1)

            except zmq.Again:
                fail_count += 1
                print(f'⚠️ 帧 {frame_count}: 超时 (#{fail_count})')
                try:
                    sock.close()
                    ctx.term()
                except:
                    pass
                ctx, sock = create_socket()
                time.sleep(0.2)

            except zmq.ZMQError as e:
                print(f'❌ ZMQError: {e}')
                try:
                    sock.close()
                    ctx.term()
                except:
                    pass
                ctx, sock = create_socket()
                time.sleep(0.2)

    except KeyboardInterrupt:
        print("\n⏹️ 退出")

    sock.close()
    ctx.term()
    print(f'\n共 {frame_count} 帧, {fail_count} 次失败')
    print(f'💾 图片保存在: {OUTPUT_DIR}/')


if __name__ == '__main__':
    main()

