#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
蓝色方块检测 - 无 GUI 调试版
- 打印所有检测到的蓝色区域
- 保存图像到文件，可用图片查看器打开
"""

import zmq
import cv2
import numpy as np
import time
import os

host = "192.168.3.70"
context = zmq.Context()
socket = context.socket(zmq.REQ)
socket.setsockopt(zmq.RCVTIMEO, 3000)
socket.connect(f"tcp://{host}:5556")

# 创建输出目录
output_dir = "detection_debug"
os.makedirs(output_dir, exist_ok=True)

print(f"📷 已连接 {host}:5556")
print(f"📁 图像保存到: {output_dir}/")
print("按 Ctrl+C 退出")
print("=" * 60)

frame_count = 0
last_save = 0

try:
    while True:
        socket.send(b"")
        response = socket.recv_multipart()
        
        if len(response) >= 3:
            img_data = response[2]
            nparr = np.frombuffer(img_data, np.uint8)
            img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            
            if img is not None:
                frame_count += 1
                hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
                
                # 宽松的蓝色范围
                lower_blue = np.array([90, 80, 80])
                upper_blue = np.array([140, 255, 255])
                mask = cv2.inRange(hsv, lower_blue, upper_blue)
                
                # 形态学
                kernel = np.ones((5, 5), np.uint8)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
                
                # 找轮廓
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                
                # 复制原图用于绘制
                display = img.copy()
                
                # 收集信息
                info_lines = []
                for i, contour in enumerate(contours):
                    area = cv2.contourArea(contour)
                    if area < 100:
                        continue
                    
                    x, y, w, h = cv2.boundingRect(contour)
                    cx, cy = x + w // 2, y + h // 2
                    
                    # 多边形拟合
                    peri = cv2.arcLength(contour, True)
                    approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
                    vertices = len(approx)
                    
                    # 长宽比
                    aspect = w / h if h > 0 else 0
                    
                    # 填充率
                    fill_ratio = area / (w * h) if w * h > 0 else 0
                    
                    # 绘制
                    cv2.rectangle(display, (x, y), (x+w, y+h), (0, 255, 0), 2)
                    cv2.circle(display, (cx, cy), 5, (0, 0, 255), -1)
                    
                    # 判断形状
                    shape = "其他"
                    if vertices == 4:
                        shape = "四边形"
                    elif vertices == 3:
                        shape = "三角形"
                    elif vertices > 6:
                        shape = "圆形"
                    
                    label = f"#{i} a={area:.0f} v={vertices}({shape}) ar={aspect:.2f} fr={fill_ratio:.2f}"
                    cv2.putText(display, label, (x, y-10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
                    
                    info_lines.append(
                        f"  区域#{i}: 面积={area:.0f}px, "
                        f"顶点={vertices}({shape}), "
                        f"长宽比={aspect:.2f}, "
                        f"填充率={fill_ratio:.2f}, "
                        f"位置=({cx},{cy}), "
                        f"尺寸={w}x{h}"
                    )
                
                # 每 30 帧打印一次
                if frame_count % 30 == 0:
                    print(f"\n--- 帧 {frame_count} ---")
                    if info_lines:
                        print(f"🔵 检测到 {len(info_lines)} 个蓝色区域:")
                        for line in info_lines:
                            print(line)
                    else:
                        print("  (无蓝色区域)")
                
                # 每 5 秒保存一次图像
                current_time = time.time()
                if current_time - last_save >= 5.0 and info_lines:
                    # 保存原图
                    cv2.imwrite(f"{output_dir}/frame_{frame_count:06d}_original.jpg", img)
                    # 保存标注图
                    cv2.imwrite(f"{output_dir}/frame_{frame_count:06d}_annotated.jpg", display)
                    # 保存掩码
                    cv2.imwrite(f"{output_dir}/frame_{frame_count:06d}_mask.jpg", mask)
                    
                    # 只保留最近 10 个文件
                    files = sorted([f for f in os.listdir(output_dir) if f.endswith('.jpg')])
                    if len(files) > 30:
                        for f in files[:10]:
                            os.remove(os.path.join(output_dir, f))
                    
                    last_save = current_time
                    print(f"💾 已保存帧 {frame_count} 到 {output_dir}/")
        
        time.sleep(0.05)

except KeyboardInterrupt:
    print("\n⏹️ 中断")
    print(f"\n📁 图像已保存到: {output_dir}/")
    print("可以用图片查看器打开查看")

finally:
    socket.close()
    context.term()
