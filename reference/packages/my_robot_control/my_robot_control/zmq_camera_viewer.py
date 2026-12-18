#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ZMQ 摄像头查看器 - 显示树莓派摄像头画面
"""

import zmq
import json
import cv2
import numpy as np
import time

class ZMQCameraViewer:
    def __init__(self, host="192.168.3.112"):
        self.host = host
        self.context = zmq.Context()
        
        # REQ 模式（测试证明可用）
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.socket.connect(f"tcp://{host}:5556")
        
        print(f"📷 连接到 {host}:5556")
        self.frame_count = 0
    
    def get_frame(self):
        """获取一帧图像"""
        try:
            # 发送空请求获取完整观测（含图像）
            self.socket.send(b"")
            response = self.socket.recv_multipart()
            
            if len(response) < 3:
                return None
            
            # 解析 JSON 状态
            state = json.loads(response[0].decode('utf-8'))
            
            # 提取图像数据
            # 格式: [json, cam_name1, img1, cam_name2, img2, ...]
            images = {}
            idx = 1
            while idx + 1 < len(response):
                cam_name = response[idx].decode('utf-8')
                img_data = response[idx + 1]
                nparr = np.frombuffer(img_data, np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                if img is not None:
                    images[cam_name] = img
                idx += 2
            
            return {
                'state': state,
                'images': images
            }
            
        except zmq.Again:
            print("⏰ 超时")
            return None
        except Exception as e:
            print(f"❌ 错误: {e}")
            return None
    
    def detect_red(self, image):
        """检测红色目标"""
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 红色范围
        lower1 = np.array([0, 80, 80])
        upper1 = np.array([10, 255, 255])
        lower2 = np.array([170, 80, 80])
        upper2 = np.array([180, 255, 255])
        
        mask1 = cv2.inRange(hsv, lower1, upper1)
        mask2 = cv2.inRange(hsv, lower2, upper2)
        mask = cv2.bitwise_or(mask1, mask2)
        
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        results = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 500:
                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    results.append({
                        'center': (cx, cy),
                        'area': area,
                        'contour': contour
                    })
        
        return results
    
    def run(self):
        """主循环"""
        print("按 'q' 退出, 's' 保存图像")
        
        # 创建窗口
        cv2.namedWindow('Camera', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Camera', 640, 480)
        
        while True:
            data = self.get_frame()
            
            if data and data['images']:
                # 获取第一个摄像头图像
                for cam_name, img in data['images'].items():
                    # 检测红色
                    red_targets = self.detect_red(img)
                    
                    # 绘制检测结果
                    for target in red_targets:
                        cx, cy = target['center']
                        cv2.circle(img, (cx, cy), 10, (0, 0, 255), 2)
                        cv2.putText(img, f"Red {target['area']:.0f}", 
                                   (cx-30, cy-20), cv2.FONT_HERSHEY_SIMPLEX, 
                                   0.5, (0, 0, 255), 2)
                    
                    # 显示图像
                    cv2.imshow('Camera', img)
                    self.frame_count += 1
                    
                    # 打印状态
                    if self.frame_count % 30 == 0:
                        state = data['state']
                        print(f"📷 帧 {self.frame_count} | 关节: {list(state.keys())[:3]}...")
                    
                    break  # 只显示第一个摄像头
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('s') and data and data['images']:
                for cam_name, img in data['images'].items():
                    filename = f"captured_{cam_name}_{int(time.time())}.jpg"
                    cv2.imwrite(filename, img)
                    print(f"💾 保存: {filename}")
        
        cv2.destroyAllWindows()
    
    def close(self):
        self.socket.close()
        self.context.term()


def main():
    viewer = ZMQCameraViewer(host="192.168.3.112")
    
    try:
        viewer.run()
    except KeyboardInterrupt:
        print("\n⏹️ 中断")
    finally:
        viewer.close()

if __name__ == '__main__':
    main()
