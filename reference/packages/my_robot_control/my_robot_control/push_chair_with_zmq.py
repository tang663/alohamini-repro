#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
推椅子任务 - 从 alohamini_host 获取摄像头图像
"""

import sys
import time
import json
import zmq
import cv2
import numpy as np
import rclpy
from hardware_control import HardwareControl

class PushChairWithZMQ:
    def __init__(self, host="192.168.3.112"):
        # 机械臂控制
        self.arm = HardwareControl()
        
        # ZMQ 连接
        self.context = zmq.Context()
        
        # 命令 socket (PUSH)
        self.cmd_socket = self.context.socket(zmq.PUSH)
        self.cmd_socket.connect(f"tcp://{host}:5555")
        
        # 观察 socket (ROUTER)
        self.obs_socket = self.context.socket(zmq.ROUTER)
        self.obs_socket.setsockopt(zmq.IDENTITY, b"push_chair_client")
        self.obs_socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.obs_socket.connect(f"tcp://{host}:5556")
        
        print(f"📷 已连接到 {host}")
    
    def get_image(self):
        """获取摄像头图像"""
        try:
            self.obs_socket.send_multipart([b"", b""])
            response = self.obs_socket.recv_multipart()
            
            if not response:
                return None
            
            # 解析 JSON
            state = json.loads(response[0].decode('utf-8'))
            
            # 提取图像
            if '_images' in state and len(state['_images']) > 0:
                idx = 1
                for cam_name in state['_images']:
                    if idx + 1 < len(response):
                        img_data = response[idx + 1]
                        nparr = np.frombuffer(img_data, np.uint8)
                        img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                        return img
                    idx += 2
            
            return None
            
        except zmq.Again:
            print("⏰ 获取图像超时")
            return None
        except Exception as e:
            print(f"❌ 获取图像失败: {e}")
            return None
    
    def detect_red_target(self, image):
        """检测红色目标"""
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lower1 = np.array([0, 80, 80])
        upper1 = np.array([10, 255, 255])
        lower2 = np.array([170, 80, 80])
        upper2 = np.array([180, 255, 255])
        
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, lower1, upper1),
            cv2.inRange(hsv, lower2, upper2)
        )
        
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 500:
                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    return {'center': (cx, cy), 'area': area}
        
        return None
    
    def execute(self):
        """执行推椅子任务"""
        print('🪑 开始推椅子任务')
        
        # 1. 升高肩部
        print('⬆️ 升高肩部...')
        self.arm.move_left(shoulder_pan=0, shoulder_lift=-60, elbow_flex=30, duration=2.0)
        time.sleep(2.5)
        
        # 2. 寻找目标
        print('👀 寻找红色目标...')
        target = None
        for i in range(30):
            img = self.get_image()
            if img is not None:
                target = self.detect_red_target(img)
                if target:
                    print(f'🎯 目标检测到! 位置: {target["center"]}')
                    break
            time.sleep(0.1)
        
        if target is None:
            print('❌ 目标识别超时')
            return
        
        # 3. 对准
        print('🎯 对准目标...')
        cx, cy = target['center']
        pan_angle = (cx - 320) / 320 * 15
        self.arm.move_left(shoulder_pan=pan_angle, shoulder_lift=-40, elbow_flex=40, duration=1.5)
        time.sleep(1.5)
        
        # 4. 推椅子
        print('🚀 推椅子...')
        time.sleep(2)
        
        # 5. 回家
        print('🏠 回家...')
        self.arm.home()
        
        print('🎉 完成！')

def main():
    rclpy.init()
    task = PushChairWithZMQ(host="192.168.3.112")
    
    try:
        time.sleep(1)
        task.execute()
    except KeyboardInterrupt:
        print('\n⏹️ 中断')
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
