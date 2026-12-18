#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
推椅子任务 - 最终版
使用 ZMQ 获取图像，检测蓝色标识，执行推椅子动作
"""

import sys
import time
import json
import zmq
import cv2
import numpy as np
import rclpy
from hardware_control import HardwareControl

class PushChairFinal:
    def __init__(self, host="192.168.3.112"):
        # 机械臂控制
        self.arm = HardwareControl()
        
        # ZMQ 连接
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.socket.connect(f"tcp://{host}:5556")
        
        print(f"📷 已连接到 {host}:5556")
        self.detected_count = 0
    
    def get_image(self):
        """获取图像"""
        try:
            self.socket.send(b"")
            response = self.socket.recv_multipart()
            
            if len(response) < 3:
                return None
            
            # 获取第一个图像
            idx = 1
            while idx + 1 < len(response):
                cam_name = response[idx].decode('utf-8')
                img_data = response[idx + 1]
                nparr = np.frombuffer(img_data, np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                if img is not None:
                    return img
                idx += 2
            
            return None
            
        except zmq.Again:
            print("⏰ 获取图像超时")
            return None
        except Exception as e:
            print(f"❌ 获取图像失败: {e}")
            return None
    
    def detect_blue(self, image):
        """
        检测蓝色标识
        蓝色范围 (HSV):
        - 蓝色: H=100~130, S=80~255, V=80~255
        """
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 蓝色范围
        lower_blue = np.array([100, 80, 80])
        upper_blue = np.array([130, 255, 255])
        
        mask = cv2.inRange(hsv, lower_blue, upper_blue)
        
        # 去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 300:  # 最小面积阈值
                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    if best is None or area > best['area']:
                        best = {
                            'center': (cx, cy),
                            'area': area,
                            'contour': contour
                        }
        
        return best
    
    def detect_green(self, image):
        """
        检测绿色标识
        绿色范围 (HSV): H=40~80, S=80~255, V=80~255
        """
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        lower_green = np.array([40, 80, 80])
        upper_green = np.array([80, 255, 255])
        
        mask = cv2.inRange(hsv, lower_green, upper_green)
        
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 300:
                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    if best is None or area > best['area']:
                        best = {
                            'center': (cx, cy),
                            'area': area
                        }
        
        return best
    
    def detect_red(self, image):
        """检测红色标识"""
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
        
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if area > 300:
                M = cv2.moments(contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00'])
                    if best is None or area > best['area']:
                        best = {
                            'center': (cx, cy),
                            'area': area,
                            'color': 'red'
                        }
        
        return best
    
    def detect_target(self, image):
        """检测目标（优先使用蓝色标识）"""
        if image is None:
            return None
        
        # 尝试检测蓝色
        blue_target = self.detect_blue(image)
        if blue_target:
            return blue_target
        
        # 尝试检测绿色
        green_target = self.detect_green(image)
        if green_target:
            return green_target
        
        # 尝试检测红色
        red_target = self.detect_red(image)
        if red_target:
            return red_target
        
        return None
    
    def execute(self):
        """执行推椅子任务"""
        print('🪑 开始推椅子任务')
        print('📌 请将蓝色/绿色/红色标识贴在椅子上')
        
        # 1. 升高肩部
        print('\n⬆️ 步骤1: 升高肩部...')
        self.arm.move_left(shoulder_pan=0, shoulder_lift=-60, elbow_flex=30, duration=2.0)
        time.sleep(2.5)
        
        # 2. 识别目标
        print('\n👀 步骤2: 识别目标标识...')
        target = None
        for attempt in range(30):
            img = self.get_image()
            if img is not None:
                target = self.detect_target(img)
                if target:
                    print(f'   ✅ 检测到目标! 位置: {target["center"]}, 面积: {target["area"]}')
                    break
            time.sleep(0.1)
            if (attempt + 1) % 10 == 0:
                print(f'   ⏳ 尝试 {attempt+1}/30...')
        
        if target is None:
            print('\n❌ 目标识别失败!')
            print('   请检查:')
            print('   1. 蓝色/绿色/红色标识是否贴在椅子上')
            print('   2. 摄像头是否对准椅子')
            return False
        
        # 3. 对准目标
        print('\n🎯 步骤3: 对准目标...')
        cx, cy = target['center']
        # 像素坐标转角度
        pan_angle = (cx - 320) / 320 * 15
        print(f'   调整角度: {pan_angle:.1f}°')
        self.arm.move_left(
            shoulder_pan=pan_angle,
            shoulder_lift=-40,
            elbow_flex=40,
            duration=1.5
        )
        time.sleep(1.5)
        
        # 4. 前推
        print('\n🚀 步骤4: 推椅子...')
        # 这里需要调用底盘控制
        # 如果有底盘控制接口:
        # self.chassis.move_forward(0.3)
        print('   ⚠️ 底盘控制接口待接入')
        time.sleep(2.0)
        
        # 5. 回家
        print('\n🏠 步骤5: 回家...')
        self.arm.home()
        
        print('\n🎉 推椅子任务完成!')
        return True

def main():
    rclpy.init()
    task = PushChairFinal(host="192.168.3.112")
    
    try:
        time.sleep(1)
        task.execute()
    except KeyboardInterrupt:
        print('\n⏹️ 中断')
    except Exception as e:
        print(f'❌ 错误: {e}')
        import traceback
        traceback.print_exc()
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()

