#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
推椅子任务 - 安全版本
使用在关节限制范围内的角度
"""

import sys
import time
import json
import zmq
import cv2
import numpy as np
import rclpy
from hardware_control import HardwareControl

class PushChairSafe:
    def __init__(self, host="192.168.3.112"):
        self.arm = HardwareControl()
        
        # ZMQ 连接
        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.socket.connect(f"tcp://{host}:5556")
        
        print(f"📷 已连接到 {host}:5556")
        
        # 安全关节角度范围（度）
        # 根据 URDF 限制调整
        self.safe_limits = {
            'shoulder_pan': (-30, 30),    # 左右摆动
            'shoulder_lift': (-45, 10),   # 抬起 - 根据URDF限制
            'elbow_flex': (0, 90),        # 手肘弯曲
            'wrist_flex': (-45, 45),      # 手腕弯曲
        }
    
    def get_image(self):
        """获取图像"""
        try:
            self.socket.send(b"")
            response = self.socket.recv_multipart()
            if len(response) < 3:
                return None
            
            idx = 1
            while idx + 1 < len(response):
                img_data = response[idx + 1]
                nparr = np.frombuffer(img_data, np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                if img is not None:
                    return img
                idx += 2
            return None
        except Exception as e:
            print(f"❌ 获取图像失败: {e}")
            return None
    
    def detect_blue(self, image):
        """检测蓝色标识"""
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lower = np.array([100, 80, 80])
        upper = np.array([130, 255, 255])
        mask = cv2.inRange(hsv, lower, upper)
        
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
                        best = {'center': (cx, cy), 'area': area}
        return best
    
    def move_arm_safe(self, shoulder_pan=0, shoulder_lift=-20, elbow_flex=20,
                      wrist_flex=0, wrist_yaw=0, wrist_roll=0, duration=1.5):
        """安全移动 - 限制在关节范围内"""
        # 限制角度在安全范围内
        pan = max(self.safe_limits['shoulder_pan'][0], 
                  min(self.safe_limits['shoulder_pan'][1], shoulder_pan))
        lift = max(self.safe_limits['shoulder_lift'][0], 
                   min(self.safe_limits['shoulder_lift'][1], shoulder_lift))
        elbow = max(self.safe_limits['elbow_flex'][0], 
                    min(self.safe_limits['elbow_flex'][1], elbow_flex))
        wrist = max(self.safe_limits['wrist_flex'][0], 
                    min(self.safe_limits['wrist_flex'][1], wrist_flex))
        
        print(f"   📐 实际角度: pan={pan}°, lift={lift}°, elbow={elbow}°")
        return self.arm.move_left(
            shoulder_pan=pan,
            shoulder_lift=lift,
            elbow_flex=elbow,
            wrist_flex=wrist,
            wrist_yaw=wrist_yaw,
            wrist_roll=wrist_roll,
            duration=duration
        )
    
    def execute(self):
        """执行推椅子任务"""
        print('🪑 开始推椅子任务')
        print('📌 请将蓝色标识贴在椅子上')
        
        # 1. 升高肩部（安全角度）
        print('\n⬆️ 步骤1: 升高肩部 (限制在 -20°)...')
        self.move_arm_safe(shoulder_pan=0, shoulder_lift=-20, elbow_flex=20, duration=2.0)
        time.sleep(2.0)
        
        # 2. 识别目标
        print('\n👀 步骤2: 识别目标标识...')
        target = None
        for attempt in range(20):
            img = self.get_image()
            if img is not None:
                target = self.detect_blue(img)
                if target:
                    print(f'   ✅ 检测到目标! 位置: {target["center"]}, 面积: {target["area"]:.0f}')
                    break
            time.sleep(0.1)
        
        if target is None:
            print('\n❌ 目标识别失败!')
            return False
        
        # 3. 对准目标
        print('\n🎯 步骤3: 对准目标...')
        cx, cy = target['center']
        # 像素坐标转角度 (限制范围)
        pan_angle = max(-25, min(25, (cx - 320) / 320 * 15))
        print(f'   调整角度: {pan_angle:.1f}°')
        
        self.move_arm_safe(
            shoulder_pan=pan_angle,
            shoulder_lift=-20,
            elbow_flex=20,
            duration=1.5
        )
        time.sleep(1.5)
        
        # 4. 前推姿势
        print('\n🚀 步骤4: 准备推椅子...')
        self.move_arm_safe(
            shoulder_pan=pan_angle,
            shoulder_lift=-15,
            elbow_flex=30,
            duration=1.0
        )
        time.sleep(1.0)
        
        # 5. 回家
        print('\n🏠 步骤5: 回家...')
        self.arm.home()
        
        print('\n🎉 推椅子任务完成!')
        return True

def main():
    rclpy.init()
    task = PushChairSafe(host="192.168.3.112")
    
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
