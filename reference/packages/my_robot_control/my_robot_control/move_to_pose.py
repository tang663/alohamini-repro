#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
控制机器人运动到指定角度
基于图片中的关节角度
"""

import sys
import time
import rclpy
from hardware_control import HardwareControl

def main():
    rclpy.init()
    arm = HardwareControl()
    
    try:
        time.sleep(1)
        
        if not arm.left_ready or not arm.right_ready:
            print('❌ 控制器未连接！')
            return
        
        print('🎯 移动到目标角度...')
        print('=' * 50)
        
        # ===== 左臂目标角度 =====
        # 从图片读取:
        # left_shoulder_pan: 0°
        # left_shoulder_lift: -84°
        # left_elbow_flex: 89°
        # left_wrist_flex: 63°
        # left_wrist_yaw_joint: 5°
        # left_wrist_roll: -5°
        
        print('\n⬅️ 左臂:')
        print(f'   shoulder_pan: 0°')
        print(f'   shoulder_lift: -84°')
        print(f'   elbow_flex: 89°')
        print(f'   wrist_flex: 63°')
        print(f'   wrist_yaw: 5°')
        print(f'   wrist_roll: -5°')
        
        success_left = arm.move_left(
            shoulder_pan=0,
            shoulder_lift=-84,
            elbow_flex=89,
            wrist_flex=63,
            wrist_yaw=5,
            wrist_roll=-5,
            duration=3.0
        )
        
        if success_left:
            print('   ✅ 左臂成功')
        else:
            print('   ❌ 左臂失败')
        
        time.sleep(0.5)
        
        # ===== 右臂目标角度 =====
        # 从图片读取:
        # right_shoulder_pan: 0°
        # right_shoulder_lift: -88°
        # right_elbow_flex: 94°
        # right_wrist_flex: 80°
        # right_wrist_yaw_joint: 2°
        # right_wrist_roll: 0°
        
        print('\n➡️ 右臂:')
        print(f'   shoulder_pan: 0°')
        print(f'   shoulder_lift: -88°')
        print(f'   elbow_flex: 94°')
        print(f'   wrist_flex: 80°')
        print(f'   wrist_yaw: 2°')
        print(f'   wrist_roll: 0°')
        
        success_right = arm.move_right(
            shoulder_pan=0,
            shoulder_lift=-88,
            elbow_flex=94,
            wrist_flex=80,
            wrist_yaw=2,
            wrist_roll=0,
            duration=3.0
        )
        
        if success_right:
            print('   ✅ 右臂成功')
        else:
            print('   ❌ 右臂失败')
        
        # ===== 升降轴 =====
        # vertical_move: 0.058m = 58mm
        
        print('\n⬆️ 升降轴:')
        print(f'   vertical_move: 58mm')
        # 注意: hardware_control.py 目前没有升降轴控制接口
        # 如果需要控制升降轴，需要添加相应功能
        print('   ⚠️ 升降轴控制待添加')
        
        print('\n' + '=' * 50)
        
        if success_left and success_right:
            print('🎉 所有关节移动成功！')
        else:
            print('⚠️ 部分关节移动失败')
        
        # 保持位置5秒
        print('\n⏳ 保持位置 5 秒...')
        time.sleep(5)
        
        # 回家
        print('\n🏠 回家...')
        arm.home()
        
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
