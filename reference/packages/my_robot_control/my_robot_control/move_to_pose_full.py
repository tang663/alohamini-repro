#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
控制机器人运动到指定角度（包含升降轴）
基于图片中的关节角度
"""

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from hardware_control import HardwareControl

class MoveToPoseFull(Node):
    def __init__(self):
        super().__init__('move_to_pose_full')
        
        # 机械臂控制
        self.arm = HardwareControl()
        
        # 升降轴控制
        self.lift_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/lift_controller/follow_joint_trajectory'
        )
        
        self.lift_joint_names = ["vertical_move"]
        
        # 等待升降轴控制器
        self.get_logger().info('⏳ 等待升降轴控制器...')
        self.lift_ready = self.lift_client.wait_for_server(timeout_sec=3.0)
        if self.lift_ready:
            self.get_logger().info('✅ 升降轴控制器已连接')
        else:
            self.get_logger().warn('⚠️ 升降轴控制器未连接')
    
    def move_lift(self, height_m, duration=2.0):
        """
        控制升降轴
        height_m: 高度（米），例如 0.058
        """
        if not self.lift_ready:
            self.get_logger().error('❌ 升降轴未就绪')
            return False
        
        traj = JointTrajectory()
        traj.joint_names = self.lift_joint_names
        
        point = JointTrajectoryPoint()
        point.positions = [height_m]
        point.velocities = [0.0]
        point.accelerations = [0.0]
        point.time_from_start = Duration(sec=int(duration), nanosec=0)
        traj.points.append(point)
        
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        goal.goal_time_tolerance = Duration(sec=1, nanosec=0)
        
        self.get_logger().info(f'📤 升降轴: {height_m*1000:.0f}mm')
        
        future = self.lift_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if not future.result():
            return False
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            return False
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=10.0)
        
        if result_future.result():
            result = result_future.result().result
            return result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        
        return False
    
    def execute(self):
        """执行移动到目标位置"""
        print('\n' + '=' * 60)
        print('🎯 移动到目标角度')
        print('=' * 60)
        
        # ===== 1. 先移动升降轴 =====
        print('\n⬆️ 步骤1: 升降轴移动到 58mm...')
        success_lift = self.move_lift(0.058, 2.0)
        if success_lift:
            print('   ✅ 升降轴成功')
        else:
            print('   ❌ 升降轴失败')
        
        time.sleep(0.5)
        
        # ===== 2. 左臂移动到目标 =====
        print('\n⬅️ 步骤2: 左臂移动到目标...')
        print('   shoulder_pan: 0°')
        print('   shoulder_lift: -84°')
        print('   elbow_flex: 89°')
        print('   wrist_flex: 63°')
        print('   wrist_yaw: 5°')
        print('   wrist_roll: -5°')
        
        success_left = self.arm.move_left(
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
        
        # ===== 3. 右臂移动到目标 =====
        print('\n➡️ 步骤3: 右臂移动到目标...')
        print('   shoulder_pan: 0°')
        print('   shoulder_lift: -88°')
        print('   elbow_flex: 94°')
        print('   wrist_flex: 80°')
        print('   wrist_yaw: 2°')
        print('   wrist_roll: 0°')
        
        success_right = self.arm.move_right(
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
        
        # ===== 结果汇总 =====
        print('\n' + '=' * 60)
        print('📊 执行结果:')
        print(f'   升降轴: {"✅" if success_lift else "❌"}')
        print(f'   左臂: {"✅" if success_left else "❌"}')
        print(f'   右臂: {"✅" if success_right else "❌"}')
        
        if success_left and success_right and success_lift:
            print('\n🎉 所有关节移动成功！')
        else:
            print('\n⚠️ 部分关节移动失败')
        
        # 保持位置5秒
        print('\n⏳ 保持位置 5 秒...')
        time.sleep(5)
        
        # 回家
        print('\n🏠 回家...')
        self.arm.home()
        self.move_lift(0.0, 2.0)

def main():
    rclpy.init()
    node = MoveToPoseFull()
    
    try:
        time.sleep(1)
        node.execute()
    except KeyboardInterrupt:
        print('\n⏹️ 中断')
    except Exception as e:
        print(f'❌ 错误: {e}')
        import traceback
        traceback.print_exc()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
