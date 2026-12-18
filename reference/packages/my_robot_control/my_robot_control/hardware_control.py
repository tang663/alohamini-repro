#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
硬件执行模式控制 - 向真实机器人发送轨迹指令
适用于 hardware_execution.launch.py 启动的硬件模式
"""

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_srvs.srv import SetBool

class HardwareControl(Node):
    def __init__(self):
        super().__init__('hardware_control')
        
        # ========== 关节名称 ==========
        self.left_joint_names = [
            "left_shoulder_pan",
            "left_shoulder_lift",
            "left_elbow_flex",
            "left_wrist_flex",
            "left_wrist_yaw_joint",
            "left_wrist_roll"
        ]
        
        self.right_joint_names = [
            "right_shoulder_pan",
            "right_shoulder_lift",
            "right_elbow_flex",
            "right_wrist_flex",
            "right_wrist_yaw_joint",
            "right_wrist_roll"
        ]
        
        # ========== 关节限制（度）- 从 URDF 获取 ==========
        self.joint_limits = {
            # 左臂
            'left_shoulder_pan':   (-125.9, 126.6),
            'left_shoulder_lift':  (-200.8, 1.05),    # ⚠️ 上限只有 1.05°
            'left_elbow_flex':     (-0.6, 186.7),
            'left_wrist_flex':     (-101.8, 87.4),
            'left_wrist_yaw':      (-82.4, 87.6),
            'left_wrist_roll':     (-180, 180),
            # 右臂
            'right_shoulder_pan':  (-127.2, 125.2),
            'right_shoulder_lift': (-199.5, 0.53),    # ⚠️ 上限只有 0.53°
            'right_elbow_flex':    (-0.7, 190.8),
            'right_wrist_flex':    (-95.6, 90.7),
            'right_wrist_yaw':     (-84.6, 84.6),
            'right_wrist_roll':    (-180, 180),
        }
        
        # ========== 安全角度范围（度）==========
        # 推椅子任务推荐范围
        self.safe_ranges = {
            # 左臂
            'left_shoulder_pan':   (-30, 30),
            'left_shoulder_lift':  (-60, -10),    # ⚠️ 只能向下
            'left_elbow_flex':     (10, 60),
            'left_wrist_flex':     (-30, 30),
            'left_wrist_yaw':      (-30, 30),
            'left_wrist_roll':     (-180, 180),
            # 右臂
            'right_shoulder_pan':  (-30, 30),
            'right_shoulder_lift': (-60, -10),    # ⚠️ 只能向下
            'right_elbow_flex':    (10, 50),
            'right_wrist_flex':    (-30, 30),
            'right_wrist_yaw':     (-30, 30),
            'right_wrist_roll':    (-180, 180),
        }
        
        # ========== 控制器客户端 ==========
        self.left_client = ActionClient(
            self, 
            FollowJointTrajectory, 
            '/left_arm_controller/follow_joint_trajectory'
        )
        self.right_client = ActionClient(
            self, 
            FollowJointTrajectory, 
            '/right_arm_controller/follow_joint_trajectory'
        )
        
        # ========== 启用命令服务客户端 ==========
        self.enable_client = self.create_client(SetBool, '/alohamini_lerobot_bridge/command_enable')
        
        # 等待服务
        self.get_logger().info('⏳ 等待命令启用服务...')
        if not self.enable_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('⚠️ 命令启用服务不可用，跳过')
        else:
            self.get_logger().info('✅ 命令启用服务可用')
            self.enable_command(True)
        
        # ========== 等待控制器 ==========
        self.get_logger().info('⏳ 等待控制器连接...')
        self.left_ready = self.left_client.wait_for_server(timeout_sec=5.0)
        self.right_ready = self.right_client.wait_for_server(timeout_sec=5.0)
        
        if self.left_ready:
            self.get_logger().info('✅ 左臂控制器已连接')
        else:
            self.get_logger().error('❌ 左臂控制器未连接！')
        
        if self.right_ready:
            self.get_logger().info('✅ 右臂控制器已连接')
        else:
            self.get_logger().error('❌ 右臂控制器未连接！')
        
        self.get_logger().info('📐 关节限制: shoulder_lift 只能向下（负值）')
    
    def enable_command(self, enable=True):
        """启用/禁用命令接收"""
        req = SetBool.Request()
        req.data = enable
        future = self.enable_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
        if future.result():
            self.get_logger().info(f'✅ 命令启用: {enable}')
            return True
        else:
            self.get_logger().warn(f'⚠️ 命令启用失败: {enable}')
            return False
    
    def deg_to_rad(self, deg):
        """角度转弧度"""
        return deg * 3.141592653589793 / 180.0
    
    def clamp_angle(self, value, min_val, max_val):
        """限制角度在范围内"""
        return max(min_val, min(max_val, value))
    
    def clamp_left(self, shoulder_pan, shoulder_lift, elbow_flex,
                   wrist_flex, wrist_yaw, wrist_roll):
        """限制左臂角度在安全范围内"""
        return (
            self.clamp_angle(shoulder_pan, *self.safe_ranges['left_shoulder_pan']),
            self.clamp_angle(shoulder_lift, *self.safe_ranges['left_shoulder_lift']),
            self.clamp_angle(elbow_flex, *self.safe_ranges['left_elbow_flex']),
            self.clamp_angle(wrist_flex, *self.safe_ranges['left_wrist_flex']),
            self.clamp_angle(wrist_yaw, *self.safe_ranges['left_wrist_yaw']),
            self.clamp_angle(wrist_roll, *self.safe_ranges['left_wrist_roll']),
        )
    
    def clamp_right(self, shoulder_pan, shoulder_lift, elbow_flex,
                    wrist_flex, wrist_yaw, wrist_roll):
        """限制右臂角度在安全范围内"""
        return (
            self.clamp_angle(shoulder_pan, *self.safe_ranges['right_shoulder_pan']),
            self.clamp_angle(shoulder_lift, *self.safe_ranges['right_shoulder_lift']),
            self.clamp_angle(elbow_flex, *self.safe_ranges['right_elbow_flex']),
            self.clamp_angle(wrist_flex, *self.safe_ranges['right_wrist_flex']),
            self.clamp_angle(wrist_yaw, *self.safe_ranges['right_wrist_yaw']),
            self.clamp_angle(wrist_roll, *self.safe_ranges['right_wrist_roll']),
        )
    
    def send_joint_goal(self, client, joint_names, positions, duration=1.0):
        """发送关节目标到控制器"""
        if client is None:
            return False
        
        traj = JointTrajectory()
        traj.joint_names = joint_names
        
        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * len(positions)
        point.accelerations = [0.0] * len(positions)
        point.time_from_start = Duration(
            sec=int(duration), 
            nanosec=int((duration - int(duration)) * 1e9)
        )
        traj.points.append(point)
        
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj
        goal.goal_time_tolerance = Duration(sec=1, nanosec=0)
        
        self.get_logger().info(f'📤 发送目标: {[round(p, 3) for p in positions[:3]]}...')
        
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        
        if not future.result():
            self.get_logger().error('❌ 发送目标失败')
            return False
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('❌ 目标被拒绝')
            return False
        
        self.get_logger().info('✅ 目标已接受，等待执行...')
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=10.0)
        
        if result_future.result():
            result = result_future.result().result
            if result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
                self.get_logger().info('✅ 执行成功！')
                return True
            else:
                self.get_logger().error(f'❌ 执行失败: {result.error_code}')
                return False
        
        return False
    
    # ==================== 控制接口（角度单位：度）====================
    
    def move_left(self, shoulder_pan=0, shoulder_lift=-20, elbow_flex=20,
                  wrist_flex=0, wrist_yaw=0, wrist_roll=0, duration=1.0):
        """
        左臂控制 - 自动限制在安全范围内
        ⚠️ shoulder_lift 只能向下（负值），上限 ~1°
        """
        if not self.left_ready:
            self.get_logger().error('❌ 左臂未就绪')
            return False
        
        # 限制角度在安全范围内
        shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_yaw, wrist_roll = \
            self.clamp_left(shoulder_pan, shoulder_lift, elbow_flex,
                           wrist_flex, wrist_yaw, wrist_roll)
        
        positions = [
            self.deg_to_rad(shoulder_pan),
            self.deg_to_rad(shoulder_lift),
            self.deg_to_rad(elbow_flex),
            self.deg_to_rad(wrist_flex),
            self.deg_to_rad(wrist_yaw),
            self.deg_to_rad(wrist_roll)
        ]
        
        self.get_logger().info(f'⬅️ 左臂: pan={shoulder_pan}°, lift={shoulder_lift}°')
        return self.send_joint_goal(self.left_client, self.left_joint_names, positions, duration)
    
    def move_right(self, shoulder_pan=0, shoulder_lift=-20, elbow_flex=20,
                   wrist_flex=0, wrist_yaw=0, wrist_roll=0, duration=1.0):
        """
        右臂控制 - 自动限制在安全范围内
        ⚠️ shoulder_lift 只能向下（负值），上限 ~0.5°
        """
        if not self.right_ready:
            self.get_logger().error('❌ 右臂未就绪')
            return False
        
        # 限制角度在安全范围内
        shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_yaw, wrist_roll = \
            self.clamp_right(shoulder_pan, shoulder_lift, elbow_flex,
                            wrist_flex, wrist_yaw, wrist_roll)
        
        positions = [
            self.deg_to_rad(shoulder_pan),
            self.deg_to_rad(shoulder_lift),
            self.deg_to_rad(elbow_flex),
            self.deg_to_rad(wrist_flex),
            self.deg_to_rad(wrist_yaw),
            self.deg_to_rad(wrist_roll)
        ]
        
        self.get_logger().info(f'➡️ 右臂: pan={shoulder_pan}°, lift={shoulder_lift}°')
        return self.send_joint_goal(self.right_client, self.right_joint_names, positions, duration)
    
    def move_both(self, left_params=None, right_params=None, duration=2.0):
        """双臂同时控制"""
        success = True
        if left_params:
            success &= self.move_left(**left_params, duration=duration)
        if right_params:
            success &= self.move_right(**right_params, duration=duration)
        return success
    
    # ==================== 预设动作 ====================
    
    def home(self):
        """回到初始位置（安全位置）"""
        self.get_logger().info('🏠 回家...')
        self.move_left(0, -20, 10, 0, 0, 0, 2.0)
        self.move_right(0, -20, 10, 0, 0, 0, 2.0)
        time.sleep(0.5)
        return True
    
    def wave_left(self, times=3):
        """左臂挥手 - 安全角度"""
        self.get_logger().info(f'👋 左臂挥手 {times} 次')
        
        for i in range(times):
            self.move_left(shoulder_pan=-15, shoulder_lift=-35, elbow_flex=25, wrist_flex=10, duration=0.4)
            time.sleep(0.15)
            self.move_left(shoulder_pan=-15, shoulder_lift=-20, elbow_flex=25, wrist_flex=-5, duration=0.4)
            time.sleep(0.15)
            self.get_logger().info(f'  挥手 {i+1}/{times}')
        
        self.move_left(0, -20, 10, 0, 0, 0, 0.5)
        return True
    
    def wave_right(self, times=3):
        """右臂挥手 - 安全角度"""
        self.get_logger().info(f'👋 右臂挥手 {times} 次')
        
        for i in range(times):
            self.move_right(shoulder_pan=15, shoulder_lift=-35, elbow_flex=25, wrist_flex=10, duration=0.4)
            time.sleep(0.15)
            self.move_right(shoulder_pan=15, shoulder_lift=-20, elbow_flex=25, wrist_flex=-5, duration=0.4)
            time.sleep(0.15)
            self.get_logger().info(f'  挥手 {i+1}/{times}')
        
        self.move_right(0, -20, 10, 0, 0, 0, 0.5)
        return True
    
    def reach_forward(self):
        """双臂向前伸展 - 安全角度"""
        self.get_logger().info('🤲 向前伸展...')
        self.move_both(
            left_params={'shoulder_pan': 10, 'shoulder_lift': -30, 'elbow_flex': 50, 'wrist_flex': 10},
            right_params={'shoulder_pan': -10, 'shoulder_lift': -30, 'elbow_flex': 50, 'wrist_flex': 10},
            duration=2.0
        )
        return True
    
    def lift_arm(self, side='left', height=-30):
        """抬起手臂（向下弯曲）"""
        self.get_logger().info(f'⬆️ {side} 臂抬高 (lift={height}°)')
        if side == 'left':
            return self.move_left(shoulder_lift=height, duration=2.0)
        else:
            return self.move_right(shoulder_lift=height, duration=2.0)
    
    def push_chair_pose(self, side='left', pan=0):
        """推椅子姿态"""
        self.get_logger().info(f'🚀 {side} 臂推椅子姿态')
        if side == 'left':
            return self.move_left(shoulder_pan=pan, shoulder_lift=-25, elbow_flex=55, duration=1.5)
        else:
            return self.move_right(shoulder_pan=pan, shoulder_lift=-25, elbow_flex=55, duration=1.5)
    
    def demo(self):
        """完整演示 - 使用安全角度"""
        self.get_logger().info('🎬 开始演示...')
        
        self.home()
        time.sleep(1)
        
        self.wave_left(3)
        time.sleep(1)
        
        self.wave_right(3)
        time.sleep(1)
        
        self.reach_forward()
        time.sleep(1)
        
        self.home()
        
        self.get_logger().info('🎉 演示完成！')

def main(args=None):
    rclpy.init(args=args)
    node = HardwareControl()
    
    try:
        time.sleep(1)
        
        if not node.left_ready or not node.right_ready:
            print('\n❌ 控制器未连接！')
            print('   请确保已启动:')
            print('   ros2 launch alohamini_bringup hardware.launch.py host:=192.168.8.108 enable_moveit:=true')
            return
        
        node.demo()
        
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
