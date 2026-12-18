#!/usr/bin/env python3
"""
控制 alohamini2pro 机器人前进 50cm
使用 ros2_control 或 joint_state_publisher 控制
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from builtin_interfaces.msg import Time
import math
import time

class RobotController(Node):
    def __init__(self):
        super().__init__('robot_controller')
        
        # 发布关节状态（用于 joint_state_publisher 模式）
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        
        # 发布速度指令（用于 ros2_control 模式）
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # 定时器
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # 状态变量
        self.start_time = None
        self.phase = 'idle'  # idle, moving, stopping
        self.move_duration = 0.0
        self.target_distance = 0.5  # 50cm
        
        # 轮子半径 (m) - 根据你的机器人调整
        self.wheel_radius = 0.032  # 约 32mm
        self.wheel_base = 0.2      # 轮距
        
        self.get_logger().info('Robot Controller Started!')
        self.get_logger().info('Press Ctrl+C to stop')
        
        # 等待 1 秒后开始移动
        self.start_time = time.time() + 1.0
        
    def timer_callback(self):
        current_time = time.time()
        
        if self.phase == 'idle':
            if current_time >= self.start_time:
                self.phase = 'moving'
                self.move_start_time = current_time
                self.get_logger().info('Moving forward 50cm...')
                
        elif self.phase == 'moving':
            elapsed = current_time - self.move_start_time
            
            # 前进速度 0.1 m/s，前进 0.5m 需要 5 秒
            speed = 0.1  # m/s
            duration = self.target_distance / speed  # 5 seconds
            
            if elapsed < duration:
                self.move_forward(speed)
            else:
                self.stop()
                self.phase = 'stopping'
                self.get_logger().info('Reached 50cm! Stopping...')
                
    def move_forward(self, speed):
        """发布前进指令"""
        # 方法1：使用 cmd_vel (ros2_control)
        twist = Twist()
        twist.linear.x = speed
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
        
        # 方法2：直接控制轮子关节 (joint_state_publisher)
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.header.frame_id = 'base_link'
        
        # 计算轮子角速度: v = w * r -> w = v / r
        wheel_vel = speed / self.wheel_radius
        
        # 三个轮子（全向轮）
        joint_state.name = ['wheel1_joint', 'wheel2_joint', 'wheel3_joint']
        joint_state.velocity = [wheel_vel, wheel_vel, wheel_vel]
        joint_state.position = [0.0, 0.0, 0.0]
        joint_state.effort = [0.0, 0.0, 0.0]
        
        self.joint_pub.publish(joint_state)
        
    def stop(self):
        """停止移动"""
        # 停止 cmd_vel
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
        
        # 停止轮子
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.header.frame_id = 'base_link'
        joint_state.name = ['wheel1_joint', 'wheel2_joint', 'wheel3_joint']
        joint_state.velocity = [0.0, 0.0, 0.0]
        self.joint_pub.publish(joint_state)
        
    def move_distance(self, distance, speed=0.1):
        """
        移动指定距离
        distance: 距离 (m)，正数前进，负数后退
        speed: 速度 (m/s)
        """
        self.target_distance = abs(distance)
        if distance < 0:
            speed = -speed
            
        # 等待完成
        duration = abs(distance) / abs(speed)
        self.move_forward(speed)
        time.sleep(duration)
        self.stop()


def main(args=None):
    rclpy.init(args=args)
    node = RobotController()
    
    try:
        # 运行节点
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
