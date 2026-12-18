#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
通过 MoveIt MoveGroup Action 控制升降轴
与 RViz 使用完全相同的接口
"""

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# MoveIt 的 MoveGroup action
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, JointConstraint,
    MoveItErrorCodes
)
from builtin_interfaces.msg import Duration


class MoveItLiftControl(Node):
    def __init__(self):
        super().__init__('moveit_lift_control')
        
        # 连接到 MoveIt 的 move_action（与 RViz 相同）
        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            '/move_action'
        )
        
        self.get_logger().info('⏳ 等待 MoveIt move_action 服务器...')
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('❌ MoveIt 服务器未连接！')
            self.ready = False
            return
        
        self.get_logger().info('✅ MoveIt 服务器已连接')
        self.ready = True
    
    def move_lift(self, height_m, duration=2.0, group_name="lift"):
        """
        通过 MoveIt 控制升降轴
        
        Args:
            height_m: 目标高度（米），例如 0.058 或 -0.275
            duration: 运动时间（秒）
            group_name: MoveIt 规划组名称
        """
        if not self.ready:
            return False
        
        # 构造目标约束
        joint_constraint = JointConstraint()
        joint_constraint.joint_name = "vertical_move"
        joint_constraint.position = float(height_m)
        joint_constraint.tolerance_above = 0.005
        joint_constraint.tolerance_below = 0.005
        joint_constraint.weight = 1.0
        
        # 构造规划请求
        request = MotionPlanRequest()
        request.group_name = group_name
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        
        # 设置目标约束
        goal_constraints = Constraints()
        goal_constraints.joint_constraints.append(joint_constraint)
        request.goal_constraints.append(goal_constraints)
        
        # 构造 action 目标
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False
        
        self.get_logger().info(f'📤 升降轴 -> {height_m*1000:.0f}mm (group={group_name})')
        
        # 发送目标
        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if not future.result():
            self.get_logger().error('❌ 发送目标失败')
            return False
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('❌ 目标被拒绝')
            return False
        
        self.get_logger().info('✅ 目标已接受，等待执行...')
        
        # 等待结果
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=15.0)
        
        if result_future.result():
            result = result_future.result().result
            error_code = result.error_code.val
            
            if error_code == MoveItErrorCodes.SUCCESS:
                self.get_logger().info('✅ 执行成功！')
                return True
            else:
                self.get_logger().error(f'❌ 执行失败: error_code={error_code}')
                return False
        
        self.get_logger().error('❌ 未收到结果')
        return False
    
    def execute(self, target_mm):
        """执行"""
        target_m = target_mm / 1000.0
        
        print('\n' + '='*60)
        print(f'⬆️ 升降轴 -> {target_mm}mm')
        print('='*60)
        
        # 1. 先回 0
        print('\n📍 步骤1: 回到 0mm')
        self.move_lift(0.0, 2.0)
        time.sleep(1.0)
        
        # 2. 移动到目标
        print(f'\n📍 步骤2: 移动到 {target_mm}mm')
        success = self.move_lift(target_m, 2.0)
        
        if success:
            print(f'\n✅ 成功移动到 {target_mm}mm')
            print('\n⏳ 保持 3 秒...')
            time.sleep(3.0)
        
        # 3. 回家
        print('\n📍 步骤3: 回到 0mm')
        self.move_lift(0.0, 2.0)
        
        return success


def main():
    # 解析参数
    target_mm = 58  # 默认 58mm
    group_name = "lift"  # 默认规划组
    
    if len(sys.argv) > 1:
        try:
            target_mm = float(sys.argv[1])
        except ValueError:
            print(f'❌ 无效参数: {sys.argv[1]}，使用默认值 58mm')
    
    if len(sys.argv) > 2:
        group_name = sys.argv[2]
    
    rclpy.init()
    node = MoveItLiftControl()
    
    try:
        time.sleep(1)
        node.execute(target_mm)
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
