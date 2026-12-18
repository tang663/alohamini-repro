#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest,
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    JointConstraint,
    WorkspaceParameters
)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose, Point, Quaternion
from moveit_msgs.msg import MoveItErrorCodes

import sys
import time

class MoveIt2Controller(Node):
    def __init__(self, group_name="right_arm"):
        super().__init__('moveit2_controller')
        self.group_name = group_name
        
        # 创建MoveGroup Action客户端
        self.action_client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info('⏳ 等待MoveIt2 Action服务...')
        
        # 等待服务可用
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('❌ MoveIt2 Action服务不可用！')
            raise RuntimeError("MoveIt2 Action服务不可用")
        self.get_logger().info('✅ MoveIt2 Action服务已连接')
    
    def move_to_pose(self, target_pose, frame_id="base_link"):
        """
        移动到目标位姿
        target_pose: geometry_msgs.msg.Pose
        frame_id: 目标位姿的参考坐标系
        """
        # 创建规划请求
        request = MotionPlanRequest()
        request.group_name = self.group_name
        request.num_planning_attempts = 10
        request.allowed_planning_time = 5.0
        
        # 设置工作空间参数
        request.workspace_parameters = WorkspaceParameters()
        request.workspace_parameters.header.frame_id = frame_id
        request.workspace_parameters.min_corner = Point(x=-1.0, y=-1.0, z=-1.0)
        request.workspace_parameters.max_corner = Point(x=1.0, y=1.0, z=1.0)
        
        # 设置目标约束（位置约束）
        position_constraint = PositionConstraint()
        position_constraint.header.frame_id = frame_id
        position_constraint.link_name = "right_tcp"  # 你的TCP链接名称
        
        # 位置约束：使用一个点约束
        position_constraint.constraint_region.primitives.append(
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])
        )
        position_constraint.constraint_region.primitive_poses.append(
            Pose(position=target_pose.position)
        )
        position_constraint.weight = 1.0
        
        # 设置方向约束
        orientation_constraint = OrientationConstraint()
        orientation_constraint.header.frame_id = frame_id
        orientation_constraint.link_name = "right_tcp"
        orientation_constraint.orientation = target_pose.orientation
        orientation_constraint.absolute_x_axis_tolerance = 0.1
        orientation_constraint.absolute_y_axis_tolerance = 0.1
        orientation_constraint.absolute_z_axis_tolerance = 0.1
        orientation_constraint.weight = 1.0
        
        # 组合约束
        constraints = Constraints()
        constraints.position_constraints.append(position_constraint)
        constraints.orientation_constraints.append(orientation_constraint)
        request.goal_constraints.append(constraints)
        
        # 创建并发送目标
        goal = MoveGroup.Goal()
        goal.request = request
        goal.planning_options.plan_only = False  # 规划并执行
        goal.planning_options.look_around = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 5
        
        self.get_logger().info(f'🎯 发送规划目标: x={target_pose.position.x:.3f}, y={target_pose.position.y:.3f}, z={target_pose.position.z:.3f}')
        
        # 异步发送目标
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)
        
        return future
    
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('❌ 目标被拒绝！')
            return
        
        self.get_logger().info('✅ 目标被接受，等待执行结果...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)
    
    def result_callback(self, future):
        result = future.result().result
        error_code = result.error_code.val
        
        if error_code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info('✅ 规划执行成功！')
        else:
            self.get_logger().error(f'❌ 规划执行失败，错误码: {error_code}')
            # 打印错误码含义
            error_names = {
                MoveItErrorCodes.SUCCESS: "成功",
                MoveItErrorCodes.FAILURE: "失败",
                MoveItErrorCodes.PLANNING_FAILED: "规划失败",
                MoveItErrorCodes.INVALID_MOTION_PLAN: "无效运动规划",
                MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE: "环境变化导致规划失效",
                MoveItErrorCodes.CONTROL_FAILED: "控制失败",
                MoveItErrorCodes.UNABLE_TO_AQUIRE_SENSOR_DATA: "无法获取传感器数据",
                MoveItErrorCodes.TIMED_OUT: "超时",
                MoveItErrorCodes.PREEMPTED: "被抢占",
            }
            self.get_logger().error(f'  错误含义: {error_names.get(error_code, "未知错误")}')

def main():
    rclpy.init()
    
    # 检查是否有正确的机器人模型加载
    node = rclpy.create_node('check_robot')
    robot_desc = node.get_parameter('/robot_description')
    if not robot_desc:
        print('⚠️ 警告: robot_description参数未加载！')
        print('请先启动 MoveIt launch 文件')
    
    # 创建控制器
    try:
        controller = MoveIt2Controller("right_arm")
    except RuntimeError as e:
        print(f'❌ 初始化失败: {e}')
        return
    
    # 设置目标位姿
    target_pose = Pose()
    target_pose.position.x = 0.3
    target_pose.position.y = -0.1
    target_pose.position.z = 0.4
    target_pose.orientation.w = 1.0
    
    # 执行运动
    controller.move_to_pose(target_pose)
    
    # 保持节点运行以接收回调
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        print('⏹️ 用户中断')
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
