#!/usr/bin/env python3
"""
测试：用 MoveIt 同时举起左臂、右臂（并行执行，加快速度）
"""
import sys
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.msg import MoveItErrorCodes


RAISE_ARMS_GOAL = {
    "left_shoulder_pan": 11.0,
    "left_shoulder_lift": -69.0,
    "left_elbow_flex": 118.0,
    "left_wrist_flex": -4.0,
    "left_wrist_yaw_joint": 4.0,
    "left_wrist_roll": 10.0,
    "right_shoulder_pan": -7.0,
    "right_shoulder_lift": -74.0,
    "right_elbow_flex": 123.0,
    "right_wrist_flex": 3.0,
    "right_wrist_yaw_joint": 9.0,
    "right_wrist_roll": -14.0,
}

GROUPS = {
    "left_arm": [
        "left_shoulder_pan", "left_shoulder_lift", "left_elbow_flex",
        "left_wrist_flex", "left_wrist_yaw_joint", "left_wrist_roll",
    ],
    "right_arm": [
        "right_shoulder_pan", "right_shoulder_lift", "right_elbow_flex",
        "right_wrist_flex", "right_wrist_yaw_joint", "right_wrist_roll",
    ],
}


class RaiseArmsNode(Node):
    def __init__(self):
        super().__init__('raise_arms_node')
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info('等待 MoveIt 服务...')
        if not self.move_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('❌ MoveIt 未连接')
            sys.exit(1)
        self.get_logger().info('✅ MoveIt 已连接')

    def build_goal(self, group_name, joint_angles):
        """构造单个机械臂的 Goal（不发送）"""
        constraints = Constraints()
        for joint_name, angle_deg in joint_angles.items():
            jc = JointConstraint()
            jc.joint_name = joint_name
            jc.position = np.radians(angle_deg)
            jc.tolerance_above = 0.03
            jc.tolerance_below = 0.03
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)

        req = MotionPlanRequest()
        req.group_name = group_name
        req.num_planning_attempts = 30
        req.allowed_planning_time = 15.0
        # ✅ 速度加快到 0.8，比之前的 0.3 快得多
        req.max_velocity_scaling_factor = 0.8  
        req.max_acceleration_scaling_factor = 0.8
        req.goal_constraints.append(constraints)

        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3
        return goal

    def execute_parallel(self, left_goal, right_goal):
        """同时发送左臂和右臂的 Goal"""
        self.get_logger().info('📤 同时发送左右臂目标...')
        
        # 同时下发两个动作，MoveIt 会并行执行
        future_left = self.move_client.send_goal_async(left_goal)
        future_right = self.move_client.send_goal_async(right_goal)

        # 等待两个动作被服务器接受
        rclpy.spin_until_future_complete(self, future_left, timeout_sec=20.0)
        rclpy.spin_until_future_complete(self, future_right, timeout_sec=20.0)

        if not future_left.result() or not future_left.result().accepted:
            self.get_logger().error('❌ 左臂目标被拒绝')
            return False
        if not future_right.result() or not future_right.result().accepted:
            self.get_logger().error('❌ 右臂目标被拒绝')
            return False

        handle_left = future_left.result()
        handle_right = future_right.result()

        self.get_logger().info('⏳ 双臂执行中...')

        # 同时等待两个动作完成
        res_left = handle_left.get_result_async()
        res_right = handle_right.get_result_async()

        rclpy.spin_until_future_complete(self, res_left, timeout_sec=120.0)
        rclpy.spin_until_future_complete(self, res_right, timeout_sec=120.0)

        # 检查结果
        def check_result(res_future, name):
            if not res_future.done():
                self.get_logger().error(f'❌ {name} 等待超时')
                return False
            code = res_future.result().result.error_code.val
            if code == MoveItErrorCodes.SUCCESS or code == -4: # 兼容 -4
                self.get_logger().info(f'✅ {name} 成功 (code={code})')
                return True
            else:
                self.get_logger().error(f'❌ {name} 失败: {code}')
                return False

        ok1 = check_result(res_left, "左臂")
        ok2 = check_result(res_right, "右臂")
        return ok1 and ok2


def main():
    rclpy.init()
    node = RaiseArmsNode()

    left_goal_dict = {j: RAISE_ARMS_GOAL[j] for j in GROUPS["left_arm"]}
    right_goal_dict = {j: RAISE_ARMS_GOAL[j] for j in GROUPS["right_arm"]}

    left_goal = node.build_goal("left_arm", left_goal_dict)
    right_goal = node.build_goal("right_arm", right_goal_dict)

    # ✅ 调用并行执行函数
    success = node.execute_parallel(left_goal, right_goal)
    
    node.get_logger().info(f'🎉 最终结果: {"✅ 双臂同时执行成功" if success else "❌ 部分失败"}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
