#!/usr/bin/env python3
import json
import time
import rclpy
import zmq
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, JointConstraint
from geometry_msgs.msg import PoseStamped
from shape_msgs.msg import SolidPrimitive

ZMQ_CONNECT = "tcp://192.168.3.70:5558"
BASE_FRAME = "right_Base"
TCP_LINK = "right_tcp"
PRE_GRASP_OFFSET_Z = 0.05

# ================= 物理偏移补偿区 =================
OFFSET_X = 0.0
OFFSET_Y = 0.0
MIN_SAFE_Z = 0.12
# ==================================================

class MoveItClient(Node):
    def __init__(self):
        super().__init__("grasp_client")
        # 只用 MoveGroup 这一个服务，同时控制手臂和夹爪
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info("等待 MoveGroup 服务...")
        if not self.move_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("未找到 MoveGroup 服务！请检查 launch 是否正常运行。")
            return
        self.get_logger().info("MoveGroup 连接成功！")

    def move_arm(self, x, y, z):
        goal = MoveGroup.Goal()
        goal.request.group_name = "right_arm"
        goal.request.num_planning_attempts = 20
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.5

        constraints = Constraints()
        pos = PositionConstraint()
        pos.header.frame_id = BASE_FRAME
        pos.link_name = TCP_LINK
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [0.02] 
        pos.constraint_region.primitives.append(primitive)
        
        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pos.constraint_region.primitive_poses.append(pose.pose)
        pos.weight = 1.0
        constraints.position_constraints.append(pos)

        # 姿态约束：要求工具Z朝下，但给 0.3 的大容差，防止无解报 -4
        orient = OrientationConstraint()
        orient.header.frame_id = BASE_FRAME
        orient.link_name = TCP_LINK
        orient.orientation.x = 1.0
        orient.orientation.y = 0.0
        orient.orientation.z = 0.0
        orient.orientation.w = 0.0
        orient.absolute_x_axis_tolerance = 0.3
        orient.absolute_y_axis_tolerance = 0.3
        orient.absolute_z_axis_tolerance = 0.3
        orient.weight = 1.0
        constraints.orientation_constraints.append(orient)

        goal.request.goal_constraints.append(constraints)

        self.get_logger().info(f"机械臂目标: ({x:.3f}, {y:.3f}, {z:.3f})")
        future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        res = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, res)
        
        code = res.result().result.error_code.val
        if code != 1:
            self.get_logger().error(f"机械臂规划失败，错误码: {code}")
            return False
        return True

    def move_gripper(self, position):
        goal = MoveGroup.Goal()
        goal.request.group_name = "right_gripper"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 2.0

        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = "right_gripper"
        jc.position = float(position)
        jc.tolerance_above = 0.1 # 放大容差
        jc.tolerance_below = 0.1
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)

        self.get_logger().info(f"夹爪目标: {position}")
        future = self.move_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        res = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, res)
        
        code = res.result().result.error_code.val
        if code != 1:
            self.get_logger().warn(f"夹爪控制失败，错误码: {code} (忽略并继续)")
        return True

def main():
    rclpy.init()
    node = MoveItClient()

    # 如果 MoveGroup 没连上，直接退出
    if not node.move_client.server_is_ready():
        node.destroy_node()
        rclpy.shutdown()
        return

    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.connect(ZMQ_CONNECT)
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    sub.RCVTIMEO = 5000

    x, y, z = 0.0, 0.0, 0.0
    got_target = False
    while rclpy.ok() and not got_target:
        try:
            data = json.loads(sub.recv_string())
            x, y, z = data["x"], data["y"], data["z"]
            got_target = True
        except zmq.Again:
            continue

    if got_target:
        target_x = x + OFFSET_X
        target_y = y + OFFSET_Y
        target_z = max(z, MIN_SAFE_Z)
        if target_z != z:
            node.get_logger().warn(f"视觉 Z 过低({z:.3f})，强制固定在安全高度 {MIN_SAFE_Z}")

        hover_z = target_z + PRE_GRASP_OFFSET_Z
        node.get_logger().info(f"锁定飞镖坐标: ({x:.3f}, {y:.3f}, {z:.3f})")
        
        # 1. 张开夹爪
        node.move_gripper(-0.80)
        time.sleep(0.5)

        # 2. 移动到悬停点
        if node.move_arm(target_x, target_y, hover_z):
            time.sleep(0.5)
            # 3. 下降到目标点
            if node.move_arm(target_x, target_y, target_z):
                time.sleep(0.5)
                # 4. 闭合夹爪
                node.move_gripper(0.32)
                node.get_logger().info("抓取流程完成！")
            else:
                node.get_logger().error("抓取点失败")
        else:
            node.get_logger().error("悬停点失败")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
