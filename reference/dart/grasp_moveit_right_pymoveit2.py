#!/usr/bin/env python3
import json
import time
import rclpy
import zmq
import threading
from rclpy.executors import MultiThreadedExecutor
from pymoveit2 import MoveIt2
from geometry_msgs.msg import PoseStamped

ZMQ_CONNECT = "tcp://192.168.3.70:5558"
BASE_FRAME = "right_Base"
TCP_LINK = "right_tcp"
ARM_GROUP = "right_arm"
PRE_GRASP_OFFSET_Z = 0.05
MIN_SAFE_Z = 0.12
OFFSET_X = 0.0
OFFSET_Y = 0.0

def main():
    rclpy.init()
    node = rclpy.create_node("grasp_moveit_right")

    # 初始化 MoveIt2（只控手臂，避免夹爪组报错 -4）
    arm = MoveIt2(
        node=node,
        joint_names=[
            "right_shoulder_pan", "right_shoulder_lift", 
            "right_elbow_flex", "right_wrist_flex", 
            "right_wrist_yaw_joint", "right_wrist_roll"
        ],
        base_link_name=BASE_FRAME,
        end_effector_name=TCP_LINK,
        group_name=ARM_GROUP,
    )

    # 启动后台线程（解决 pymoveit2 主线程阻塞收不到状态的问题）
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    print("MoveIt2 后台线程已启动！")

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
        node.get_logger().info(f"移动到悬停点: ({target_x:.3f}, {target_y:.3f}, {hover_z:.3f})")

        # 1. 移动到悬停点（去掉强制姿态约束，用默认姿态）
        arm.set_pose_goal(position=[target_x, target_y, hover_z])
        if arm.plan() is None or not arm.execute():
            node.get_logger().error("悬停点失败")
            return
        
        time.sleep(0.5)
        
        # 2. 下降到目标点
        node.get_logger().info("下降到目标点...")
        arm.set_pose_goal(position=[target_x, target_y, target_z])
        if arm.plan() is None or not arm.execute():
            node.get_logger().error("抓取点失败")
            return

        node.get_logger().info("机械臂动作完成！")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
