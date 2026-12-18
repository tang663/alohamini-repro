"""
行为树执行器（ROS 2 接入版）
支持：RAISE_ARMS / NAVIGATE_TO / DETECT / WAIT / REPORT / STOP
"""
import time
import math
import numpy as np
import py_trees
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest
from moveit_msgs.msg import MoveItErrorCodes


# ============ 举双手目标关节角（从你截图读的） ============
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

# ============ 双臂 group 名 ============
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

# ============ 位置坐标表（根据你的地图修改） ============
WAYPOINTS = {
    "kitchen":          {"x": 1.0, "y": 2.0, "yaw": 0.0},
    "dash_room":        {"x": 3.0, "y": 4.0, "yaw": 1.57},
    "living_room":      {"x": 5.0, "y": 1.0, "yaw": 3.14},
    "charging_station": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    "home":             {"x": 0.0, "y": 0.0, "yaw": 0.0},
    "workbench":        {"x": 2.0, "y": 3.0, "yaw": 0.0},
}


# ==================== 工具函数 ====================
def _send_move_group(ros_node, group_name, joint_angles_deg):
    """发送 MoveIt 目标，返回 (success, goal_handle)"""
    constraints = Constraints()
    for jn, angle_deg in joint_angles_deg.items():
        jc = JointConstraint()
        jc.joint_name = jn
        jc.position = np.radians(angle_deg)
        jc.tolerance_above = 0.03
        jc.tolerance_below = 0.03
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)

    req = MotionPlanRequest()
    req.group_name = group_name
    req.num_planning_attempts = 30
    req.allowed_planning_time = 15.0
    req.max_velocity_scaling_factor = 0.3
    req.max_acceleration_scaling_factor = 0.3
    req.goal_constraints.append(constraints)

    goal = MoveGroup.Goal()
    goal.request = req
    goal.planning_options.plan_only = False
    goal.planning_options.replan = True
    goal.planning_options.replan_attempts = 3

    client = ActionClient(ros_node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=5.0):
        print(f"  ❌ MoveIt 未连接")
        return False, None

    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(ros_node, future, timeout_sec=20.0)
    if not future.result() or not future.result().accepted:
        return False, None

    return True, future.result()


def _wait_move_group(ros_node, goal_handle, timeout=120.0):
    """等待 MoveIt 结果"""
    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(ros_node, result_future, timeout_sec=timeout)
    if not result_future.done():
        return False
    code = result_future.result().result.error_code.val
    return code == MoveItErrorCodes.SUCCESS or code == -4  # -4 也当成功


# ==================== 原子动作节点 ====================
class RaiseArms(py_trees.behaviour.Behaviour):
    """举起双臂（串行）"""
    def __init__(self, ros_node):
        super().__init__("RaiseArms")
        self.ros_node = ros_node
        self.phase = "INIT"
        self.left_handle = None
        self.right_handle = None

    def initialise(self):
        self.phase = "INIT"
        self.left_handle = None
        self.right_handle = None

    def update(self):
        if self.phase == "INIT":
            left_goal = {j: RAISE_ARMS_GOAL[j] for j in GROUPS["left_arm"]}
            print("  [执行] 左臂举起...")
            ok, self.left_handle = _send_move_group(self.ros_node, "left_arm", left_goal)
            if not ok:
                print("  ❌ 左臂发送失败")
                return py_trees.common.Status.FAILURE
            self.phase = "LEFT"
            return py_trees.common.Status.RUNNING

        if self.phase == "LEFT":
            if _wait_move_group(self.ros_node, self.left_handle):
                print("  ✅ 左臂到位")
                right_goal = {j: RAISE_ARMS_GOAL[j] for j in GROUPS["right_arm"]}
                print("  [执行] 右臂举起...")
                ok, self.right_handle = _send_move_group(self.ros_node, "right_arm", right_goal)
                if not ok:
                    print("  ❌ 右臂发送失败")
                    return py_trees.common.Status.FAILURE
                self.phase = "RIGHT"
                return py_trees.common.Status.RUNNING
            else:
                # 结果还没出，继续等
                return py_trees.common.Status.RUNNING

        if self.phase == "RIGHT":
            if _wait_move_group(self.ros_node, self.right_handle):
                print("  ✅ 右臂到位")
                print("  🎉 举双手完成")
                return py_trees.common.Status.SUCCESS
            return py_trees.common.Status.RUNNING

        return py_trees.common.Status.FAILURE


class NavigateTo(py_trees.behaviour.Behaviour):
    """导航到位置（用 Nav2）"""
    def __init__(self, location, ros_node):
        super().__init__(f"NavigateTo({location})")
        self.location = location
        self.ros_node = ros_node
        self.goal_handle = None
        self.start_time = None

    def initialise(self):
        self.goal_handle = None
        self.start_time = time.time()

    def update(self):
        from nav2_msgs.action import NavigateToPose
        from geometry_msgs.msg import PoseStamped

        if self.location not in WAYPOINTS:
            print(f"  ❌ 未知位置: {self.location}")
            return py_trees.common.Status.FAILURE

        if self.goal_handle is None:
            wp = WAYPOINTS[self.location]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.ros_node.get_clock().now().to_msg()
            goal.pose.pose.position.x = wp["x"]
            goal.pose.pose.position.y = wp["y"]
            goal.pose.pose.orientation.z = math.sin(wp["yaw"] / 2.0)
            goal.pose.pose.orientation.w = math.cos(wp["yaw"] / 2.0)

            client = ActionClient(self.ros_node, NavigateToPose, 'navigate_to_pose')
            if not client.wait_for_server(timeout_sec=5.0):
                print("  ❌ Nav2 未连接")
                return py_trees.common.Status.FAILURE

            print(f"  [执行] 导航到 {self.location} ({wp['x']}, {wp['y']})")
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self.ros_node, future, timeout_sec=5.0)
            self.goal_handle = future.result()
            if not self.goal_handle or not self.goal_handle.accepted:
                return py_trees.common.Status.FAILURE
            self._client = client
            return py_trees.common.Status.RUNNING

        # 超时
        if time.time() - self.start_time > 120.0:
            print("  ❌ 导航超时")
            return py_trees.common.Status.FAILURE

        result_future = self.goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self.ros_node, result_future, timeout_sec=0.1)
        if result_future.done():
            print(f"  ✅ 到达 {self.location}")
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class Detect(py_trees.behaviour.Behaviour):
    """检测物体（用 YOLO 检测结果）"""
    def __init__(self, obj, ros_node):
        super().__init__(f"Detect({obj})")
        self.obj = obj
        self.ros_node = ros_node
        self.detected = False
        self.start_time = None
        self.sub = None

    def _cb(self, msg):
        for det in msg.detections:
            for r in det.results:
                if r.hypothesis.class_id == self.obj and r.hypothesis.score > 0.5:
                    self.detected = True

    def initialise(self):
        from vision_msgs.msg import Detection2DArray
        self.detected = False
        self.start_time = time.time()
        self.sub = self.ros_node.create_subscription(
            Detection2DArray, '/yolo/detections', self._cb, 10)

    def update(self):
        if time.time() - self.start_time > 5.0:
            print(f"  ❌ 超时未检测到 {self.obj}")
            return py_trees.common.Status.FAILURE
        if self.detected:
            print(f"  ✅ 检测到 {self.obj}")
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class Stop(py_trees.behaviour.Behaviour):
    """停止"""
    def __init__(self, ros_node):
        super().__init__("Stop")
        self.ros_node = ros_node

    def update(self):
        print("  [执行] 停止")
        # 发空速度
        from geometry_msgs.msg import Twist
        pub = self.ros_node.create_publisher(Twist, '/cmd_vel', 10)
        pub.publish(Twist())
        return py_trees.common.Status.SUCCESS


class Wait(py_trees.behaviour.Behaviour):
    def __init__(self, duration, ros_node):
        super().__init__(f"Wait({duration}s)")
        self.duration = duration
        self.ros_node = ros_node
        self.start_time = None

    def initialise(self):
        self.start_time = time.time()

    def update(self):
        if time.time() - self.start_time >= self.duration:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class Report(py_trees.behaviour.Behaviour):
    def __init__(self, message, ros_node):
        super().__init__(f"Report({message})")
        self.message = message
        self.ros_node = ros_node

    def update(self):
        print(f"  [报告] {self.message}")
        return py_trees.common.Status.SUCCESS


# ==================== DSL → 行为树 ====================
def build_tree(dsl, ros_node):
    t = dsl["type"]

    if t == "SEQUENCE":
        node = py_trees.composites.Sequence(name="SEQUENCE", memory=True)
        for c in dsl["children"]:
            node.add_child(build_tree(c, ros_node))
        return node

    if t == "PARALLEL":
        node = py_trees.composites.Parallel(
            name="PARALLEL",
            policy=py_trees.common.ParallelPolicy.SuccessOnAll())
        for c in dsl["children"]:
            node.add_child(build_tree(c, ros_node))
        return node

    if t == "IF":
        root = py_trees.composites.Selector(name="IF", memory=True)
        then_seq = py_trees.composites.Sequence(name="THEN", memory=True)
        then_seq.add_child(build_tree(dsl["condition"], ros_node))
        for c in dsl.get("then", []):
            then_seq.add_child(build_tree(c, ros_node))
        root.add_child(then_seq)
        if dsl.get("else"):
            else_seq = py_trees.composites.Sequence(name="ELSE", memory=True)
            for c in dsl["else"]:
                else_seq.add_child(build_tree(c, ros_node))
            root.add_child(else_seq)
        return root

    if t == "RAISE_ARMS":   return RaiseArms(ros_node)
    if t == "NAVIGATE_TO":  return NavigateTo(dsl["location"], ros_node)
    if t == "DETECT":       return Detect(dsl["object"], ros_node)
    if t == "STOP":         return Stop(ros_node)
    if t == "WAIT":         return Wait(dsl["duration"], ros_node)
    if t == "REPORT":       return Report(dsl["message"], ros_node)

    raise ValueError(f"未知动作: {t}")


def execute_dsl(dsl, ros_node, max_ticks=100000):
    """执行 DSL"""
    tree = build_tree(dsl, ros_node)
    tree.setup(timeout=15)

    ticks = 0
    while ticks < max_ticks:
        tree.tick_once()
        ticks += 1
        if tree.status in (py_trees.common.Status.SUCCESS,
                           py_trees.common.Status.FAILURE):
            break
        time.sleep(0.1)

    return tree.status == py_trees.common.Status.SUCCESS
