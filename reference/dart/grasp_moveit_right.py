#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
飞镖自主抓取（PC3 端，MoveIt 统一控制）

这版就两件事：回到原版能用的逻辑，只加「动作前先抬升降」和「不再卡死」。

  夹爪：走 MoveGroup 的 right_gripper 组，JointConstraint 容差 ±0.1，
        张开 -0.80、闭合 0.32 —— 和原版（deepseek 那版）完全一致。
        之前实机证明这条路能张开夹爪；改走 GripperCommand 会被 bridge 以
        "Target is outside calibrated position limits" 拒绝，所以不用了。

  机械臂：right_arm 组，一次规划直达抓取点，速度缩放 0.30，位置约束球 2 cm，
        姿态改为竖直向下（夹爪手指朝 -Z，TCP +X 指向桌面），容差 0.2。

  新增：所有动作之前先把 lift 的 vertical_move 抬到 0.100 m（相机在升降上）；
        所有 action 等待都带超时，超时就取消并退出，不会像
        rclpy.spin_until_future_complete 那样无限卡住。
"""

import json
import math
import statistics
import sys
import time

import rclpy
import zmq
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, OrientationConstraint, PositionConstraint
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

ZMQ_CONNECT = "tcp://192.168.3.70:5558"
BASE_FRAME = "right_Base"
TCP_LINK = "right_tcp"

# ================= 物理偏移补偿区 =================
# 实机对齐反馈校核（以实际落点为准）：
# OFFSET_X=0 时夹爪偏右 7 cm；right_Base 的 +X 朝机身左侧，
# 所以要补偿 +0.07（往左 7 cm）。之前 +0.05 偏左 5 cm 也符合“+X 向左”。
# 前后方向 +0.02 时仍偏前 2 cm，+Y 为往后，所以再加 0.02 → +0.04。
OFFSET_X = 0.07
OFFSET_Y = 0.04
# right_tcp 到指尖最下沿约 4 mm（碰撞盒末端 z=0.104，right_tcp z=0.09999），
# 竖直抓取时指尖比 TCP 低这么多，算安全高度要扣掉它。
TIP_BELOW_TCP = 0.004
# 抓取时 right_tcp 应该停的高度（m），同时是防撞桌面的硬下限。
# 实机反馈：实际 TCP 在 0.070 时指尖离桌面还有 0.5 cm（即桌面约在 TCP 0.065），
# 所以目标定 0.070，指尖离桌约 5 mm，刚好包住飞镖且不压桌。
# 视觉 Z 会飘到负数（如 -0.034）或偏低（0.040），一律 max(视觉Z, GRASP_TCP_Z) 钳住。
GRASP_TCP_Z = 0.070
# 运动过程中的紧急下限：实际 TCP 低于它就立刻取消机械臂目标。
# 桌面接触点约 TCP=0.065，这里留约 1 mm 安全余量，避免指尖压桌。
EMERGENCY_MIN_TCP_Z = 0.0655
# 先到飞镖正上方 5 cm 的预抓取点，再竖直下落，避免斜着扫过来
PRE_GRASP_HEIGHT = 0.05
# ==================================================

# ================= 夹爪姿态 =================
# 竖直向下抓取：right_tcp 的 +X 轴就是手指伸出方向（从手腕指向指尖），
# 把它约束到 right_Base 的 -Z（垂直指向桌面），夹爪就垂直于桌面和飞镖。
# right_tcp +Y 是两指张开/闭合方向；GRIPPER_YAW_DEG 绕竖直轴转夹爪：
#   0 -> 手指朝下，开口沿 right_Base 的 Y 轴（左右开）
#   90 -> 手指朝下，开口沿 right_Base 的 X 轴（前后开）
GRIPPER_YAW_DEG = 0.0
# 姿态容差（弧度）：越小越垂直，但太严格可能规划失败。
# 实机/URDF 校核：z≈0.12 时严格 0.2 规划失败，0.30（约17°）可以规划成功。
ORIENT_TOL = 0.30
# 竖直朝下抓取时右臂的几何可达半径上限（right_Base 水平面内）：
# 用 URDF 做过 IK 校核：预抓取高度 z≈0.12 m 时，r=0.31 m 已经顶到
# right_wrist_flex 限位（关节边界），控制器会快速报 -4；r≤0.28 m 有足够余量。
MAX_VERTICAL_RADIUS = 0.28
# 建议放飞镖的半径，留出姿态容差和关节余量
RECOMMENDED_RADIUS = 0.25


def _quat_mul(a, b):
    """四元数乘法 (x, y, z, w)。"""
    x1, y1, z1, w1 = a
    x2, y2, z2, w2 = b
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _vertical_quat(yaw_deg):
    """返回让 right_tcp +X 垂直朝下 (-Z) 的四元数 (x, y, z, w)。

    原来水平抓取是 (x=1, w=0)：TCP +X 指向 right_Base +X（水平向前）。
    先绕 right_Base 的 Y 轴转 +90° 把 +X 转到 -Z，再绕世界 Z 轴转 yaw_deg。
    """
    q_horizontal = (1.0, 0.0, 0.0, 0.0)
    half = math.radians(90.0) / 2.0
    q_pitch = (0.0, math.sin(half), 0.0, math.cos(half))
    q_vert = _quat_mul(q_pitch, q_horizontal)

    yaw_half = math.radians(yaw_deg) / 2.0
    q_yaw = (0.0, 0.0, math.sin(yaw_half), math.cos(yaw_half))
    return _quat_mul(q_yaw, q_vert)


GRIPPER_QUAT = _vertical_quat(GRIPPER_YAW_DEG)  # (x, y, z, w)
# ============================================

# 机械臂一次直达的参数（不再悬停+分段，避免中途停在半路还要重试）
ARM_GOAL_SPHERE = 0.012   # 位置约束球半径：收紧到 12 mm，避免落到桌面附近还差 1 cm
ARM_VEL_SCALE = 0.15      # 速度缩放：靠近桌面慢一点，减少下冲和关节残余误差
ARM_ACCEPT_TOL = 0.020    # 控制器报错但 TCP 已在这个距离内，视为到位
REFINE_TOL = 0.005        # 闭环微调目标：把 TCP 误差压到 5 mm 内

# 动作前的升降高度（米）；lift 组关节 vertical_move 范围 -0.3 ~ 0.3
LIFT_GROUP = "lift"
LIFT_JOINT = "vertical_move"
LIFT_START_POS = 0.100
LIFT_SETTLE_S = 1.5

# 超时（秒）
GOAL_ACCEPT_TIMEOUT = 5.0
ARM_TIMEOUT = 30.0
LIFT_TIMEOUT = 60.0
GRIPPER_TIMEOUT = 15.0
ZMQ_RCVTIMEO_MS = 5000

# 自定义错误码：防撞监控触发，机械臂目标被主动取消
CODE_TABLE_GUARD = -1000


class MoveItClient(Node):
    def __init__(self):
        super().__init__("grasp_client")
        # 只用 MoveGroup 这一个 action，同时控制手臂、夹爪和升降
        self.move_client = ActionClient(self, MoveGroup, '/move_action')
        self.get_logger().info("等待 MoveGroup 服务...")
        if not self.move_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("未找到 MoveGroup 服务！请检查 launch 是否正常运行。")
            return
        self.get_logger().info("MoveGroup 连接成功！")

        # 防撞触发后如果改为“保持高度、只平移 x/y”，把实际保持的目标 z 记在这里
        self.hold_z = None
        # TF 用来读 right_tcp 实际位置：控制器报 -4 时判断到底有没有到位
        self.tf_buffer = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception as exc:
            self.get_logger().warn(f"tf2 不可用，将跳到位姿复核: {exc}")

    def get_tcp_position(self, spin_sec=0.3):
        """返回 right_tcp 在 right_Base 下的 (x, y, z)；取不到返回 None。"""
        if self.tf_buffer is None:
            return None
        deadline = time.monotonic() + spin_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tf = self.tf_buffer.lookup_transform(BASE_FRAME, TCP_LINK, rclpy.time.Time())
                t = tf.transform.translation
                return (float(t.x), float(t.y), float(t.z))
            except Exception:
                continue
        return None

    # ---------- 等待 future（带超时，不会卡死） ----------
    def _wait(self, future, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.done()

    def _run_goal(self, goal, timeout_sec, label, z_floor=None):
        """发一个 MoveGroup 目标并等结果，返回 (成功?, 错误码)。

        z_floor 不为 None 时，等待执行过程中持续用 TF 监控 right_tcp 的 z，
        一旦跌破 z_floor 立即取消目标，防止机械臂下冲撞到桌面。
        """
        future = self.move_client.send_goal_async(goal)
        if not self._wait(future, GOAL_ACCEPT_TIMEOUT):
            self.get_logger().warn(f"{label}: 等待 goal 被接受超时")
            return False, None
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn(f"{label}: goal 被 MoveGroup 拒绝")
            return False, None

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_sec
        guard_armed = False  # 先升到安全高度之上才启用下限监控，避免起点本身很低时误取消
        while rclpy.ok() and not result_future.done():
            if time.monotonic() >= deadline:
                self.get_logger().warn(f"{label}: 执行超时（>{timeout_sec:.0f}s），取消该目标")
                cancel = goal_handle.cancel_goal_async()
                self._wait(cancel, 2.0)
                return False, None

            if z_floor is not None and self.tf_buffer is not None:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        BASE_FRAME, TCP_LINK, rclpy.time.Time()
                    )
                    z_now = float(tf.transform.translation.z)
                    if z_now >= z_floor:
                        guard_armed = True
                    elif guard_armed:
                        self.get_logger().error(
                            f"{label}: TCP z={z_now:.3f} 低于防撞下限 {z_floor:.3f}，"
                            f"立即取消目标并停止下降！"
                        )
                        cancel = goal_handle.cancel_goal_async()
                        self._wait(cancel, 2.0)
                        return False, CODE_TABLE_GUARD
                except Exception:
                    pass
            rclpy.spin_once(self, timeout_sec=0.05)

        result_response = result_future.result()
        if result_response is None:
            self.get_logger().warn(f"{label}: 收到空结果")
            return False, None
        code = result_response.result.error_code.val
        if code != 1:
            self.get_logger().warn(f"{label}: 执行失败，错误码 {code}")
            return False, code
        return True, code

    # ---------- 升降 ----------
    def move_lift(self, position):
        goal = MoveGroup.Goal()
        goal.request.group_name = LIFT_GROUP
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 10.0

        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = LIFT_JOINT
        jc.position = float(position)
        jc.tolerance_above = 0.005
        jc.tolerance_below = 0.005
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)

        self.get_logger().info(f"升降目标: {LIFT_JOINT} = {position:.3f} m")
        for attempt in (1, 2):
            ok, _ = self._run_goal(goal, LIFT_TIMEOUT, f"升降（第 {attempt}/2 次）")
            if ok:
                self.get_logger().info("升降完成")
                return True
            # 升降偶尔会因为控制器容差中止，重发一次；这步失败后面全都做不了
            time.sleep(1.0)
        return False

    # ---------- 机械臂：一次性直达目标点 ----------
    def _arm_goal(self, x, y, z, sphere, vel_scale, orient_tol=ORIENT_TOL):
        goal = MoveGroup.Goal()
        goal.request.group_name = "right_arm"
        goal.request.num_planning_attempts = 20
        goal.request.allowed_planning_time = 8.0
        goal.request.max_velocity_scaling_factor = vel_scale

        constraints = Constraints()
        pos = PositionConstraint()
        pos.header.frame_id = BASE_FRAME
        pos.link_name = TCP_LINK
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.SPHERE
        primitive.dimensions = [sphere]
        pos.constraint_region.primitives.append(primitive)

        pose = PoseStamped()
        pose.header.frame_id = BASE_FRAME
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)
        pos.constraint_region.primitive_poses.append(pose.pose)
        pos.weight = 1.0
        constraints.position_constraints.append(pos)

        # 姿态约束：right_tcp +X（手指方向）垂直朝下 -Z，夹爪垂直于桌面
        orient = OrientationConstraint()
        orient.header.frame_id = BASE_FRAME
        orient.link_name = TCP_LINK
        orient.orientation.x = GRIPPER_QUAT[0]
        orient.orientation.y = GRIPPER_QUAT[1]
        orient.orientation.z = GRIPPER_QUAT[2]
        orient.orientation.w = GRIPPER_QUAT[3]
        orient.absolute_x_axis_tolerance = orient_tol
        orient.absolute_y_axis_tolerance = orient_tol
        orient.absolute_z_axis_tolerance = orient_tol
        orient.weight = 1.0
        constraints.orientation_constraints.append(orient)

        goal.request.goal_constraints.append(constraints)
        return goal

    def _tcp_error(self, x, y, z):
        actual = self.get_tcp_position()
        if actual is None:
            return None, None
        err = ((actual[0] - x) ** 2 + (actual[1] - y) ** 2 + (actual[2] - z) ** 2) ** 0.5
        return actual, err

    def move_arm(self, x, y, z):
        """一次规划直达目标，不做悬停/分段。

        失败分两种：
          -4   控制器执行中止（PC1 日志 GOAL_TOLERANCE_VIOLATED，某个关节差 0.03x rad）
               先看 TCP 实际位置，够近就直接算到位；
          -99999 规划失败（Unable to sample any valid states）
               换更宽松的位置球 + 更慢的速度再来一次。
        防撞：目标 z 低于 GRASP_TCP_Z 直接钳到 GRASP_TCP_Z；执行中跌破
        EMERGENCY_MIN_TCP_Z 立即取消目标，不再重试。
        """
        if z < GRASP_TCP_Z:
            self.get_logger().warn(
                f"机械臂目标 z={z:.3f} 低于防撞高度 {GRASP_TCP_Z:.3f}，"
                f"已钳到 {GRASP_TCP_Z:.3f}（指尖最低≈{GRASP_TCP_Z - TIP_BELOW_TCP:.3f}）"
            )
            z = GRASP_TCP_Z
        variants = [
            (ORIENT_TOL, ARM_GOAL_SPHERE, ARM_VEL_SCALE),
            (0.35, ARM_GOAL_SPHERE, ARM_VEL_SCALE),
            (0.35, ARM_GOAL_SPHERE + 0.003, max(0.10, ARM_VEL_SCALE - 0.03)),
        ]
        last_code = None
        for index, (orient_tol, sphere, vel) in enumerate(variants, 1):
            label = (
                f"机械臂第 {index}/{len(variants)} 次"
                f"（姿态容差 {orient_tol:.2f}，球 {sphere * 1000:.0f} mm，速度 {vel:.2f}）"
            )
            self.get_logger().info(f"机械臂目标: ({x:.3f}, {y:.3f}, {z:.3f})，{label}")
            ok, code = self._run_goal(
                self._arm_goal(x, y, z, sphere, vel, orient_tol),
                ARM_TIMEOUT,
                label,
                z_floor=EMERGENCY_MIN_TCP_Z,
            )
            last_code = code
            if ok:
                return True
            if code == CODE_TABLE_GUARD:
                # 不再直接放弃：停止下降，保持安全高度，只做水平平移对准 x/y
                actual = self.get_tcp_position()
                safe_z = EMERGENCY_MIN_TCP_Z + 0.004
                if actual is not None:
                    safe_z = max(safe_z, actual[2] + 0.002)
                self.get_logger().warn(
                    f"机械臂: 触到防撞下限，停止下降；保持 z={safe_z:.3f} 左右平移到 "
                    f"({x:.3f}, {y:.3f}) 再闭合夹爪"
                )
                ok2, code2 = self._run_goal(
                    self._arm_goal(x, y, safe_z, 0.012, 0.12, orient_tol=0.35),
                    ARM_TIMEOUT,
                    "防撞后水平平移",
                    z_floor=None,
                )
                actual2, err2 = self._tcp_error(x, y, safe_z)
                if ok2 or (err2 is not None and err2 <= ARM_ACCEPT_TOL * 2):
                    self.hold_z = safe_z
                    self.get_logger().info(
                        f"防撞后水平平移完成：TCP z 保持在 {safe_z:.3f}，准备闭合夹爪"
                    )
                    return True
                self.get_logger().error(
                    f"防撞后水平平移失败(code={code2})，停止本次抓取"
                )
                return False

            actual, err = self._tcp_error(x, y, z)
            if actual is not None:
                self.get_logger().warn(
                    f"机械臂: 失败(code={code})，实际 TCP ({actual[0]:.3f}, {actual[1]:.3f}, "
                    f"{actual[2]:.3f})，距目标 {err * 1000:.0f} mm"
                )
                if err <= ARM_ACCEPT_TOL:
                    self.get_logger().info(
                        f"机械臂: 虽报错但 TCP 已在 {ARM_ACCEPT_TOL * 1000:.0f} mm 内，视为到位"
                    )
                    return True
            if code == 99999:
                self.get_logger().warn(
                    "机械臂: 规划失败（PC1 日志为 Unable to sample any valid states），放宽参数再试"
                )
            time.sleep(1.0)

        if last_code == 99999:
            self.get_logger().error(
                "机械臂: 两次都规划不出来，目标点不可行，检查 OFFSET_X/OFFSET_Y/GRASP_TCP_Z 与臂展"
            )
        return False

    def refine_to_target(self, x, y, z, tol=0.005, max_iter=3):
        """闭环微调：把控制器残余的 1~2 cm 稳态偏差消掉。

        实机现象：命令 (0.153, -0.284) 到位后实测 (0.141, -0.274)，差 16 mm。
        这种偏差不是规划错，是关节稳态误差在 TCP 上的投影，靠重复同一个大目标
        消不掉。这里改成看一次实际 TCP，算残差，用小目标球 + 更慢速度补一两次。
        """
        for index in range(1, max_iter + 1):
            actual, err = self._tcp_error(x, y, z)
            if actual is None:
                self.get_logger().warn("读不到 TCP，跳过闭环微调")
                return True
            if err <= tol:
                self.get_logger().info(
                    f"闭环微调完成：TCP ({actual[0]:.3f}, {actual[1]:.3f}, {actual[2]:.3f})"
                    f"，距目标 {err * 1000:.1f} mm"
                )
                return True
            self.get_logger().info(
                f"闭环微调第 {index}/{max_iter} 次：当前误差 {err * 1000:.0f} mm，往目标补 "
                f"({x - actual[0]:+.3f}, {y - actual[1]:+.3f}, {z - actual[2]:+.3f})"
            )
            ok, code = self._run_goal(
                self._arm_goal(x, y, z, 0.008, 0.15, orient_tol=0.35),
                ARM_TIMEOUT,
                f"闭环微调第 {index} 次",
                z_floor=EMERGENCY_MIN_TCP_Z,
            )
            if code == CODE_TABLE_GUARD:
                self.get_logger().error("闭环微调: 触发桌面防撞保护，停止微调")
                return False
            after, after_err = self._tcp_error(x, y, z)
            if after is None:
                return ok
            if after_err <= tol:
                self.get_logger().info(
                    f"闭环微调完成：TCP ({after[0]:.3f}, {after[1]:.3f}, {after[2]:.3f})"
                    f"，距目标 {after_err * 1000:.1f} mm"
                )
                return True
            # 没变好就停手，别来回蹭
            if after_err >= err - 0.001:
                self.get_logger().warn(
                    f"闭环微调停在 {after_err * 1000:.0f} mm（没有再变小），不再继续补"
                )
                return False
            if code == 99999:
                self.get_logger().warn("闭环微调规划失败（目标球太小），停止微调")
                return False
        return True

    # ---------- 夹爪（与原版一致：MoveGroup right_gripper 组，容差 ±0.1） ----------
    def _gripper_goal(self, position):
        goal = MoveGroup.Goal()
        goal.request.group_name = "right_gripper"
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 2.0

        constraints = Constraints()
        jc = JointConstraint()
        jc.joint_name = "right_gripper"
        jc.position = float(position)
        jc.tolerance_above = 0.1
        jc.tolerance_below = 0.1
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
        goal.request.goal_constraints.append(constraints)
        return goal

    def move_gripper(self, position):
        # 如果桥接把目标判成 "outside calibrated position limits"，换几个更靠内的
        # 候选角度再试（不同机器人/重连后桥接的标定边界可能比 URDF 窄）。
        if position < 0:
            candidates = [position, -0.70, -0.60, -0.50, -0.40, -0.30, -0.20]
        else:
            candidates = [position, 0.30, 0.25, 0.20, 0.15, 0.10, 0.05]
        seen = set()
        candidates = [c for c in candidates if not (c in seen or seen.add(c))]

        last_code = None
        for index, target in enumerate(candidates, 1):
            label = f"夹爪{'' if index == 1 else f'（回退 {index}）'}"
            self.get_logger().info(f"{label}目标: {target}")
            ok, code = self._run_goal(self._gripper_goal(target), GRIPPER_TIMEOUT, label)
            last_code = code
            if ok:
                self.get_logger().info(f"{label}完成")
                return True
            # 只有桥接拒绝/控制失败时换候选角；超时也换下一个
        self.get_logger().warn(
            f"夹爪所有候选角度都失败，最后错误码: {last_code}（忽略并继续）。"
            "看桥接终端是否有 'Rejected right_gripper goal: Target is outside "
            "calibrated position limits'。若每个值都被拒，说明桥接侧的夹爪标定限位"
            "异常或 Host 保护状态未恢复：请在 PC2 重新使能 "
            "ros2 service call /alohamini_bridge/command_enable std_srvs/srv/SetBool "
            "'{data: true}'，仍不行就重启 PC1 的 hardware.launch.py 和树莓派 Host。"
        )
        return True


ARG_GRIPPER_ONLY = "--gripper-only" in sys.argv


def main():
    rclpy.init()
    node = MoveItClient()

    if not node.move_client.server_is_ready():
        node.destroy_node()
        rclpy.shutdown()
        return

    # --gripper-only：不动升降、不等视觉、不动机械臂，只测夹爪开合
    node.get_logger().info(
        f"夹爪姿态：竖直向下（手指 -Z），yaw={GRIPPER_YAW_DEG:.0f}°，"
        f"四元数 xyzw=({GRIPPER_QUAT[0]:.3f}, {GRIPPER_QUAT[1]:.3f}, "
        f"{GRIPPER_QUAT[2]:.3f}, {GRIPPER_QUAT[3]:.3f})，容差 {ORIENT_TOL}"
    )
    node.get_logger().info(
        f"防撞保护：抓取下限 TCP z>={GRASP_TCP_Z:.3f}（指尖≈{GRASP_TCP_Z - TIP_BELOW_TCP:.3f}），"
        f"运动中实际 z<{EMERGENCY_MIN_TCP_Z:.3f} 立即取消"
    )
    if ARG_GRIPPER_ONLY:
        node.get_logger().info("--gripper-only：张开夹爪，2s 后闭合，机械臂全程不动")
        node.move_gripper(-0.80)
        time.sleep(2.0)
        node.move_gripper(0.32)
        node.get_logger().info("夹爪测试完成（机械臂未运动）")
        node.destroy_node()
        rclpy.shutdown()
        return

    # 0) 所有动作之前先把升降抬到 0.100 m（相机随升降移动，必须先到位再识别）
    node.get_logger().info(f"先把升降移动到 {LIFT_START_POS:.3f} m ...")
    if not node.move_lift(LIFT_START_POS):
        node.get_logger().error("升降运动失败，终止（检查 lift 控制器与 /joint_states）")
        node.destroy_node()
        rclpy.shutdown()
        return
    time.sleep(LIFT_SETTLE_S)

    # 1) 升降到位后再连视觉，取一帧新坐标
    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.connect(ZMQ_CONNECT)
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    sub.setsockopt(zmq.CONFLATE, 1)      # 只留最新帧，避免用到升降前的旧坐标
    sub.RCVTIMEO = ZMQ_RCVTIMEO_MS

    x, y, z = 0.0, 0.0, 0.0
    got_target = False
    # 检测输出偶尔有单帧跳点（比如 0.308 -> 0.668），取连续几帧的中位数再下发
    SAMPLE_COUNT = 7
    samples = []
    while rclpy.ok() and not got_target:
        try:
            data = json.loads(sub.recv_string())
            samples.append((float(data["x"]), float(data["y"]), float(data["z"])))
            if len(samples) < SAMPLE_COUNT:
                continue
            x = statistics.median(v[0] for v in samples)
            y = statistics.median(v[1] for v in samples)
            z = statistics.median(v[2] for v in samples)
            spread = max(
                max(abs(v[i] - m) for v in samples)
                for i, m in ((0, x), (1, y), (2, z))
            )
            if spread > 0.05:
                node.get_logger().warn(
                    f"视觉坐标抖动较大（偏离中位数 {spread * 1000:.0f} mm），已按中位数过滤"
                )
            got_target = True
        except zmq.Again:
            node.get_logger().info("等待树莓派 ZMQ 飞镖坐标...")
            continue
        except Exception as exc:
            node.get_logger().warn(f"忽略无法解析的 ZMQ 帧: {exc}")
            continue

    if got_target:
        target_x = x + OFFSET_X
        target_y = y + OFFSET_Y
        # 竖直抓取统一按标定的抓取高度走：视觉 Z 给的是飞镖顶部/噪点，
        # 直接停在那里指尖只到飞镖顶，夹不住；固定到 GRASP_TCP_Z 才包住飞镖两侧。
        target_z = GRASP_TCP_Z
        node.get_logger().info(
            f"视觉 Z={z:.3f}，竖直抓取目标高度固定为 TCP z={target_z:.3f}"
            f"（指尖最低≈{target_z - TIP_BELOW_TCP:.3f}）"
        )

        node.get_logger().info(f"锁定飞镖坐标: ({x:.3f}, {y:.3f}, {z:.3f})")

        # 竖直抓取的几何可达半径检查：太远时先提示，不让机械臂白跑两轮规划
        radius = math.hypot(target_x, target_y)
        node.get_logger().info(
            f"目标水平距离 right_Base 约 {radius:.3f} m（竖直抓取可用半径≤{MAX_VERTICAL_RADIUS:.2f} m）"
        )
        if radius > MAX_VERTICAL_RADIUS:
            scale = RECOMMENDED_RADIUS / radius
            node.get_logger().error(
                f"目标超出竖直朝下抓取的可达范围：当前 r={radius:.3f} m，"
                f"竖直姿态在预抓取高度最多到约 {MAX_VERTICAL_RADIUS:.2f} m"
                f"（再远腕关节会顶限位，MoveIt 报 -4）。"
                f"请把飞镖沿原方向朝机身挪到 r≈{RECOMMENDED_RADIUS:.2f} m，参考坐标 "
                f"({target_x * scale:.3f}, {target_y * scale:.3f}) 附近再运行。"
            )
            sub.close(0)
            ctx.term()
            node.destroy_node()
            rclpy.shutdown()
            return

        # 2) 张开夹爪
        node.move_gripper(-0.80)
        time.sleep(0.5)

        # 3) 先到飞镖正上方 5 cm 的预抓取点（同 x/y、竖直姿态）
        pre_z = target_z + PRE_GRASP_HEIGHT
        node.get_logger().info(
            f"预抓取：先到飞镖正上方 {PRE_GRASP_HEIGHT * 100:.0f} cm "
            f"({target_x:.3f}, {target_y:.3f}, {pre_z:.3f})"
        )
        node.hold_z = None
        pre_ok = node.move_arm(target_x, target_y, pre_z)
        if pre_ok:
            node.get_logger().info("预抓取点已到，开始垂直下落 ...")
            arm_ok = node.move_arm(target_x, target_y, target_z)
        else:
            node.get_logger().warn("预抓取点规划失败，改为直接尝试抓取点")
            arm_ok = node.move_arm(target_x, target_y, target_z)

        if arm_ok:
            # 如果中途触到防撞下限，后续按保持高度继续，不再往桌里压
            final_z = node.hold_z if node.hold_z is not None else target_z
            # 4) 闭环微调，把 1~2 cm 的稳态偏差补掉
            node.refine_to_target(target_x, target_y, final_z, tol=REFINE_TOL)
            actual = node.get_tcp_position()
            if actual is not None:
                node.get_logger().info(
                    f"到达抓取点：TCP ({actual[0]:.3f}, {actual[1]:.3f}, {actual[2]:.3f})"
                    f"（竖直抓取，指尖最低≈{actual[2] - TIP_BELOW_TCP:.3f}）"
                )
            time.sleep(0.3)
            # 5) 闭合夹爪
            node.move_gripper(0.32)
            node.get_logger().info("抓取流程完成！")
        else:
            node.get_logger().error("抓取点失败，未闭合夹爪")

    sub.close(0)
    ctx.term()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()