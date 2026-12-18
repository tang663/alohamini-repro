#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
识别红色方块 -> 升高到 68mm -> 右臂位置1 -> 右臂位置2 -> 夹爪
修复:
  1. 夹爪用独立的 right_gripper_controller (GripperCommand action)
  2. right_arm 规划组只发 6 个臂关节
  3. 每个请求都带 start_state
  4. 删除步骤5-1 张开夹爪
"""

import sys
import time
import zmq
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    MotionPlanRequest, Constraints, JointConstraint,
    MoveItErrorCodes, RobotState
)
from control_msgs.action import GripperCommand
from sensor_msgs.msg import JointState


class MoveItLiftWithVision(Node):
    def __init__(self, host="192.168.8.108"):
        super().__init__('moveit_lift_with_vision')
        
        self.initial_height_m = -0.3
        self.speed_scaling = 1.0
        self.group_name = "lift"
        
        # 红色检测参数
        self.min_area = 200
        self.max_area = 200000
        self.min_fill_ratio = 0.65
        self.aspect_range = (0.4, 2.5)
        self.angle_tolerance = 35
        
        # 关节状态订阅
        self.current_joint_state = None
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10
        )
        
        # MoveIt 客户端（臂）
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        
        # 夹爪客户端（独立控制器）
        self.right_gripper_client = ActionClient(
            self, 
            GripperCommand,
            '/right_gripper_controller/gripper_cmd'
        )
        
        self.get_logger().info('⏳ 等待 MoveIt 服务器...')
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('❌ MoveIt 未连接')
            self.ready = False
            return
        self.get_logger().info('✅ MoveIt 已连接')
        
        self.gripper_ready = self.right_gripper_client.wait_for_server(timeout_sec=3.0)
        if self.gripper_ready:
            self.get_logger().info('✅ 右夹爪控制器已连接')
        else:
            self.get_logger().warn('⚠️ 右夹爪控制器未连接，夹爪功能不可用')
        
        self.ready = True
        
        # ZMQ
        self.zmq_context = zmq.Context()
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.zmq_socket.connect(f"tcp://{host}:5556")
        
        self.get_logger().info(f'📷 已连接 {host}:5556')
    
    def joint_state_callback(self, msg):
        self.current_joint_state = msg
    
    def _get_robot_state(self):
        state = RobotState()
        if self.current_joint_state is not None:
            state.joint_state = self.current_joint_state
        return state
    
    def _spin_wait(self, timeout_sec=2.0):
        start = time.time()
        while time.time() - start < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.current_joint_state is not None:
                return
    
    # ==================== 视觉 ====================
    
    def get_image(self):
        try:
            self.zmq_socket.send(b"")
            response = self.zmq_socket.recv_multipart()
            if len(response) < 3:
                return None
            idx = 1
            while idx + 1 < len(response):
                img_data = response[idx + 1]
                nparr = np.frombuffer(img_data, np.uint8)
                img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                if img is not None:
                    return img
                idx += 2
            return None
        except:
            return None
    
    def _order_points(self, pts):
        rect = np.zeros((4, 2), dtype=np.float32)
        s = pts.sum(axis=1)
        rect[0] = pts[np.argmin(s)]
        rect[2] = pts[np.argmax(s)]
        diff = np.diff(pts, axis=1)
        rect[1] = pts[np.argmin(diff)]
        rect[3] = pts[np.argmax(diff)]
        return rect
    
    def _is_rectangular(self, approx, angle_tolerance=35):
        if len(approx) != 4:
            return False
        pts = approx.reshape(4, 2).astype(np.float32)
        pts = self._order_points(pts)
        for i in range(4):
            p1 = pts[i]
            p2 = pts[(i + 1) % 4]
            p3 = pts[(i + 2) % 4]
            v1 = p1 - p2
            v2 = p3 - p2
            n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
            if n1 < 1e-6 or n2 < 1e-6:
                return False
            cos_a = np.dot(v1, v2) / (n1 * n2)
            cos_a = np.clip(cos_a, -1.0, 1.0)
            angle = np.degrees(np.arccos(cos_a))
            if abs(angle - 90) > angle_tolerance:
                return False
        return True
    
    def detect_red_square(self, image):
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        lower_red1 = np.array([0, 80, 60])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([170, 80, 60])
        upper_red2 = np.array([180, 255, 255])
        
        mask = cv2.bitwise_or(
            cv2.inRange(hsv, lower_red1, upper_red1),
            cv2.inRange(hsv, lower_red2, upper_red2)
        )
        
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < self.min_area or area > self.max_area:
                continue
            
            peri = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
            if len(approx) != 4:
                continue
            if not self._is_rectangular(approx, self.angle_tolerance):
                continue
            
            x, y, w, h = cv2.boundingRect(approx)
            if h == 0:
                continue
            aspect_ratio = float(w) / h
            if aspect_ratio < self.aspect_range[0] or aspect_ratio > self.aspect_range[1]:
                continue
            fill_ratio = area / (w * h)
            if fill_ratio < self.min_fill_ratio:
                continue
            
            M = cv2.moments(contour)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                candidates.append({
                    'center': (cx, cy),
                    'area': area,
                    'score': area * fill_ratio
                })
        
        if not candidates:
            return None
        return max(candidates, key=lambda c: c['score'])
    
    def wait_for_red_square(self, timeout=60.0):
        self.get_logger().info(f'👀 寻找红色方块（超时 {timeout}s）...')
        start_time = time.time()
        last_report = 0
        
        while time.time() - start_time < timeout:
            image = self.get_image()
            if image is not None:
                result = self.detect_red_square(image)
                if result:
                    self.get_logger().info(
                        f"✅ 检测到红色方块! 位置={result['center']}, 面积={result['area']:.0f}"
                    )
                    return result
                
                elapsed = time.time() - start_time
                if elapsed - last_report >= 5.0:
                    self.get_logger().info(f'⏳ 已等待 {elapsed:.1f}s...')
                    last_report = elapsed
            
            time.sleep(0.1)
        
        self.get_logger().error('❌ 超时未检测到红色方块')
        return None
    
    # ==================== MoveIt 控制（臂）====================
    
    def move_joints(self, group_name, joint_positions, duration=2.0, max_retries=3):
        if not self.ready:
            return False
        
        for attempt in range(max_retries):
            if attempt > 0:
                self.get_logger().info(f'🔄 重试 {attempt+1}/{max_retries}...')
                time.sleep(2.0)
            
            self._spin_wait(timeout_sec=2.0)
            
            goal_constraints = Constraints()
            for joint_name, angle_deg in joint_positions.items():
                jc = JointConstraint()
                jc.joint_name = joint_name
                jc.position = np.radians(angle_deg)
                jc.tolerance_above = 0.03
                jc.tolerance_below = 0.03
                jc.weight = 1.0
                goal_constraints.joint_constraints.append(jc)
            
            req = MotionPlanRequest()
            req.group_name = group_name
            req.num_planning_attempts = 30
            req.allowed_planning_time = 15.0
            req.max_velocity_scaling_factor = self.speed_scaling
            req.max_acceleration_scaling_factor = self.speed_scaling
            req.goal_constraints.append(goal_constraints)
            req.start_state = self._get_robot_state()
            
            goal = MoveGroup.Goal()
            goal.request = req
            goal.planning_options.plan_only = False
            goal.planning_options.replan = True
            goal.planning_options.replan_attempts = 3
            
            self.get_logger().info(f'📤 {group_name}...')
            
            future = self.move_group_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
            
            if not future.result():
                continue
            
            goal_handle = future.result()
            if not goal_handle.accepted:
                continue
            
            self.get_logger().info(f'⏳ {group_name} 执行中...')
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
            
            if result_future.result():
                result = result_future.result().result
                if result.error_code.val == MoveItErrorCodes.SUCCESS:
                    self.get_logger().info(f'✅ {group_name} 执行完成')
                    time.sleep(1.0)
                    return True
                else:
                    self.get_logger().warn(f'⚠️ {group_name} 失败: {result.error_code.val}')
        
        self.get_logger().error(f'❌ {group_name} 所有尝试都失败')
        return False
    
    def _move_lift_impl(self, height_m, duration=2.0):
        if height_m < -0.3 or height_m > 0.3:
            return False
        
        self._spin_wait(timeout_sec=2.0)
        
        jc = JointConstraint()
        jc.joint_name = "vertical_move"
        jc.position = float(height_m)
        jc.tolerance_above = 0.005
        jc.tolerance_below = 0.005
        jc.weight = 1.0
        
        req = MotionPlanRequest()
        req.group_name = self.group_name
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = self.speed_scaling
        req.max_acceleration_scaling_factor = self.speed_scaling
        gc = Constraints()
        gc.joint_constraints.append(jc)
        req.goal_constraints.append(gc)
        req.start_state = self._get_robot_state()
        
        goal = MoveGroup.Goal()
        goal.request = req
        goal.planning_options.plan_only = False
        
        self.get_logger().info(f'📤 升降轴 -> {height_m*1000:.0f}mm')
        
        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        
        if not future.result() or not future.result().accepted:
            return False
        
        self.get_logger().info(f'⏳ 升降轴执行中...')
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        
        if result_future.result():
            result = result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info('✅ 升降轴执行完成')
                time.sleep(1.0)
                return True
            else:
                self.get_logger().error(f'❌ 升降轴失败: {result.error_code.val}')
                return False
        return False
    
    def move_right_arm(self, shoulder_pan, shoulder_lift, elbow_flex,
                       wrist_flex, wrist_yaw, wrist_roll, duration=2.0):
        """右臂（6个关节，不含夹爪）"""
        return self.move_joints("right_arm", {
            "right_shoulder_pan": shoulder_pan,
            "right_shoulder_lift": shoulder_lift,
            "right_elbow_flex": elbow_flex,
            "right_wrist_flex": wrist_flex,
            "right_wrist_yaw_joint": wrist_yaw,
            "right_wrist_roll": wrist_roll,
        }, duration)
    
    # ==================== 夹爪控制（独立控制器）====================
    
    def move_right_gripper(self, gripper_deg, duration=1.5):
        """通过独立的 GripperCommand action 控制右夹爪"""
        if not self.gripper_ready:
            self.get_logger().warn('⚠️ 夹爪控制器未连接，跳过')
            return False
        
        target_rad = np.radians(gripper_deg)
        
        goal = GripperCommand.Goal()
        goal.command.position = float(target_rad)
        goal.command.max_effort = 0.0
        
        self.get_logger().info(f'📤 右夹爪 -> {gripper_deg}° ({target_rad:.3f} rad)')
        
        future = self.right_gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if not future.result():
            self.get_logger().error('❌ 夹爪发送失败')
            return False
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('❌ 夹爪目标被拒绝')
            return False
        
        self.get_logger().info('⏳ 夹爪执行中...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        
        if result_future.result():
            result = result_future.result().result
            if hasattr(result, 'reached_goal'):
                if result.reached_goal:
                    self.get_logger().info('✅ 夹爪到达目标')
                    time.sleep(0.5)
                    return True
                else:
                    self.get_logger().warn('⚠️ 夹爪未到达目标（但已发送）')
                    return True
            else:
                self.get_logger().info('✅ 夹爪执行完成')
                time.sleep(0.5)
                return True
        
        return False
    
    # ==================== 任务 ====================
    
    def execute(self, target_mm, timeout=60.0):
        target_m = target_mm / 1000.0
        
        # 目标位置1
        right_target_1 = {
            'pan': 2, 'lift': -102, 'elbow': 97,
            'wrist': -7, 'yaw': -60, 'roll': 2
        }
        
        # 目标位置2
        right_target_2 = {
            'pan': -21, 'lift': -130, 'elbow': 140,
            'wrist': 12, 'yaw': -23, 'roll': 23
        }
        
        print('\n' + '='*60)
        print(f'🎯 识别红色方块 -> 升高到 {target_mm}mm -> 右臂两次运动 -> 夹爪')
        print('='*60)
        
        # ===== 步骤1: 回到初始位置 =====
        print(f'\n📍 步骤1: 升降轴回到 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        time.sleep(1.0)
        
        # ===== 步骤2: 识别红色方块 =====
        print('\n👀 步骤2: 识别红色方块...')
        result = self.wait_for_red_square(timeout=timeout)
        if result is None:
            print('\n❌ 未检测到红色方块')
            return False
        print(f'\n✅ 检测成功! 位置: {result["center"]}')
        time.sleep(0.5)
        
        # ===== 步骤3: 升高 =====
        print(f'\n📍 步骤3: 升高到 {target_mm}mm')
        if not self._move_lift_impl(target_m, 2.0):
            print('\n❌ 升降轴失败')
            return False
        print(f'\n✅ 升高到 {target_mm}mm 成功')
        time.sleep(2.0)
        
        # ===== 步骤4: 右臂 -> 目标位置1 =====
        print('\n📍 步骤4: 右臂 -> 目标位置1')
        
        print('   ✅ 4-1: 臂关节')
        success_1 = self.move_right_arm(
            shoulder_pan=right_target_1['pan'],
            shoulder_lift=right_target_1['lift'],
            elbow_flex=right_target_1['elbow'],
            wrist_flex=right_target_1['wrist'],
            wrist_yaw=right_target_1['yaw'],
            wrist_roll=right_target_1['roll'],
            duration=3.0
        )
        print(f'   {"✅" if success_1 else "❌"} 位置1臂')
        time.sleep(2.0)
        
        print('   ✅ 4-2: 夹爪 -> -80°')
        success_1_gripper = self.move_right_gripper(-80, duration=1.5)
        print(f'   {"✅" if success_1_gripper else "❌"} 位置1夹爪')
        time.sleep(2.0)
        
        # ===== 步骤5: 右臂 -> 目标位置2（分步，已删除5-1张开夹爪）=====
        print('\n📍 步骤5: 右臂 -> 目标位置2（分步）')
        
        # 5-1: 中间位置（✅ 已删除原来的"张开夹爪"步骤）
        print('   🔄 5-1: 中间位置 (lift=-80°, elbow=80°)')
        self.move_right_arm(
            shoulder_pan=right_target_2['pan'],
            shoulder_lift=-80,
            elbow_flex=80,
            wrist_flex=right_target_2['wrist'],
            wrist_yaw=right_target_2['yaw'],
            wrist_roll=right_target_2['roll'],
            duration=2.5
        )
        time.sleep(2.0)
        
        # 5-2: 目标位置
        print('   🎯 5-2: 目标位置 (lift=-130°, elbow=140°)')
        success_2 = self.move_right_arm(
            shoulder_pan=right_target_2['pan'],
            shoulder_lift=right_target_2['lift'],
            elbow_flex=right_target_2['elbow'],
            wrist_flex=right_target_2['wrist'],
            wrist_yaw=right_target_2['yaw'],
            wrist_roll=right_target_2['roll'],
            duration=2.5
        )
        print(f'   {"✅" if success_2 else "❌"} 位置2')
        time.sleep(2.0)
        
        # ===== 步骤6: 夹爪 -> -2° =====
        print('\n📍 步骤6: 夹爪 -> -2°')
        success_gripper = self.move_right_gripper(-2, duration=1.5)
        print(f'   {"✅" if success_gripper else "❌"} 夹爪')
        time.sleep(1.0)
        
        # ===== 步骤7: 保持 =====
        print('\n⏳ 保持 3 秒...')
        time.sleep(3.0)
        
        # ===== 步骤8: 右臂回零 =====
        print('\n📍 步骤8: 右臂回零')
        self.move_right_arm(0, -20, 10, 0, 0, 0, 2.0)
        time.sleep(2.0)
        
        # ===== 步骤9: 升降轴回初始 =====
        print(f'\n📍 步骤9: 升降轴回 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        
        # 汇总
        print('\n' + '='*60)
        print('📊 执行结果:')
        print(f'   位置1臂:   {"✅" if success_1 else "❌"}')
        print(f'   位置1夹爪: {"✅" if success_1_gripper else "❌"}')
        print(f'   位置2:     {"✅" if success_2 else "❌"}')
        print(f'   夹爪-2°:   {"✅" if success_gripper else "❌"}')
        print('='*60)
        print('🎉 任务完成!')
        
        return success_1 and success_2
    
    def close(self):
        try:
            self.zmq_socket.close()
            self.zmq_context.term()
        except:
            pass


def main():
    target_mm = 80
    timeout = 60.0
    host = "192.168.8.108"
    
    if len(sys.argv) > 1:
        try:
            target_mm = float(sys.argv[1])
        except ValueError:
            pass
    if len(sys.argv) > 2:
        try:
            timeout = float(sys.argv[2])
        except ValueError:
            pass
    if len(sys.argv) > 3:
        host = sys.argv[3]
    
    print(f'\n配置:')
    print(f'  目标高度: {target_mm}mm')
    print(f'  初始位置: -300mm')
    print(f'  识别超时: {timeout}s')
    print(f'  树莓派 IP: {host}')
    
    rclpy.init()
    node = MoveItLiftWithVision(host=host)
    
    try:
        time.sleep(1)
        node.execute(target_mm, timeout)
    except KeyboardInterrupt:
        print('\n⏹️ 中断')
    except Exception as e:
        print(f'❌ 错误: {e}')
        import traceback
        traceback.print_exc()
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
