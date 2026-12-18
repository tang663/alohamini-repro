#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
识别红色方块 -> 底盘微调到(340,240) -> 升高到 80mm -> 右臂位置1 -> 右臂位置2 -> 夹爪
- ✅ 目标像素改为 (340, 240)
- ✅ vy_sign = -1.0（vy>0 机器人向左）
- ✅ SNDHWM=1000, SNDTIMEO=100ms
"""

import sys
import time
import json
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
        self.host = host
        
        # 红色检测参数
        self.min_area = 200
        self.max_area = 200000
        self.min_fill_ratio = 0.65
        self.aspect_range = (0.4, 2.5)
        self.angle_tolerance = 35
        
        # ========== 底盘微调参数 ==========
        self.target_pixel_x = 340          # ✅ 保持不变
        self.target_pixel_y = 240          # ✅ 从 213 改到 240
        
        # 分段速度
        self.v_far = 0.35
        self.v_mid = 0.20
        self.v_near = 0.10
        
        # 精调
        self.fine_tolerance = 20
        self.fine_max_v = 0.08
        self.fine_gain = 0.005
        
        # 分段阈值
        self.threshold_far = 250
        self.threshold_mid = 150
        self.threshold_near = 100
        
        # ✅ 方向（用户已确认 vy=+0.3 机器人向左）
        self.vy_sign = -1.0    # ✅ vy>0 → 机器人向左
        self.vx_sign = -1.0    # 前后：方块偏下 → 后退
        
        # 停止条件
        self.stable_required = 5
        self.max_adjust_steps = 300
        self.step_duration = 0.3
        self.max_adjust_timeout = 120.0
        self.no_progress_limit = 50
        
        # 控制 FPS
        self.control_fps = 30
        self.control_interval = 1.0 / self.control_fps
        
        # 图像获取
        self.image_timeout_ms = 500
        self.last_detection = None
        self.image_fail_count = 0
        self.send_fail_count = 0
        
        # 速度平滑
        self.velocity_smoothing = 0.5
        self.velocity_deadzone = 0.005
        self.last_vx = 0.0
        self.last_vy = 0.0
        
        # 关节状态订阅
        self.current_joint_state = None
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        
        # MoveIt 客户端
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.right_gripper_client = ActionClient(
            self, GripperCommand, '/right_gripper_controller/gripper_cmd'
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
            self.get_logger().warn('⚠️ 右夹爪控制器未连接')
        
        self.ready = True
        
        # ZMQ
        self.zmq_context = zmq.Context()
        self.zmq_socket = None
        self.zmq_cmd_socket = None
        self._init_zmq_sockets()
        
        self.get_logger().info(f'📷 摄像头: {host}:5556')
        self.get_logger().info(f'🚗 底盘命令: {host}:5555')
        self.get_logger().info(f'⚡ 控制频率: {self.control_fps} Hz')
        self.get_logger().info(f'✅ 方向: vy_sign={self.vy_sign}, vx_sign={self.vx_sign}')
        self.get_logger().info(f'🎯 目标像素: ({self.target_pixel_x}, {self.target_pixel_y})')
        self.get_logger().info(f'📤 SNDHWM=1000, SNDTIMEO=100ms')
    
    def _init_zmq_sockets(self):
        if self.zmq_socket is not None:
            try:
                self.zmq_socket.close()
            except:
                pass
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.LINGER, 0)
        self.zmq_socket.connect(f"tcp://{self.host}:5556")
        
        if self.zmq_cmd_socket is None:
            self.zmq_cmd_socket = self.zmq_context.socket(zmq.PUSH)
            self.zmq_cmd_socket.setsockopt(zmq.SNDHWM, 1000)
            self.zmq_cmd_socket.setsockopt(zmq.SNDTIMEO, 100)
            self.zmq_cmd_socket.setsockopt(zmq.LINGER, 0)
            self.zmq_cmd_socket.connect(f"tcp://{self.host}:5555")
    
    def _reconnect_observation_socket(self):
        try:
            self.zmq_socket.close()
        except:
            pass
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.LINGER, 0)
        self.zmq_socket.connect(f"tcp://{self.host}:5556")
    
    # ==================== ZMQ 底盘控制 ====================
    
    def send_action(self, vx=0.0, vy=0.0, wz=0.0):
        action = {
            "x.vel": float(vx),
            "y.vel": float(vy),
            "theta.vel": float(wz)
        }
        try:
            self.zmq_cmd_socket.send_string(json.dumps(action))
            return True
        except zmq.Again:
            self.send_fail_count += 1
            return False
        except Exception:
            self.send_fail_count += 1
            return False
    
    def run_chassis_control_loop(self, vx, vy, wz, duration):
        start = time.perf_counter()
        loop_count = 0
        fail_count = 0
        
        while time.perf_counter() - start < duration:
            t0 = time.perf_counter()
            if self.send_action(vx, vy, wz):
                loop_count += 1
            else:
                fail_count += 1
            
            elapsed = time.perf_counter() - t0
            sleep_time = self.control_interval - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)
        
        if fail_count > 0:
            print(f'         ⚠️ ZMQ发送: {loop_count}成功/{fail_count}失败')
        
        return loop_count
    
    def stop_chassis(self):
        self.run_chassis_control_loop(0.0, 0.0, 0.0, 0.3)
        self.last_vx = 0.0
        self.last_vy = 0.0
    
    def smooth_velocity(self, new_vx, new_vy):
        alpha = self.velocity_smoothing
        smoothed_vx = (1 - alpha) * self.last_vx + alpha * new_vx
        smoothed_vy = (1 - alpha) * self.last_vy + alpha * new_vy
        
        if abs(smoothed_vx) < self.velocity_deadzone:
            smoothed_vx = 0.0
        if abs(smoothed_vy) < self.velocity_deadzone:
            smoothed_vy = 0.0
        
        self.last_vx = smoothed_vx
        self.last_vy = smoothed_vy
        return smoothed_vx, smoothed_vy
    
    # ==================== 状态订阅 ====================
    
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
                    self.image_fail_count = 0
                    return img
                idx += 2
            return None
            
        except zmq.Again:
            self.image_fail_count += 1
            self._reconnect_observation_socket()
            return None
            
        except zmq.ZMQError:
            self.image_fail_count += 1
            self._reconnect_observation_socket()
            return None
            
        except Exception:
            self.image_fail_count += 1
            self._reconnect_observation_socket()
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
            
            time.sleep(0.05)
        
        self.get_logger().error('❌ 超时未检测到红色方块')
        return None
    
    # ==================== 底盘微调 ====================
    
    def adjust_chassis_to_target(self, max_steps=None, timeout=None):
        if max_steps is None:
            max_steps = self.max_adjust_steps
        if timeout is None:
            timeout = self.max_adjust_timeout
        
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.send_fail_count = 0
        
        print('\n' + '='*60)
        print('🚗 步骤3: 底盘微调（分段速度）')
        print(f'   目标: ({self.target_pixel_x}, {self.target_pixel_y})')   # ✅ 显示 (340, 240)
        print(f'   分段速度: 远={self.v_far}, 中={self.v_mid}, 近={self.v_near}')
        print(f'   每步时长: {self.step_duration}s')
        print(f'   ✅ 方向: vy_sign={self.vy_sign}, vx_sign={self.vx_sign}')
        print('='*60)
        
        start_time = time.time()
        stable_count = 0
        last_pos = None
        no_progress_count = 0
        phase = "粗调"
        
        for step in range(max_steps):
            if time.time() - start_time > timeout:
                print(f'⏰ 底盘微调超时 ({timeout}s)')
                self.stop_chassis()
                return False
            
            image = self.get_image()
            
            if image is None:
                if self.last_detection is not None:
                    result = self.last_detection
                else:
                    print(f'第{step+1:3d}步 [图像失败]')
                    time.sleep(0.05)
                    continue
            else:
                result = self.detect_red_square(image)
                if result is None:
                    if self.last_detection is not None:
                        result = self.last_detection
                    else:
                        print(f'第{step+1:3d}步 [未检测到方块]')
                        time.sleep(0.05)
                        continue
                else:
                    self.last_detection = result
            
            cx, cy = result['center']
            err_x = cx - self.target_pixel_x
            err_y = cy - self.target_pixel_y       # ✅ 用新的 y=240
            
            max_err = max(abs(err_x), abs(err_y))
            
            if max_err > self.threshold_far:
                phase = "远"
                base_v = self.v_far
            elif max_err > self.threshold_mid:
                phase = "中"
                base_v = self.v_mid
            elif max_err > self.threshold_near:
                phase = "近"
                base_v = self.v_near
            elif max_err > self.fine_tolerance:
                phase = "精调"
                base_v = min(self.fine_max_v, max_err * self.fine_gain)
            else:
                phase = "到达"
                base_v = 0.0
            
            if last_pos is not None:
                dx = abs(cx - last_pos[0])
                dy = abs(cy - last_pos[1])
                if dx < 2 and dy < 2 and max_err > self.fine_tolerance:
                    no_progress_count += 1
                    if no_progress_count > self.no_progress_limit:
                        print(f'⚠️ 连续 {no_progress_count} 步无进展，停止')
                        print(f'   ⚠️ 累计 ZMQ 发送失败: {self.send_fail_count}')
                        self.stop_chassis()
                        return False
                else:
                    no_progress_count = 0
            last_pos = (cx, cy)
            
            print(f'第{step+1:3d}步 [{phase}]: pos=({cx:3d},{cy:3d}) | '
                  f'dx={err_x:+4d} dy={err_y:+4d} | v={base_v:.3f}')
            
            both_ok = abs(err_x) <= self.fine_tolerance and abs(err_y) <= self.fine_tolerance
            
            if both_ok:
                stable_count += 1
                if stable_count >= self.stable_required:
                    print(f'✅ 底盘微调完成!')
                    self.stop_chassis()
                    return True
            else:
                stable_count = 0
            
            # ========== 计算速度 ==========
            vy_target = 0.0
            vx_target = 0.0
            
            if max_err > self.fine_tolerance:
                norm = max_err
                dir_x = err_x / norm
                dir_y = err_y / norm
                
                # ✅ vy: 用 vy_sign=-1.0（vy>0 → 机器人向左）
                vy_target = self.vy_sign * dir_x * base_v
                
                # ✅ vx: 用 vx_sign=-1.0
                vx_target = self.vx_sign * dir_y * base_v
            
            vx_smooth, vy_smooth = self.smooth_velocity(vx_target, vy_target)
            
            print(f'         目标 vx={vx_target:+.3f} vy={vy_target:+.3f} '
                  f'→ 平滑 vx={vx_smooth:+.3f} vy={vy_smooth:+.3f}')
            
            self.run_chassis_control_loop(
                vx=vx_smooth, vy=vy_smooth, wz=0.0, duration=self.step_duration
            )
        
        print(f'⚠️ 底盘微调达到最大步数 {max_steps}')
        self.stop_chassis()
        return False
    
    # ==================== MoveIt 控制 ====================
    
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
        return self.move_joints("right_arm", {
            "right_shoulder_pan": shoulder_pan,
            "right_shoulder_lift": shoulder_lift,
            "right_elbow_flex": elbow_flex,
            "right_wrist_flex": wrist_flex,
            "right_wrist_yaw_joint": wrist_yaw,
            "right_wrist_roll": wrist_roll,
        }, duration)
    
    def move_right_gripper(self, gripper_deg, duration=1.5):
        if not self.gripper_ready:
            return False
        
        target_rad = np.radians(gripper_deg)
        goal = GripperCommand.Goal()
        goal.command.position = float(target_rad)
        goal.command.max_effort = 0.0
        
        self.get_logger().info(f'📤 右夹爪 -> {gripper_deg}°')
        
        future = self.right_gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if not future.result() or not future.result().accepted:
            return False
        
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        
        if result_future.result():
            self.get_logger().info('✅ 夹爪执行完成')
            time.sleep(0.5)
            return True
        return False
    
    # ==================== 任务 ====================
    
    def execute(self, target_mm, timeout=60.0):
        target_m = target_mm / 1000.0
        
        right_target_1 = {
            'pan': 2, 'lift': -102, 'elbow': 97,
            'wrist': -7, 'yaw': -60, 'roll': 2
        }
        right_target_2 = {
            'pan': -21, 'lift': -130, 'elbow': 140,
            'wrist': 12, 'yaw': -23, 'roll': 23
        }
        
        print('\n' + '='*60)
        print(f'🎯 识别红色方块 -> 底盘微调到({self.target_pixel_x},{self.target_pixel_y}) -> 升高到 {target_mm}mm -> 右臂两次 -> 夹爪')
        print('='*60)
        
        print(f'\n📍 步骤1: 升降轴回到 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        time.sleep(1.0)
        
        print('\n👀 步骤2: 识别红色方块...')
        result = self.wait_for_red_square(timeout=timeout)
        if result is None:
            print('\n❌ 未检测到红色方块')
            return False
        print(f'\n✅ 检测成功! 位置: {result["center"]}')
        time.sleep(0.5)
        
        print(f'\n📍 步骤3: 底盘微调到 ({self.target_pixel_x}, {self.target_pixel_y})')
        chassis_ok = self.adjust_chassis_to_target()
        if chassis_ok:
            print('   ✅ 底盘微调完成')
        else:
            print('   ⚠️ 底盘微调未完全到位，继续执行')
        time.sleep(1.0)
        
        print(f'\n📍 步骤4: 升高到 {target_mm}mm')
        if not self._move_lift_impl(target_m, 2.0):
            print('\n❌ 升降轴失败')
            return False
        print(f'\n✅ 升高到 {target_mm}mm 成功')
        time.sleep(1.0)
        
        print('\n📍 步骤5: 右臂 -> 目标位置1')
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
        
        success_1_gripper = self.move_right_gripper(-80, duration=1.5)
        print(f'   {"✅" if success_1_gripper else "❌"} 位置1夹爪')
        time.sleep(2.0)
        
        print('\n📍 步骤6: 右臂 -> 目标位置2（分步）')
        print('   🔄 6-1: 中间位置')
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
        
        print('   🎯 6-2: 目标位置')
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
        
        print('\n📍 步骤7: 夹爪 -> -2°')
        success_gripper = self.move_right_gripper(-2, duration=1.5)
        print(f'   {"✅" if success_gripper else "❌"} 夹爪')
        time.sleep(1.0)
        
        print('\n⏳ 保持 3 秒...')
        time.sleep(3.0)
        
        print('\n📍 步骤9: 右臂回零')
        self.move_right_arm(0, -20, 10, 0, 0, 0, 2.0)
        time.sleep(2.0)
        
        print(f'\n📍 步骤10: 升降轴回 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        
        print('\n' + '='*60)
        print('📊 执行结果:')
        print(f'   底盘微调:  {"✅" if chassis_ok else "⚠️"}')
        print(f'   位置1臂:   {"✅" if success_1 else "❌"}')
        print(f'   位置1夹爪: {"✅" if success_1_gripper else "❌"}')
        print(f'   位置2:     {"✅" if success_2 else "❌"}')
        print(f'   夹爪-2°:   {"✅" if success_gripper else "❌"}')
        print(f'   ZMQ发送失败总数: {self.send_fail_count}')
        print('='*60)
        print('🎉 任务完成!')
        
        return success_1 and success_2
    
    def close(self):
        try:
            for _ in range(10):
                self.send_action(0.0, 0.0, 0.0)
                time.sleep(0.05)
            if self.zmq_socket:
                self.zmq_socket.close()
            if self.zmq_cmd_socket:
                self.zmq_cmd_socket.close()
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
    print(f'  底盘目标像素: (340, 240)')     # ✅ 更新显示
    print(f'  ✅ vy_sign=-1.0, vx_sign=-1.0')
    print(f'  ✅ SNDHWM=1000, SNDTIMEO=100ms')
    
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
