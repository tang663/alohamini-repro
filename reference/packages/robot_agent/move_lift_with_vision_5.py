#!/usr/bin/env python3
# -*- coding: utf-8 -*-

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
    def __init__(self, host="192.168.8.121"):
        super().__init__('moveit_lift_with_vision')
        
        self.initial_height_m = -0.3
        self.speed_scaling = 1.0
        self.group_name = "lift"
        self.host = host
        
        self.min_area = 200
        self.max_area = 200000
        self.min_fill_ratio = 0.65
        self.aspect_range = (0.4, 2.5)
        self.angle_tolerance = 35
        
        # ✅ 目标像素位置为 (340, 233)
        self.target_pixel_x = 340
        self.target_pixel_y = 233
        
        self.v_far = 0.35
        self.v_mid = 0.20
        self.v_near = 0.10
        
        self.fine_tolerance = 20
        self.fine_max_v = 0.08
        self.fine_gain = 0.005
        
        self.threshold_far = 250
        self.threshold_mid = 150
        self.threshold_near = 100
        
        self.vy_sign = -1.0
        self.vx_sign = -1.0
        
        self.stable_required = 5
        self.max_adjust_steps = 300
        self.step_duration = 0.3
        self.max_adjust_timeout = 120.0
        self.no_progress_limit = 50
        
        self.control_fps = 30
        self.control_interval = 1.0 / self.control_fps
        
        self.image_timeout_ms = 500
        self.last_detection = None
        self.image_fail_count = 0
        self.send_fail_count = 0
        
        self.velocity_smoothing = 0.5
        self.velocity_deadzone = 0.005
        self.last_vx = 0.0
        self.last_vy = 0.0
        
        self.current_joint_state = None
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.right_gripper_client = ActionClient(
            self, GripperCommand, '/right_gripper_controller/gripper_cmd'
        )
        
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.ready = False
            return
        self.gripper_ready = self.right_gripper_client.wait_for_server(timeout_sec=3.0)
        self.ready = True
        
        self.zmq_context = zmq.Context()
        self.zmq_socket = None
        self.zmq_cmd_socket = None
        self._init_zmq_sockets()
    
    def _init_zmq_sockets(self):
        if self.zmq_socket is not None:
            try: self.zmq_socket.close()
            except: pass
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
        try: self.zmq_socket.close()
        except: pass
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, self.image_timeout_ms)
        self.zmq_socket.setsockopt(zmq.LINGER, 0)
        self.zmq_socket.connect(f"tcp://{self.host}:5556")
    
    def send_action(self, vx=0.0, vy=0.0, wz=0.0):
        action = {"x.vel": float(vx), "y.vel": float(vy), "theta.vel": float(wz)}
        try:
            self.zmq_cmd_socket.send_string(json.dumps(action))
            return True
        except: 
            self.send_fail_count += 1
            return False
    
    def run_chassis_control_loop(self, vx, vy, wz, duration):
        start = time.perf_counter()
        while time.perf_counter() - start < duration:
            self.send_action(vx, vy, wz)
            time.sleep(self.control_interval)
    
    def stop_chassis(self):
        self.run_chassis_control_loop(0.0, 0.0, 0.0, 0.3)
        self.last_vx = 0.0
        self.last_vy = 0.0
    
    def smooth_velocity(self, new_vx, new_vy):
        alpha = self.velocity_smoothing
        smoothed_vx = (1 - alpha) * self.last_vx + alpha * new_vx
        smoothed_vy = (1 - alpha) * self.last_vy + alpha * new_vy
        if abs(smoothed_vx) < self.velocity_deadzone: smoothed_vx = 0.0
        if abs(smoothed_vy) < self.velocity_deadzone: smoothed_vy = 0.0
        self.last_vx = smoothed_vx
        self.last_vy = smoothed_vy
        return smoothed_vx, smoothed_vy
    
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
    
    def get_image(self):
        try:
            self.zmq_socket.send(b"")
            response = self.zmq_socket.recv_multipart()
            if len(response) < 3: return None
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
        except: 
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
        if len(approx) != 4: return False
        pts = approx.reshape(4, 2).astype(np.float32)
        pts = self._order_points(pts)
        for i in range(4):
            p1 = pts[i]
            p2 = pts[(i + 1) % 4]
            p3 = pts[(i + 2) % 4]
            v1 = p1 - p2
            v2 = p3 - p2
            n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
            if n1 < 1e-6 or n2 < 1e-6: return False
            cos_a = np.dot(v1, v2) / (n1 * n2)
            angle = np.degrees(np.arccos(np.clip(cos_a, -1.0, 1.0)))
            if abs(angle - 90) > angle_tolerance: return False
        return True
    
    def detect_red_square(self, image):
        if image is None: return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # ===== 红色检测核心阈值 =====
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
            if area < self.min_area or area > self.max_area: continue
            
            peri = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
            if len(approx) != 4: continue
            if not self._is_rectangular(approx, self.angle_tolerance): continue
            
            x, y, w, h = cv2.boundingRect(approx)
            if h == 0: continue
            aspect_ratio = float(w) / h
            if aspect_ratio < self.aspect_range[0] or aspect_ratio > self.aspect_range[1]: continue
            fill_ratio = area / (w * h)
            if fill_ratio < self.min_fill_ratio: continue
            
            M = cv2.moments(contour)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                candidates.append({'center': (cx, cy), 'area': area, 'score': area * fill_ratio})
        
        best = max(candidates, key=lambda c: c['score']) if candidates else None
        
        # ✅ 已彻底删除 cv2.imshow 和 cv2.waitKey，防止子进程卡死
        return best
    
    def wait_for_red_square(self, timeout=60.0):
        self.get_logger().info(f'👀 寻找红色方块（超时 {timeout}s）...')
        start_time = time.time()
        while time.time() - start_time < timeout:
            image = self.get_image()
            if image is not None:
                result = self.detect_red_square(image)
                if result:
                    self.get_logger().info(f"✅ 检测到红色方块! 位置={result['center']}")
                    return result
            time.sleep(0.05)
        self.get_logger().error('❌ 超时未检测到红色方块')
        return None
    
    def adjust_chassis_to_target(self, max_steps=None, timeout=None):
        if max_steps is None: max_steps = self.max_adjust_steps
        if timeout is None: timeout = self.max_adjust_timeout
        self.last_vx = 0.0
        self.last_vy = 0.0
        self.send_fail_count = 0
        start_time = time.time()
        stable_count = 0
        last_pos = None
        no_progress_count = 0
        
        for step in range(max_steps):
            if time.time() - start_time > timeout:
                self.stop_chassis()
                return False
            
            image = self.get_image()
            if image is None:
                if self.last_detection is not None: result = self.last_detection
                else: continue
            else:
                result = self.detect_red_square(image)
                if result is None:
                    if self.last_detection is not None: result = self.last_detection
                    else: continue
                else: self.last_detection = result
            
            cx, cy = result['center']
            err_x = cx - self.target_pixel_x
            err_y = cy - self.target_pixel_y
            max_err = max(abs(err_x), abs(err_y))
            
            if max_err > self.threshold_far: base_v = self.v_far
            elif max_err > self.threshold_mid: base_v = self.v_mid
            elif max_err > self.threshold_near: base_v = self.v_near
            elif max_err > self.fine_tolerance: base_v = min(self.fine_max_v, max_err * self.fine_gain)
            else: base_v = 0.0
            
            if last_pos is not None:
                if abs(cx - last_pos[0]) < 2 and abs(cy - last_pos[1]) < 2 and max_err > self.fine_tolerance:
                    no_progress_count += 1
                    if no_progress_count > self.no_progress_limit:
                        self.stop_chassis()
                        return False
                else: no_progress_count = 0
            last_pos = (cx, cy)
            
            if abs(err_x) <= self.fine_tolerance and abs(err_y) <= self.fine_tolerance:
                stable_count += 1
                if stable_count >= self.stable_required:
                    self.stop_chassis()
                    return True
            else: stable_count = 0
            
            vy_target = 0.0
            vx_target = 0.0
            if max_err > self.fine_tolerance:
                norm = max_err
                vy_target = self.vy_sign * (err_x / norm) * base_v
                vx_target = self.vx_sign * (err_y / norm) * base_v
            
            vx_smooth, vy_smooth = self.smooth_velocity(vx_target, vy_target)
            self.run_chassis_control_loop(vx=vx_smooth, vy=vy_smooth, wz=0.0, duration=self.step_duration)
        
        self.stop_chassis()
        return False
    
    def move_joints(self, group_name, joint_positions, duration=2.0, max_retries=3):
        if not self.ready: return False
        for attempt in range(max_retries):
            if attempt > 0: time.sleep(2.0)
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
            future = self.move_group_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, future, timeout_sec=20.0)
            if not future.result() or not future.result().accepted: continue
            result_future = future.result().get_result_async()
            rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
            if result_future.result():
                if result_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
                    time.sleep(1.0)
                    return True
        return False
    
    def _move_lift_impl(self, height_m, duration=2.0):
        if height_m < -0.3 or height_m > 0.3: return False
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
        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if not future.result() or not future.result().accepted: return False
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=60.0)
        if result_future.result():
            if result_future.result().result.error_code.val == MoveItErrorCodes.SUCCESS:
                time.sleep(1.0)
                return True
        return False
    
    def move_right_arm(self, shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_yaw, wrist_roll, duration=2.0):
        return self.move_joints("right_arm", {
            "right_shoulder_pan": shoulder_pan, "right_shoulder_lift": shoulder_lift,
            "right_elbow_flex": elbow_flex, "right_wrist_flex": wrist_flex,
            "right_wrist_yaw_joint": wrist_yaw, "right_wrist_roll": wrist_roll,
        }, duration)
    
    def move_right_gripper(self, gripper_deg, duration=1.5):
        if not self.gripper_ready: return False
        goal = GripperCommand.Goal()
        goal.command.position = float(np.radians(gripper_deg))
        goal.command.max_effort = 0.0
        future = self.right_gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if not future.result() or not future.result().accepted: return False
        result_future = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        if result_future.result(): 
            time.sleep(0.5)
            return True
        return False
    
    def execute(self, target_mm, timeout=60.0):
        target_m = target_mm / 1000.0
        right_target_1 = {'pan': 2, 'lift': -102, 'elbow': 97, 'wrist': -7, 'yaw': -60, 'roll': 2}
        right_target_2 = {'pan': -21, 'lift': -130, 'elbow': 140, 'wrist': 12, 'yaw': -23, 'roll': 23}
        
        self._move_lift_impl(self.initial_height_m, 2.0)
        result = self.wait_for_red_square(timeout=timeout)
        if result is None: return False
        chassis_ok = self.adjust_chassis_to_target()
        if not self._move_lift_impl(target_m, 2.0): return False
        
        success_1 = self.move_right_arm(right_target_1['pan'], right_target_1['lift'], right_target_1['elbow'], right_target_1['wrist'], right_target_1['yaw'], right_target_1['roll'])
        self.move_right_gripper(-80)
        self.move_right_arm(right_target_2['pan'], -80, 80, right_target_2['wrist'], right_target_2['yaw'], right_target_2['roll'])
        success_2 = self.move_right_arm(right_target_2['pan'], right_target_2['lift'], right_target_2['elbow'], right_target_2['wrist'], right_target_2['yaw'], right_target_2['roll'])
        self.move_right_gripper(-2)
        self.move_right_arm(0, -20, 10, 0, 0, 0, 2.0)
        self._move_lift_impl(self.initial_height_m, 2.0)
        return success_1 and success_2
    
    def close(self):
        try:
            cv2.destroyAllWindows()
            for _ in range(10): self.send_action(0.0, 0.0, 0.0); time.sleep(0.05)
            if self.zmq_socket: self.zmq_socket.close()
            if self.zmq_cmd_socket: self.zmq_cmd_socket.close()
            self.zmq_context.term()
        except: pass

def main():
    target_mm = 80
    timeout = 60.0
    host = "192.168.8.121"
    
    # 接收外部传入的参数
    if len(sys.argv) > 1:
        try: target_mm = float(sys.argv[1])
        except ValueError: pass
    if len(sys.argv) > 2:
        try: timeout = float(sys.argv[2])
        except ValueError: pass
    if len(sys.argv) > 3:
        host = sys.argv[3]
    
    rclpy.init()
    node = MoveItLiftWithVision(host=host)
    try:
        node.execute(target_mm, timeout)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
