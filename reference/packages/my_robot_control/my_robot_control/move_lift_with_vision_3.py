#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
识别红色方块 -> 底盘ZMQ调整 -> 升高到 68mm -> 右臂到目标位置
底盘控制: 通过 ZMQ 发送 x.vel / y.vel / theta.vel 给树莓派 Host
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
    MoveItErrorCodes
)


class MoveItLiftWithVision(Node):
    def __init__(self, host="192.168.8.108"):
        super().__init__('moveit_lift_with_vision')
        
        # ========== 参数 ==========
        self.initial_height_m = -0.3
        self.speed_scaling = 1.0
        self.group_name = "lift"
        self.host = host
        
        # 视觉参数
        self.min_area = 200
        self.max_area = 200000
        self.min_fill_ratio = 0.65
        self.aspect_range = (0.4, 2.5)
        self.angle_tolerance = 35
        
        # 底盘调整参数
        self.target_pixel_x = 317
        self.target_pixel_y = 223
        self.pixel_tolerance = 5
        self.target_area = 3000
        self.area_min = 2000
        self.area_max = 4000
        self.max_adjust_steps = 80
        self.step_duration = 0.3
        
        # 速度控制参数（通过 ZMQ 发送）
        self.max_vx = 0.08       # 前后最大速度 m/s
        self.max_vy = 0.08       # 左右最大速度 m/s
        self.max_wz = 0.0        # 不旋转
        self.area_gain = 0.00005 # 面积误差 -> vx
        self.pixel_gain = 0.0008 # 像素误差 -> vy
        
        # ========== MoveIt 客户端 ==========
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        
        self.get_logger().info('⏳ 等待 MoveIt 服务器...')
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('❌ MoveIt 未连接')
            self.ready = False
            return
        self.get_logger().info('✅ MoveIt 已连接')
        self.ready = True
        
        # ========== ZMQ 摄像头 + 命令 ==========
        self.zmq_context = zmq.Context()
        
        # 观测端口 (获取图像)
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.zmq_socket.connect(f"tcp://{host}:5556")
        
        # ✅ 命令端口 (发送底盘速度)
        self.zmq_cmd_socket = self.zmq_context.socket(zmq.PUSH)
        self.zmq_cmd_socket.connect(f"tcp://{host}:5555")
        
        self.get_logger().info(f'📷 摄像头: {host}:5556')
        self.get_logger().info(f'🚗 底盘命令: {host}:5555')
    
    # ==================== ZMQ 底盘控制 ====================
    
    def send_chassis_command(self, vx=0.0, vy=0.0, wz=0.0):
        """
        ✅ 通过 ZMQ 发送底盘速度指令给 Host
        
        Args:
            vx: 前进速度 m/s (正=前进)
            vy: 平移速度 m/s (正=向左)
            wz: 旋转速度 deg/s
        """
        action = {
            "x.vel": float(vx),
            "y.vel": float(vy),
            "theta.vel": float(wz)
        }
        try:
            self.zmq_cmd_socket.send_string(json.dumps(action))
            return True
        except Exception as e:
            self.get_logger().error(f'❌ ZMQ 发送失败: {e}')
            return False
    
    def stop_chassis(self):
        """停止底盘"""
        self.send_chassis_command(0.0, 0.0, 0.0)
    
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
    
    # ==================== 底盘调整 ====================
    
    def adjust_chassis(self, max_steps=None, timeout=60.0):
        """
        【新增】底盘调整:
        - y.vel 左右移动 -> x 像素到 317
        - x.vel 前后移动 -> 面积到 3000 附近
        """
        if max_steps is None:
            max_steps = self.max_adjust_steps
        
        print('\n' + '='*60)
        print('🚗 底盘调整 (ZMQ 控制)')
        print(f'   目标: x={self.target_pixel_x}, y={self.target_pixel_y}, area≈{self.target_area}')
        print(f'   容差: x±{self.pixel_tolerance}, y±{self.pixel_tolerance}')
        print(f'   面积: <{self.area_min}前进, >{self.area_max}后退')
        print('='*60)
        
        start_time = time.time()
        stable_count = 0
        
        for step in range(max_steps):
            if time.time() - start_time > timeout:
                print(f'⏰ 底盘调整超时 ({timeout}s)')
                self.stop_chassis()
                return False
            
            image = self.get_image()
            if image is None:
                self.stop_chassis()
                time.sleep(0.1)
                continue
            
            result = self.detect_red_square(image)
            if result is None:
                self.stop_chassis()
                time.sleep(0.2)
                continue
            
            cx, cy = result['center']
            area = result['area']
            
            err_x = cx - self.target_pixel_x
            err_y = cy - self.target_pixel_y
            err_area = area - self.target_area
            
            x_ok = abs(err_x) <= self.pixel_tolerance
            y_ok = abs(err_y) <= self.pixel_tolerance
            area_ok = self.area_min <= area <= self.area_max
            
            print(f'第{step+1:2d}步: pos=({cx:3d},{cy:3d}) area={area:5.0f} | '
                  f'dx={err_x:+4d} dy={err_y:+4d} da={err_area:+5.0f} | '
                  f'x{"✓" if x_ok else "✗"} y{"✓" if y_ok else "✗"} a{"✓" if area_ok else "✗"}')
            
            if x_ok and y_ok and area_ok:
                stable_count += 1
                if stable_count >= 3:
                    print(f'✅ 底盘调整完成!')
                    self.stop_chassis()
                    return True
            else:
                stable_count = 0
            
            # ✅ 计算速度 (通过 ZMQ 发送)
            # 左右: 方块偏右(err_x>0) -> 向左(vy>0)
            vy = 0.0
            if not x_ok:
                vy = np.clip(err_x * self.pixel_gain, -self.max_vy, self.max_vy)
            
            # 前后: 面积大(太近) -> 后退(vx<0)
            vx = 0.0
            if not area_ok:
                vx = np.clip(-err_area * self.area_gain, -self.max_vx, self.max_vx)
            elif not y_ok:
                # 面积OK但 y 不OK，微调前后
                vx = np.clip(-err_y * self.pixel_gain, -self.max_vx, self.max_vx)
            
            # ✅ 通过 ZMQ 发送底盘速度
            self.send_chassis_command(vx=vx, vy=vy, wz=0.0)
            
            # ✅ 保持速度一小段时间
            time.sleep(self.step_duration)
        
        print(f'⚠️ 底盘调整达到最大步数 {max_steps}')
        self.stop_chassis()
        return False
    
    # ==================== MoveIt 控制 ====================
    
    def move_joints(self, group_name, joint_positions, duration=2.0, max_retries=3):
        if not self.ready:
            return False
        
        for attempt in range(max_retries):
            if attempt > 0:
                self.get_logger().info(f'🔄 重试 {attempt+1}/{max_retries}...')
                time.sleep(1.5)
            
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
                    time.sleep(0.5)
                    return True
                else:
                    self.get_logger().warn(f'⚠️ {group_name} 失败: {result.error_code.val}')
        
        self.get_logger().error(f'❌ {group_name} 所有尝试都失败')
        return False
    
    def _move_lift_impl(self, height_m, duration=2.0):
        if height_m < -0.3 or height_m > 0.3:
            return False
        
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
                time.sleep(0.5)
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
    
    # ==================== 任务 ====================
    
    def execute(self, target_mm, timeout=60.0):
        target_m = target_mm / 1000.0
        
        right_target = {
            'pan': -10, 'lift': -71, 'elbow': 86,
            'wrist': 61, 'yaw': 4, 'roll': 1
        }
        
        print('\n' + '='*60)
        print(f'🎯 任务流程:')
        print(f'   1. 升降轴 -> {self.initial_height_m*1000:.0f}mm')
        print(f'   2. 识别红色方块')
        print(f'   3. 底盘调整 (ZMQ): x={self.target_pixel_x}, area≈{self.target_area}')
        print(f'   4. 升高到 {target_mm}mm')
        print(f'   5. 右臂 -> 目标位置')
        print(f'   6. 回零')
        print('='*60)
        
        # 步骤1
        print(f'\n📍 步骤1: 升降轴回到 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        time.sleep(1.0)
        
        # 步骤2
        print('\n👀 步骤2: 识别红色方块...')
        result = self.wait_for_red_square(timeout=timeout)
        if result is None:
            print('\n❌ 未检测到红色方块')
            return False
        print(f'\n✅ 检测成功! 位置: {result["center"]}, 面积: {result["area"]:.0f}')
        time.sleep(0.5)
        
        # 步骤3: 底盘调整
        print('\n🚗 步骤3: 底盘调整...')
        self.adjust_chassis(max_steps=self.max_adjust_steps, timeout=60.0)
        time.sleep(1.0)
        
        # 步骤4: 升高
        print(f'\n📍 步骤4: 升高到 {target_mm}mm')
        if not self._move_lift_impl(target_m, 2.0):
            print('\n❌ 升降轴失败')
            return False
        print(f'\n✅ 升高到 {target_mm}mm 成功')
        time.sleep(1.0)
        
        # 步骤5: 右臂
        print('\n📍 步骤5: 右臂 -> 目标位置')
        print(f'   pan={right_target["pan"]}°, lift={right_target["lift"]}°, '
              f'elbow={right_target["elbow"]}°, wrist={right_target["wrist"]}°, '
              f'yaw={right_target["yaw"]}°, roll={right_target["roll"]}°')
        
        right_success = self.move_right_arm(
            shoulder_pan=right_target['pan'],
            shoulder_lift=right_target['lift'],
            elbow_flex=right_target['elbow'],
            wrist_flex=right_target['wrist'],
            wrist_yaw=right_target['yaw'],
            wrist_roll=right_target['roll'],
            duration=3.0
        )
        if right_success:
            print('   ✅ 右臂成功')
        else:
            print('   ❌ 右臂失败')
        time.sleep(2.0)
        
        # 步骤6: 保持
        print('\n⏳ 保持 3 秒...')
        time.sleep(3.0)
        
        # 步骤7: 右臂回零
        print('\n📍 步骤7: 右臂回零')
        self.move_right_arm(0, -20, 10, 0, 0, 0, 2.0)
        time.sleep(2.0)
        
        # 步骤8: 升降轴回初始
        print(f'\n📍 步骤8: 升降轴回 {self.initial_height_m*1000:.0f}mm')
        self._move_lift_impl(self.initial_height_m, 2.0)
        
        print('\n' + '='*60)
        print('📊 执行结果:')
        print(f'   右臂: {"✅" if right_success else "❌"}')
        print('='*60)
        print('🎉 任务完成!')
        
        return right_success
    
    def close(self):
        try:
            self.stop_chassis()
            self.zmq_socket.close()
            self.zmq_cmd_socket.close()
            self.zmq_context.term()
        except:
            pass


def main():
    target_mm = 68
    timeout = 60.0
    host = "192.168.3.70"
    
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
    print(f'  底盘控制: ZMQ (x.vel / y.vel)')
    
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
