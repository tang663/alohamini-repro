#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
识别红色方块后升高升降轴
- 初始位置: -0.3m
- 速度: 1.0
- 注意: 摄像头图像通道顺序导致蓝色显示为红色，因此直接检测红色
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
    MoveItErrorCodes
)


class MoveItLiftWithVision(Node):
    def __init__(self, host="192.168.8.108"):
        super().__init__('moveit_lift_with_vision')
        
        # ========== 参数 ==========
        self.initial_height_m = -0.3
        self.speed_scaling = 1.0
        self.group_name = "lift"
        
        # ========== 红色检测参数 ==========
        self.min_area = 200
        self.max_area = 200000
        self.min_fill_ratio = 0.65
        self.aspect_range = (0.4, 2.5)
        self.angle_tolerance = 35
        
        # ========== MoveIt 客户端 ==========
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        
        self.get_logger().info('⏳ 等待 MoveIt move_action 服务器...')
        if not self.move_group_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('❌ MoveIt 服务器未连接！')
            self.ready = False
            return
        
        self.get_logger().info('✅ MoveIt 服务器已连接')
        self.ready = True
        
        # ========== ZMQ 摄像头 ==========
        self.zmq_context = zmq.Context()
        self.zmq_socket = self.zmq_context.socket(zmq.REQ)
        self.zmq_socket.setsockopt(zmq.RCVTIMEO, 3000)
        self.zmq_socket.setsockopt(zmq.SNDTIMEO, 3000)
        self.zmq_socket.connect(f"tcp://{host}:5556")
        
        self.get_logger().info(f'📷 已连接到 {host}:5556')
    
    # ==================== 视觉识别 ====================
    
    def get_image(self):
        """获取摄像头图像"""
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
        except Exception as e:
            return None
    
    def _order_points(self, pts):
        """对四边形顶点排序"""
        rect = np.zeros((4, 2), dtype=np.float32)
        s = pts.sum(axis=1)
        rect[0] = pts[np.argmin(s)]      # 左上
        rect[2] = pts[np.argmax(s)]      # 右下
        diff = np.diff(pts, axis=1)
        rect[1] = pts[np.argmin(diff)]   # 右上
        rect[3] = pts[np.argmax(diff)]   # 左下
        return rect
    
    def _is_rectangular(self, approx, angle_tolerance=35):
        """检查四边形是否接近矩形"""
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
        """
        ✅ 检测红色方块
        （原 detect_blue_square，因摄像头红蓝通道互换改为检测红色）
        """
        if image is None:
            return None
        
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # ✅ 红色范围（HSV 中红色跨越 0° 和 180° 两侧）
        # 红色区间1: H = 0~10
        lower_red1 = np.array([0, 80, 60])
        upper_red1 = np.array([10, 255, 255])
        # 红色区间2: H = 170~180
        lower_red2 = np.array([170, 80, 60])
        upper_red2 = np.array([180, 255, 255])
        
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)
        
        # 形态学去噪
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        candidates = []
        for contour in contours:
            area = cv2.contourArea(contour)
            
            if area < self.min_area or area > self.max_area:
                continue
            
            # 检查四边形
            peri = cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, 0.04 * peri, True)
            
            if len(approx) != 4:
                continue
            
            # 检查矩形角度
            if not self._is_rectangular(approx, self.angle_tolerance):
                continue
            
            # 检查长宽比
            x, y, w, h = cv2.boundingRect(approx)
            if h == 0:
                continue
            
            aspect_ratio = float(w) / h
            if aspect_ratio < self.aspect_range[0] or aspect_ratio > self.aspect_range[1]:
                continue
            
            # 检查填充率
            fill_ratio = area / (w * h)
            if fill_ratio < self.min_fill_ratio:
                continue
            
            M = cv2.moments(contour)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                
                score = area * fill_ratio
                
                candidates.append({
                    'center': (cx, cy),
                    'area': area,
                    'contour': contour,
                    'aspect_ratio': aspect_ratio,
                    'fill_ratio': fill_ratio,
                    'bounds': (x, y, w, h),
                    'score': score
                })
        
        if not candidates:
            return None
        
        best = max(candidates, key=lambda c: c['score'])
        return best
    
    # 保留原函数名作为别名，兼容旧代码
    def detect_blue_square(self, image):
        """兼容旧名称 -> 实际上检测红色"""
        return self.detect_red_square(image)
    
    def wait_for_red_square(self, timeout=60.0):
        """等待检测到红色方块"""
        self.get_logger().info(f'👀 寻找红色方块（超时 {timeout}s）...')
        self.get_logger().info(
            f'   面积范围: {self.min_area}~{self.max_area}px'
        )
        
        start_time = time.time()
        attempt = 0
        last_report = 0
        
        while time.time() - start_time < timeout:
            attempt += 1
            image = self.get_image()
            
            if image is not None:
                result = self.detect_red_square(image)
                
                if result:
                    self.get_logger().info(
                        f"✅ 检测到红色方块! "
                        f"位置={result['center']}, "
                        f"面积={result['area']:.0f}, "
                        f"长宽比={result['aspect_ratio']:.2f}, "
                        f"填充率={result['fill_ratio']:.2f}"
                    )
                    return result
                
                elapsed = time.time() - start_time
                if elapsed - last_report >= 5.0:
                    self.get_logger().info(f'⏳ 已等待 {elapsed:.1f}s...')
                    last_report = elapsed
            
            time.sleep(0.1)
        
        self.get_logger().error(f'❌ 超时未检测到红色方块')
        return None
    
    # 兼容旧名称
    def wait_for_blue_square(self, timeout=60.0):
        """兼容旧名称 -> 实际等待红色"""
        return self.wait_for_red_square(timeout)
    
    # ==================== 升降轴控制 ====================
    
    def move_lift(self, height_m, duration=2.0):
        """通过 MoveIt 控制升降轴"""
        if not self.ready:
            return False
        
        if height_m < -0.3 or height_m > 0.3:
            self.get_logger().error(f'❌ 高度 {height_m}m 超出范围 [-0.3, 0.3]')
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
        goal.planning_options.replan = False
        
        self.get_logger().info(f'📤 升降轴 -> {height_m*1000:.0f}mm')
        
        future = self.move_group_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        
        if not future.result():
            return False
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            return False
        
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=20.0)
        
        if result_future.result():
            result = result_future.result().result
            if result.error_code.val == MoveItErrorCodes.SUCCESS:
                self.get_logger().info('✅ 执行成功！')
                return True
            else:
                self.get_logger().error(f'❌ 执行失败: {result.error_code.val}')
                return False
        
        return False
    
    # ==================== 任务主流程 ====================
    
    def execute(self, target_mm, timeout=60.0):
        """执行任务"""
        target_m = target_mm / 1000.0
        
        print('\n' + '='*60)
        print(f'🎯 任务: 识别红色方块 -> 升高到 {target_mm}mm')
        print(f'   初始位置: {self.initial_height_m*1000:.0f}mm')
        print('='*60)
        
        # 步骤1: 回到初始位置
        print(f'\n📍 步骤1: 回到初始位置 ({self.initial_height_m*1000:.0f}mm)')
        self.move_lift(self.initial_height_m, 2.0)
        time.sleep(1.0)
        
        # 步骤2: 识别红色方块
        print('\n👀 步骤2: 识别红色方块...')
        result = self.wait_for_red_square(timeout=timeout)
        
        if result is None:
            print('\n❌ 未检测到红色方块，任务取消')
            return False
        
        print(f'\n✅ 检测成功!')
        print(f'   位置: {result["center"]}')
        print(f'   面积: {result["area"]:.0f}')
        
        time.sleep(0.5)
        
        # 步骤3: 升高
        print(f'\n📍 步骤3: 升高升降轴到 {target_mm}mm')
        success = self.move_lift(target_m, 2.0)
        
        if not success:
            print('\n❌ 升降轴运动失败')
            return False
        
        print(f'\n✅ 成功升高到 {target_mm}mm')
        
        # 步骤4: 保持
        print('\n⏳ 保持位置 3 秒...')
        time.sleep(3.0)
        
        # 步骤5: 回到初始位置
        print(f'\n📍 步骤4: 回到初始位置 ({self.initial_height_m*1000:.0f}mm)')
        self.move_lift(self.initial_height_m, 2.0)
        
        print('\n' + '='*60)
        print('🎉 任务完成!')
        print('='*60)
        return True
    
    def close(self):
        try:
            self.zmq_socket.close()
            self.zmq_context.term()
        except:
            pass


def main():
    target_mm = 58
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
    print(f'  速度: 1.0')
    print(f'  检测颜色: 红色（因摄像头红蓝通道互换）')
    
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
