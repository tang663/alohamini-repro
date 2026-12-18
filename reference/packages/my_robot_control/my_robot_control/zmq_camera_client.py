#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
从 alohamini_host 获取摄像头图像（ROUTER 请求-响应模式）
"""

import zmq
import json
import cv2
import numpy as np
import time
import struct

class AlohaMiniCameraClient:
    def __init__(self, host="192.168.3.112", port_observations=5556, port_cmd=5555):
        self.host = host
        self.port_observations = port_observations
        self.port_cmd = port_cmd
        
        # ZMQ 上下文
        self.context = zmq.Context()
        
        # 命令 socket (PUSH 到 Host)
        self.cmd_socket = self.context.socket(zmq.PUSH)
        self.cmd_socket.connect(f"tcp://{self.host}:{self.port_cmd}")
        
        # 观察 socket (ROUTER 请求-响应)
        self.obs_socket = self.context.socket(zmq.REQ)
        self.obs_socket.setsockopt(zmq.RCVTIMEO, 3000)  # 3秒超时
        self.obs_socket.connect(f"tcp://{self.host}:{self.port_observations}")
        
        # 生成唯一的客户端 ID
        self.client_id = f"camera_client_{int(time.time())}".encode()
        
        print(f"📷 连接到 Host: {self.host}")
        print(f"   命令端口: {self.port_cmd}")
        print(f"   观察端口: {self.port_observations}")
        print(f"   客户端 ID: {self.client_id.decode()}")
    
    def send_command(self, action: dict):
        """发送控制命令到 Host"""
        try:
            self.cmd_socket.send_string(json.dumps(action))
            return True
        except Exception as e:
            print(f"❌ 发送命令失败: {e}")
            return False
    
    def get_observation(self, include_cameras=True):
        """获取观测数据（包括摄像头图像）"""
        try:
            # 发送请求（空消息或带 token）
            if include_cameras:
                self.obs_socket.send(b"")
            else:
                self.obs_socket.send(b":state")
            
            # 等待响应
            response = self.obs_socket.recv_multipart()
            
            # 解析响应
            # 格式: [json_state, cam1_name, cam1_data, cam2_name, cam2_data, ...]
            if not response:
                return None
            
            # 第一帧是 JSON 状态
            state_json = json.loads(response[0].decode('utf-8'))
            
            # 提取图像
            images = {}
            if '_images' in state_json:
                # 解析图像数据
                idx = 1
                for cam_name in state_json['_images']:
                    if idx + 1 < len(response):
                        # 图像名称
                        name = response[idx].decode('utf-8')
                        # 图像数据（JPEG）
                        img_data = response[idx + 1]
                        # 解码为 OpenCV 图像
                        nparr = np.frombuffer(img_data, np.uint8)
                        img = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                        images[name] = img
                        idx += 2
            
            return {
                'state': state_json,
                'images': images
            }
            
        except zmq.Again:
            print("⏰ 请求超时")
            return None
        except Exception as e:
            print(f"❌ 获取观测失败: {e}")
            return None
    
    def get_camera_image(self, camera_name=None):
        """获取单个摄像头图像"""
        obs = self.get_observation(include_cameras=True)
        if obs is None:
            return None
        
        # 如果指定了摄像头名称，返回该摄像头图像
        if camera_name:
            return obs['images'].get(camera_name)
        
        # 否则返回第一个可用的摄像头图像
        for name, img in obs['images'].items():
            return img
        
        return None
    
    def close(self):
        """关闭连接"""
        self.obs_socket.close()
        self.cmd_socket.close()
        self.context.term()


def main():
    """测试摄像头图像获取"""
    # 连接到树莓派
    client = AlohaMiniCameraClient(host="192.168.3.112")
    
    print("\n按 'q' 退出，按 's' 保存图像，按 'c' 获取图像")
    
    try:
        while True:
            key = input("> ").strip().lower()
            
            if key == 'q':
                break
            elif key == 's':
                print("📷 获取图像...")
                img = client.get_camera_image()
                if img is not None:
                    cv2.imwrite('captured_image.jpg', img)
                    print(f"✅ 图像已保存: captured_image.jpg ({img.shape[1]}x{img.shape[0]})")
                else:
                    print("❌ 获取图像失败")
            elif key == 'c':
                print("📷 获取图像...")
                obs = client.get_observation(include_cameras=True)
                if obs:
                    print(f"✅ 获取成功!")
                    print(f"  状态: {len(obs['state'])} 个字段")
                    print(f"  图像: {list(obs['images'].keys())}")
                    for name, img in obs['images'].items():
                        print(f"    {name}: {img.shape[1]}x{img.shape[0]}")
                    
                    # 显示第一个图像
                    for name, img in obs['images'].items():
                        cv2.imshow(name, img)
                        cv2.waitKey(1)
                        break
                else:
                    print("❌ 获取失败")
            else:
                print("按 'q' 退出, 's' 保存, 'c' 获取")
    
    except KeyboardInterrupt:
        print("\n⏹️ 中断")
    finally:
        cv2.destroyAllWindows()
        client.close()


if __name__ == '__main__':
    main()
