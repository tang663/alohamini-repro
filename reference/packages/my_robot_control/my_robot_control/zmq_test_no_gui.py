#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
简化 ZMQ 测试 - 无 GUI 依赖
"""

import zmq
import json
import time

class AlohaMiniTestClient:
    def __init__(self, host="192.168.3.112"):
        self.host = host
        self.context = zmq.Context()
        
        # 命令 socket (PUSH)
        self.cmd_socket = self.context.socket(zmq.PUSH)
        self.cmd_socket.connect(f"tcp://{host}:5555")
        
        # 观察 socket (ROUTER 模式)
        self.obs_socket = self.context.socket(zmq.ROUTER)
        self.obs_socket.setsockopt(zmq.IDENTITY, b"test_client")
        self.obs_socket.setsockopt(zmq.RCVTIMEO, 5000)
        self.obs_socket.setsockopt(zmq.SNDTIMEO, 5000)
        self.obs_socket.connect(f"tcp://{host}:5556")
        
        print(f"📷 连接到 {host}")
        print(f"   端口 5555 (命令), 5556 (观测)")
    
    def test_connection(self):
        """测试连接"""
        print("\n🔍 发送请求...")
        try:
            # ROUTER 模式发送请求
            self.obs_socket.send_multipart([b"", b""])
            response = self.obs_socket.recv_multipart()
            print(f"✅ 收到响应: {len(response)} 个帧")
            print(f"   第一帧大小: {len(response[0])} 字节")
            
            # 尝试解析 JSON
            try:
                state = json.loads(response[0].decode('utf-8'))
                print(f"   状态字段: {list(state.keys())[:5]}...")
                if '_images' in state:
                    print(f"   图像数量: {len(state['_images'])}")
                if '_robot_metadata' in state:
                    print(f"   机器人: {state['_robot_metadata'].get('robot_model', 'unknown')}")
            except:
                print("   无法解析 JSON")
            
            return True
            
        except zmq.Again:
            print("❌ 超时: 没有收到响应")
            return False
        except Exception as e:
            print(f"❌ 错误: {e}")
            return False
    
    def close(self):
        self.obs_socket.close()
        self.cmd_socket.close()
        self.context.term()


def main():
    client = AlohaMiniTestClient(host="192.168.3.112")
    
    try:
        success = client.test_connection()
        if success:
            print("\n✅ 连接测试完成！")
        else:
            print("\n❌ 连接失败！请检查:")
            print("  1. 树莓派是否运行了 alohamini_host")
            print("  2. 网络是否连通 (ping 192.168.3.112)")
            print("  3. 端口是否开放 (nc -zv 192.168.3.112 5556)")
    except KeyboardInterrupt:
        print("\n⏹️ 中断")
    finally:
        client.close()

if __name__ == '__main__':
    main()
