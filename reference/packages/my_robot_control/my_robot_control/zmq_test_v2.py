#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ZMQ 测试 v2 - 多种请求格式测试
"""

import zmq
import json
import time

def test_connection(host="192.168.3.112"):
    context = zmq.Context()
    
    # 使用 REQ 模式（更简单）
    socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.RCVTIMEO, 3000)
    socket.setsockopt(zmq.SNDTIMEO, 3000)
    socket.connect(f"tcp://{host}:5556")
    
    print(f"📷 连接到 {host}:5556 (REQ 模式)")
    
    tests = [
        (b"", "空消息"),
        (b":state", ":state 消息"),
    ]
    
    for msg, desc in tests:
        print(f"\n🔍 测试: {desc}")
        try:
            socket.send(msg)
            response = socket.recv_multipart()
            print(f"✅ 收到响应: {len(response)} 个帧")
            for i, frame in enumerate(response[:3]):
                print(f"   帧 {i}: {len(frame)} 字节")
                if i == 0:
                    try:
                        data = json.loads(frame.decode('utf-8'))
                        print(f"   JSON 字段: {list(data.keys())}")
                    except:
                        pass
        except zmq.Again:
            print("❌ 超时")
        except Exception as e:
            print(f"❌ 错误: {e}")
        time.sleep(0.5)
    
    socket.close()
    context.term()

if __name__ == '__main__':
    test_connection()

