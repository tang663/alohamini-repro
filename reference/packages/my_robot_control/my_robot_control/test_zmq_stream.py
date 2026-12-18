#!/usr/bin/env python3
import zmq
import time
import hashlib

host = "192.168.8.108"
ctx = zmq.Context()

def create_socket():
    """创建新 socket"""
    sock = ctx.socket(zmq.REQ)
    sock.setsockopt(zmq.RCVTIMEO, 1000)
    sock.setsockopt(zmq.SNDTIMEO, 1000)
    sock.setsockopt(zmq.LINGER, 0)
    sock.connect(f"tcp://{host}:5556")
    return sock

sock = create_socket()

print(f"📷 连接 {host}:5556")
print("测试图像更新（按 Ctrl+C 退出）\n")

last_hash = None
count = 0
same_count = 0
timeout_count = 0

try:
    while True:
        try:
            sock.send(b"")
            response = sock.recv_multipart()
            
            if len(response) >= 3:
                img_data = response[2]
                current_hash = hashlib.md5(img_data).hexdigest()[:8]
                
                if last_hash is not None:
                    if current_hash == last_hash:
                        same_count += 1
                        status = f"❌ 相同 ({same_count})"
                    else:
                        same_count = 0
                        status = "✅ 变化"
                else:
                    status = "首次"
                
                print(f"帧 {count+1:3d}: 大小={len(img_data):6d}, 哈希={current_hash}, {status}")
                last_hash = current_hash
                count += 1
                timeout_count = 0
                
        except zmq.Again:
            # ✅ 超时后重建 socket
            timeout_count += 1
            print(f"帧 {count+1}: ⏰ 超时 ({timeout_count})")
            count += 1
            
            try:
                sock.close()
            except:
                pass
            sock = create_socket()
            time.sleep(0.1)
        
        except zmq.ZMQError as e:
            # ✅ ZMQ 错误也重建
            print(f"帧 {count+1}: ❌ ZMQError: {e}")
            
            try:
                sock.close()
            except:
                pass
            sock = create_socket()
            time.sleep(0.1)
        
        time.sleep(0.2)
        
except KeyboardInterrupt:
    print(f"\n⏹️ 退出，共 {count} 帧")
finally:
    sock.close()
    ctx.term()
