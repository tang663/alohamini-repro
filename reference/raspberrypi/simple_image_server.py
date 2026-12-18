import zmq
import cv2
import time

print("🚀 极简图像服务已启动，监听 5556 端口...")
ctx = zmq.Context()
sock = ctx.socket(zmq.REP)
sock.bind("tcp://0.0.0.0:5556")

# 打开摄像头 6
cap = cv2.VideoCapture(6)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

while True:
    try:
        # 等待客户端请求
        req = sock.recv()
        
        # 读取一帧
        ret, frame = cap.read()
        if not ret:
            sock.send_multipart([b"error", b""])
            continue
            
        # 编码为 JPEG
        _, buffer = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        jpg_bytes = buffer.tobytes()
        
        # 按照 debug_viewer 期望的格式发送：[header, index, data]
        sock.send_multipart([b"reply", b"0", jpg_bytes])
        
    except KeyboardInterrupt:
        break
    except Exception as e:
        print(f"❌ 发生错误: {e}")
        time.sleep(1)

cap.release()
sock.close()
ctx.term()
