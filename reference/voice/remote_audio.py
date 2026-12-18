import os
import subprocess
import tempfile
import base64

PI_HOST = "pi5@192.168.8.121"
PI_SCRIPT = "/home/pi5/pi_audio_io.py"
MIC_DEVICE = "plughw:CARD=amcameraforward,DEV=0"

def record_on_pi(filename="mic_test.wav"):
    """
    远程录音：检测到静音 1.5 秒后自动停止，最长录 10 秒
    """
    remote_path = f"/home/pi5/{filename}"
    local_path = os.path.join(tempfile.gettempdir(), filename)

    # -V mono 监控音量，-s 1.5 表示静音1.5秒停止，-d 10 表示最长10秒兜底
    cmd = ["ssh", PI_HOST, f"arecord -D {MIC_DEVICE} -t wav -f S16_LE -r 16000 -c 1 -V mono -s 1.5 -d 10 {remote_path}"]
    try:
        # 因为会有最长10秒的等待，超时时间设长一点 (15秒)
        subprocess.run(cmd, check=True, timeout=15)
    except Exception as e:
        print(f"❌ 树莓派录音失败: {e}")
        return None

    # 下载回本地电脑
    try:
        subprocess.run(["scp", f"{PI_HOST}:{remote_path}", local_path], check=True, timeout=30)
        return local_path
    except Exception as e:
        print(f"❌ 下载录音失败: {e}")
        return None

def play_on_pi(text):
    """
    远程调用树莓派脚本发声
    """
    if not text:
        return False
        
    # 把文本进行 base64 编码，避免命令行引号和中文问题
    b64 = base64.b64encode(text.encode("utf-8")).decode("ascii")
    
    # 通过 SSH 运行树莓派脚本，并在播放前稍微清理一下可能卡死的音频进程
    # 注意：这里加上 || true 是为了防止清理进程没找到时 ssh 返回非 0 导致报错
    remote_cmd = f"pkill -9 aplay || true; pkill -9 espeak || true; python3 {PI_SCRIPT} '{b64}'"
    cmd = ["ssh", PI_HOST, remote_cmd]
    
    try:
        subprocess.run(cmd, check=True, timeout=30)
        return True
    except Exception as e:
        print(f"❌ 播放失败: {e}")
        return False
