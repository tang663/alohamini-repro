import os
import subprocess
import tempfile

PI_HOST = "pi5@192.168.43.42"
MIC_DEVICE = "plughw:CARD=amcameraforward,DEV=0"

def record_on_pi(duration=5):
    """远程录音并拉回本地"""
    remote_path = "/home/pi5/mic_test.wav"
    local_path = os.path.join(tempfile.gettempdir(), "mic_test.wav")

    # 1. 录音
    cmd = ["ssh", PI_HOST, f"arecord -D {MIC_DEVICE} -t wav -f S16_LE -r 16000 -c 1 -d {duration} {remote_path}"]
    try:
        subprocess.run(cmd, check=True, timeout=duration + 10)
    except Exception as e:
        print(f"❌ 录音失败: {e}")
        return None

    # 2. 下载
    try:
        subprocess.run(["scp", f"{PI_HOST}:{remote_path}", local_path], check=True, timeout=30)
        return local_path
    except Exception as e:
        print(f"❌ 下载失败: {e}")
        return None

def play_wav_on_pi(local_wav_path):
    """把本机已合成好的 wav 文件传到树莓派并播放（阿里云 TTS 合成后调用）"""
    remote_path = "/home/pi5/say.wav"

    # 1. 上传 wav
    try:
        subprocess.run(["scp", local_wav_path, f"{PI_HOST}:{remote_path}"], check=True, timeout=30)
    except Exception as e:
        print(f"❌ 上传音频失败: {e}")
        return False

    # 2. 树莓派播放
    try:
        subprocess.run(["ssh", PI_HOST, f"aplay -q {remote_path}"], check=True, timeout=30)
        return True
    except Exception as e:
        print(f"❌ 播放失败: {e}")
        return False
