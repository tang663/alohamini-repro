import sys
import os
import base64

def speak(text):
    # 使用管道直接把声音推给 aplay，最稳定
    os.system(f'espeak -v zh "{text}" --stdout | aplay')

if __name__ == "__main__":
    if len(sys.argv) > 1:
        # 接收 base64 编码的文本，避免中文和引号在命令行出错
        try:
            text = base64.b64decode(sys.argv[1]).decode('utf-8')
        except:
            text = sys.argv[1]
    else:
        text = "测试"
    speak(text)
