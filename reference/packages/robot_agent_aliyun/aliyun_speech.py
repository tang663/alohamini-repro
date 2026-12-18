#!/usr/bin/env python3
"""
阿里云百炼语音模块（DashScope）

- 语音识别 ASR: Qwen3-ASR-Flash
    OpenAI 兼容接口，直接上传本地 wav 文件（base64 Data URL），同步返回识别文本。
- 语音合成 TTS: CosyVoice
    SpeechSynthesizer HTTP 接口，返回音频下载链接，拉取后保存为本地 wav。

API Key 从环境变量 DASHSCOPE_API_KEY 读取（在 .env 中配置）。
模型名 / 音色 / 采样率等都可按需修改。
"""
import base64
import os
import pathlib

# OpenAI 兼容接口（华北2 北京，主域名，无需 WorkspaceId）
DASHSCOPE_COMPATIBLE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
# CosyVoice 非实时合成接口
TTS_URL = "https://dashscope.aliyuncs.com/api/v1/services/audio/tts/SpeechSynthesizer"

# 默认模型与参数
ASR_MODEL = "qwen3-asr-flash"       # 阿里云百炼语音识别（支持最长 5 分钟录音）
ASR_LANGUAGE = "zh"                 # 识别语种
TTS_MODEL = "cosyvoice-v3-flash"    # 阿里云百炼语音合成（经济实惠）
TTS_VOICE = "longanyang"            # 系统音色（可换：longxiaochun/longshu 等）
TTS_FORMAT = "wav"
TTS_SAMPLE_RATE = 24000             # CosyVoice 推荐采样率，树莓派 aplay 按 wav 头自动适配


def load_env():
    """轻量加载同目录 .env 到环境变量（不依赖 python-dotenv），已存在的环境变量优先"""
    env_path = pathlib.Path(__file__).resolve().parent / ".env"
    if not env_path.exists():
        return
    for line in env_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, _, value = line.partition("=")
        key = key.strip()
        value = value.strip().strip('"').strip("'")
        if key and key not in os.environ:
            os.environ[key] = value


def get_api_key():
    load_env()
    key = os.environ.get("DASHSCOPE_API_KEY")
    if not key:
        raise ValueError("DASHSCOPE_API_KEY 未设置：请在 .env 中配置阿里云百炼 API Key")
    return key


def _audio_data_uri(wav_path):
    """把本地 wav 文件转成 data:audio/wav;base64,... 格式"""
    data = pathlib.Path(wav_path).read_bytes()
    b64 = base64.b64encode(data).decode("ascii")
    return f"data:audio/wav;base64,{b64}"


def asr(wav_path, language=ASR_LANGUAGE):
    """语音识别。输入本地 wav 文件路径，返回识别文本。

    使用 Qwen3-ASR-Flash 的 OpenAI 兼容接口（chat/completions）。
    """
    from openai import OpenAI

    client = OpenAI(api_key=get_api_key(), base_url=DASHSCOPE_COMPATIBLE_URL)
    completion = client.chat.completions.create(
        model=ASR_MODEL,
        messages=[
            {
                "role": "user",
                "content": [
                    {
                        "type": "input_audio",
                        "input_audio": {"data": _audio_data_uri(wav_path)},
                    }
                ],
            }
        ],
        stream=False,
        extra_body={
            "asr_options": {
                "language": language,
                "enable_itn": True,  # 中文数字转阿拉伯数字
            }
        },
    )
    text = completion.choices[0].message.content.strip()
    return text


def tts(text, out_path):
    """语音合成。把 text 合成成本地 wav 文件，保存到 out_path。

    使用 CosyVoice 非实时合成：一次提交完整文本，返回音频 URL（24 小时有效），下载保存。
    """
    import requests

    resp = requests.post(
        TTS_URL,
        headers={"Authorization": f"Bearer {get_api_key()}"},
        json={
            "model": TTS_MODEL,
            "input": {
                "text": text,
                "voice": TTS_VOICE,
                "format": TTS_FORMAT,
                "sample_rate": TTS_SAMPLE_RATE,
            },
        },
        timeout=60,
    )
    resp.raise_for_status()

    audio_url = resp.json()["output"]["audio"]["url"]
    audio_resp = requests.get(audio_url, timeout=60)
    audio_resp.raise_for_status()

    pathlib.Path(out_path).write_bytes(audio_resp.content)
    return out_path


if __name__ == "__main__":
    # 自测：识别本地 wav
    import sys
    if len(sys.argv) > 1:
        print("识别结果:", asr(sys.argv[1]))
    else:
        print("用法: python aliyun_speech.py <wav文件路径>")
