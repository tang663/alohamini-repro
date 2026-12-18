#!/usr/bin/env python3
"""
机器人语音助手：远程麦克风听 -> LLM 生成 DSL + reply -> 执行 -> 远程喇叭说
语音识别/语音合成/对话全部走阿里云百炼：
  - 识别: Qwen3-ASR-Flash
  - 对话: 通义千问（qwen-plus）
  - 合成: CosyVoice
"""
import os
import tempfile
import rclpy

from llm_planner import LLMPlanner
from dsl_validator import validate, ValidationError
from executor_ros import execute_dsl
from remote_audio import record_on_pi, play_wav_on_pi
import aliyun_speech

# 举手臂触发词：识别文本包含这些词时，直接执行 RAISE_ARMS，不依赖 LLM
ARM_RAISE_KEYWORDS = [
    "举双手", "举手", "手臂抬起来", "抬起手臂", "手臂举起来",
    "胳膊抬", "举起手臂", "把手举起来", "双手举起", "raise arms",
]


def _is_raise_arms_command(text):
    """判断语音指令是否为"举手臂"类指令（关键词直连，保证可靠）"""
    t = (text or "").lower()
    return any(k in t for k in ARM_RAISE_KEYWORDS)


def listen():
    wav_path = record_on_pi(duration=5)
    if not wav_path:
        return None

    try:
        text = aliyun_speech.asr(wav_path)
        print(f"你说: {text}")
        return text or None
    except Exception as e:
        print(f"❌ 阿里云识别失败: {e}")
        return None


def speak(text):
    """阿里云 CosyVoice 合成 -> 传回树莓派播放"""
    if not text:
        return
    fd, wav_path = tempfile.mkstemp(suffix=".wav")
    os.close(fd)
    try:
        aliyun_speech.tts(text, wav_path)
        play_wav_on_pi(wav_path)
    except Exception as e:
        print(f"❌ 阿里云合成/播放失败: {e}")
    finally:
        if os.path.exists(wav_path):
            os.remove(wav_path)


def main():
    rclpy.init()
    ros_node = rclpy.create_node('voice_agent_ros')

    # ✅ 删除了后台 spin 线程，彻底避免与子程序的 ROS 回调冲突

    planner = LLMPlanner()
    print("🤖 机器人语音助手已启动（远程麦克风 + 树莓派喇叭）")
    speak("语音助手已启动")

    try:
        while True:
            user_input = listen()
            if not user_input:
                continue

            # 关键词直连：说"举手/手臂抬起来"直接执行举手臂，不依赖 LLM 生成
            if _is_raise_arms_command(user_input):
                dsl = {"type": "RAISE_ARMS"}
                reply_text = "好的，双臂举起来。"
                print(f"[关键词直连] 识别为 RAISE_ARMS: {user_input}")
            else:
                try:
                    result = planner.plan(user_input)
                    dsl = result["dsl"]
                    reply_text = result["reply"]
                    print(f"DSL: {dsl}")
                    print(f"回复: {reply_text}")
                except Exception as e:
                    print(f"❌ 生成失败: {e}")
                    speak("抱歉，我没能理解。")
                    continue

            if dsl.get("type") == "REPORT":
                speak(reply_text)
                continue

            try:
                validate(dsl)
            except ValidationError as e:
                print(f"❌ DSL 不合法: {e}")
                speak("指令不合法，无法执行。")
                continue

            speak(reply_text)

            try:
                ok = execute_dsl(dsl, ros_node)
                speak("任务完成。" if ok else "任务执行失败。")
            except Exception as e:
                print(f"❌ 执行异常: {e}")
                import traceback
                traceback.print_exc()
                speak("执行出错。")

    except KeyboardInterrupt:
        print("\n👋 停止语音助手。")
    finally:
        # ✅ 安全退出，防止重复 shutdown 报错
        try:
            ros_node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
