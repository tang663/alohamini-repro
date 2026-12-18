#!/usr/bin/env python3
"""
机器人语音助手：远程麦克风听 -> LLM 生成 DSL + reply -> 执行 -> 远程喇叭说
"""
import os
import threading
import rclpy

from llm_planner import LLMPlanner
from dsl_validator import validate, ValidationError
from executor_ros import execute_dsl
from remote_audio import record_on_pi, play_on_pi

try:
    from funasr import AutoModel
    _asr_model = AutoModel(
        model="iic/speech_seaco_paraformer_large_asr_nat-zh-cn-16k-common-vocab8404-pytorch"
    )
    _ASR_READY = True
except Exception as e:
    print(f"⚠️ FunASR 未就绪，回退到 Google STT: {e}")
    _ASR_READY = False
    import speech_recognition as sr


def listen():
    wav_path = record_on_pi(duration=5)
    if not wav_path:
        return None

    if _ASR_READY:
        try:
            result = _asr_model.generate(input=wav_path)
            text = result[0]["text"].strip() if result else ""
            print(f"你说: {text}")
            return text or None
        except Exception as e:
            print(f"❌ FunASR 识别失败: {e}")
            return None
    else:
        r = sr.Recognizer()
        with sr.AudioFile(wav_path) as source:
            audio = r.record(source)
        try:
            text = r.recognize_google(audio, language="zh-CN")
            print(f"你说: {text}")
            return text
        except Exception:
            return None


def speak(text):
    if text:
        play_on_pi(text)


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
