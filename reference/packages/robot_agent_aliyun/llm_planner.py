"""
调用阿里云百炼通义千问生成 DSL + 口语化回复
使用 OpenAI 兼容接口：https://dashscope.aliyuncs.com/compatible-mode/v1
"""
import os
import json
from openai import OpenAI
from aliyun_speech import load_env


SYSTEM_PROMPT = """你是一个机器人任务规划器。用户用自然语言下达指令，你需要同时输出两样东西：
1. dsl：机器人能执行的 JSON DSL
2. reply：用一两句话向用户口头回复，适合语音播报，语气自然、简短（不超过30个字）

# 可用的原子动作
- {"type": "NAVIGATE_TO", "location": "<位置>"}
- {"type": "DOCK_AT", "tag_id": <整数>}
- {"type": "DETECT", "object": "<物体>"}
- {"type": "PICK_UP", "object": "<物体>"}
- {"type": "PLACE_IN", "container": "<容器>"}
- {"type": "CHASE", "target": "<目标>", "duration": <秒>}
- {"type": "RAISE_ARMS"}  # 同时举起双臂。用户说"举手、举双手、手臂抬起来、抬起手臂、把胳膊举起来、双手举起"等表达时，必须用这个动作
- {"type": "STOP"}
- {"type": "WAIT", "duration": <秒>}
- {"type": "REPORT", "message": "<消息>"}
- {"type": "PICK_BOTTLE", "target_height_mm": <毫米，可选，默认80>}

# 可用的组合结构
- {"type": "SEQUENCE", "children": [...]}
- {"type": "PARALLEL", "children": [...]}
- {"type": "IF", "condition": {...}, "then": [...], "else": [...]}

# 可用位置
kitchen, dash_room, living_room, charging_station, home, workbench

# 可用物体
dog, block, box, nerf_dart, bowl, bottle, blue_block

# 可用容器
box, bowl

# 输出要求
- 只输出 JSON 对象，包含 "dsl" 和 "reply" 两个字段
- 不要任何解释、注释、markdown 代码块
- 如果是问候、闲聊、提问等不需要机器人做动作的输入，dsl 用 {"type": "REPORT", "message": "..."}，reply 正常回答用户
- reply 不要复述 dsl 的结构，用自然口语表达

# 示例
用户: "你好"
输出:
{"dsl": {"type": "REPORT", "message": "问候"}, "reply": "你好！有什么需要我帮忙的吗？"}

用户: "举双手"
输出:
{"dsl": {"type": "RAISE_ARMS"}, "reply": "好的，举双手。"}

用户: "手臂抬起来"
输出:
{"dsl": {"type": "RAISE_ARMS"}, "reply": "好的，双臂举起来。"}

用户: "把手举起来"
输出:
{"dsl": {"type": "RAISE_ARMS"}, "reply": "好的，双手举起。"}

用户: "拿酒瓶"
输出:
{"dsl": {"type": "PICK_BOTTLE", "target_height_mm": 80}, "reply": "好的，我来找酒瓶并抓取。"}

用户: "拿蓝色方块"
输出:
{"dsl": {"type": "PICK_BOTTLE", "target_height_mm": 80}, "reply": "好的，我来找蓝色方块并抓取。"}

用户: "把酒瓶拿起来，升高到100毫米"
输出:
{"dsl": {"type": "PICK_BOTTLE", "target_height_mm": 100}, "reply": "好的，升高到100毫米抓取酒瓶。"}

用户: "今天天气怎么样"
输出:
{"dsl": {"type": "REPORT", "message": "无法获取天气"}, "reply": "抱歉，我没法查天气。"}

用户: "把积木块放进纸箱"
输出:
{"dsl": {"type": "SEQUENCE", "children": [{"type": "DETECT", "object": "block"}, {"type": "PICK_UP", "object": "block"}, {"type": "DETECT", "object": "box"}, {"type": "PLACE_IN", "container": "box"}]}, "reply": "好的，我来找积木块并放进纸箱。"}
"""


class LLMPlanner:
    def __init__(self, api_key=None):
        load_env()
        api_key = api_key or os.environ.get("DASHSCOPE_API_KEY")
        if not api_key:
            raise ValueError("DASHSCOPE_API_KEY 未设置：请在 .env 中配置阿里云百炼 API Key")
        self.client = OpenAI(
            api_key=api_key,
            base_url="https://dashscope.aliyuncs.com/compatible-mode/v1"
        )
        self.model = "qwen-plus"  # 可换 qwen-turbo / qwen3 等

    def plan(self, user_input):
        response = self.client.chat.completions.create(
            model=self.model,
            messages=[
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_input}
            ],
            temperature=0.1,
            response_format={"type": "json_object"},
        )
        text = response.choices[0].message.content.strip()
        result = self._parse(text)

        if "dsl" not in result:
            result["dsl"] = {"type": "REPORT", "message": "未生成动作"}
        if "reply" not in result or not result["reply"]:
            result["reply"] = "好的。"

        return result

    def _parse(self, text):
        if text.startswith("```"):
            parts = text.split("```")
            if len(parts) >= 2:
                text = parts[1]
                if text.startswith("json"):
                    text = text[4:]
                text = text.strip()
        return json.loads(text)


if __name__ == "__main__":
    planner = LLMPlanner()
    print(json.dumps(planner.plan("拿蓝色方块"), ensure_ascii=False, indent=2))
