"""
DSL 定义：机器人能执行的原子动作和组合结构
"""

# ============ 原子动作 ============
ACTIONS = {
    "NAVIGATE_TO": {"location": str},
    "DOCK_AT": {"tag_id": int},
    "DETECT": {"object": str},
    "PICK_UP": {"object": str},
    "PLACE_IN": {"container": str},
    "CHASE": {"target": str, "duration": (int, float)},
    "RAISE_ARMS": {},
    "STOP": {},
    "WAIT": {"duration": (int, float)},
    "REPORT": {"message": str},
}

# ============ 组合结构 ============
COMPOSITES = ["SEQUENCE", "PARALLEL", "IF"]

# ============ 合法参数 ============
VALID_LOCATIONS = {
    "kitchen", "dash_room", "living_room",
    "charging_station", "home", "workbench"
}

VALID_OBJECTS = {
    "dog", "block", "box", "nerf_dart", "bowl"
}

VALID_CONTAINERS = {"box", "bowl"}

VALID_CHASE_TARGETS = {"dog"}

# ============ 安全限制 ============
MAX_CHASE_DURATION = 60          # 最长追逐 60 秒
MAX_WAIT_DURATION = 30           # 最长等待 30 秒
