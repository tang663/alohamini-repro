"""
DSL 校验器
"""
class ValidationError(Exception):
    pass

VALID_LOCATIONS = {"kitchen", "dash_room", "living_room", "charging_station", "home", "workbench"}
VALID_OBJECTS = {"dog", "block", "box", "nerf_dart", "bowl", "bottle"}
VALID_CONTAINERS = {"box", "bowl"}

ATOMIC_TYPES = {
    "NAVIGATE_TO", "DOCK_AT", "DETECT", "PICK_UP", "PLACE_IN",
    "CHASE", "RAISE_ARMS", "STOP", "WAIT", "REPORT", "PICK_BOTTLE"
}

def validate(dsl):
    if not isinstance(dsl, dict) or "type" not in dsl:
        raise ValidationError("DSL 必须是包含 type 字段的字典")

    t = dsl["type"]

    if t == "NAVIGATE_TO":
        if dsl.get("location") not in VALID_LOCATIONS:
            raise ValidationError(f"未知位置: {dsl.get('location')}")

    elif t == "DOCK_AT":
        if not isinstance(dsl.get("tag_id"), int):
            raise ValidationError("tag_id 必须是整数")

    elif t == "DETECT":
        if dsl.get("object") not in VALID_OBJECTS:
            raise ValidationError(f"未知物体: {dsl.get('object')}")

    elif t == "PICK_UP":
        if dsl.get("object") not in VALID_OBJECTS:
            raise ValidationError(f"未知物体: {dsl.get('object')}")

    elif t == "PLACE_IN":
        if dsl.get("container") not in VALID_CONTAINERS:
            raise ValidationError(f"未知容器: {dsl.get('container')}")

    elif t == "CHASE":
        if dsl.get("target") not in VALID_OBJECTS:
            raise ValidationError(f"未知目标: {dsl.get('target')}")
        if not isinstance(dsl.get("duration"), (int, float)) or dsl["duration"] <= 0:
            raise ValidationError("duration 必须是正数")

    elif t == "WAIT":
        if not isinstance(dsl.get("duration"), (int, float)) or dsl["duration"] <= 0:
            raise ValidationError("duration 必须是正数")

    elif t == "REPORT":
        if not isinstance(dsl.get("message"), str):
            raise ValidationError("message 必须是字符串")

    elif t == "PICK_BOTTLE":
        h = dsl.get("target_height_mm", 80)
        if not isinstance(h, (int, float)) or h < -300 or h > 300:
            raise ValidationError("target_height_mm 必须在 -300 到 300 之间")

    # ✅ 补上这些直接执行的动作校验
    elif t in ("RAISE_ARMS", "STOP"):
        pass  # 它们不需要任何参数，直接放行

    elif t == "SEQUENCE" or t == "PARALLEL":
        children = dsl.get("children")
        if not isinstance(children, list) or len(children) == 0:
            raise ValidationError(f"{t} 必须包含非空 children 列表")
        for c in children:
            validate(c)

    elif t == "IF":
        if "condition" not in dsl or "then" not in dsl:
            raise ValidationError("IF 必须包含 condition 和 then")
        validate(dsl["condition"])
        for c in dsl["then"]:
            validate(c)
        for c in dsl.get("else", []):
            validate(c)

    else:
        raise ValidationError(f"未知 DSL 类型: {t}")
