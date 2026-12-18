"""
DSL 执行器：把 DSL 翻译成 ROS 2 / MoveIt 动作
"""
import time
import rclpy
import subprocess

def execute_dsl(dsl, node):
    t = dsl["type"]

    if t == "NAVIGATE_TO":
        return _navigate(node, dsl["location"])

    elif t == "DOCK_AT":
        return _dock(node, dsl["tag_id"])

    elif t == "DETECT":
        return _detect(node, dsl["object"])

    elif t == "PICK_UP":
        return _pick_up(node, dsl["object"])

    elif t == "PLACE_IN":
        return _place_in(node, dsl["container"])

    elif t == "CHASE":
        return _chase(node, dsl["target"], dsl["duration"])

    elif t == "RAISE_ARMS":
        return _raise_arms(node)

    elif t == "STOP":
        return _stop(node)

    elif t == "WAIT":
        time.sleep(dsl["duration"])
        return True

    elif t == "REPORT":
        print(f"  [报告] {dsl['message']}")
        return True

    elif t == "PICK_BOTTLE":
        return _pick_bottle(node, dsl.get("target_height_mm", 80))

    elif t == "SEQUENCE":
        for child in dsl["children"]:
            if not execute_dsl(child, node):
                return False
        return True

    elif t == "PARALLEL":
        # 简化：顺序执行，实际可改为多线程
        return all(execute_dsl(c, node) for c in dsl["children"])

    elif t == "IF":
        cond_ok = execute_dsl(dsl["condition"], node)
        branch = dsl["then"] if cond_ok else dsl.get("else", [])
        for child in branch:
            if not execute_dsl(child, node):
                return False
        return True

    return False


# ============ 具体动作实现（占位，按你的机器人替换） ============

def _navigate(node, location):
    print(f"  [执行] 导航到 {location}...")
    time.sleep(1.0)
    print(f"  ✅ 到达 {location}")
    return True


def _dock(node, tag_id):
    print(f"  [执行] 对接标签 {tag_id}...")
    time.sleep(1.0)
    return True


def _detect(node, obj):
    print(f"  [执行] 检测 {obj}...")
    time.sleep(0.5)
    return True


def _pick_up(node, obj):
    print(f"  [执行] 抓取 {obj}...")
    time.sleep(1.0)
    return True


def _place_in(node, container):
    print(f"  [执行] 放入 {container}...")
    time.sleep(1.0)
    return True


def _chase(node, target, duration):
    print(f"  [执行] 追逐 {target} {duration}秒...")
    time.sleep(min(duration, 3.0))  # 演示用，实际按 duration 执行
    return True


import subprocess

def _raise_arms(node):
    print("  [执行] 调用 raise_arms_action.py 举双手...")
    
    # 直接调用你之前写好的脚本
    result = subprocess.run(
        ["python3", "raise_arms_action.py"],
        capture_output=True, 
        text=True, 
        timeout=180  # 给足机械臂运动的时间
    )
    
    # 打印脚本的输出，方便看 MoveIt 的日志
    if result.stdout:
        print(result.stdout)
    if result.stderr:
        print(result.stderr)
        
    if result.returncode == 0:
        print("  🎉 举双手完成")
        return True
    else:
        print(f"  ❌ 举双手脚本运行失败，退出码: {result.returncode}")
        return False


def _stop(node):
    print("  [执行] 停止所有动作")
    return True


def _pick_bottle(node, target_height_mm):
    print(f"  [执行] 拿酒瓶（独立子进程模式，高度 {target_height_mm}mm）...")
    
    # 直接通过子进程运行，彻底隔离 ROS 和 ZMQ
    result = subprocess.run(
        ["python3", "move_lift_with_vision_5.py", str(target_height_mm)],
        capture_output=True, 
        text=True, 
        timeout=180
    )
    
    # 打印子进程的输出，方便排错
    if result.stdout:
        print(result.stdout)
    if result.stderr:
        print(result.stderr)
        
    if result.returncode == 0:
        print("  ✅ 拿酒瓶任务完成")
        return True
    else:
        print(f"  ❌ 拿酒瓶任务失败，退出码: {result.returncode}")
        return False
