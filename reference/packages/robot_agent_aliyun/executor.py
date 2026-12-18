"""
把 DSL 转成行为树并执行
"""
import time
import py_trees


# ============ 原子动作节点 ============
class NavigateTo(py_trees.behaviour.Behaviour):
    def __init__(self, location, ros_node=None):
        super().__init__(f"NavigateTo({location})")
        self.location = location
        self.ros_node = ros_node

    def update(self):
        print(f"  [执行] 导航到 {self.location}")
        if self.ros_node:
            # TODO: 调用 Nav2
            pass
        time.sleep(1.0)  # 模拟执行
        return py_trees.common.Status.SUCCESS


class Detect(py_trees.behaviour.Behaviour):
    def __init__(self, obj, ros_node=None):
        super().__init__(f"Detect({obj})")
        self.obj = obj
        self.ros_node = ros_node

    def update(self):
        print(f"  [执行] 检测 {self.obj}")
        if self.ros_node:
            # TODO: 调用 YOLO
            pass
        time.sleep(0.5)
        # 模拟：假设总检测到
        self.feedback_message = "detected"
        return py_trees.common.Status.SUCCESS


class PickUp(py_trees.behaviour.Behaviour):
    def __init__(self, obj, ros_node=None):
        super().__init__(f"PickUp({obj})")
        self.obj = obj
        self.ros_node = ros_node

    def update(self):
        print(f"  [执行] 抓取 {self.obj}")
        if self.ros_node:
            # TODO: 调用 MoveIt
            pass
        time.sleep(1.0)
        return py_trees.common.Status.SUCCESS


class PlaceIn(py_trees.behaviour.Behaviour):
    def __init__(self, container, ros_node=None):
        super().__init__(f"PlaceIn({container})")
        self.container = container
        self.ros_node = ros_node

    def update(self):
        print(f"  [执行] 放入 {self.container}")
        time.sleep(1.0)
        return py_trees.common.Status.SUCCESS


class Chase(py_trees.behaviour.Behaviour):
    def __init__(self, target, duration, ros_node=None):
        super().__init__(f"Chase({target}, {duration}s)")
        self.target = target
        self.duration = duration
        self.ros_node = ros_node
        self.start_time = None

    def initialise(self):
        self.start_time = time.time()
        print(f"  [执行] 追逐 {self.target} {self.duration} 秒")

    def update(self):
        elapsed = time.time() - self.start_time
        if elapsed >= self.duration:
            return py_trees.common.Status.SUCCESS
        # 模拟：加速完成
        time.sleep(0.1)
        if elapsed < self.duration:
            return py_trees.common.Status.RUNNING
        return py_trees.common.Status.SUCCESS


class RaiseArms(py_trees.behaviour.Behaviour):
    def __init__(self, ros_node=None):
        super().__init__("RaiseArms")
        self.ros_node = ros_node

    def update(self):
        print("  [执行] 举起双臂")
        time.sleep(0.8)
        return py_trees.common.Status.SUCCESS


class Stop(py_trees.behaviour.Behaviour):
    def __init__(self, ros_node=None):
        super().__init__("Stop")
        self.ros_node = ros_node

    def update(self):
        print("  [执行] 停止所有动作")
        return py_trees.common.Status.SUCCESS


class Wait(py_trees.behaviour.Behaviour):
    def __init__(self, duration, ros_node=None):
        super().__init__(f"Wait({duration}s)")
        self.duration = duration
        self.ros_node = ros_node
        self.start_time = None

    def initialise(self):
        self.start_time = time.time()

    def update(self):
        if time.time() - self.start_time >= self.duration:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class Report(py_trees.behaviour.Behaviour):
    def __init__(self, message, ros_node=None):
        super().__init__(f"Report({message})")
        self.message = message
        self.ros_node = ros_node

    def update(self):
        print(f"  [报告] {self.message}")
        return py_trees.common.Status.SUCCESS


# ============ DSL -> 行为树 ============
def build_tree(dsl, ros_node=None):
    t = dsl["type"]

    if t == "SEQUENCE":
        node = py_trees.composites.Sequence(name="SEQUENCE", memory=True)
        for child in dsl["children"]:
            node.add_child(build_tree(child, ros_node))
        return node

    if t == "PARALLEL":
        node = py_trees.composites.Parallel(
            name="PARALLEL",
            policy=py_trees.common.ParallelPolicy.SuccessOnAll()
        )
        for child in dsl["children"]:
            node.add_child(build_tree(child, ros_node))
        return node

    if t == "IF":
        root = py_trees.composites.Selector(name="IF", memory=True)
        # THEN 分支：条件 + 动作
        then_seq = py_trees.composites.Sequence(name="THEN", memory=True)
        then_seq.add_child(build_tree(dsl["condition"], ros_node))
        for c in dsl.get("then", []):
            then_seq.add_child(build_tree(c, ros_node))
        root.add_child(then_seq)
        # ELSE 分支
        if dsl.get("else"):
            else_seq = py_trees.composites.Sequence(name="ELSE", memory=True)
            for c in dsl["else"]:
                else_seq.add_child(build_tree(c, ros_node))
            root.add_child(else_seq)
        return root

    # 原子动作
    if t == "NAVIGATE_TO":
        return NavigateTo(dsl["location"], ros_node)
    if t == "DOCK_AT":
        return NavigateTo(f"tag_{dsl['tag_id']}", ros_node)
    if t == "DETECT":
        return Detect(dsl["object"], ros_node)
    if t == "PICK_UP":
        return PickUp(dsl["object"], ros_node)
    if t == "PLACE_IN":
        return PlaceIn(dsl["container"], ros_node)
    if t == "CHASE":
        return Chase(dsl["target"], dsl["duration"], ros_node)
    if t == "RAISE_ARMS":
        return RaiseArms(ros_node)
    if t == "STOP":
        return Stop(ros_node)
    if t == "WAIT":
        return Wait(dsl["duration"], ros_node)
    if t == "REPORT":
        return Report(dsl["message"], ros_node)

    raise ValueError(f"未知动作: {t}")


def execute_dsl(dsl, ros_node=None, max_ticks=10000):
    """执行 DSL，返回成功/失败"""
    tree = build_tree(dsl, ros_node)
    tree.setup(timeout=15)

    ticks = 0
    while ticks < max_ticks:
        tree.tick_once()
        ticks += 1
        if tree.status in (
            py_trees.common.Status.SUCCESS,
            py_trees.common.Status.FAILURE,
        ):
            break
        time.sleep(0.1)

    return tree.status == py_trees.common.Status.SUCCESS


if __name__ == "__main__":
    import json
    test_dsl = {
        "type": "SEQUENCE",
        "children": [
            {"type": "NAVIGATE_TO", "location": "kitchen"},
            {"type": "IF",
             "condition": {"type": "DETECT", "object": "dog"},
             "then": [{"type": "CHASE", "target": "dog", "duration": 2}]},
            {"type": "NAVIGATE_TO", "location": "dash_room"}
        ]
    }
    print(f"DSL:\n{json.dumps(test_dsl, ensure_ascii=False, indent=2)}\n")
    ok = execute_dsl(test_dsl)
    print(f"\n执行结果: {'✅ 成功' if ok else '❌ 失败'}")
