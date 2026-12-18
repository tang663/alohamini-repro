#!/usr/bin/env python3
"""
用 ZMQ 5556 采集 forward 图像 + TF 位姿，用于手眼标定。
借鉴官方 capture_hand_eye_samples 的时间戳对齐 + 门控逻辑。
"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import yaml
import zmq

import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


# ==================== 工具函数 ====================
def quaternion_angle(a, b):
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return 2.0 * math.acos(min(1.0, max(-1.0, dot)))


def transform_document(transform):
    t = transform.transform.translation
    r = transform.transform.rotation
    return {
        "translation_m": [float(t.x), float(t.y), float(t.z)],
        "quaternion_xyzw": [float(r.x), float(r.y), float(r.z), float(r.w)],
    }


def poses_within(ref, cur, t_tol, r_tol):
    return (
        math.dist(ref["translation_m"], cur["translation_m"]) <= t_tol
        and quaternion_angle(ref["quaternion_xyzw"], cur["quaternion_xyzw"]) <= r_tol
    )


# ==================== ZMQ 相机 ====================
class ZmqCamera:
    """从 Host 5556 订阅 forward 图像"""
    def __init__(self, host, port, camera_name):
        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.setsockopt(zmq.RCVTIMEO, 500)
        self.sock.setsockopt(zmq.SNDTIMEO, 500)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.connect(f"tcp://{host}:{port}")
        self.camera_name = camera_name

    def get(self):
        """返回 (jpeg_bytes, capture_unix_ns) 或 (None, None)"""
        try:
            self.sock.send(b"")
            parts = self.sock.recv_multipart()
            # parts = [state_json, cam1, img1, cam2, img2, ...]
            if len(parts) < 3:
                return None, None
            # 解析 state 拿时间戳
            state = None
            try:
                state = json.loads(parts[0].decode("utf-8"))
            except Exception:
                pass
            capture_unix_ns = None
            if state:
                # Host 可能提供这些字段（按优先级）
                for key in ("capture_unix_ns", "state_sample_unix_ns",
                            "timestamp_ns", "unix_ns"):
                    if key in state:
                        capture_unix_ns = int(state[key])
                        break
            # 找对应相机
            idx = 1
            while idx + 1 < len(parts):
                try:
                    name = parts[idx].decode("utf-8").strip()
                except Exception:
                    idx += 2
                    continue
                if name == self.camera_name:
                    return parts[idx + 1], capture_unix_ns
                idx += 2
            return None, None
        except zmq.Again:
            return None, None
        except Exception as e:
            print(f"ZMQ 错误: {e}")
            return None, None

    def close(self):
        self.sock.close(linger=0)
        self.ctx.term()


# ==================== ROS 2 节点 ====================
class HandEyeCapture(Node):
    def __init__(self, args):
        super().__init__("hand_eye_capture_zmq")
        self.args = args
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.camera = ZmqCamera(args.host, args.port, args.camera)
        self.samples = []
        self.stable_ref = None
        self.stable_since_ns = None
        self.last_grab_monotonic = time.monotonic()
        self.preview_enabled = not args.no_preview
        self.window_name = f"HandEye: {args.camera}"
        if self.preview_enabled:
            cv2.namedWindow(self.window_name,
                            cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            cv2.resizeWindow(self.window_name, 960, 540)

    def close(self):
        if self.preview_enabled:
            cv2.destroyWindow(self.window_name)
        self.camera.close()

    def try_capture(self):
        """尝试抓一帧 + TF，满足门控就保存"""
        jpeg, capture_ns = self.camera.get()
        if jpeg is None:
            return False
        self.last_grab_monotonic = time.monotonic()

        # 如果 Host 不提供时间戳，用当前时间
        if capture_ns is None:
            capture_ns = self.get_clock().now().nanoseconds

        # 查 TF（用 capture_ns 对齐）
        try:
            base_gripper = self.buffer.lookup_transform(
                self.args.base_frame, self.args.gripper_frame,
                Time(nanoseconds=capture_ns),
                timeout=Duration(seconds=0.05),
            )
            base_mount = self.buffer.lookup_transform(
                self.args.base_frame, self.args.mount_link,
                Time(nanoseconds=capture_ns),
                timeout=Duration(seconds=0.05),
            )
        except Exception as e:
            self.set_preview(jpeg, f"waiting TF: {e}")
            return False

        gripper = transform_document(base_gripper)
        mount = transform_document(base_mount)

        # 静止门控
        t_tol = self.args.stationary_translation_mm / 1000.0
        r_tol = math.radians(self.args.stationary_rotation_deg)
        stable = (self.stable_ref is not None
                  and poses_within(self.stable_ref, gripper, t_tol, r_tol))
        if not stable or self.stable_since_ns is None:
            self.stable_ref = gripper
            self.stable_since_ns = capture_ns
            self.set_preview(jpeg, "hold stationary")
            return False

        stable_dur = (capture_ns - self.stable_since_ns) / 1e9
        if stable_dur < self.args.stationary_dwell_sec:
            self.set_preview(jpeg, f"stabilizing {stable_dur:.1f}s")
            return False

        # 多样性门控
        if self.samples:
            pos = gripper["translation_m"]
            quat = gripper["quaternion_xyzw"]
            diverse = all(
                math.dist(pos, s["T_base_from_gripper"]["translation_m"])
                    >= self.args.min_translation_m
                or quaternion_angle(quat, s["T_base_from_gripper"]["quaternion_xyzw"])
                    >= math.radians(self.args.min_rotation_deg)
                for s in self.samples
            )
            if not diverse:
                self.set_preview(jpeg, "move more for diversity")
                return False

        # 保存
        idx = len(self.samples)
        fn = f"{self.args.camera}_{idx:04d}.jpg"
        (self.args.output / fn).write_bytes(jpeg)
        self.samples.append({
            "file": fn,
            "sha256": hashlib.sha256(jpeg).hexdigest(),
            "capture_unix_ns": int(capture_ns),
            "stationary_duration_sec": stable_dur,
            "T_base_from_gripper": gripper,
            "T_base_from_mount": mount,
        })
        self.get_logger().info(f"✅ Captured {idx + 1}/{self.args.count}: {fn}")
        self.set_preview(jpeg, f"captured {idx + 1}; move")
        return True

    def set_preview(self, jpeg, status):
        if not self.preview_enabled:
            return
        frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        lines = (
            f"{self.args.camera}  saved {len(self.samples)}/{self.args.count}",
            f"{status}  [Q/ESC: finish]",
        )
        for i, line in enumerate(lines):
            cv2.putText(frame, line, (16, 32 + i * 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.imshow(self.window_name, frame)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), ord("Q"), 27):
            self.args.stop = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--port", type=int, default=5556)
    parser.add_argument("--camera", default="forward")
    parser.add_argument("--base-frame", default="right_Base")
    parser.add_argument("--gripper-frame", default="right_Fixed_Jaw")
    parser.add_argument("--mount-link", default="front_camera")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--count", type=int, default=25)
    parser.add_argument("--min-translation-m", type=float, default=0.015)
    parser.add_argument("--min-rotation-deg", type=float, default=8.0)
    parser.add_argument("--stationary-dwell-sec", type=float, default=0.4)
    parser.add_argument("--stationary-translation-mm", type=float, default=1.5)
    parser.add_argument("--stationary-rotation-deg", type=float, default=0.75)
    parser.add_argument("--no-preview", action="store_true")
    args = parser.parse_args()
    args.stop = False
    args.output.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = HandEyeCapture(args)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    print(f"相机={args.camera}, base={args.base_frame}, "
          f"gripper={args.gripper_frame}, mount={args.mount_link}")
    print(f"目标: {args.count} 对样本")
    print("按 Q/ESC 提前结束")

    try:
        while (rclpy.ok() and len(node.samples) < args.count
               and not args.stop):
            executor.spin_once(timeout_sec=0.05)
            node.try_capture()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown(timeout_sec=1.0)
        executor.remove_node(node)
        node.close()
        del node.listener
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    manifest = {
        "schema_version": 1,
        "status": "raw_hand_eye_capture_zmq",
        "calibration_type": "eye_to_hand",
        "captured_at": datetime.now(timezone.utc).isoformat(),
        "camera_name": args.camera,
        "requested_samples": args.count,
        "captured_samples": len(node.samples),
        "base_frame": args.base_frame,
        "gripper_frame": args.gripper_frame,
        "mount_link": args.mount_link,
        "host": args.host,
        "port": args.port,
        "stationary_gate": {
            "dwell_sec": args.stationary_dwell_sec,
            "translation_tolerance_mm": args.stationary_translation_mm,
            "rotation_tolerance_deg": args.stationary_rotation_deg,
        },
        "samples": node.samples,
    }
    (args.output / "manifest.yaml").write_text(
        yaml.safe_dump(manifest, sort_keys=False), encoding="utf-8")
    print(f"\n✅ 采集完成: {len(node.samples)}/{args.count} 对")
    print(f"   保存于: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
