#!/usr/bin/env python3
"""
手眼标定求解（移植官方 calibrate_hand_eye 的多算法对比）。
读取 ZMQ 采集的 manifest.yaml，用 Tsai/Park/Horaud 求解，选最优。
"""
from __future__ import annotations
import argparse
import math
from datetime import datetime, timezone
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml

# 用官方 camera_board
PKG = Path.home() / "alohamini_ros2/src/alohamini_calibration"
sys.path.insert(0, str(PKG / "scripts"))
from camera_board import board_report, detect_board, load_board


def quaternion_matrix(values):
    x, y, z, w = (float(v) for v in values)
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
    ], dtype=np.float64)


def transform_matrix(doc):
    T = np.eye(4)
    T[:3, :3] = quaternion_matrix(doc["quaternion_xyzw"])
    T[:3, 3] = np.asarray(doc["translation_m"], dtype=np.float64)
    return T


def matrix_quaternion(R):
    tr = float(np.trace(R))
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2,1] - R[1,2]) / s
        y = (R[0,2] - R[2,0]) / s
        z = (R[1,0] - R[0,1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1.0 + R[0,0] - R[1,1] - R[2,2]) * 2
            w = (R[2,1] - R[1,2]) / s
            x, y, z = 0.25*s, (R[0,1]+R[1,0])/s, (R[0,2]+R[2,0])/s
        elif i == 1:
            s = math.sqrt(1.0 + R[1,1] - R[0,0] - R[2,2]) * 2
            w = (R[0,2] - R[2,0]) / s
            x, y, z = (R[0,1]+R[1,0])/s, 0.25*s, (R[1,2]+R[2,1])/s
        else:
            s = math.sqrt(1.0 + R[2,2] - R[0,0] - R[1,1]) * 2
            w = (R[1,0] - R[0,1]) / s
            x, y, z = (R[0,2]+R[2,0])/s, (R[1,2]+R[2,1])/s, 0.25*s
    q = np.array([x, y, z, w]); q /= np.linalg.norm(q)
    if q[3] < 0: q *= -1
    return q.tolist()


def camera_matrix(intr):
    K = np.asarray(intr["camera_matrix"]["data"], dtype=np.float64).reshape(3,3)
    D = np.asarray(intr["distortion_coefficients"]["data"], dtype=np.float64).reshape(-1,1)
    return K, D


def target_to_camera(path, board, intr):
    img = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("image decode failed")
    det = detect_board(img, board)
    if det is None:
        raise ValueError("target not found")
    K, D = camera_matrix(intr)
    pts = det.image_points.astype(np.float64)
    if intr["distortion_model"] == "equidistant":
        pts = cv2.fisheye.undistortPoints(pts, K, D, P=K)
        D_use = np.zeros((4,1))
    else:
        D_use = D
    ok, rvec, tvec = cv2.solvePnP(
        det.object_points.reshape(-1,3).astype(np.float64),
        pts, K, D_use, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("solvePnP failed")
    T = np.eye(4)
    T[:3,:3] = cv2.Rodrigues(rvec)[0]
    T[:3,3] = tvec.reshape(3)
    return T


def rot_angle(R):
    return math.acos(min(1.0, max(-1.0, (float(np.trace(R)) - 1.0) / 2.0)))


def closure_residual(base_gripper, cam_target, X):
    """eye_in_hand: base @ X @ cam 应该恒定"""
    base_target = [b @ X @ c for b, c in zip(base_gripper, cam_target)]
    tr = np.asarray([v[:3,3] for v in base_target])
    c = np.mean(tr, axis=0)
    t_rms = math.sqrt(float(np.mean(np.sum((tr - c)**2, axis=1))))
    ref = base_target[0][:3,:3]
    r_rms = math.sqrt(float(np.mean(
        [rot_angle(ref.T @ v[:3,:3])**2 for v in base_target])))
    return t_rms, r_rms


def eye_to_hand_residual(base_gripper, cam_target, X):
    """eye_to_hand: inv(base) @ X @ cam 应该恒定"""
    gt = [np.linalg.inv(b) @ X @ c for b, c in zip(base_gripper, cam_target)]
    tr = np.asarray([v[:3,3] for v in gt])
    c = np.mean(tr, axis=0)
    t_rms = math.sqrt(float(np.mean(np.sum((tr - c)**2, axis=1))))
    ref = gt[0][:3,:3]
    r_rms = math.sqrt(float(np.mean(
        [rot_angle(ref.T @ v[:3,:3])**2 for v in gt])))
    return t_rms, r_rms


def transform_output(T):
    return {
        "xyz_m": T[:3,3].tolist(),
        "quaternion_xyzw": matrix_quaternion(T[:3,:3]),
        "matrix": T.tolist(),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture-dir", type=Path, required=True)
    ap.add_argument("--intrinsics", type=Path, required=True)
    ap.add_argument("--board", type=Path, required=True)
    ap.add_argument("--optical-frame", required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--min-valid-samples", type=int, default=15)
    args = ap.parse_args()

    manifest = yaml.safe_load(
        (args.capture_dir / "manifest.yaml").read_text(encoding="utf-8"))
    cal_type = manifest["calibration_type"]
    if cal_type not in ("eye_in_hand", "eye_to_hand"):
        raise ValueError("calibration_type invalid")

    intr = yaml.safe_load(args.intrinsics.read_text(encoding="utf-8"))
    board = load_board(args.board)

    base_gripper, base_mount, cam_target = [], [], []
    accepted, rejected = [], []

    for s in manifest["samples"]:
        try:
            cam = target_to_camera(args.capture_dir / s["file"], board, intr)
        except ValueError as e:
            rejected.append({"file": s["file"], "reason": str(e)})
            continue
        base_gripper.append(transform_matrix(s["T_base_from_gripper"]))
        base_mount.append(transform_matrix(s["T_base_from_mount"]))
        cam_target.append(cam)
        accepted.append(s["file"])

    print(f"有效样本: {len(accepted)}, 拒绝: {len(rejected)}")
    if len(accepted) < args.min_valid_samples:
        raise ValueError(f"样本太少（{len(accepted)} < {args.min_valid_samples}）")

    methods = {
        "tsai":   cv2.CALIB_HAND_EYE_TSAI,
        "park":   cv2.CALIB_HAND_EYE_PARK,
        "horaud": cv2.CALIB_HAND_EYE_HORAUD,
    }

    # eye_to_hand 需要把 base_gripper 反一下
    solver_gripper = (base_gripper if cal_type == "eye_in_hand"
                      else [np.linalg.inv(v) for v in base_gripper])
    Rg = [v[:3,:3] for v in solver_gripper]
    tg = [v[:3,3].reshape(3,1) for v in solver_gripper]
    Rt = [v[:3,:3] for v in cam_target]
    tt = [v[:3,3].reshape(3,1) for v in cam_target]

    solutions = {}
    for name, m in methods.items():
        R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=m)
        T = np.eye(4); T[:3,:3] = R; T[:3,3] = t.reshape(3)
        if cal_type == "eye_in_hand":
            t_rms, r_rms = closure_residual(base_gripper, cam_target, T)
        else:
            t_rms, r_rms = eye_to_hand_residual(base_gripper, cam_target, T)
        solutions[name] = {
            "transform": T,
            "translation_rms_m": t_rms,
            "rotation_rms_rad": r_rms,
            "score": t_rms + 0.05 * r_rms,
        }
        print(f"  {name}: t_rms={t_rms:.6f}m, r_rms={r_rms:.6f}rad")

    best = min(solutions, key=lambda k: solutions[k]["score"])
    T_best = solutions[best]["transform"]
    print(f"\n最优算法: {best}")
    print(T_best)

    # eye_to_hand: 输出 base_link <- cam
    # eye_in_hand: 输出 gripper <- cam
    if cal_type == "eye_to_hand":
        # selected 是 base <- cam（反了 base_gripper 求解出的）
        T_base_cam = T_best
        T_mount_cam = np.linalg.inv(base_mount[0]) @ T_base_cam
        parent_frame = manifest["base_frame"]
    else:
        T_gripper_cam = T_best
        T_base_cam = base_gripper[0] @ T_gripper_cam
        T_mount_cam = np.linalg.inv(base_mount[0]) @ T_base_cam
        parent_frame = manifest["gripper_frame"]

    doc = {
        "schema_version": 1,
        "status": "candidate_hand_eye_requires_review",
        "calibration_type": cal_type,
        "camera_name": manifest["camera_name"],
        "method": best,
        "calibrated_at": datetime.now(timezone.utc).isoformat(),
        "opencv_version": cv2.__version__,
        "board": board_report(board),
        "parent_frame": parent_frame,
        "mount_link": manifest["mount_link"],
        "optical_frame": args.optical_frame,
        "T_parent_from_camera_optical": transform_output(T_base_cam),
        "T_mount_link_from_camera_optical": transform_output(T_mount_cam),
        "report": {
            "valid_samples": len(accepted),
            "accepted_files": accepted,
            "rejected": rejected,
            "solvers": {
                name: {
                    "translation_rms_m": v["translation_rms_m"],
                    "rotation_rms_rad": v["rotation_rms_rad"],
                    "T_parent_from_camera_optical": transform_output(v["transform"]),
                }
                for name, v in solutions.items()
            },
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(doc, sort_keys=False), encoding="utf-8")
    print(f"\n✅ 已保存 {args.output}")
    print(f"   solver={best}, samples={len(accepted)}, "
          f"t_rms={solutions[best]['translation_rms_m']:.6f}m, "
          f"r_rms={solutions[best]['rotation_rms_rad']:.6f}rad")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
