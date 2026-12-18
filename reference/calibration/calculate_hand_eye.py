import cv2
import numpy as np
import glob
import json
import os
from scipy.spatial.transform import Rotation as R

# ================= 参数配置 =================
IMAGE_DIR = "~/hand_eye_forward/images"
POSE_DIR = "~/hand_eye_forward/poses"
CALIB_FILE = "camera_calibration_pc.npz" # 你的内参文件

SQUARE_LENGTH = 0.026
MARKER_LENGTH = 0.0187
# ============================================

image_dir = os.path.expanduser(IMAGE_DIR)
pose_dir = os.path.expanduser(POSE_DIR)

# 1. 加载相机内参
calib = np.load(CALIB_FILE)
camera_matrix = calib['mtx']
dist_coeffs = calib['dist']

# 2. 初始化标定板 (注意你的 ID 是 300-330)
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
custom_ids = np.arange(300, 331)
board = cv2.aruco.CharucoBoard((9, 7), SQUARE_LENGTH, MARKER_LENGTH, aruco_dict, ids=custom_ids)
board.setLegacyPattern(False)

R_gripper2base = []
t_gripper2base = []
R_target2cam = []
t_target2cam = []

image_paths = sorted(glob.glob(os.path.join(image_dir, "*.jpg")))
print(f"找到 {len(image_paths)} 张图片...")

for img_path in image_paths:
    base_name = os.path.basename(img_path).replace('.jpg', '')
    json_path = os.path.join(pose_dir, f"{base_name}.json")
    
    if not os.path.exists(json_path):
        continue
        
    # 3. 读取机械臂位姿 (从 TF 得到的 base 到 gripper)
    with open(json_path, 'r') as f:
        pose_data = json.load(f)
        
    t = pose_data['translation']
    r = pose_data['rotation']
    t_gripper2base.append([t['x'], t['y'], t['z']])
    
    # 四元数转旋转矩阵
    rot = R.from_quat([r['x'], r['y'], r['z'], r['w']])
    R_gripper2base.append(rot.as_matrix())

    # 4. 计算标定板相对于相机的位姿 (Target to Cam)
    img = cv2.imread(img_path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict)
    
    if ids is not None and len(corners) > 0:
        retval, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
            corners, ids, gray, board, minMarkers=0
        )
        
        if retval >= 8:
            # 提取 3D 点
            board_corners = board.getChessboardCorners()
            objp = board_corners[charuco_ids.flatten()].reshape(-1, 3).astype(np.float32)
            imgp = charuco_corners.reshape(-1, 2).astype(np.float32)
            
            # 使用 solvePnP 求解位姿
            success, rvec, tvec = cv2.solvePnP(objp, imgp, camera_matrix, dist_coeffs)
            if success:
                R_mat, _ = cv2.Rodrigues(rvec)
                R_target2cam.append(R_mat)
                t_target2cam.append(tvec)

# 5. 执行手眼标定 (Eye-to-Hand: 机械臂夹着标定板动，相机固定)
print(f"有效数据对：{len(R_target2cam)} 组")
print("正在计算手眼矩阵...")

# 使用 TSAI 算法
R_cam2base, t_cam2base = cv2.calibrateHandEye(
    R_gripper2base, t_gripper2base, 
    R_target2cam, t_target2cam,
    method=cv2.CALIB_HAND_EYE_TSAI
)

T_cam2base = np.eye(4)
T_cam2base[:3, :3] = R_cam2base
T_cam2base[:3, 3] = t_cam2base.flatten()

print("\n✅ 手眼矩阵 (Cam 到 Base) 计算完成：")
print(np.array2string(T_cam2base, precision=4, suppress_small=True))

np.savetxt("hand_eye_matrix.txt", T_cam2base)
print("结果已保存到 hand_eye_matrix.txt")
