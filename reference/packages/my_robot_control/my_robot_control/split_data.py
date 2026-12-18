import os
import random
import shutil

# 你的原图目录
src_dir = "imagedataset"
# 目标 YOLO 根目录
dst_dir = "datasets/dart"

# 获取所有图片文件
images = [f for f in os.listdir(src_dir) if f.endswith('.jpg')]
random.seed(42) # 固定随机种子，保证每次切分结果一致
random.shuffle(images)

# 按 80% 训练集，20% 验证集划分
split_idx = int(len(images) * 0.8)
train_imgs = images[:split_idx]
val_imgs = images[split_idx:]

def move_files(img_list, subset):
    for img in img_list:
        # 移动图片
        src_img = os.path.join(src_dir, img)
        dst_img = os.path.join(dst_dir, "images", subset, img)
        shutil.move(src_img, dst_img)
        
        # 移动对应的 txt 标签
        txt = img.replace('.jpg', '.txt')
        src_txt = os.path.join(src_dir, txt)
        dst_txt = os.path.join(dst_dir, "labels", subset, txt)
        if os.path.exists(src_txt):
            shutil.move(src_txt, dst_txt)

print(f"开始划分: 训练集 {len(train_imgs)} 张, 验证集 {len(val_imgs)} 张")
move_files(train_imgs, "train")
move_files(val_imgs, "val")
print("划分完成！文件已移动到 datasets/dart 下。")
