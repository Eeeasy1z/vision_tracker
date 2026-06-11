"""
从视频中抽帧并中心裁剪为正方形数据集。

用法:
    python extract_frames.py -i 0.mp4 -o ./dataset/images -r 5 -s 320

参数:
    --input/-i   视频文件路径，支持 * 通配符（如 "./*.mp4"）
    --output/-o  输出目录（默认 ./dataset/images）
    --rate/-r    抽帧频率，每 N 帧取 1 帧（默认 5）
    --size/-s    最终输出1:1图片尺寸（默认 320*320）
"""

import cv2
import argparse
import os
import glob
from pathlib import Path


def center_crop_square(frame, target_size):
    """中心裁切成正方形（以短边为基准）再缩放到 target_size×target_size"""
    h, w = frame.shape[:2]
    side = min(w, h)
    x1 = (w - side) // 2
    y1 = (h - side) // 2
    cropped = frame[y1:y1 + side, x1:x1 + side]
    resized = cv2.resize(cropped, (target_size, target_size),
                         interpolation=cv2.INTER_AREA)
    return resized


def extract_frames(video_path, output_dir, rate, target_size):
    video_name = Path(video_path).stem
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        print(f"[ERR] 无法打开: {video_path}")
        return

    input_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    input_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)

    crop_size = min(input_w, input_h)
    print(f"[INFO] {video_name}: {input_w}×{input_h}, {total} 帧, {fps:.1f} fps")
    print(f"[INFO] 中心裁切 {crop_size}×{crop_size} → resize {target_size}×{target_size}")
    print(f"[INFO] 每 {rate} 帧抽 1 帧")

    os.makedirs(output_dir, exist_ok=True)
    count = 0
    saved = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            break
        if count % rate == 0:
            img = center_crop_square(frame, target_size)
            out_path = os.path.join(output_dir, f"{video_name}_frame{saved:04d}.jpg")
            cv2.imwrite(out_path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
            saved += 1
        count += 1

    cap.release()
    print(f"[DONE] {video_name}: 保存 {saved} 张 → {output_dir}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="从视频抽帧并裁剪为正方形数据集")
    parser.add_argument("-i", "--input", required=True, help="视频路径或通配符")
    parser.add_argument("-o", "--output", default="./dataset/images", help="输出目录（默认 ./dataset/images）")
    parser.add_argument("-r", "--rate", type=int, default=5, help="每 N 帧抽 1 帧（默认 5）")
    parser.add_argument("-s", "--size", type=int, default=320, help="最终图片尺寸（默认 320）")
    args = parser.parse_args()

    files = glob.glob(args.input)
    if not files:
        print(f"[ERR] 找不到文件: {args.input}")
        exit(1)

    for f in files:
        extract_frames(f, args.output, args.rate, args.size)

    print(f"\n✅ 全部完成！图片保存在: {os.path.abspath(args.output)}")
    print(f"   图片尺寸: {args.size}×{args.size}")
    print(f"   接下来在这些图上标注，然后上传 MaixHub 训练即可。")
