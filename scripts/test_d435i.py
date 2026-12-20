from pathlib import Path

import cv2

from telerig.camera.realsense.realsense_d435i import RealSenseD435i

SAVE_DIR = Path("/home/ygg/ygg_ws/telecap-daq/scripts/img")  # 图像保存目录
WARMUP_FRAMES = 45                                           # 自动曝光与白平衡预热丢帧数


# 从RealSense D435i截取一帧640x480彩色图像并保存
def main():
    SAVE_DIR.mkdir(parents=True, exist_ok=True)
    cam = RealSenseD435i()
    for _ in range(WARMUP_FRAMES):
        cam.image_pub()
    img = cam.image_pub()
    cam.pipeline.stop()

    save_path = SAVE_DIR / "realsense_d435i.jpg"
    cv2.imwrite(str(save_path), img)
    print(f"已保存图像: {save_path}, 尺寸: {img.shape}")


if __name__ == "__main__":
    main()
