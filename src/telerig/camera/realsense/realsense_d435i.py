import numpy as np
import pyrealsense2 as rs

# 设置相机参数
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
CAMERA_FPS = 15


class RealSenseD435i:
    """RealSense D435i相机彩色BGR图像采集接口。"""

    # 初始化配置参数并启动RealSense相机流
    def __init__(self):
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(
            rs.stream.color,
            IMAGE_WIDTH,
            IMAGE_HEIGHT,
            rs.format.bgr8,
            CAMERA_FPS,
        )
        self.pipeline.start(self.config)

    # 抓取并返回单帧彩色BGR图像(numpy数组)
    def image_pub(self):
        frames = self.pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        color_bgr = np.array(color_frame.get_data(), copy=True)
        return color_bgr
