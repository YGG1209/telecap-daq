import cv2
import pyzed.sl as sl

# 设置相机参数
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480
CAMERA_FPS = 15


class ZedMini:
    """ZED Mini相机右目BGR图像采集接口。"""

    # 初始化配置参数并打开ZED相机
    def __init__(self):
        self.zed = sl.Camera()
        self.params = sl.InitParameters(
            camera_resolution=sl.RESOLUTION.HD720,
            camera_fps=CAMERA_FPS,
            depth_mode=sl.DEPTH_MODE.NONE,
            coordinate_units=sl.UNIT.METER,
        )
        self.zed.open(self.params)
        self.image_size = sl.Resolution(IMAGE_WIDTH, IMAGE_HEIGHT)
        self.right_image = sl.Mat()

    # 抓取并返回缩放后的单帧右目BGR图像(numpy数组)
    def image_pub(self):
        self.zed.grab()
        self.zed.retrieve_image(
            self.right_image,
            sl.VIEW.RIGHT,
            sl.MEM.CPU,
            self.image_size,
        )
        right_bgr = cv2.cvtColor(self.right_image.get_data(), cv2.COLOR_BGRA2BGR)
        return right_bgr
