from mcap_recorder import McapRecorder
from schema_pb2 import EpisodeMeta, ImageFrame, JointFrame, PoseFrame


class DataOrganizer:
    """VLA数据组织器，按Protobuf图纸将数据序列化为二进制并调用McapRecorder写入。"""

    # 初始化底层MCAP录制器实例
    def __init__(self, file_path: str):
        self.recorder = McapRecorder(file_path)

    # 打包关节空间状态或动作数据并写入MCAP
    def write_joint(
        self,
        topic: str,
        pos,
        log_time: int,
        publish_time: int,
        vel=(),
        effort=(),
        gripper: float = 0.0,
        sequence: int = 0,
    ):
        msg = JointFrame(pos=pos, vel=vel, effort=effort, gripper=gripper)
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    # 打包末端笛卡尔位姿状态或动作数据并写入MCAP
    def write_pose(
        self,
        topic: str,
        position,
        orientation,
        log_time: int,
        publish_time: int,
        gripper: float = 0.0,
        sequence: int = 0,
    ):
        msg = PoseFrame(
            position=position,
            orientation=orientation,
            gripper=gripper,
        )
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    # 打包相机图像或深度帧数据并写入MCAP
    def write_image(
        self,
        topic: str,
        data: bytes,
        width: int,
        height: int,
        img_format: str,
        log_time: int,
        publish_time: int,
        sequence: int = 0,
    ):
        msg = ImageFrame(
            format=img_format,
            width=width,
            height=height,
            data=data,
        )
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    # 打包单集任务指令与标定元数据并写入MCAP
    def write_meta(
        self,
        task_prompt: str,
        robot_id: str,
        log_time: int,
        publish_time: int,
        urdf: str = "",
        calibration_json: str = "",
        topic: str = "/episode/meta",
    ):
        msg = EpisodeMeta(
            task_prompt=task_prompt,
            robot_id=robot_id,
            urdf=urdf,
            calibration_json=calibration_json,
        )
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
        )

    # 调用底层接口刷盘或封装保存MCAP文件
    def save(self, is_finished: bool):
        self.recorder.save(is_finished)
