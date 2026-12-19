from epivault.mcap_recorder import McapRecorder
from epivault.schema_pb2 import ArmJointFrame, EpisodeMeta, ImageFrame, PoseFrame


class DataOrganizer: 
    """
    VLA数据组织器，按Protobuf编排写入MCAP。
    publish_time: 传感器或数据源实际产出该帧的纳秒时间戳（用于多模态数据对齐）。
    log_time: 采集端接收并记录该帧的纳秒时间戳（用于MCAP索引、时长统计与通信延迟排查）。
    """

    def __init__(self, file_path: str):
        self.recorder = McapRecorder(file_path)
        self.last_log_time = 0

    def write_arm_joint(
        self,
        topic: str,
        pos,                   # 关节角列表
        log_time: int,
        publish_time: int,
        gripper: float = 0.0,  # 夹爪开合数据
        sequence: int = 0,
    ):
        msg = ArmJointFrame(pos=pos, gripper=gripper)
        self.last_log_time = log_time
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    def write_arm_pose(
        self,
        topic: str,
        position,              # 末端位置 [x, y, z]
        orientation,           # 末端姿态四元数 [x, y, z, w]
        log_time: int,
        publish_time: int,
        gripper: float = 0.0,  # 夹爪开合数据
        sequence: int = 0,
    ):
        msg = PoseFrame(
            position=position,
            orientation=orientation,
            gripper=gripper,
        )
        self.last_log_time = log_time
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    def write_cam_image(
        self,
        topic: str,
        data: bytes,        # 图像二进制数据
        width: int,         # 图像宽度
        height: int,        # 图像高度
        img_format: str,    # 图像编码格式（如 "jpeg"）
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
        self.last_log_time = log_time
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
            sequence=sequence,
        )

    def write_robot_meta(
        self,
        episode_id: str,               # 单集编号标识
        task_prompt: str,              # 自然语言任务指令
        robot_type: str,               # 机器人型号
        topic: str = "/episode/meta",
    ):
        msg = EpisodeMeta(
            episode_id=episode_id,
            task_prompt=task_prompt,
            robot_type=robot_type,
        )
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=self.last_log_time,
            publish_time=self.last_log_time,
        )

    def save(self, is_finished: bool):
        self.recorder.save(is_finished)
