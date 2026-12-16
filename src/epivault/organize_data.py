from src.epivault.mcap_recorder import McapRecorder
from schema_pb2 import ArmJointFrame, EpisodeMeta, ImageFrame, PoseFrame


class DataOrganizer:
    def __init__(self, file_path: str):
        self.recorder = McapRecorder(file_path)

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
        log_time: int,
        publish_time: int,
        fps: int = 30,                 # 基准采样帧率
        topic: str = "/episode/meta",
    ):
        msg = EpisodeMeta(
            episode_id=episode_id,
            task_prompt=task_prompt,
            robot_type=robot_type,
            fps=fps,
        )
        self.recorder.write(
            topic=topic,
            data=msg.SerializeToString(),
            log_time=log_time,
            publish_time=publish_time,
        )

    def save(self, is_finished: bool):
        self.recorder.save(is_finished)
