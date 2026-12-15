from mcap.writer import Writer


class McapRecorder:
    """最底层MCAP数据录制器，负责二进制消息流写入及文件封装保存。"""

    # 打开目标文件并初始化启动MCAP写入器
    def __init__(self, file_path: str):
        self.stream = open(file_path, "wb")
        self.writer = Writer(self.stream)
        self.writer.start()
        self.channels = {}

    # 将二进制数据按话题与纳秒时间戳写入MCAP
    def write(
        self,
        topic: str,         # 数据通道话题名（如 "/cam/head"）
        data: bytes,        # 待写入的原始二进制字节数据
        log_time: int,      # 主机实际记录该数据的纳秒时间戳
        publish_time: int,  # 传感器或数据源产出该数据的纳秒时间戳
        sequence: int = 0,  # 消息帧递增序号
    ):
        if topic not in self.channels:
            self.channels[topic] = self.writer.register_channel(
                topic=topic,
                message_encoding="raw",
                schema_id=0,
            )
        self.writer.add_message(
            channel_id=self.channels[topic],
            log_time=log_time,
            data=data,
            publish_time=publish_time,
            sequence=sequence,
        )

    # 根据结束标志刷盘或封装索引并关闭保存MCAP文件
    def save(self, is_finished: bool):
        if is_finished:
            self.writer.finish()
            self.stream.close()
        else:
            self.stream.flush()
