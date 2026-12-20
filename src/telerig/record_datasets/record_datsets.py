import atexit
import os
from pathlib import Path
import pickle
import select
import sys
import termios
import threading
import time
import tty

import cv2
import numpy as np
from omegaconf import OmegaConf
import zmq

from epivault.organize_data import DataOrganizer
from telerig.camera.realsense.realsense_d435i import RealSenseD435i
from telerig.camera.zed.zed_mini import ZedMini

CONFIG_PATH = Path(__file__).resolve().parent / "record.yaml"


class BaseRecorder:
    """通用数据集采集基类，封装免回车单键状态机、双缓冲内存暂存与后台多线程落盘。"""

    # 初始化配置、保存目录、双缓冲状态机与终端单键监听模式
    def __init__(self, cfg):
        self.cfg = cfg
        self.save_dir = Path(cfg.save_dir)
        self.save_dir.mkdir(parents=True, exist_ok=True)
        self.state = "idle"
        self.can_early_exit = False
        self.completed_count = 0
        self.current_frames = []
        self.locked_episode = ()
        self.writer_threads = []

        self.stdin_fd = sys.stdin.fileno()
        self.old_term_attr = termios.tcgetattr(self.stdin_fd)
        tty.setcbreak(self.stdin_fd)
        atexit.register(
            termios.tcsetattr,
            self.stdin_fd,
            termios.TCSADRAIN,
            self.old_term_attr,
        )

    # 非阻塞读取单个终端按键字符
    def poll_key(self) -> str:
        if select.select([self.stdin_fd], [], [], 0.0)[0]:
            return os.read(self.stdin_fd, 1).decode("utf-8", errors="ignore")
        return ""

    # 在后台线程中创建MCAP文件并逐帧写入整集数据与元数据
    def write_episode_worker(self, ep_idx: int, frames: list):
        file_path = str(self.save_dir / f"episode_{ep_idx:06d}.mcap")
        org = DataOrganizer(file_path)

        for seq, frame in enumerate(frames):
            self.write_frame(org, frame, seq)

        org.write_robot_meta(
            episode_id=str(ep_idx),
            task_prompt=self.cfg.task_prompt,
            robot_type=self.cfg.robot_type,
            topic=self.cfg.topics.meta,
        )
        org.save(True)
        print(f"\n[落盘完成] 第 {ep_idx} 集已保存至 {file_path}")

    # 启动后台线程将内存中暂存的上一集数据异步写入磁盘
    def flush_locked_async(self):
        if not self.locked_episode:
            return
        ep_idx, frames = self.locked_episode
        self.locked_episode = ()
        thread = threading.Thread(
            target=self.write_episode_worker,
            args=(ep_idx, frames),
        )
        thread.start()
        self.writer_threads.append(thread)

    # 处理 s / Enter / d / e 按键状态流转，返回True代表采集结束退出
    def handle_key(self, key: str) -> bool:
        total = int(self.cfg.num_episodes)

        if key == "s" and self.state == "idle":
            self.current_frames = []
            self.state = "recording"
            self.can_early_exit = False
            print(
                f"\n[开始录制] 第 {self.completed_count + 1}/{total} 集 (Enter:结束本集暂存 | d:放弃重录)"
            )

        elif key in ("\n", "\r") and self.state == "recording":
            self.flush_locked_async()
            self.completed_count += 1
            self.locked_episode = (self.completed_count, self.current_frames)
            self.current_frames = []
            self.can_early_exit = True
            if self.completed_count >= total:
                self.state = "wait_final_enter"
                print(
                    f"\n[已达计划集数] 第 {self.completed_count}/{total} 集已暂存，请按下 Enter 结束录制"
                )
            else:
                self.state = "idle"
                print(
                    f"\n[暂存上锁] 第 {self.completed_count}/{total} 集已锁入内存 (s:录下一集 | d:删除本集 | e:提前结束)"
                )

        elif key == "d":
            if self.state == "recording":
                self.current_frames = []
                self.state = "idle"
                self.can_early_exit = self.completed_count > 0
                print(
                    f"\n[已放弃] 当前未完成录制已清空 (s:重新录制第 {self.completed_count + 1}/{total} 集)"
                )
            elif self.locked_episode and self.state in ("idle", "wait_final_enter"):
                self.locked_episode = ()
                deleted_idx = self.completed_count
                self.completed_count -= 1
                self.state = "idle"
                self.can_early_exit = self.completed_count > 0
                print(
                    f"\n[已删除] 第 {deleted_idx} 集暂存数据已清空 (s:重新录制第 {self.completed_count + 1}/{total} 集)"
                )

        elif key == "e" and self.state == "idle" and self.can_early_exit:
            self.state = "wait_final_enter"
            print(
                f"\n[提前结束] 已完成 {self.completed_count} 集，请按下 Enter 保存所有数据并退出"
            )

        elif key in ("\n", "\r") and self.state == "wait_final_enter":
            self.flush_locked_async()
            for thread in self.writer_threads:
                thread.join()
            print(f"\n[采集结束] 全部数据已落盘（共 {self.completed_count} 集）")
            return True

        return False

    # 运行通用的设备预热、实时采样、按键交互与资源释放主循环
    def run(self):
        self.setup_devices()
        print(f"设备预热就绪，计划采集 {self.cfg.num_episodes} 集 (按 s 开始录制第 1 集)")

        while True:
            frame = self.read_frame()
            key = self.poll_key()
            if key and self.handle_key(key):
                break
            if self.state == "recording":
                self.current_frames.append(frame)

        self.close_devices()


class ur5_robotiq_gello_zedmini_realsensed435i(BaseRecorder):
    """UR5+Robotiq+GELLO+ZED Mini(腕部)+RealSense D435i(顶部)采集子类。"""

    # 初始化双相机与ZMQ订阅端并读取舍弃首帧完成设备预热
    def setup_devices(self):
        self.wrist_cam = ZedMini()
        self.top_cam = RealSenseD435i()

        self.zmq_ctx = zmq.Context()
        self.sub_sock = self.zmq_ctx.socket(zmq.SUB)
        self.sub_sock.setsockopt(zmq.RCVHWM, 5)
        self.sub_sock.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub_sock.connect(self.cfg.zmq_addr)

        self.wrist_cam.image_pub()
        self.top_cam.image_pub()
        self.latest_arm = pickle.loads(self.sub_sock.recv())

    # 采集双相机图像与最新UR5/夹爪状态数据
    def read_frame(self):
        wrist_bgr = self.wrist_cam.image_pub()
        wrist_pub_time = time.time_ns()
        top_bgr = self.top_cam.image_pub()
        top_pub_time = time.time_ns()
        while self.sub_sock.poll(0):
            self.latest_arm = pickle.loads(self.sub_sock.recv())
        log_time = time.time_ns()
        return wrist_bgr, wrist_pub_time, top_bgr, top_pub_time, self.latest_arm, log_time

    # 将双相机图像、UR5关节角及转换后的四元数位姿写入DataOrganizer
    def write_frame(self, org: DataOrganizer, frame, seq: int):
        wrist_bgr, wrist_pub_time, top_bgr, top_pub_time, arm_data, log_time = frame
        topics = self.cfg.topics

        _, wrist_jpg = cv2.imencode(".jpg", wrist_bgr)
        wrist_h, wrist_w = wrist_bgr.shape[:2]
        org.write_cam_image(
            topic=topics.wrist_cam,
            data=wrist_jpg.tobytes(),
            width=wrist_w,
            height=wrist_h,
            img_format="jpeg",
            log_time=log_time,
            publish_time=wrist_pub_time,
            sequence=seq,
        )

        _, top_jpg = cv2.imencode(".jpg", top_bgr)
        top_h, top_w = top_bgr.shape[:2]
        org.write_cam_image(
            topic=topics.top_cam,
            data=top_jpg.tobytes(),
            width=top_w,
            height=top_h,
            img_format="jpeg",
            log_time=log_time,
            publish_time=top_pub_time,
            sequence=seq,
        )

        tcp = arm_data["tcp"]
        angle = float(np.linalg.norm(tcp[3:]))
        if angle > 1e-8:
            scale = float(np.sin(0.5 * angle)) / angle
            quat = [
                tcp[3] * scale,
                tcp[4] * scale,
                tcp[5] * scale,
                float(np.cos(0.5 * angle)),
            ]
        else:
            quat = [0.0, 0.0, 0.0, 1.0]

        gripper = float(arm_data["gripper"])
        arm_pub_time = int(arm_data["pub_time"])

        org.write_arm_joint(
            topic=topics.arm_joint,
            pos=arm_data["q"],
            log_time=log_time,
            publish_time=arm_pub_time,
            gripper=gripper,
            sequence=seq,
        )
        org.write_arm_pose(
            topic=topics.arm_pose,
            position=tcp[:3],
            orientation=quat,
            log_time=log_time,
            publish_time=arm_pub_time,
            gripper=gripper,
            sequence=seq,
        )

    # 关闭双相机与ZMQ订阅连接
    def close_devices(self):
        self.wrist_cam.zed.close()
        self.top_cam.pipeline.stop()
        self.sub_sock.close()
        self.zmq_ctx.term()


# 读取record.yaml并根据设备组合配置自动实例化对应采集子类运行
def main():
    cfg = OmegaConf.load(CONFIG_PATH)
    recorder_name = (
        f"{cfg.robot}_{cfg.gripper}_{cfg.teleop}_{cfg.wrist_cam}_{cfg.top_cam}"
    )
    recorder = globals()[recorder_name](cfg)
    recorder.run()


if __name__ == "__main__":
    main()
