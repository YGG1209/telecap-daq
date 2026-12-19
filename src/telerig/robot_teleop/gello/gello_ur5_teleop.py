import atexit
import pickle
import select
import sys
import time

import numpy as np
from gello.agents.gello_agent import DynamixelRobotConfig
import zmq

from telerig.robot.robotiq import gripper_control
from telerig.robot.ur5.ur_rc import Ur_RC

GELLO_PORT = "/dev/ttyUSB1"             # GELLO串口设备路径
ZMQ_PUB_ADDR = "tcp://127.0.0.1:5555"   # 状态广播ZMQ地址
INIT_SPEED = 0.25                       # 初始对齐moveJ关节速度
INIT_ACCEL = 0.1                        # 初始对齐moveJ关节加速度
GRIPPER_DEADBAND = 2                    # 夹爪指令发送死区阈值(0~255)

GELLO_CONFIG = DynamixelRobotConfig(
    joint_ids=(1, 2, 3, 4, 5, 6),
    joint_offsets=(
        5 * np.pi / 4,
        3 * np.pi / 2,
        2 * np.pi / 2,
        2 * np.pi / 2,
        0 * np.pi / 2,
        3 * np.pi / 2,
    ),
    joint_signs=(1, 1, -1, 1, 1, 1),
    gripper_config=(7, 216, 174),
)


class GelloUR5Teleop:
    """基于GELLO主手与Ur_RC接口的UR5机械臂实时遥操作与状态广播控制器。"""

    # 初始化UR5接口、GELLO手柄、夹爪连接及ZMQ广播端
    def __init__(self):
        self.ur = Ur_RC()
        self.gello = GELLO_CONFIG.make_robot(port=GELLO_PORT)
        self.gripper = gripper_control.connect()
        self.zmq_ctx = zmq.Context()
        self.pub_sock = self.zmq_ctx.socket(zmq.PUB)
        self.pub_sock.setsockopt(zmq.SNDHWM, 1)
        self.pub_sock.bind(ZMQ_PUB_ADDR)
        self.gripper_min = float("inf")
        self.gripper_max = float("-inf")
        self.prev_gripper_cmd = -1
        atexit.register(self.close)

    # 读取GELLO前6轴目标关节角
    def read_gello_joints(self):
        target_q = np.asarray(self.gello.get_joint_state()[:6], dtype=float)
        return target_q

    # 交互式采集GELLO夹爪开合极值完成标定
    def calibrate_gripper(self):
        print("夹爪标定 — 反复捏合张开，完成后按回车")
        while True:
            deg = float(np.rad2deg(self.gello._driver.get_joints()[6]))
            self.gripper_min = min(self.gripper_min, deg)
            self.gripper_max = max(self.gripper_max, deg)
            print(
                f"\r当前: {deg:.1f}° | min: {self.gripper_min:.1f}° | max: {self.gripper_max:.1f}°",
                end="",
            )
            if select.select([sys.stdin], [], [], 0.05)[0]:
                sys.stdin.readline()
                break
        print(f"\n标定完成: min={self.gripper_min:.3f}, max={self.gripper_max:.3f}")

    # 调用ur_c_movej将UR5平滑对齐到GELLO起始姿态
    def align_start_pose(self):
        init_q = self.read_gello_joints()
        print(f"GELLO初始位置: {[f'{q:.2f}' for q in init_q]}")
        self.ur.ur_c_movej(init_q, vel=INIT_SPEED, acc=INIT_ACCEL)
        time.sleep(1.0)

    # 读取GELLO夹爪开合比例并按死区下发夹爪指令
    def step_gripper(self):
        raw_deg = float(np.rad2deg(self.gello._driver.get_joints()[6]))
        ratio = (self.gripper_max - raw_deg) / (self.gripper_max - self.gripper_min)
        ratio = float(np.clip(ratio, 0.0, 1.0))
        cmd = int(ratio * 255)
        if abs(cmd - self.prev_gripper_cmd) >= GRIPPER_DEADBAND:
            gripper_control.move(self.gripper, ratio)
            self.prev_gripper_cmd = cmd
        return ratio

    # 读取UR5实时状态并连同夹爪开合比例通过ZMQ非阻塞广播
    def publish_state(self, gripper_ratio: float):
        actual_q, actual_tcp = self.ur.ur_r()
        payload = {
            "q": actual_q,
            "tcp": actual_tcp,
            "gripper": gripper_ratio,
            "pub_time": time.time_ns(),
        }
        self.pub_sock.send(pickle.dumps(payload))

    # 执行标定、初始对齐并进入实时servoJ遥操与广播循环
    def run(self):
        self.calibrate_gripper()
        self.align_start_pose()
        print("开始遥操")
        while True:
            target_q = self.read_gello_joints()
            self.ur.ur_c_servoj(target_q)
            gripper_ratio = self.step_gripper()
            self.publish_state(gripper_ratio)

    # 断开夹爪、关闭ZMQ并平滑停止释放UR5连接
    def close(self):
        self.pub_sock.close()
        self.zmq_ctx.term()
        gripper_control.disconnect(self.gripper)
        self.ur.close()


# 实例化遥操控制器并启动主程序
def main():
    teleop = GelloUR5Teleop()
    teleop.run()


if __name__ == "__main__":
    main()
