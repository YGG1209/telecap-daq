import numpy as np
import rtde_control
import rtde_receive

ROBOT_IP = "192.168.100.2"  # UR5机械臂IP地址
HZ = 125                   # 控制循环频率
DT = 1.0 / HZ              # 单步控制周期
MAX_VEL = 1.0              # 最大角速度（大跟手快但猛，小平缓更安全）
MAX_STEP = MAX_VEL * DT    # 单步最大步长（大单步跨度大，小过渡更柔和）
MAX_LAG = 0.25             # 最大跟随偏差（大允许滞后多，小受阻防弹射更严）
JOINT_LIMIT_MIN = np.array([-6.283, -6.283, -3.14, -6.283, -6.283, -6.283])  # 6轴角度下限（大可转范围宽，小行程限制严）
JOINT_LIMIT_MAX = np.array([6.283, 6.283, 3.14, 6.283, 6.283, 6.283])        # 6轴角度上限（大可转范围宽，小行程限制严）
LOOKAHEAD_TIME = 0.15      # 前瞻平滑时间（大平顺但滞后，小跟手但易抖）
GAIN = 200                 # 跟随比例增益（大刚硬易震荡，小柔顺但略滞后）
MOVEJ_VEL = 0.5            # moveJ关节速度（大移动快，小移动慢更安全）
MOVEJ_ACC = 0.5            # moveJ关节加速度（大启停急，小启停柔和）


class Ur_RC:
    """UR5机械臂RTDE状态读取与限幅伺服控制接口。"""

    # 初始化RTDE读写连接并记录当前初始关节角
    def __init__(self):
        self.rtde_r = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
        self.rtde_c = rtde_control.RTDEControlInterface(ROBOT_IP)
        self.cmd_q = np.asarray(self.rtde_r.getActualQ(), dtype=float)

    # 对目标6关节角做行程、速度与跟随误差限幅后下发servoJ控制
    def ur_c_servoj(self, target_q):
        t_start = self.rtde_c.initPeriod()
        target = np.clip(np.asarray(target_q, dtype=float), JOINT_LIMIT_MIN, JOINT_LIMIT_MAX)
        delta = target - self.cmd_q
        max_delta = np.abs(delta).max()
        if max_delta > MAX_STEP:
            delta = delta * (MAX_STEP / max_delta)
        actual_q = np.asarray(self.rtde_r.getActualQ(), dtype=float)
        self.cmd_q = np.clip(self.cmd_q + delta, actual_q - MAX_LAG, actual_q + MAX_LAG)
        self.rtde_c.servoJ(self.cmd_q.tolist(), 0.5, 0.5, DT, LOOKAHEAD_TIME, GAIN)
        self.rtde_c.waitPeriod(t_start)

    # 对目标6关节角做软限位后执行moveJ点到点运动并同步当前指令角
    def ur_c_movej(self, target_q, vel: float = MOVEJ_VEL, acc: float = MOVEJ_ACC):
        target = np.clip(np.asarray(target_q, dtype=float), JOINT_LIMIT_MIN, JOINT_LIMIT_MAX)
        self.rtde_c.moveJ(target.tolist(), vel, acc)
        self.cmd_q = np.asarray(self.rtde_r.getActualQ(), dtype=float)

    # 单次读取当前6关节实际角度与末端TCP位姿
    def ur_r(self):
        actual_q = self.rtde_r.getActualQ()
        actual_tcp = self.rtde_r.getActualTCPPose()
        return actual_q, actual_tcp

    # 平滑停止伺服并释放RTDE连接
    def close(self):
        self.rtde_c.servoStop()
        self.rtde_c.stopScript()
        self.rtde_c.disconnect()
        self.rtde_r.disconnect()
