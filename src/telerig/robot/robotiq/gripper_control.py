"""Robotiq 2F-85 夹爪控制模块。

统一接口（换夹爪时只需替换本文件实现，保持函数签名不变）:
    connect()           → 创建并连接夹爪
    move(g, ratio)      → ratio: 0.0=张开, 1.0=闭合
    open(g) / close(g)  → 快捷开合
    position(g)         → 当前位置 0~255
    disconnect(g)       → 断开连接
"""


import pyrobotiqgripper as rq

COM_PORT = "/dev/ttyUSB0"
BAUDRATE = 115200
DEVICE_ID = 9


# 创建并激活连接Robotiq夹爪
def connect():
    g = rq.RobotiqGripper(
        com_port=COM_PORT,
        device_id=DEVICE_ID,
        connection_type=rq.GRIPPER_MODE_RTU,
        baudrate=BAUDRATE,
    )
    if not g.isActivated():
        g.activate()
    g.start()
    return g


# 按归一化比例移动夹爪(0.0张开, 1.0闭合)
def move(g, ratio, speed=255, force=70):
    pos = int(ratio * 255)
    g.move(pos, speed=speed, force=force, wait=False, readStatus=False)


# 张开夹爪
def open(g):
    g.open()


# 闭合夹爪
def close(g):
    g.close()


# 读取夹爪当前位置(0~255)
def position(g):
    return g.position()


# 停止并断开夹爪连接
def disconnect(g):
    g.stop()
    g.disconnect()
