# -*- coding: utf-8 -*-
"""串口/协议联调测试：底盘移动 + 旋转 + 动作帧"""

from Uart import Uart, Protocol


if __name__ == "__main__":
    u = Uart("/dev/ttyUSB0")
    try:
        # 1) 短距离移动测试
        u.car_move_forward_cm(10)
        u.car_move_translate_mm(50)
        u.car_move_revolve(90)
        # 2) 车身动作测试（需下位机回复 0x01）
        u.send_action(Protocol.ACT_PICK_TURNTABLE, Protocol.COLOR_RED)
    finally:
        u.close()