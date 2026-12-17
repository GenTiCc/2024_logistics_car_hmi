# -*- coding: utf-8 -*-
"""
离线自检脚本（不连接任何真实硬件）：
    python protocol_test.py
校验内容：
1. 新协议底盘帧 / 动作帧字节与位域是否符合《数据帧格式说明》
2. 串口收发逻辑：一键启动帧 0x42、动作完成帧 0x01(连续5帧)、底盘流式发送
"""

import time
import types

from Uart import Protocol


def test_protocol_frames():
    # 前进 100，无平移/旋转
    f = Protocol.encode_chassis(forward=100, lateral=0, angle_dps=0)
    assert f == bytes.fromhex("A5 01 19 00 00 00 51 5A"), f.hex(" ")

    # 后退 100，右移 200，逆时针 37.5°/s
    f = Protocol.encode_chassis(forward=-100, lateral=200, angle_dps=-37.5)
    assert f == bytes.fromhex("A5 01 19 32 17 70 10 5A"), f.hex(" ")

    # 低位拼接测试
    f = Protocol.encode_chassis(forward=103, lateral=207, angle_dps=123.4)
    assert f == bytes.fromhex("A5 01 19 33 4D 2F 51 5A"), f.hex(" ")
    df, dl, da = Protocol.decode_chassis(f)
    assert (df, dl, da) == (103, 207, 123.4), (df, dl, da)

    # 限幅
    f = Protocol.encode_chassis(forward=9999, lateral=-9999, angle_dps=9999)
    df, dl, da = Protocol.decode_chassis(f)
    assert (df, dl, da) == (400, -400, 409.5), (df, dl, da)

    # 动作帧
    a = Protocol.encode_action(Protocol.ACT_PICK_TURNTABLE, Protocol.COLOR_BLUE)
    assert a == bytes.fromhex("A5 02 0C 03 5A"), a.hex(" ")

    try:
        Protocol.encode_action(15, 1)
        raise AssertionError("非法动作模式未抛异常")
    except ValueError:
        pass
    print("[PASS] 协议帧编码/解码测试通过")


class FakeSerial:
    """模拟下位机：写入动作帧后回 5 个 0x01，可预先注入 0x42 启动帧"""

    instances = []

    def __init__(self, port, baudrate, timeout=0.01, write_timeout=0.05):
        self.rx = bytearray()
        self.tx = bytearray()
        self.closed = False
        FakeSerial.instances.append(self)

    def write(self, data):
        if self.closed:
            raise OSError("closed")
        self.tx.extend(data)
        if len(data) == 5 and data[0] == 0xA5 and data[1] == 0x02:
            self.rx.extend(bytes([0x01]) * 5)  # 模拟动作完成帧
        return len(data)

    def read(self, n=1):
        time.sleep(0.004)
        if self.rx:
            out = bytes(self.rx[:n])
            del self.rx[:n]
            return out
        return b""

    def close(self):
        self.closed = True


def test_uart_logic():
    import Uart as UartModule
    UartModule.serial = types.SimpleNamespace(Serial=FakeSerial)

    u = UartModule.Uart("FAKE", stream_hz=50)
    fs = FakeSerial.instances[-1]
    try:
        # 一键启动
        fs.rx.extend(bytes([66]) * 5)
        assert u.wait_for_start(timeout=1.0), "未识别启动帧"

        # 定时前进：应发送若干底盘帧，最后为 0 速
        fs.tx.clear()
        u.car_move_forward_mm(100, speed=50)
        # 按 8 字节切帧解析
        assert len(fs.tx) % 8 == 0, f"底盘帧长度异常: {len(fs.tx)}"
        frames = [bytes(fs.tx[i:i + 8]) for i in range(0, len(fs.tx), 8)]
        assert len(frames) >= 2
        assert all(fr[0] == 0xA5 and fr[1] == 1 and fr[7] == 0x5A for fr in frames)
        speeds = [Protocol.decode_chassis(fr)[0] for fr in frames]
        assert max(speeds) > 0 and frames[-1] == Protocol.encode_chassis(0, 0, 0)
        assert speeds[-1] == 0

        # 车身动作：应发送 5 帧动作帧并等到完成
        fs.tx.clear()
        ok = u.send_action(Protocol.ACT_PLACE_GROUND, Protocol.COLOR_GREEN, timeout=1.0)
        assert ok, "未收到动作完成帧"
        action = Protocol.encode_action(Protocol.ACT_PLACE_GROUND, Protocol.COLOR_GREEN)
        assert fs.tx.count(action) == 5, f"动作帧发送次数={fs.tx.count(action)}"
        print("[PASS] 串口收发逻辑测试通过")
    finally:
        u.close()


if __name__ == "__main__":
    test_protocol_frames()
    test_uart_logic()
    print("全部离线自检通过")