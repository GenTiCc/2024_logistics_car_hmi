# -*- coding: utf-8 -*-
"""
上位机串口通信模块（严格按《数据帧格式说明》实现）

新协议要点：
1. 底盘移动控制模式（8 字节，文档正文“7字节/8字节”不一致，以表格 Byte0~Byte7 为准）：
   Byte0  0xA5 包头
   Byte1  0x01 模式
   Byte2  前后速度高 8 位（10-bit 速度值，向前为正）
   Byte3  左右速度高 8 位（10-bit 速度值，向右为正）
   Byte4  角度速度值高 8 位（12-bit，角度值*10，顺时针为正）
   Byte5  bit1-2 前后速度低 2 位 | bit3-4 左右速度低 2 位 | bit5-8 角度值低 4 位
   Byte6  bit7-6 前后方向(2bit, 正为1/负为0) | bit5-4 左右方向 | bit3-0 角度方向
   Byte7  0x5A 包尾
   底盘模式需要上位机持续发送数据流，下位机不回复。

2. 车身动作控制模式（5 字节）：
   Byte0 0xA5 | Byte1 0x02 | Byte2 动作模式(11/12/13/14) | Byte3 物料颜色(1红/2绿/3蓝) | Byte4 0x5A
   每条指令间隔 5~10ms 重复发送 5 次；下位机动作完成后回复 0x01（连续 5 帧，间隔 5ms）。

3. 一键启动：下位机 C 板 KEY 按下后向上位机发送 66（0x42），连续 5 帧。

4. 速度单位标定：
   文档给出“速度 200 减速距离约 20cm、速度 100 约 5cm、速度 10 忽略不计”，
   对应 1 个速度单位 ≈ 1cm/s = 10mm/s，减速度 ≈ 10m/s² = 10000mm/s²。
   若实测有偏差，只需调整 SPEED_UNIT_MMPS / DECEL_MMPS2 两个常量。
"""

import math
import threading
import time

import serial


class Protocol:
    """数据帧编解码（纯函数，方便离线测试）"""

    HEADER = 0xA5
    TAIL = 0x5A
    MODE_CHASSIS = 0x01
    MODE_ACTION = 0x02
    ACK_DONE = 0x01       # 动作完成帧内容
    CMD_START = 66        # 0x42，一键启动帧内容

    # 车身动作模式
    ACT_PICK_GROUND = 11      # 从地面抓取物料
    ACT_PICK_TURNTABLE = 12   # 从转盘上抓取物料
    ACT_PLACE_GROUND = 13     # 放置物料到地面
    ACT_STACK = 14            # 堆叠物料

    # 物料颜色编码
    COLOR_RED = 1
    COLOR_GREEN = 2
    COLOR_BLUE = 3

    MAX_LINEAR_SPEED = 400    # 文档建议范围 0~400
    MAX_ANGLE10 = 4095        # 12bit，最大 409.5°/s

    @staticmethod
    def _split_linear(value, max_speed):
        """把带符号速度拆为 (高8位, 低2位, 方向位)"""
        v = float(value)
        sign = 1 if v >= 0 else 0
        mag = int(round(abs(v)))
        mag = max(0, min(mag, int(max_speed)))
        return (mag >> 2) & 0xFF, mag & 0x03, sign

    @classmethod
    def encode_chassis(cls, forward=0, lateral=0, angle_dps=0.0, max_speed=None):
        """
        编码底盘移动控制帧（8 字节）
        :param forward: 前后速度值，向前为正，向后为负（1 单位≈1cm/s）
        :param lateral: 左右速度值，向右为正，向左为负
        :param angle_dps: 角度速度，顺时针为正，单位 °/s（内部×10 写入 12bit）
        """
        if max_speed is None:
            max_speed = cls.MAX_LINEAR_SPEED

        f_hi, f_lo, f_sign = cls._split_linear(forward, max_speed)
        l_hi, l_lo, l_sign = cls._split_linear(lateral, max_speed)

        ang10 = int(round(abs(float(angle_dps)) * 10.0))
        ang10 = max(0, min(ang10, cls.MAX_ANGLE10))
        a_sign = 1 if angle_dps >= 0 else 0
        a_hi = (ang10 >> 4) & 0xFF
        a_lo = ang10 & 0x0F

        byte5 = (f_lo & 0x03) | ((l_lo & 0x03) << 2) | ((a_lo & 0x0F) << 4)
        byte6 = (f_sign << 6) | (l_sign << 4) | a_sign

        return bytes((
            cls.HEADER, cls.MODE_CHASSIS,
            f_hi, l_hi, a_hi,
            byte5, byte6,
            cls.TAIL,
        ))

    @classmethod
    def encode_action(cls, action_mode, color):
        """编码车身动作控制帧（5 字节）"""
        if action_mode not in (cls.ACT_PICK_GROUND, cls.ACT_PICK_TURNTABLE,
                               cls.ACT_PLACE_GROUND, cls.ACT_STACK):
            raise ValueError(f"非法动作模式: {action_mode}")
        if color not in (cls.COLOR_RED, cls.COLOR_GREEN, cls.COLOR_BLUE):
            raise ValueError(f"非法物料颜色: {color}")
        return bytes((cls.HEADER, cls.MODE_ACTION, int(action_mode), int(color), cls.TAIL))

    @classmethod
    def decode_chassis(cls, frame):
        """解码底盘帧（仅用于自检/调试）"""
        if len(frame) != 8 or frame[0] != cls.HEADER or frame[-1] != cls.TAIL:
            raise ValueError("帧格式错误")
        f_hi, l_hi, a_hi = frame[2], frame[3], frame[4]
        b5, b6 = frame[5], frame[6]
        f_mag = (f_hi << 2) | (b5 & 0x03)
        l_mag = (l_hi << 2) | ((b5 >> 2) & 0x03)
        a_mag = (a_hi << 4) | ((b5 >> 4) & 0x0F)
        f_sign = 1 if (b6 >> 6) & 0x03 else -1
        l_sign = 1 if (b6 >> 4) & 0x03 else -1
        a_sign = 1 if (b6 & 0x0F) else -1
        return f_sign * f_mag, l_sign * l_mag, a_sign * a_mag / 10.0


class Uart:
    # ---------- 运动标定参数（场地实测后可微调） ----------
    SPEED_UNIT_MMPS = 10.0        # 协议速度 1 对应 10 mm/s（由文档减速距离反推）
    DECEL_MMPS2 = 10000.0         # 减速/刹车减速度 10 m/s²
    DEFAULT_MOVE_SPEED = 150      # 长距离默认速度值（1.5 m/s）
    FINE_MOVE_SPEED = 25          # 视觉精调默认速度值（0.25 m/s）
    MIN_SPEED_UNIT = 1            # 最小速度值
    MAX_ROT_SPEED_DPS = 120.0     # 最大旋转角速度 °/s
    ROT_DECEL_DPS2 = 400.0        # 旋转刹减速度 °/s²（保守取值）
    STOP_SETTLE_S = 0.12          # 停稳后的保持时间
    FRAME_PERIOD_S = 0.02         # 运动时底盘帧发送周期（50Hz）
    MIN_MOVE_MM = 0.8             # 小于该距离不动作
    MIN_PULSE_S = 0.04            # 最短速度脉冲时间，避免短距离指令被下位机漏掉

    # ---------- 车身动作帧参数 ----------
    ACTION_REPEAT = 5
    ACTION_REPEAT_INTERVAL = 0.008   # 5~10ms
    ACTION_ACK_DRAIN_S = 0.035       # 收到完成帧后等待剩余重复帧到达
    ACTION_TIMEOUT_S = 10.0

    def __init__(self, com="/dev/ttyUSB0", baudrate=115200, stream_hz=50, auto_stream=True):
        self.com = com
        self._serial = serial.Serial(com, baudrate, timeout=0.01, write_timeout=0.05)
        print(f"[Uart] 串口已打开: {com} @ {baudrate}")

        self._io_lock = threading.RLock()
        self._rx_cond = threading.Condition()
        self._rx_buf = bytearray()

        self._closed = False
        self._action_busy = False
        self._manual_tx = False          # 定时运动期间由运动函数自己定时发帧
        self._stream_enabled = bool(auto_stream)
        self._velocity = (0, 0, 0.0)     # (前后, 左右, 角度°/s)
        self._stream_period = 1.0 / max(1, int(stream_hz))

        self._rx_thread = threading.Thread(target=self._rx_loop, name="Uart-RX", daemon=True)
        self._tx_thread = threading.Thread(target=self._tx_loop, name="Uart-TX", daemon=True)
        self._rx_thread.start()
        self._tx_thread.start()

    # ================= 基础收发 =================
    def _write(self, data: bytes) -> bool:
        with self._io_lock:
            if self._closed:
                return False
            try:
                self._serial.write(data)
                return True
            except Exception as e:
                print(f"[Uart] 串口写入失败: {e}")
                return False

    def _rx_loop(self):
        while not self._closed:
            try:
                data = self._serial.read(64)
            except Exception as e:
                if not self._closed:
                    print(f"[Uart] 串口读取异常: {e}")
                    time.sleep(0.05)
                continue
            if data:
                with self._rx_cond:
                    # 防止异常情况下缓冲区无限增长
                    if len(self._rx_buf) > 4096:
                        del self._rx_buf[:-1024]
                    self._rx_buf.extend(data)
                    self._rx_cond.notify_all()

    def _tx_loop(self):
        next_t = time.perf_counter()
        while not self._closed:
            if self._stream_enabled:
                with self._io_lock:
                    if not self._action_busy and not self._manual_tx and not self._closed:
                        frame = Protocol.encode_chassis(*self._velocity)
                        try:
                            self._serial.write(frame)
                        except Exception as e:
                            print(f"[Uart] 底盘帧发送失败: {e}")
            next_t += self._stream_period
            sleep_t = next_t - time.perf_counter()
            if sleep_t < 0:
                next_t = time.perf_counter()
                sleep_t = 0
            time.sleep(sleep_t)

    def clear_rx(self):
        with self._rx_cond:
            self._rx_buf.clear()

    def wait_for_byte(self, target, timeout=None):
        """在接收缓冲区中等待一字节目标值（忽略其它字节）"""
        target = int(target) & 0xFF
        deadline = None if timeout is None else time.perf_counter() + timeout
        with self._rx_cond:
            while True:
                idx = self._rx_buf.find(bytes((target,)))
                if idx >= 0:
                    del self._rx_buf[:idx + 1]
                    return True
                if deadline is not None:
                    remain = deadline - time.perf_counter()
                    if remain <= 0:
                        return False
                    self._rx_cond.wait(remain)
                else:
                    self._rx_cond.wait(0.1)

    def _drain_rx(self, settle=0.03):
        """等待一段短时间内可能连续到达的重复帧并清空"""
        if settle > 0:
            time.sleep(settle)
        self.clear_rx()

    def wait_for_start(self, timeout=None):
        """等待下位机一键启动帧 66(0x42)"""
        print("[Uart] 等待一键启动（KEY -> 0x42）...")
        start = time.perf_counter()
        while not self._closed:
            if self.wait_for_byte(Protocol.CMD_START, 0.1):
                self._drain_rx(0.035)
                print(f"[Uart] 收到启动信号（等待 {time.perf_counter() - start:.2f}s）")
                return True
            if timeout is not None and time.perf_counter() - start >= timeout:
                print("[Uart] 等待启动超时")
                return False
        return False

    # ================= 底盘控制 =================
    def set_velocity(self, forward=0, lateral=0, angle_dps=0.0):
        """设置底盘速度（后台线程按 50Hz 持续发送）"""
        with self._io_lock:
            self._velocity = (forward, lateral, angle_dps)

    def enable_stream(self, enable=True):
        with self._io_lock:
            self._stream_enabled = bool(enable)

    def stop(self, settle=None):
        """发送零速并等待车体停稳"""
        self.set_velocity(0, 0, 0.0)
        time.sleep(self.STOP_SETTLE_S if settle is None else settle)

    def _send_chassis_frame(self, forward, lateral, angle_dps):
        self._write(Protocol.encode_chassis(forward, lateral, angle_dps))

    def _begin_manual_tx(self):
        with self._io_lock:
            self._manual_tx = True

    def _end_manual_tx(self):
        with self._io_lock:
            self._velocity = (0, 0, 0.0)
            self._manual_tx = False

    def _run_axis_motion(self, dist_mm, speed, axis):
        """
        轴向定时运动：匀速段 + 滑行段（按文档“发0后仍有减速距离”建模）
        axis: 0=前后 1=左右
        """
        d = float(dist_mm)
        if abs(d) < self.MIN_MOVE_MM:
            return
        sign = 1.0 if d > 0 else -1.0
        d = abs(d)

        speed = self.DEFAULT_MOVE_SPEED if speed is None else speed
        vmax_mm = max(self.MIN_SPEED_UNIT, float(speed)) * self.SPEED_UNIT_MMPS
        decel = self.DECEL_MMPS2

        # 限制峰值速度，使刹车距离不超过总距离一半（短距离自动降速）
        v = min(vmax_mm, math.sqrt(max(decel * d, 1e-6)))
        # 同时保证脉冲时间不短于 MIN_PULSE_S（短距离进一步降速）
        v = min(v, max(d / self.MIN_PULSE_S, self.MIN_SPEED_UNIT * self.SPEED_UNIT_MMPS))
        v = max(v, self.MIN_SPEED_UNIT * self.SPEED_UNIT_MMPS)
        brake_mm = v * v / (2.0 * decel)
        drive_mm = max(0.0, d - brake_mm)
        drive_t = drive_mm / v if drive_mm > 0 else 0.0
        brake_t = v / decel
        v_unit = sign * v / self.SPEED_UNIT_MMPS

        self._begin_manual_tx()
        try:
            t0 = time.perf_counter()
            next_send = t0
            # 匀速段：按 50Hz 持续发送当前速度帧
            while True:
                now = time.perf_counter()
                if now - t0 >= drive_t:
                    break
                if now >= next_send:
                    if axis == 0:
                        self._send_chassis_frame(v_unit, 0, 0.0)
                    else:
                        self._send_chassis_frame(0, v_unit, 0.0)
                    next_send = now + self.FRAME_PERIOD_S
                remain = drive_t - (time.perf_counter() - t0)
                if remain > 0:
                    time.sleep(min(0.004, remain))

            # 发停止帧，等待滑行结束
            self._send_chassis_frame(0, 0, 0.0)
            end_t = time.perf_counter() + brake_t + self.STOP_SETTLE_S
            while time.perf_counter() < end_t:
                # 保持零速数据流
                time.sleep(min(self.FRAME_PERIOD_S, max(0.0, end_t - time.perf_counter())))
                if time.perf_counter() < end_t - 0.003:
                    self._send_chassis_frame(0, 0, 0.0)
        finally:
            self._end_manual_tx()

    def move_forward_mm(self, mm, speed=None, wait=True):
        """前后移动，向前为正（mm）"""
        print(f"[Uart] 前后移动 {mm}mm (speed={speed})")
        self._run_axis_motion(mm, speed, axis=0)

    def move_translate_mm(self, mm, speed=None, wait=True):
        """左右平移，向右为正（mm）"""
        print(f"[Uart] 左右平移 {mm}mm (speed={speed})")
        self._run_axis_motion(mm, speed, axis=1)

    def move_forward_cm(self, cm, speed=None, wait=True):
        self.move_forward_mm(cm * 10.0, speed=speed, wait=wait)

    def move_translate_cm(self, cm, speed=None, wait=True):
        self.move_translate_mm(cm * 10.0, speed=speed, wait=wait)

    # 兼容旧 Car.py 的命名
    def car_move_forward_cm(self, x, speed=None, wait=True):
        self.move_forward_cm(x, speed=speed, wait=wait)

    def car_move_forward_mm(self, x, speed=None, wait=True):
        self.move_forward_mm(x, speed=speed, wait=wait)

    def car_move_translate_cm(self, x, speed=None, wait=True):
        self.move_translate_cm(x, speed=speed, wait=wait)

    def car_move_translate_mm(self, x, speed=None, wait=True):
        self.move_translate_mm(x, speed=speed, wait=wait)

    def car_move_revolve(self, deg, speed_dps=None, wait=True):
        """
        原地旋转，顺时针为正（°）
        角度通道按文档为“角度值*10”的 12bit 数据，作为角速度持续发送。
        """
        d = float(deg)
        if abs(d) < 0.5:
            return
        print(f"[Uart] 旋转 {deg}° (顺时针为正)")
        sign = 1.0 if d > 0 else -1.0
        d = abs(d)
        wmax = self.MAX_ROT_SPEED_DPS if speed_dps is None else abs(float(speed_dps))
        decel = self.ROT_DECEL_DPS2
        w = max(1.0, min(wmax, math.sqrt(max(decel * d, 1e-6))))
        brake_deg = w * w / (2.0 * decel)
        drive_deg = max(0.0, d - brake_deg)
        drive_t = drive_deg / w if drive_deg > 0 else 0.0
        brake_t = w / decel

        self._begin_manual_tx()
        try:
            t0 = time.perf_counter()
            next_send = t0
            while True:
                now = time.perf_counter()
                if now - t0 >= drive_t:
                    break
                if now >= next_send:
                    self._send_chassis_frame(0, 0, sign * w)
                    next_send = now + self.FRAME_PERIOD_S
                remain = drive_t - (time.perf_counter() - t0)
                if remain > 0:
                    time.sleep(min(0.004, remain))
            self._send_chassis_frame(0, 0, 0.0)
            end_t = time.perf_counter() + brake_t + self.STOP_SETTLE_S
            while time.perf_counter() < end_t:
                time.sleep(min(self.FRAME_PERIOD_S, max(0.0, end_t - time.perf_counter())))
                if time.perf_counter() < end_t - 0.003:
                    self._send_chassis_frame(0, 0, 0.0)
        finally:
            self._end_manual_tx()

    # ================= 车身动作 =================
    def send_action(self, action_mode, color, timeout=None):
        """
        发送车身动作指令：重复 5 帧（间隔 8ms），然后等待完成帧 0x01。
        动作期间暂停底盘数据流（下位机动作模式下底盘锁死）。
        """
        frame = Protocol.encode_action(action_mode, color)
        timeout = self.ACTION_TIMEOUT_S if timeout is None else timeout
        print(f"[Uart] 车身动作 mode={action_mode} color={color}")

        with self._io_lock:
            self._action_busy = True
            self._velocity = (0, 0, 0.0)
        try:
            # 先发几帧零速底盘帧，确保车体停稳
            for _ in range(3):
                self._write(Protocol.encode_chassis(0, 0, 0.0))
                time.sleep(0.005)
            # 清掉可能残留的上一动作完成帧
            self.clear_rx()
            for i in range(self.ACTION_REPEAT):
                self._write(frame)
                if i < self.ACTION_REPEAT - 1:
                    time.sleep(self.ACTION_REPEAT_INTERVAL)

            ok = self.wait_for_byte(Protocol.ACK_DONE, timeout)
            if ok:
                self._drain_rx(self.ACTION_ACK_DRAIN_S)
                print("[Uart] 动作完成（收到 0x01）")
            else:
                print(f"[Uart] 等待动作完成帧超时（>{timeout}s）")
            return ok
        finally:
            with self._io_lock:
                self._velocity = (0, 0, 0.0)
                self._action_busy = False

    # 语义化封装
    def arm_pick_ground(self, color, timeout=None):
        return self.send_action(Protocol.ACT_PICK_GROUND, color, timeout)

    def arm_pick_turntable(self, color, timeout=None):
        return self.send_action(Protocol.ACT_PICK_TURNTABLE, color, timeout)

    def arm_place_ground(self, color, timeout=None):
        return self.send_action(Protocol.ACT_PLACE_GROUND, color, timeout)

    def arm_stack(self, color, timeout=None):
        return self.send_action(Protocol.ACT_STACK, color, timeout)

    # ================= 关闭 =================
    def close(self):
        if self._closed:
            return
        try:
            self.set_velocity(0, 0, 0.0)
            for _ in range(3):
                self._send_chassis_frame(0, 0, 0.0)
                time.sleep(0.005)
        except Exception:
            pass
        self._closed = True
        with self._rx_cond:
            self._rx_cond.notify_all()
        try:
            self._serial.close()
        except Exception:
            pass
        print("[Uart] 串口已关闭")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
