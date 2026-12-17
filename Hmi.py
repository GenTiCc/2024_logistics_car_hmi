# -*- coding: utf-8 -*-
"""
淘晶驰(TJC)串口屏显示封装（可选）
仅当给定了串口屏所在端口时启用；任务码文本写入 t0 控件，格式如 "213+123"。
如果显示由下位机或其他方式完成，保持 port=None 即可。
"""

import serial


class HmiDisplay:
    def __init__(self, port=None, baudrate=115200, widget="t0"):
        self.ser = None
        self.widget = widget
        if not port:
            print("[Hmi] 未配置串口屏端口，显示功能关闭")
            return
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.05, write_timeout=0.05)
            print(f"[Hmi] 串口屏已连接: {port} @ {baudrate}")
        except Exception as e:
            print(f"[Hmi] 串口屏打开失败({port}): {e}")
            self.ser = None

    def _send(self, cmd: str):
        if self.ser is None:
            return False
        try:
            self.ser.write(cmd.encode("gb2312") + b"\xff\xff\xff")
            return True
        except Exception as e:
            print(f"[Hmi] 发送失败: {e}")
            return False

    def show_task(self, task0, task1):
        """显示任务码，如 [2,1,3],[1,2,3] -> t0.txt=\"213+123\""""
        code = "".join(str(c) for c in task0) + "+" + "".join(str(c) for c in task1)
        print(f"[Hmi] 显示任务码: {code}")
        return self._send(f'{self.widget}.txt="{code}"')

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None