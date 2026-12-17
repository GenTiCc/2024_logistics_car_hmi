# -*- coding: utf-8 -*-
"""
摄像头采集封装：后台线程持续取帧，读接口返回最新帧副本。
所有扫描接口带超时，扫描不到时返回 None（而不是死循环卡死）。
"""

import threading
import time

import cv2  # type: ignore

import Vision


class Camera:
    def __init__(self, src=1, center_sz=(238, 246), center_wk=(238, 260)):
        self.src = src
        self.center_sz = center_sz
        self.center_wk = center_wk
        self.stream = cv2.VideoCapture(src)
        if not self.stream.isOpened():
            raise RuntimeError(f"摄像头 {src} 打开失败")

        self._lock = threading.Lock()
        self._frame = None
        self._running = True

        # 预热，丢弃前几帧曝光不稳定的画面
        for _ in range(10):
            ok, frame = self.stream.read()
            if ok and frame is not None:
                self._frame = frame

        self._thread = threading.Thread(target=self._update, name=f"Camera-{src}", daemon=True)
        self._thread.start()
        shape = None if self._frame is None else self._frame.shape
        print(f"[Camera {src}] ready, frame shape={shape}")

    def _update(self):
        fail_count = 0
        while self._running:
            try:
                ok, frame = self.stream.read()
            except Exception as e:
                print(f"[Camera {self.src}] 读取异常: {e}")
                ok, frame = False, None
            if ok and frame is not None:
                fail_count = 0
                with self._lock:
                    self._frame = frame
            else:
                fail_count += 1
                if fail_count in (50, 200):
                    print(f"[Camera {self.src}] 连续读取失败 {fail_count} 帧")
                time.sleep(0.005)

    def read(self):
        """返回最新帧的副本，暂无帧时返回 None"""
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def _wait_frame(self, timeout=None):
        start = time.perf_counter()
        while self._running:
            frame = self.read()
            if frame is not None:
                return frame
            if timeout is not None and time.perf_counter() - start >= timeout:
                return None
            time.sleep(0.01)
        return None

    # 旧代码兼容
    def start(self):
        pass

    def stop(self):
        self._running = False

    def release(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=0.5)
        try:
            self.stream.release()
        except Exception:
            pass

    def close(self):
        self.release()

    def __del__(self):
        try:
            self.release()
        except Exception:
            pass

    # ================= 识别接口 =================
    def detect_all(self, mod):
        """返回当前帧全部目标的 (boxes, classes)"""
        frame = self.read()
        if frame is None:
            return [], []
        if mod == "wk":
            return Vision.wk_detect(frame)
        return Vision.sz_detect(frame)

    def qr_scan(self, timeout=15.0):
        """扫描二维码，返回 (task0, task1)；超时返回 (None, None)"""
        start = time.perf_counter()
        while self._running:
            frame = self.read()
            if frame is not None:
                task1, task2 = Vision.qr_scan(frame)
                if task1 is not None and task2 is not None:
                    return task1, task2
            if timeout is not None and time.perf_counter() - start >= timeout:
                return None, None
            time.sleep(0.02)
        return None, None

    def target_scan(self, mod, timeout=10.0):
        """
        查找最接近视野中心的色块/色环
        :param mod: "wk" 物块；"sz" 色环
        :return: (color, [dx, dy])，超时返回 (None, None)
        """
        center = self.center_wk if mod == "wk" else self.center_sz
        start = time.perf_counter()
        while self._running:
            frame = self.read()
            if frame is not None:
                boxes, classes = Vision.wk_detect(frame) if mod == "wk" else Vision.sz_detect(frame)
                if boxes:
                    color, pos = Vision.find_closest_rectangle(boxes, classes, center)
                    if color is not None:
                        return color, pos
            if timeout is not None and time.perf_counter() - start >= timeout:
                return None, None
            time.sleep(0.01)
        return None, None

    def target_scan_by_color(self, target_color, mod, timeout=10.0):
        """
        查找指定颜色的目标相对视野中心的偏差
        :return: [dx, dy] 或 None
        """
        center = self.center_wk if mod == "wk" else self.center_sz
        start = time.perf_counter()
        while self._running:
            frame = self.read()
            if frame is not None:
                boxes, classes = Vision.wk_detect(frame) if mod == "wk" else Vision.sz_detect(frame)
                pos = Vision.find_target_color(boxes, classes, center, target_color)
                if pos is not None:
                    return pos
            if timeout is not None and time.perf_counter() - start >= timeout:
                return None
            time.sleep(0.01)
        return None

    def line_scan(self, timeout=3.0):
        """扫描引导白线，返回 (angle_deg, offset_px)；超时返回 (None, None)"""
        start = time.perf_counter()
        while self._running:
            frame = self.read()
            if frame is not None:
                angle, offset = Vision.line_scan(frame)
                if angle is not None and offset is not None:
                    return angle, offset
            if timeout is not None and time.perf_counter() - start >= timeout:
                return None, None
            time.sleep(0.01)
        return None, None