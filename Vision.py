# -*- coding: utf-8 -*-
"""
视觉识别模块
- 颜色编码统一：1=红, 2=绿, 3=蓝
- 所有 detect 函数在无目标时统一返回 ([], [])，不会返回 None
- 相机内参/畸变参数沿用原小车标定值
"""

import numpy as np
import cv2  # type: ignore

kernel = np.ones((5, 5), np.uint8)

COLOR_RED = 1
COLOR_GREEN = 2
COLOR_BLUE = 3

# HSV 颜色范围（OpenCV: H 0~179, S/V 0~255），红色跨越 0 边界需要两段
HSV_RANGES = {
    COLOR_RED: [((0, 90, 70), (10, 255, 255)), ((170, 90, 70), (179, 255, 255))],
    COLOR_GREEN: [((40, 60, 50), (85, 255, 255))],
    COLOR_BLUE: [((100, 80, 50), (130, 255, 255))],
}

MIN_BLOCK_AREA = 250       # 物块轮廓最小面积（像素），滤除噪点
MIN_BLOCK_SIDE = 12        # 物块最小边长（像素）
BLOCK_MIN_FILL_RATIO = 0.45  # 色块区域在包围盒内的填充率，滤掉空心色环/细线

# 圆环（色环）霍夫检测参数
HOUGH_DP = 1
HOUGH_MIN_DIST = 40
HOUGH_PARAM1 = 70
HOUGH_PARAM2 = 50
HOUGH_MIN_RADIUS = 50
HOUGH_MAX_RADIUS = 150
RING_MIN_COLOR_PIXELS = 30  # 圆内对应颜色像素少于该值认为不是该色环

# 白线检测 ROI 与相机参数（沿用旧代码标定）
LINE_X = 0
LINE_Y = 0
LINE_W = 600
LINE_H = 400
CAMERA_MATRIX = np.array([[458.654, 0, 367.215],
                          [0, 457.296, 248.375],
                          [0, 0, 1]], dtype=np.float64)
DIST_COEFFS = np.array([-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05],
                       dtype=np.float64)

_QR_DETECTOR = cv2.QRCodeDetector()


def _build_color_masks(hsv):
    """返回 {color: 二值mask}"""
    masks = {}
    for color, ranges in HSV_RANGES.items():
        mask = None
        for lo, hi in ranges:
            m = cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8))
            mask = m if mask is None else cv2.bitwise_or(mask, m)
        masks[color] = mask
    return masks


def line_scan(frame):
    """
    检测引导白线
    :return: (angle_deg, offset_px)
        angle_deg: 白线与图像竖直方向的夹角（°），白线呈 "\\"（上左下右/顺时针倾斜）为正
        offset_px: 白线相对图像中心线的横向偏移（像素），白线在中心右侧为正
        没检测到时返回 (None, None)
    """
    if frame is None:
        return None, None
    fh, fw = frame.shape[:2]
    x0 = min(LINE_X, fw)
    y0 = min(LINE_Y, fh)
    rw = min(LINE_W, fw - x0)
    rh = min(LINE_H, fh - y0)
    if rw < 50 or rh < 50:
        return None, None
    roi = frame[y0:y0 + rh, x0:x0 + rw].copy()

    # 去畸变（失败也不影响后续检测）
    try:
        roi = cv2.undistort(roi, CAMERA_MATRIX, DIST_COEFFS)
    except Exception:
        pass

    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    # 白色引导线：低饱和、高亮度
    mask = cv2.inRange(hsv, np.array([0, 0, 180], np.uint8), np.array([180, 60, 255], np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    edges = cv2.Canny(mask, 50, 150, apertureSize=3)

    lines = cv2.HoughLines(edges, 1, np.pi / 180, 80)
    if lines is None:
        return None, None

    cx, cy = rw / 2.0, rh / 2.0
    tilts = []
    offsets = []
    for line in lines:
        rho, theta = float(line[0][0]), float(line[0][1])
        # 法线角归一化到 (-pi/2, pi/2]，保证 cos(theta) > 0
        if theta > np.pi / 2:
            theta -= np.pi
            rho = -rho
        # 直线方向向量（指向下方）：(-sin, cos)
        dx, dy = -np.sin(theta), np.cos(theta)
        if dy < 0:
            dx, dy = -dx, -dy
        tilt = np.degrees(np.arctan2(dx, dy))
        # 只保留接近竖直的线（排除横向边缘干扰）
        if abs(tilt) > 45:
            continue
        offset = rho - (cx * np.cos(theta) + cy * np.sin(theta))
        tilts.append(tilt)
        offsets.append(offset)

    if not tilts:
        return None, None
    return float(round(float(np.mean(tilts)), 2)), float(round(float(np.mean(offsets)), 2))


def qr_scan(frame):
    """
    二维码识别
    :return: (task0, task1)，各为长度 3 的 [1/2/3] 数组；失败返回 (None, None)
    """
    if frame is None:
        return None, None
    try:
        data, points, _ = _QR_DETECTOR.detectAndDecode(frame)
    except Exception as e:
        print(f"[Vision] 二维码解码异常: {e}")
        return None, None
    if not data:
        return None, None
    raw = "".join(ch for ch in str(data) if ch.isdigit())
    if len(raw) != 6 or any(ch not in "123" for ch in raw):
        print(f"[Vision] 二维码内容格式非法: {data!r}")
        return None, None
    task0 = [int(raw[0]), int(raw[1]), int(raw[2])]
    task1 = [int(raw[3]), int(raw[4]), int(raw[5])]
    return task0, task1


def wk_detect(frame):
    """
    寻找地面/托盘上的物块色块
    返回: (boxes, classes)
        boxes: [(x1, y1, x2, y2), ...]
        classes: [1/2/3, ...] 1红 2绿 3蓝
    """
    if frame is None:
        return [], []
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks = _build_color_masks(hsv)
    fh, fw = frame.shape[:2]

    boxes = []
    classes = []
    for color in (COLOR_RED, COLOR_GREEN, COLOR_BLUE):
        mask = cv2.morphologyEx(masks[color], cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < MIN_BLOCK_AREA:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            if w < MIN_BLOCK_SIDE or h < MIN_BLOCK_SIDE:
                continue
            # 物块是实心色块；色环/线条在包围盒内填充率低，借此过滤
            roi = mask[y:y + h, x:x + w]
            fill = float(cv2.countNonZero(roi)) / float(max(1, w * h))
            if fill < BLOCK_MIN_FILL_RATIO:
                continue
            x1 = max(0, x)
            y1 = max(0, y)
            x2 = min(fw - 1, x + w)
            y2 = min(fh - 1, y + h)
            boxes.append((x1, y1, x2, y2))
            classes.append(color)
    return boxes, classes


def sz_detect(frame):
    """
    检测色环（圆环）
    返回: (boxes, classes)，boxes 为圆的外接框；classes 为该环颜色 1/2/3
    """
    if frame is None:
        return [], []
    fh, fw = frame.shape[:2]
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.blur(gray, (7, 7))
    circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, HOUGH_DP,
                               minDist=HOUGH_MIN_DIST,
                               param1=HOUGH_PARAM1, param2=HOUGH_PARAM2,
                               minRadius=HOUGH_MIN_RADIUS, maxRadius=HOUGH_MAX_RADIUS)
    if circles is None:
        return [], []

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    masks = _build_color_masks(hsv)

    raw = []
    for i in circles[0, :]:
        x, y, r = int(round(i[0])), int(round(i[1])), int(round(i[2]))
        if r <= 0 or x < 0 or y < 0 or x >= fw or y >= fh:
            continue
        # 圆区域内各颜色像素数量，取最多者作为色环颜色
        x1, y1 = max(0, x - r), max(0, y - r)
        x2, y2 = min(fw, x + r), min(fh, y + r)
        if x2 <= x1 or y2 <= y1:
            continue
        best_color, best_cnt = None, 0
        for color in (COLOR_RED, COLOR_GREEN, COLOR_BLUE):
            cnt = int(cv2.countNonZero(masks[color][y1:y2, x1:x2]))
            if cnt > best_cnt:
                best_cnt = cnt
                best_color = color
        if best_color is None or best_cnt < RING_MIN_COLOR_PIXELS:
            continue
        raw.append((x, y, r, best_color))

    # 同心圆去重：圆心非常接近的只保留半径最大的一个（同一圆环的重复检测）
    raw.sort(key=lambda c: -c[2])
    kept = []
    for x, y, r, color in raw:
        dup = False
        for kx, ky, kr, _ in kept:
            if (x - kx) ** 2 + (y - ky) ** 2 < 30 ** 2:
                dup = True
                break
        if not dup:
            kept.append((x, y, r, color))

    boxes = []
    classes = []
    for x, y, r, color in kept:
        x1, y1 = max(0, x - r), max(0, y - r)
        x2, y2 = min(fw - 1, x + r), min(fh - 1, y + r)
        boxes.append((x1, y1, x2, y2))
        classes.append(color)
    return boxes, classes


def find_closest_rectangle(boxes, classes, center):
    """
    寻找最接近 center 的色块/色环
    :return: (color, [dx, dy])，dx=center_x-target_x, dy=center_y-target_y；无目标返回 (None, None)
    """
    if not boxes or not classes:
        return None, None
    centers = np.zeros((len(boxes), 2), dtype=np.float64)
    for i, rect in enumerate(boxes):
        x1, y1, x2, y2 = rect
        centers[i] = ((x1 + x2) / 2.0, (y1 + y2) / 2.0)
    distances = np.linalg.norm(centers - np.asarray(center, dtype=np.float64), axis=1)
    idx = int(np.argmin(distances))
    dx = int(center[0] - centers[idx][0])
    dy = int(center[1] - centers[idx][1])
    return int(classes[idx]), [dx, dy]


def find_target_color(boxes, classes, center, target_color):
    """
    在指定颜色目标中找离 center 最近的一个
    :return: [dx, dy] 或 None
    """
    if not boxes or not classes:
        return None
    candidates = [i for i, c in enumerate(classes) if int(c) == int(target_color)]
    if not candidates:
        return None
    best_i = None
    best_d = None
    for i in candidates:
        x1, y1, x2, y2 = boxes[i]
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        d = (center[0] - cx) ** 2 + (center[1] - cy) ** 2
        if best_d is None or d < best_d:
            best_d = d
            best_i = i
    x1, y1, x2, y2 = boxes[best_i]
    cx = (x1 + x2) / 2.0
    cy = (y1 + y2) / 2.0
    dx = int(center[0] - cx)
    dy = int(center[1] - cy)
    return [dx, dy]