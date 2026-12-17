# -*- coding: utf-8 -*-
"""视觉联调：显示相机画面并打印各识别结果"""

import cv2  # type: ignore

import Camera
import Vision


if __name__ == "__main__":
    cam = Camera.Camera(1)
    cv2.namedWindow("camera")
    try:
        while True:
            frame = cam.read()
            if frame is None:
                continue
            boxes, classes = Vision.wk_detect(frame)
            sboxes, sclasses = Vision.sz_detect(frame)
            angle, offset = Vision.line_scan(frame)
            qr0, qr1 = Vision.qr_scan(frame)
            print(f"wk={list(zip(classes, boxes))} | sz={list(zip(sclasses, sboxes))} | "
                  f"line=({angle}, {offset}) | qr=({qr0}, {qr1})")
            cv2.imshow("camera", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        cam.close()
        cv2.destroyAllWindows()