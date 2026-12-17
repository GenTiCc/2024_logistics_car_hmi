# -*- coding: utf-8 -*-
"""
智能物流搬运小车 上位机主程序
流程：等待一键启动 -> 读二维码 -> 原料区(第一批) -> 粗加工区(放+取)
      -> 暂存区(第一批平面) -> 原料区(第二批) -> 粗加工区(放+取)
      -> 暂存区(第二批码垛) -> 返回启停区

运行前请确认：
1. COM_PORT / 相机编号与本机一致
2. HMI_PORT 若使用独立串口屏则填写端口，否则保持 None
"""

import sys
import traceback

import Car
from Hmi import HmiDisplay

# ================= 现场配置 =================
COM_PORT = "/dev/ttyUSB0"     # Windows 调试可改 'COM3' 等
CAM_F = 0                     # 前视/巡线相机
CAM_G = 1                     # 抓取/放置相机
CENTER_SZ = (238, 246)        # 色环识别中心点
CENTER_WK = (238, 246)        # 物块识别中心点
CORRECT_TIMES = 5             # 视觉对准最大迭代次数
HMI_PORT = None               # 例如 '/dev/ttyUSB1'；None 表示不启用串口屏
WAIT_KEY_START = True         # True=等待下位机 KEY 启动帧(0x42)；调试可设 False


def build_car():
    hmi = HmiDisplay(HMI_PORT) if HMI_PORT else None
    return Car.Car(com=COM_PORT, camG=CAM_G, camF=CAM_F,
                   correct_times=CORRECT_TIMES,
                   center_sz=CENTER_SZ, center_wk=CENTER_WK, hmi=hmi)


def run_mission(car: Car.Car):
    if WAIT_KEY_START:
        car.wait_for_start()
    # 1. 二维码
    car.move_to_qr()
    car.qr_task()
    # 2. 原料区第一批
    car.move_to_material()
    car.material_first_times_task()
    # 3. 粗加工区：放第一批 + 取第一批
    car.move_to_store()
    car.store_first_times_task()
    # 4. 暂存区：第一批平面放置
    car.move_to_temp()
    car.temp_first_times_task()
    # 5. 返回原料区取第二批
    car.back_to_material()
    car.material_second_times_task()
    # 6. 粗加工区：放第二批 + 取第二批
    car.move_to_store()
    car.store_second_times_task()
    # 7. 暂存区：第二批码垛
    car.move_to_temp()
    car.temp_second_times_task()
    # 8. 返回启停区
    car.back_to_begin()


if __name__ == "__main__":
    if "--no-wait" in sys.argv:
        WAIT_KEY_START = False

    car = None
    try:
        car = build_car()
        run_mission(car)
    except Exception as e:
        print(f"[Main] 任务异常终止: {e}")
        traceback.print_exc()
    finally:
        if car is not None:
            car.shutdown()