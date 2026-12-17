# -*- coding: utf-8 -*-
"""底盘行驶路径测试（仅验证走位，不做识别/抓取）"""

import Car


if __name__ == "__main__":
    car = None
    try:
        car = Car.Car(com="/dev/ttyUSB0", camG=1, camF=0, correct_times=5,
                      center_sz=(238, 246), center_wk=(238, 246))
        car.wait_for_start()
        car.move_to_qr()
        car.move_to_material()
        car.move_to_store()
        car.move_to_temp()
        car.back_to_material()
        car.move_to_store()
        car.move_to_temp()
        car.back_to_begin()
    finally:
        if car is not None:
            car.shutdown()