# -*- coding: utf-8 -*-
"""
整车任务流程（适配新数据帧协议 + 智能物流搬运初赛规则）

坐标/视觉约定（沿用旧代码标定，现场若方向不对只改这几个常量）：
- 物块/色环偏移 [dx, dy] = (center - target)：
    forward_mm = FORWARD_SIGN * dx * PIXEL_TO_MM
    lateral_mm = LATERAL_SIGN * dy * PIXEL_TO_MM   (向右为正)
- 三个色环沿“向右”方向依次为索引 0/1/2，间距 RING_SPACING_MM
- 颜色编码：1=红，2=绿，3=蓝（与二维码任务码一致）
"""

import time

import Uart
import Camera
from Uart import Protocol


class Car:
    # ---------- 视觉对准参数 ----------
    PIXEL_TO_MM = 0.2          # 像素 -> 毫米换算系数（原代码 /5 即 0.2）
    FORWARD_SIGN = 1.0         # 前后方向符号（原代码 forward = +dx/5）
    LATERAL_SIGN = -1.0        # 左右方向符号（原代码 translate = -dy/5，向右为正）
    ALIGN_DEADBAND_PX = 6      # 对准死区（像素）
    ALIGN_MAX_STEP_MM = 60     # 单次视觉修正最大步长（mm），防止跳变
    ALIGN_MIN_STEP_MM = 2.0    # 小于该步长不再移动
    ALIGN_SPEED = Uart.Uart.FINE_MOVE_SPEED  # 视觉精调速度值

    # ---------- 场地布局参数 ----------
    RING_SPACING_MM = 150.0    # 相邻色环中心间距（旧代码：每次平移 150mm）
    DEFAULT_RING_COLORS = (1, 2, 3)  # 色环扫描失败时的兜底顺序（左->右）

    # ---------- 流程参数 ----------
    MATERIAL_SKIP_WAIT_S = 10.0  # 原料区首见即目标色时的等待时间（旧策略，设0关闭）
    MATERIAL_PICK_TIMEOUT_S = 25.0

    # ---------- 巡线参数（可选功能） ----------
    LINE_ANGLE_GAIN = 0.6
    LINE_OFFSET_GAIN_MM_PER_PX = 0.3
    LINE_ANGLE_DEADBAND = 1.5
    LINE_OFFSET_DEADBAND = 8.0

    def __init__(self, camF, camG, com: str, correct_times: int = 5,
                 center_sz=(238, 246), center_wk=(238, 260), hmi=None):
        """
        :param camF: 前/寻线相机编号（二维码、白线）
        :param camG: 抓取/放置相机编号（物块、色环）
        :param com: 下位机串口（Linux 如 '/dev/ttyUSB0'，Windows 如 'COM3'）
        :param correct_times: 视觉对准最大迭代次数
        :param center_sz: 色环识别目标中心（像素）
        :param center_wk: 物块识别目标中心（像素）
        :param hmi: 可选 HmiDisplay 对象，用于显示任务码
        """
        self.correct_times = correct_times
        self.hmi = hmi

        self.task = [[0, 0, 0], [0, 0, 0]]
        self.ring_colors = {0: None, 1: None}  # 0=暂存区, 1=粗加工区
        self.pos_now = 0

        print("[Car] 初始化串口与相机...")
        self.uart = Uart.Uart(com)
        self.cameraF = Camera.Camera(camF, center_sz=center_sz, center_wk=center_wk)
        self.cameraG = Camera.Camera(camG, center_sz=center_sz, center_wk=center_wk)
        print("[Car] 初始化完成")

    # ================= 资源管理 =================
    def shutdown(self):
        """急停/收尾：停底盘、关串口、关相机（可重复调用）"""
        try:
            self.uart.close()
        except Exception:
            pass
        try:
            self.cameraF.close()
        except Exception:
            pass
        try:
            self.cameraG.close()
        except Exception:
            pass
        if self.hmi is not None:
            try:
                self.hmi.close()
            except Exception:
                pass

    def __del__(self):
        try:
            self.shutdown()
        except Exception:
            pass

    # ================= 基础动作封装 =================
    def car_ready(self):
        """兼容旧接口：确保车体静止"""
        self.uart.stop()

    def wait_for_start(self, timeout=None):
        """等待下位机 KEY 一键启动帧（0x42）"""
        return self.uart.wait_for_start(timeout)

    def _action(self, mode, color, timeout=None):
        ok = self.uart.send_action(mode, color, timeout=timeout)
        if not ok:
            print(f"[Car] 警告: 动作 mode={mode} color={color} 未收到完成帧")
        return ok

    def _align(self, scan_fn, max_iters=None, deadband=None,
               max_step=None, min_step=None, speed=None):
        """
        通用视觉对准：根据 [dx, dy] 前后/左右微调
        :param scan_fn: 无参函数，返回 [dx, dy] 或 None
        """
        max_iters = self.correct_times if max_iters is None else max_iters
        deadband = self.ALIGN_DEADBAND_PX if deadband is None else deadband
        max_step = self.ALIGN_MAX_STEP_MM if max_step is None else max_step
        min_step = self.ALIGN_MIN_STEP_MM if min_step is None else min_step
        speed = self.ALIGN_SPEED if speed is None else speed

        for _ in range(max_iters):
            pos = scan_fn()
            if pos is None:
                print("[Car] 对准失败: 未检测到目标")
                return False
            dx, dy = pos
            if abs(dx) <= deadband and abs(dy) <= deadband:
                return True

            fwd_mm = self.FORWARD_SIGN * dx * self.PIXEL_TO_MM
            lat_mm = self.LATERAL_SIGN * dy * self.PIXEL_TO_MM
            fwd_mm = max(-max_step, min(max_step, fwd_mm))
            lat_mm = max(-max_step, min(max_step, lat_mm))

            # 与旧代码顺序一致：先平移对准，再前后对准
            if abs(lat_mm) >= min_step:
                self.uart.move_translate_mm(round(lat_mm, 1), speed=speed)
            if abs(fwd_mm) >= min_step:
                self.uart.move_forward_mm(round(fwd_mm, 1), speed=speed)

        pos = scan_fn()
        if pos is None:
            return False
        ok = abs(pos[0]) <= deadband * 1.5 and abs(pos[1]) <= deadband * 1.5
        print(f"[Car] 对准结束: 残差 {pos} -> {'OK' if ok else '未到位'}")
        return ok

    def place_correct(self, mod: str, color=0):
        """
        视觉对准目标中心
        :param mod: 'wk' 对准物块, 'sz' 对准色环
        :param color: 指定颜色（0 表示对准离中心最近的目标）
        """
        if color:
            scan_fn = lambda: self.cameraG.target_scan_by_color(color, mod, timeout=3.0)
        else:
            scan_fn = lambda: self.cameraG.target_scan(mod, timeout=3.0)[1]
        return self._align(scan_fn)

    # ================= 二维码任务 =================
    def move_to_qr(self):
        """车辆行驶到二维码检测区域"""
        self.uart.move_translate_cm(-21)
        self.uart.move_forward_cm(65)

    def qr_task(self):
        """扫描二维码，结果保存为 task[0]、task[1]；可选显示到串口屏"""
        task0, task1 = self.cameraF.qr_scan(timeout=20.0)
        if task0 is None or task1 is None:
            raise RuntimeError("二维码识别失败")
        self.task[0], self.task[1] = task0, task1
        print(f"[Car] 任务码: 第一批={task0} 第二批={task1}")
        if self.hmi is not None:
            self.hmi.show_task(task0, task1)
        # 注意：cameraF 后续巡线还可能用到，不再关闭

    # ================= 原料区 =================
    def move_to_material(self):
        """车辆行驶到原料区域"""
        self.uart.move_forward_cm(83)
        self.uart.move_translate_mm(50)

    def material_correct(self):
        """原料区粗校准：等待物块静止后对最近物块微调"""
        color, pos = self.cameraG.target_scan("wk", timeout=5.0)
        if pos is None:
            print("[Car] 原料区未检测到物块，跳过校准")
            return
        last = pos
        start = time.perf_counter()
        stationary = False
        while time.perf_counter() - start < 5.0:
            time.sleep(0.2)
            now = self.cameraG.target_scan("wk", timeout=2.0)[1]
            if now is None:
                continue
            if abs(last[0] - now[0]) >= 10 or abs(last[1] - now[1]) >= 10:
                last = now
                continue
            stationary = True
            break
        if not stationary:
            print("[Car] 物块持续移动，跳过原料区校准")
            return
        print(f"[Car] 原料区校准起点偏移 {last}")
        self._align(lambda: self.cameraG.target_scan("wk", timeout=2.0)[1],
                    max_iters=2, max_step=30)

    def material_skip(self, color_skip):
        """
        旧策略：若第一次扫到就是第一个目标色，延时等待防止漏抓。
        可通过 MATERIAL_SKIP_WAIT_S=0 关闭。
        """
        if self.MATERIAL_SKIP_WAIT_S <= 0:
            return
        color, pos = self.cameraG.target_scan("wk", timeout=2.0)
        if color is not None and color == color_skip:
            print(f"[Car] 首见颜色即目标色 {color_skip}，等待 {self.MATERIAL_SKIP_WAIT_S}s")
            time.sleep(self.MATERIAL_SKIP_WAIT_S)

    def material_task(self, task_id: int):
        """原料区任务：按任务码顺序从转盘抓取 3 个物料装车"""
        print(f"[Car] 原料区任务 {task_id}: {self.task[task_id]}")
        self.material_correct()
        self.material_skip(self.task[task_id][0])
        for color in self.task[task_id]:
            start = time.perf_counter()
            found = False
            while time.perf_counter() - start < self.MATERIAL_PICK_TIMEOUT_S:
                color_now, pos = self.cameraG.target_scan("wk", timeout=1.0)
                if color_now == color:
                    found = True
                    break
                time.sleep(0.05)
            if not found:
                print(f"[Car] 等待目标颜色 {color} 超时，仍尝试抓取")
            else:
                print(f"[Car] 检测到目标颜色 {color}，抓取")
            self._action(Protocol.ACT_PICK_TURNTABLE, color)

    def material_first_times_task(self):
        self.material_task(0)

    def material_second_times_task(self):
        self.material_task(1)

    # ================= 区域往返行驶 =================
    def move_to_store(self):
        """粗加工/存放区"""
        self.uart.move_translate_mm(-50)
        self.uart.move_forward_cm(-42)
        self.uart.move_translate_cm(-187)
        self.uart.car_move_revolve(180)
        self.uart.move_forward_cm(-15)
        self.uart.move_translate_mm(80)

    def move_to_temp(self):
        """暂存区"""
        self.uart.move_translate_mm(-50)
        self.uart.move_forward_cm(-90)
        self.uart.move_translate_cm(-108)
        self.uart.car_move_revolve(90)
        self.uart.move_translate_mm(50)

    def back_to_material(self):
        """返回原料区"""
        self.uart.move_translate_mm(80)
        self.uart.move_forward_cm(-107)
        self.uart.move_translate_cm(-45)
        self.uart.car_move_revolve(90)
        self.uart.move_translate_mm(50)

    def back_to_begin(self):
        """返回启停区"""
        self.uart.move_translate_cm(10)
        self.uart.move_forward_cm(-107)
        self.uart.car_move_revolve(90)
        self.uart.move_forward_cm(-205)
        self.uart.move_translate_cm(-22)
        self.uart.stop()
        print("[Car] ALL DONE")

    # ================= 色环扫描 / 批量放置与抓取 =================
    def scan_ring_colors(self, timeout=3.0):
        """
        扫描当前区域的三个色环，按“从右移方向左->右（图像 y 从小到大）”排序返回颜色列表
        例如 [1, 2, 3]；失败返回 None
        """
        start = time.perf_counter()
        while time.perf_counter() - start < timeout:
            boxes, classes = self.cameraG.detect_all("sz")
            if boxes:
                items = []
                for (x1, y1, x2, y2), c in zip(boxes, classes):
                    items.append(((y1 + y2) / 2.0, int(c)))
                items.sort(key=lambda t: t[0])  # 图像 y 越大越靠右
                colors = [c for _, c in items]
                if len(colors) == 3 and set(colors) == {1, 2, 3}:
                    print(f"[Car] 色环颜色(左->右): {colors}")
                    return colors
                # 若检测到更多（噪声），按首次出现去重
                uniq = []
                for c in colors:
                    if c not in uniq:
                        uniq.append(c)
                if len(uniq) == 3:
                    print(f"[Car] 色环颜色(去重后左->右): {uniq}")
                    return uniq
            time.sleep(0.1)
        print("[Car] 色环扫描失败")
        return None

    def _get_ring_colors(self, area_id):
        if self.ring_colors.get(area_id) is None:
            rc = self.scan_ring_colors()
            if rc is None:
                rc = list(self.DEFAULT_RING_COLORS)
                print(f"[Car] 警告: 色环扫描失败，暂用默认顺序 {rc}（下次到达会重试）")
                return rc  # 不写入缓存，下次到达重试
            self.ring_colors[area_id] = rc
        return self.ring_colors[area_id]

    def _sync_ring_position(self, area_id):
        """根据当前正对色环的颜色，同步 self.pos_now 索引"""
        ring_colors = self._get_ring_colors(area_id)
        color_now, _ = self.cameraG.target_scan("sz", timeout=3.0)
        if color_now is not None and color_now in ring_colors:
            self.pos_now = ring_colors.index(color_now)
        else:
            self.pos_now = 0
        print(f"[Car] 当前色环索引 pos_now={self.pos_now} (颜色={color_now})")

    def _goto_ring(self, area_id, idx):
        """沿色环排列方向平移到目标索引位置"""
        delta = (idx - self.pos_now) * self.RING_SPACING_MM
        if abs(delta) >= 1.0:
            self.uart.move_translate_mm(round(delta, 1))
        self.pos_now = idx

    def place_with_correct(self, mod: str, color, height: str = "low"):
        """
        对准后放置物料
        :param mod: 'sz' 按色环对准（平面放置）; 'wk' 按已有物块对准（码垛）
        :param color: 物料颜色 1/2/3
        :param height: 'low' 放置到地面(13); 'high' 堆叠(14)
        """
        self.place_correct(mod, color)
        mode = Protocol.ACT_STACK if height == "high" else Protocol.ACT_PLACE_GROUND
        return self._action(mode, color)

    def place_batch_flat(self, task_id: int, area_id: int):
        """
        第一次到某区域：按任务码顺序将该批次物料平面放置在对应色环上
        :param task_id: 0=第一批, 1=第二批
        :param area_id: 0=暂存区, 1=粗加工区
        """
        ring_colors = self._get_ring_colors(area_id)
        # 先对准视野中最近的色环，并确认它在色环序列中的索引
        self.place_correct("sz")
        self._sync_ring_position(area_id)
        for color in self.task[task_id]:
            if color not in ring_colors:
                print(f"[Car] 错误: 色环中不存在颜色 {color}")
                continue
            idx = ring_colors.index(color)
            self._goto_ring(area_id, idx)
            print(f"[Car] 平面放置 颜色={color} 色环索引={idx}")
            self.place_with_correct("sz", color, "low")

    def pick_batch_from_ground(self, task_id: int, area_id: int):
        """按任务码顺序从粗加工区色环上抓取该批次物料装车"""
        ring_colors = self._get_ring_colors(area_id)
        for color in self.task[task_id]:
            if color not in ring_colors:
                print(f"[Car] 错误: 色环中不存在颜色 {color}")
                continue
            idx = ring_colors.index(color)
            self._goto_ring(area_id, idx)
            print(f"[Car] 从地面抓取 颜色={color} 色环索引={idx}")
            self.place_correct("wk", color)
            self._action(Protocol.ACT_PICK_GROUND, color)

    def stack_batch(self, task_id: int, area_id: int):
        """第二次到暂存区：将第二批物料按任务码顺序同色码垛在第一层上"""
        ring_colors = self._get_ring_colors(area_id)
        self.place_correct("sz")
        self._sync_ring_position(area_id)
        for color in self.task[task_id]:
            if color not in ring_colors:
                print(f"[Car] 错误: 色环中不存在颜色 {color}")
                continue
            idx = ring_colors.index(color)
            self._goto_ring(area_id, idx)
            print(f"[Car] 码垛放置 颜色={color} 色环索引={idx}")
            self.place_with_correct("wk", color, "high")

    # ---- 兼容旧方法名 ----
    def download_function_first_times_to_place(self, task_id: int, temp_id: int):
        self.place_batch_flat(task_id, temp_id)

    def download_function_second_times_to_place(self, task_id: int, temp_id: int, height: str):
        if height == "high":
            self.stack_batch(task_id, temp_id)
        else:
            self.place_batch_flat(task_id, temp_id)

    def upload_function(self, task_id: int, area_id: int = 1):
        self.pick_batch_from_ground(task_id, area_id)

    # ================= 各区域任务入口 =================
    def store_first_times_task(self):
        """第一次到粗加工区：平面放置第一批 -> 再从该区抓取第一批装车"""
        print("[Car] 粗加工区第一次任务")
        self.place_batch_flat(0, 1)
        self.pick_batch_from_ground(0, 1)

    def temp_first_times_task(self):
        """第一次到暂存区：平面放置第一批"""
        print("[Car] 暂存区第一次任务")
        self.place_batch_flat(0, 0)

    def store_second_times_task(self):
        """第二次到粗加工区：平面放置第二批 -> 再从该区抓取第二批装车"""
        print("[Car] 粗加工区第二次任务")
        self.place_batch_flat(1, 1)
        self.pick_batch_from_ground(1, 1)

    def temp_second_times_task(self):
        """第二次到暂存区：第二批同色码垛"""
        print("[Car] 暂存区第二次任务")
        self.stack_batch(1, 0)

    # ================= 巡线校正（可选） =================
    def line_correct(self):
        """基于前视相机白线的闭环校正（默认主流程未调用，需要时在行驶中调用）"""
        for _ in range(self.correct_times):
            angle, offset = self.cameraF.line_scan(timeout=2.0)
            if angle is None:
                print("[Car] 巡线: 未检测到白线")
                return False
            print(f"[Car] 巡线: angle={angle:.1f}°, offset={offset:.1f}px")
            if abs(angle) <= self.LINE_ANGLE_DEADBAND and abs(offset) <= self.LINE_OFFSET_DEADBAND:
                return True
            corr_deg = -self.LINE_ANGLE_GAIN * angle
            if abs(corr_deg) >= 0.5:
                self.uart.car_move_revolve(round(corr_deg, 1), speed_dps=40)
            corr_mm = self.LINE_OFFSET_GAIN_MM_PER_PX * offset
            if abs(corr_mm) >= 2.0:
                self.uart.move_translate_mm(round(corr_mm, 1), speed=self.ALIGN_SPEED)
        return True