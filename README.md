# 2024 智能物流搬运小车 · 上位机（Python）

> 第八届湖南省大学生工程实践与创新能力大赛 · 智能物流搬运赛项 · 上位机程序  
> 适配新数据帧协议的视觉识别 + 运动控制 + 全流程任务调度上位机

本项目是一套基于 **Python + OpenCV + PySerial** 的智能物流搬运小车上位机，负责：

- 通过串口按新数据帧协议控制下位机底盘（8 字节速度帧）与车身执行机构（5 字节动作帧）；
- 通过双 USB 相机完成二维码识别、物块颜色/位置检测、色环识别与白线检测；
- 串联“读码 → 原料区抓取 → 粗加工区放/取 → 暂存区平面放置 → 第二轮抓取 → 同色码垛 → 返回启停区”的完整比赛流程；
- 提供可选的淘晶驰串口屏任务码显示与离线协议自检脚本。

---

## 目录

- [项目结构](#-项目结构)
- [系统架构](#-系统架构)
- [比赛任务流程](#-比赛任务流程)
- [通信协议](#-通信协议)
- [快速开始](#-快速开始)
- [参数标定速查表](#-参数标定速查表)
- [竞赛规则与计分](#-竞赛规则与计分)
- [上车检查清单](#-上车检查清单)
- [文档与参考](#-文档与参考)

---

## 项目结构

```
2024_logistics_car_hmi/
├── main.py                  # 主程序入口：现场配置 + 全流程任务
├── Car.py                   # 整车任务逻辑（走位、视觉对准、放置/抓取/码垛）
├── Uart.py                  # 新协议帧编解码 + 50Hz 流式发送 + 动作帧交互
├── Vision.py                # 图像算法（HSV 色块、Hough 色环、二维码、白线）
├── Camera.py                # 相机采集封装（后台线程、超时扫描）
├── Hmi.py                   # 可选：淘晶驰串口屏任务码显示
├── protocol_test.py         # 离线自检：协议帧编解码 + 串口逻辑（无需硬件）
├── car_test.py              # 底盘走位测试
├── uart_test.py             # 串口/动作帧联调测试
├── vision_test.py           # 视觉识别联调（实时显示）
├── requirements.txt
├── .gitignore
└── docs/
    ├── 开发与调试说明.md          # 协议实现、控制模型、视觉算法、标定与修复记录
    ├── 数据帧格式说明.md          # 协议说明整理版（Markdown）
    ├── 数据帧格式说明.docx        # 协议原始文档
    ├── 竞赛规则_智能物流搬运.md   # 赛项规则整理版（Markdown）
    └── 竞赛流程与评审规则_智能物流搬运赛项.pdf  # 官方规则原文
```

---

## 系统架构

```mermaid
flowchart LR
    subgraph Base[竞赛场地]
        UI[主控上位机<br/>main.py]
        T[串口下位机<br/>STM32 / 运动控制板]
        CF[前视相机 camF<br/>二维码 · 白线]
        CG[抓取相机 camG<br/>物块 · 色环]
        SCREEN[可选：串口屏<br/>t0.txt 任务码]
    end
    UI -->|car.move_to_xxx / place / pick / stack| CarDict
    CarDict[Car.py<br/>任务状态机] -->|底盘速度 8 字节串口帧| T
    CarDict -->|动作帧 5 字节| T
    T -->|0x01 动作完成 / 0x42 一键启动| CarDict
    CF --> Camera
    CG --> Camera
    Camera[Camera.py] --> Vision
    Vision[Vision.py<br/>OpenCV] --> CarDict
    CarDict -->|213+123 格式| SCREEN
```


---

## 比赛任务流程

```mermaid
flowchart TD
    A[等待按下 KEY · 接收 0x42] --> B[前往二维码区 · 识别任务码]
    B --> C[显示任务码 · 串口屏可选]
    C --> D[前往原料区 · 抓取第一批 3 个物料]
    D --> E[前往粗加工区 · 平面放置第一批]
    E --> F[从粗加工区抓回第一批物料]
    F --> G[前往暂存区 · 平面放置第一批]
    G --> H[返回原料区 · 抓取第二批 3 个物料]
    H --> I[前往粗加工区 · 平面放置第二批]
    I --> J[从粗加工区抓回第二批物料]
    J --> K[前往暂存区 · 同色码垛第二批]
    K --> L[返回启停区 · 结束]
```

对应代码 `main.py`：

| 序号 | 方法 | 说明 |
| --- | --- | --- |
| 0 | `wait_for_start()` | 等待下位机 0x42 一键启动帧 |
| 1 | `move_to_qr()` → `qr_task()` | 识别 6 位任务码，校验每位属于 1/2/3 |
| 2 | `move_to_material()` → `material_first_times_task()` | 第一批原料区转盘抓取（mode 12） |
| 3 | `move_to_store()` → `store_first_times_task()` | 粗加工区平面放/取（mode 13 / 11） |
| 4 | `move_to_temp()` → `temp_first_times_task()` | 暂存区平面放置（mode 13） |
| 5 | `back_to_material()` → `material_second_times_task()` | 第二批原料区抓取（mode 12） |
| 6 | `move_to_store()` → `store_second_times_task()` | 第二批粗加工区放/取（mode 13 / 11） |
| 7 | `move_to_temp()` → `temp_second_times_task()` | 第二批暂存区同色码垛（mode 14） |
| 8 | `back_to_begin()` | 返回启停区并停车 |

色环颜色顺序不再硬编码：`Car.scan_ring_colors()` 通过视觉识别三个色环并按其排列方向排序（图像 y 从小到大），失败时兜底 `[1,2,3]` 且下次到达重试；物料按任务码顺序放/取，码垛时按同色放置。

---

## 通信协议

完整协议见 [`docs/数据帧格式说明.md`](./docs/数据帧格式说明.md)，实现细节见 [`docs/开发与调试说明.md`](./docs/开发与调试说明.md)。

### 底盘移动模式（上位机 → 下位机，8 字节，50Hz 持续发送）

| 字节 | 位域 | 含义 |
| --- | --- | --- |
| Byte0 | 8 bit | 包头 `0xA5` |
| Byte1 | 8 bit | 模式 `0x01`（底盘移动） |
| Byte2 | bit9~bit2 高 8 位 | 前后速度（10-bit），向前为正 |
| Byte3 | bit9~bit2 高 8 位 | 左右速度（10-bit），向右为正 |
| Byte4 | bit11~bit4 高 8 位 | 角度×10（12-bit），顺时针为正 |
| Byte5 | bit1-2 / bit3-4 / bit5-8 | 前后速度低 2 位 / 左右速度低 2 位 / 角度值低 4 位 |
| Byte6 | bit7-6 / bit5-4 / bit3-0 | 2 位前后方向 / 2 位左右方向 / 4 位角度方向（正=1，负=0） |
| Byte7 | 8 bit | 包尾 `0x5A` |

> 注：数据帧说明原文篇幅写“7 字节”，但标注为“（8 字节）”且表格为 Byte0~Byte7，代码按 8 字节实现；上车前建议与下位机固件核对。

**速度换算**：1 速度单位 ≈ 10 mm/s；减速特性按文档“速度 200 减速距离≈20cm、速度 100 减速距离≈5cm”反推减速度约 10000 mm/s²。

### 车身动作模式（5 字节，同一帧重复 5 次，等待 `0x01` 完成帧）

| 字节 | 含义 |
| --- | --- |
| Byte0 | `0xA5` |
| Byte1 | `0x02` |
| Byte2 | 动作模式：`11` 地面抓取 / `12` 转盘抓取 / `13` 地面放置 / `14` 堆叠 |
| Byte3 | 物料颜色：`1` 红 / `2` 绿 / `3` 蓝 |
| Byte4 | `0x5A` |

### 下位机 → 上位机

| 字节 | 含义 |
| --- | --- |
| `0x01` | 车身动作完成帧（连续发 5 次，间隔 5ms） |
| `0x42` (66) | 一键启动（按下 C 板 KEY 后连续发 5 次，间隔 5ms） |

---

## 快速开始

### 环境要求

- Python 3.8+（开发与测试环境：Windows + Python 3.13）
- 依赖见 `requirements.txt`：`pyserial`、`opencv-python-headless`、`numpy`

```bash
pip install -r requirements.txt
```

> 若使用 `vision_test.py` 实时显示窗口，请安装带 GUI 的 `opencv-python` 替代 `opencv-python-headless`。

### 运行前配置

打开 `main.py` 顶部现场配置：

```python
COM_PORT = "/dev/ttyUSB0"     # Windows 调试可改 'COM3' 等
CAM_F = 0                     # 前视/巡线相机
CAM_G = 1                     # 抓取/放置相机
CENTER_SZ = (238, 246)        # 色环识别中心点
CENTER_WK = (238, 246)        # 物块识别中心点
CORRECT_TIMES = 5             # 视觉对准最大迭代次数
HMI_PORT = None               # 例如 '/dev/ttyUSB1'；None 表示不启用串口屏
WAIT_KEY_START = True         # True=等待 KEY 启动帧(0x42)；调试可设 False
```

### 常用命令

```bash
# 1. 离线协议与串口逻辑自检（无需硬件）
python protocol_test.py

# 2. 视觉联调（实时显示识别框、颜色、白线角度与二维码）
python vision_test.py

# 3. 串口与动作帧联调（短距离前进/平移/旋转 + 一次动作）
python uart_test.py

# 4. 仅底盘走位联调（不做视觉/抓取）
python car_test.py

# 5. 完整比赛流程
python main.py
# 调试时跳过等待一键启动帧
python main.py --no-wait
```

### 历史与纪念

本项目基于往届/旧版 HC-SR04、旧 5 字节动作协议的上位机代码重构而来，适配 2024 年赛项的新数据帧格式与双相机视觉流程。重构后代码仅完成离线协议、视觉合成图与流程仿真验证，**上实车前务必按下方清单低速联调**。

---

## 参数标定速查表

| 位置 | 常量 | 默认值 | 作用 / 调整时机 |
| --- | --- | --- | --- |
| `Uart.py` | `SPEED_UNIT_MMPS` | `10.0` | 速度单位→mm/s；实走偏长/偏短时改 |
| `Uart.py` | `DECEL_MMPS2` | `10000.0` | 减速模型；滑行过冲/不足时改 |
| `Uart.py` | `DEFAULT_MOVE_SPEED` | `150` | 长距离默认速度值 |
| `Uart.py` | `FINE_MOVE_SPEED` | `25` | 视觉对准/精调速度值 |
| `Uart.py` | `MAX_ROT_SPEED_DPS` | `120.0` | 旋转最大角速度 |
| `Uart.py` | `ROT_DECEL_DPS2` | `400.0` | 旋转减速度 |
| `Uart.py` | `ACTION_REPEAT` / `ACTION_REPEAT_DELAY_S` | `5` / `0.008` | 动作帧重发次数与间隔 |
| `Uart.py` | `ACTION_TIMEOUT_S` | `10.0` | 等待 0x01 超时 |
| `Car.py` | `PIXEL_TO_MM` | `0.2` | 视觉像素→毫米 |
| `Car.py` | `FORWARD_SIGN` | `1.0` | 前后方向符号 |
| `Car.py` | `LATERAL_SIGN` | `-1.0` | 左右方向符号（右为正） |
| `Car.py` | `ALIGN_DEADBAND_PX` | `6` | 对准死区（px） |
| `Car.py` | `ALIGN_MAX_STEP_MM` | `60` | 单次视觉修正最大步长 |
| `Car.py` | `RING_SPACING_MM` | `150.0` | 相邻色环中心间距 |
| `Car.py` | `MATERIAL_SKIP_WAIT_S` | `10.0` | 原料区首见即目标色等待策略，设 0 关闭 |
| `Vision.py` | `HSV_RANGES` | 见源码 | 红/绿/蓝 HSV 阈值 |
| `Vision.py` | `MIN_BLOCK_AREA` / `MIN_BLOCK_SIDE` | `150` / `8` | 物块最小面积/边长 |
| `Vision.py` | `BLOCK_MIN_FILL_RATIO` | `0.25` | 物块包围盒掩码填充率，过滤空心环 |
| `Vision.py` | `HOUGH_DP` / `HOUGH_MIN_DIST` / `HOUGH_PARAM1` / `HOUGH_PARAM2` | `1.2` / `50` / `100` / `30` | 色环 Hough 参数 |
| `Vision.py` | `RING_MIN_RADIUS` / `RING_MAX_RADIUS` | `12` / `160` | 色环半径范围 |

完整标定步骤见 [`docs/开发与调试说明.md`](./docs/开发与调试说明.md) 第 5 节。

---

## 竞赛规则与计分

详情见 [`docs/竞赛规则_智能物流搬运.md`](./docs/竞赛规则_智能物流搬运.md)。初赛现场评分核心：

| 任务 | 内容 | 计分要点 |
| --- | --- | --- |
| 读码与显示 | 正确读取二维码并在显示装置显示任务码 | 读码 4 分 + 持续显示 2 分 |
| 原料/粗加工区抓取 | 按任务码顺序每批 3 个物料放上车 | 每个正确抓取并放上车 2 分，共 24 分 |
| 粗加工区放置 | 按任务码顺序垂直放到对应色环 | 1~6 环分别 15/10/7/5/3/1 分，倾倒 0 分 |
| 暂存区放置 | 第一批平面放置；第二批同色码垛在第一层上 | 同第一层；不影响第一层成绩 |
| 返回启停区 | 在规定时间内回到启停区 | 4 分 |

> 现场初赛 70 分折算：`C = 70 × 本队得分 / 参赛队最高得分`。每轮调试 4 分钟、运行 4 分钟；开始后不得再接触机器。

---

## 上车检查清单

- [ ] `python protocol_test.py` 输出“全部离线自检通过”
- [ ] 串口抓包确认 Byte0=`A5`、Byte7=`5A`、Byte1=1/2 及 Byte5 低位拼接正确
- [ ] 实测前进/后退/左右方向与 Byte6 方向位一致
- [ ] 标定 `SPEED_UNIT_MMPS` 与 `DECEL_MMPS2`（低速短距离先测）
- [ ] 确认动作模式 11/12/13/14 与颜色 1/2/3 对应正确，每次动作收到 5 个 0x01
- [ ] 确认按下 KEY 后上位机能收到 0x42 并启动（或调试用 `--no-wait`）
- [ ] `python vision_test.py` 识别颜色、色环、二维码、白线正常
- [ ] 确认视觉对准方向符号 `FORWARD_SIGN` / `LATERAL_SIGN` 使误差收敛
- [ ] 确认三个色环间距与实际一致，`scan_ring_colors` 排序方向与平移方向一致
- [ ] 先跑 `car_test.py` 确认走位不越线（越过车道进入其他颜色区将导致比赛结束）
- [ ] 现场每轮运行不超过 4 分钟；机器人停止 15 秒即本轮结束

---

## 文档与参考

- [`docs/开发与调试说明.md`](./docs/开发与调试说明.md)：通信协议实现、运动控制模型、视觉算法、参数标定、重构修复记录
- [`docs/数据帧格式说明.md`](./docs/数据帧格式说明.md)：下位机数据帧格式整理（Markdown 版）；原始 docx 见本地压缩包
- [`docs/竞赛规则_智能物流搬运.md`](./docs/竞赛规则_智能物流搬运.md)：赛项评分与现场规则整理（Markdown 版）；原始 PDF 见本地压缩包
- 致谢与纪念：感谢队友与指导老师在备赛期间的协作；本仓库由 `@GenTiCc` 整理并留作纪念，愿每一次调试都不白费。
