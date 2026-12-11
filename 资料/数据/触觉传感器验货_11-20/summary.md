# 触觉传感器到货验货（2026-11-20）

> 对应 `Mac_agent待办.md` v23 第三十三节。本轮**只做验货**（33.4 第 1 条 + 按压响应 + 33.1 的“先停下”检查）；
> 33.4 第 2–7 条（零点统计、压力对秤、压力中心、切向力、钢件、尺寸）**推迟**。
> 不碰真臂、不碰夹爪；未发清零命令，未改任何寄存器。

## 结论

| 项 | 甲 | 乙 |
|---|---|---|
| 认得出（33.4-1） | 过：S2015 / 52 点 / 地址 3 / v1.0.0 | 过：S2015 / 52 点 / 地址 3 / v1.0.0 |
| 空载帧率 | ~108 Hz，X/Y/Z 全 0 | ~108 Hz，X/Y/Z 全 0 |
| 指肚按压响应 | 过：热力图亮，52 点摸过都有反应 | 过：热力图亮，试过无异常 |
| 发烫 / 异味 | 没有 | 没有 |
| 硅胶破损 / 鼓包 | 没有 | 没有 |
| 空载顶 25.5 N | 没有 | 没有 |

验货结论：**两颗都是好的**。接收端本身也正常。

遗留现象：图形界面（paxkit）下出现过 **stall**（丢帧后不再发请求）和一次 **USB 串口掉线**
（`OSError: [Errno 6] Device not configured`）。命令行连续跑 75 / 180 / 300 s 均未复现，
判断是 paxkit GUI 侧的脆弱性（它照 PXSR 的逻辑，丢一帧后不自动重发），不是传感器损坏。
详见回报 `回报/回报_2026-11-20_C组.md`。

## 环境

- 接收端：`/dev/cu.usbmodem5C930246721`，`1A86:55D3`，产品名 `USB Single Serial`，序列号 `5C93024672`（CH343）。
- 工具（按 33.1 装在项目仓库外，各自独立 venv，Python **3.12.15**）：
  - `~/third_party/paxini-toolkit`（paxkit），commit `71ba402`
  - `~/third_party/paxini-sdk`（备用/交叉验证），commit `79c8214`
- 本机没有 python3.12；先用 3.13 装 paxkit 失败（`UsbSensor` 的 `_handle()` 方法与 3.13 起
  `threading.Thread._handle` 属性撞名，报 `'_thread._ThreadHandle' object is not callable`），
  后用 `uv python install 3.12` 装 CPython 3.12.15 重建两个 venv，`--sim S2015` 与真机都正常。
- 双击启动图形界面：`~/third_party/启动paxkit.command`。
- 数据：`~/third_party/paxini-toolkit/data/logs/2026-11-20-234806.csv`（75 s）、
  `2026-11-20-234933.csv`（180 s），按 33.5 不进项目；两次空载录制都是 0，
  因为按压没落在录制窗口内，不能当压力证据。

## 诊断脚本

- `probe_serial.py`：底层串口探针，向地址 0–8 发版本查询并打印原始回包。
  用法：`~/third_party/paxini-toolkit/.venv/bin/python probe_serial.py [端口]`

## 下一步（以后做）

33.4 第 2–7 条，按 `待Mac确认.md` C3–C8 回报。正式长记录建议：
- 用命令行而不是 GUI（GUI 更容易 stall）；
- 单段录短一点，或写一个“超时就重发/自动重连”的读取脚本（paxini-sdk 是 MIT，可自己写）；
- 记录到 stall 的次数和时刻，判断是否触发 33.1 的“USB 反复断开”。
