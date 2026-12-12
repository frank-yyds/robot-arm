# GLUON 2L6-4L3 · 阶段一 A

新控制程序（不是在验机脚本上加）。分层：

```
ECB UDP / 帧 / CRC / 重试        arm/transport.py
关节配置 / 使能 / 参数 / 单位     arm/joints.py, arm/sca.py
URDF / FK / IK / 围栏             arm/kinematics.py, arm/fence.py
重力力矩 / 容量 / 预检（18.2）     arm/gravity.py
运动层（同步 PTP / 路径 / 中止）   arm/motion.py
执行器（独立后台程序，HTTP/SSE）   arm/executor.py
网页客户端（three.js）            web/
16.3 网页校准会话                 arm/calib.py
```

## 抬高 / IK（2026-11-15）

- 抬高不再把工具轴强转成 `(0,0,-1)`：保留当前工具轴、偏航自由；同一 XY 抬不到
  TCP z=150 时，依次尝试向底座收 1%–20%、工具轴朝 −z 倾斜 15°–90°、降低到
  z=148–130，取跳变最小的连续解。单关节总跳 >75° 仍拒绝，执行按 5° 拆段。
- `ik` 的完整姿态约束在误差 <2° 时用解析雅可比；轴方向约束仍用数值差分
  （180° 附近解析式会退化）。自检：`python3 tools/ik_check.py`。
- 10000 点扫描的 734 个“起点合法但抬高失败”已全部能生成连续计划；失败只剩
  “起点本来就在地面以下”的点。复核脚本：`tools/lift_guard_check.py`。

## 网页运行时状态（debug）

> 页面每 100 ms 把**当前**按钮亮/灰、可见性、文字，所有输入/下拉值和带 id 的显示文字写到 `runs/web_state.json`（只覆盖最新一份，不存历史）。
> 查看：`curl -s http://127.0.0.1:8770/api/debug/page_state`，或直接读 `~/robot-arm-data/runs/web_state.json`。

## 快速开始

**41.1（2026-12-04）：启动必须选一套配置，不选就不启动。** 两套并存：

| 名字 | 配置目录 | URDF |
|---|---|---|
| `old` | `config/`（和以前一样，内容没动） | `urdf/gluon_2l6_4l3.urdf` |
| `metal` | `config/metal/`（实测版，2026-12-09；**47.3 标定完以前只开放校准工具**） | `urdf/gluon_2l6_metal.urdf` |

选法：命令行 `--arm old|metal`，或者环境变量 `ARM_CONFIG=old|metal`（进程一启动就生效，
run 脚本和自检也一样）。选了哪个写进日志和 `/api/config` 的 `machine`。

```bash
cd arm-control
python3 -m arm.executor --arm old --port 8770                 # 旧臂，真机
python3 -m arm.executor --arm old --mock --port 8770          # 旧臂，无硬件模拟
python3 -m arm.executor --arm metal --mock --port 8770        # 金属臂，mock
python3 -m arm.executor --arm metal --port 8770               # 金属臂，真机（标定完以前只开放 47.3 校准）
ARM_CONFIG=metal python3 tools/metal_selfcheck.py             # 41.3 自检
tools/reg16_4a_run.sh --arm old                               # 16.4a 全套（必须给 --arm）
```

不选（或 `ARM_CONFIG` 写了不认识的名字）→ 执行器打印原因、退出码 2，不启动。
`metal` 不带 `--mock` → 真机（52 节 P39 起可以连；没标定完时门槛挡住：不进保持、拒绝一切运动，只开放 47.3 校准工具）。
`executor.json` 两套都读 `config/executor.json`（52.5 第 1 条；`config/metal/executor.json` 只是一份留痕，不读）。

- 执行器只读 `config/executor.json` 里的 ECB IP、端口、绑定地址、目录；搬到 Linux 小主机只改这个文件。
  （52.5 第 1 条：**两套臂都读这一份**，`config/metal/executor.json` 不读，只是 52 节之前的留痕。）
- 网页只是执行器的一个客户端；关掉网页执行器仍在跑。网页不直接发 CAN/UDP。
- 端口、心跳、状态推送频率都在 `config/executor.json`。

## 配置和版本

| 文件 | 内容 |
|---|---|
| `config/executor.json` | 绑定地址/端口、ECB IP、目录、心跳/推送频率、默认执行模式 |
| `config/joints.json` | 六关节 ID/SN/型号/sign/offset/EEPROM 限位/软件限位/速度/加速度/限流/设零日期/`sign_checked`；`expected_count`=6（带夹爪 7）、`gripper_installed`；**J2 已按 P03 改为 EEPROM ±95°、软件 ±90°** |
| `config/tcp.json` | TCP 预设 `flange` 0、`probe` 90（临针，未实测）、`gripper_tip` 161.65、`gripper_center` 139.15（后两者 ψ=−19.2°，未装） |
| `config/park.json` | 18.1 搁架外形包络 + 18.3 三个停机点 / 接住比例 / 失能顺序 / `park_side` |
| `config/park_state.json` | 停机时写入的 `parked_q`、I₀/I₁（运行时生成，不属于 config_version） |
| `config/kt.json` | 18.4 Kt 标定结果（`kt_eff`/`offset`/`r2`/日期）；标定后自动热重载 |
| `urdf/gluon_2l6_4l3.urdf` | 运动学唯一数据源（m；程序内换 mm） |

`config_version` = joints.json + tcp.json + URDF 三个文件的 sha256 前 12 位（按选中的配置算）。

`config/metal/`（41.2 + 52 节，数都照 `运动学参数_金属臂.md` 实测版 `84f27914` / URDF `855b07ab`）：
`joints.json`（§3 关节表；**52.1 第 3 条：`sign` 和 `eeprom_limits_deg` 留空/null，§7 的设计值放
`eeprom_limits_design_deg`**，门槛不看设计值，只看 `calibration.<J>` 里 47.3 写下的记录；
§8 限流：J2 6 A 且 `j2_bracket="6A"` → 启动阈值 6.5 A；`fence_bodies` 由
`tools/fence_bodies_from_urdf.py --apply` 从 URDF 生成（J5/J6 半径 = `wrist.motor_cylinder_r_mm` 28.7）；
`tcp_presets_expected`；`version` 已换成实测版）、
`tcp.json`（L 不变；probe 仍是 40.4 实测 89.0，和 §4 的 90 对不上，启动时打一条提醒）、
`park.json`（§9 的 P / 收拢点；**52.3：`pre_park_z_mm=189.6`，`contact_j4_z=null`**（原来 162.98 是
名义版推出来的、不是接住记录，已清）；`auto_park_disabled=true` → 停机回搁架关掉，只能扶持停机，
网页停机按钮灰掉并写明原因；**52.3 第 4 条：空闲 10 分钟不管这一项开没开，都一步规划回零位、
25% 速度、过力矩/围栏/路径碰撞，到了保持不失能**；G2 过了、PC 说了才改回停机回搁架）。
`urdf/gluon_2l6_metal.urdf` 是 PC 给的原件用 `tools/metal_urdf_import.py` 只改了名字
（base_link→base、joint1..6→J1..J6、joint6-flange→flange、flange→flange_link），几何没动。客户端拿控制权时比对，不一致拒绝一切运动命令。校准时 `zero_date`/`sign` 会改 joints.json，执行器会刷新版本，网页自动重新拿控制权。

## 16.3 网页校准（J6 → J5 → J4 → J3 → J2 → J1）

1. 打开网页 → 左栏 **校准（16.3）** → **打开校准向导**。
2. 选关节 → **开始**，确认臂已支撑。
   - 执行器先把其余关节全部失能；目标关节 **零扭矩使能**（电流模式，给 0 A），输出端可用手转。
   - 读电池电压（0xB7），<2.5 V 不做。
3. 面板实时显示角度/电机位置/电池/错误/模式/电流。按面板上的参考姿态说明，用手摆好。
4. **设为零位**：清 Homing → 当前位置设零 → 回读 |q|<0.05° → 写限位/限流/限速 → 存 EEPROM → 全部回读比对。任何不符：恢复原值、失能、报错。
5. **点动 +5°（电机正方向）**，看实际方向；按 16.1 关节表选 `sign=+1` 或 `−1`。选完自动回 raw 0 并失能。
6. 继续下一颗。六颗完成后，回“连接” → 连接真机 → 使能，进入 16.4 验收。

安全：校准期间每个关节的其余关节全部失能，臂必须支撑好；网页心跳断 0.5 s，执行器会自动结束校准并失能。

## 47.3 从零完整校准（金属臂，2026-12-09）

金属臂**不用 16.3 的“点动 +5° 看方向”**：全程手拨、电机零扭矩，零点取两头机械限位的中点
（用户 2026-12-08 定）。面板在“校准向导”里选中关节后出现，`/api/calib/m47/*`。

1. **开始**（零扭矩使能，和 16.3 一样）→ 选 J4 有没有挡块（47.2 第 3 条 f）。
2. **a 核方向**：按正方向手拨 10–20°，点“记起点读数”；再拨一次点“记”。两次方向一致才记
   `sign`（转得 <3° 不记；两次相反就停下，16.7）。
3. **b 量两头**：慢慢转到正方向机械限位，**轻轻碰到就停**，点“记 q+”；负方向同样点“记 q−”。
   行程和设计比（J2 200、J3 274、J4 292、J5 290，容差 ±4°）。
4. **c 以中点设零**：转到“读数 − m”在 ±0.5° 以内、扶住不动 → “以中点设零”
   （清 Homing → 设零 → 回读 |q| < 0.05°）。
5. **d 复测两头**：设完零再碰一次两头，填新 q+ / q− → 算 `offset`（≤0.5°）和重复性（行程差 ≤0.3°）。
6. **47.3 第 4 条 三层限位**：EEPROM = min(行程/2 − 5°, §7)，软件再收 5°，运动中再收 2°；
   J1、J6 用“线绷紧角度 − 10°”和 §7 比。点“写 EEPROM 限位并回读比对”。
   J2 限流 6 A **要用户说“换”才写**（不点头就不动，回读照旧）。
7. 六颗都做完：`/api/calib/m47/finish` 写 `calibration.<J>` 的记录，47.1 e 的门槛才放开
   （`arm/calibration.py` 的 `status()` / `require_calibrated()`；在那之前真机不会进保持、
   拒绝一切运动命令，网页显示“金属臂还没校准完：差 …”）。记录字段见 `calibration.RECORD_FIELDS`。
8. **搁架标定（47.3 第 5 条）**：零扭矩下把臂放到搁架上，网页 47.3 面板“读六个位置”+ 两头长度，
   `POST /api/park/calib47` 算 h / 外形（`arm/park_calib.py`，中线方向 = (cos q1, sin q1)）；
   判据全过才写 `park.json`（`poses.park`、`park_taught`、`parked_q`“手放”、名义接住高度、外形，
   并清 `contact_j4_z`）。`tools/park_calib.py` 现在是它的薄壳。
9. **断电重上电核零点**：`POST /api/calib/m47/check_zero`（六颗各零扭矩读一次、读完失能，
   和 `parked_q` 逐颗比 ≤0.5°）。
10. **从零开始**：`POST /api/calib/m47/reset_all`（清之前整份配置备份到 `~/robot-arm-data/配置备份/`）。

J4 走**机械限位分支**（用户 2026-12-12 定：打印挡块已经装上）：按 ±146° 两头量，零点取中点；
记录在 `config/metal/joints.json` 的 `calibration.j4_has_stop`（true）。真没装挡块时在面板上改成“没装”，
走“目测零点 + 线限位 ±140°”那组（47.3 第 3 条末尾）。


## 16.4 启动序列（零扭矩 + 成链）

`/api/enable`（网页“使能 J6→J1”）：

1. 握手 → 枚举 → 颗数（`expected_count`）和 ID↔SN 逐一核对，不符拒绝。
2. 用户确认臂有支撑。
3. J6→J1 一次一颗：先尽量设电流模式/0 A，再使能；使能后立刻再给 0 A，回读模式、电流、限流、速度限制、位置限位、母线电压，按 16.3 表核对。任何一项不过：这颗马上失能、整个启动停下、网页写明哪颗哪项。
4. 成链检查：比较母线电压；带 J7 时 B4AE 读数 +1.5 V；任何一颗比最高低 >1.0 V 报警并全部失能。
5. 全部通过：切 S 曲线模式（0x06），目标=当前位置，写 0x1F/0x20/0x21 并回读，就绪。
6. 启动流程不改写电机参数（限位/限流/限速只能走 16.3）。

注意：这颗固件失能时不回答位置/参数（只回 0xB7），所以“失能状态读位置”用零扭矩使能代替。B4AE 台架零扭矩试验还没做（J7 未接）。

## 直接执行 / 控制权 / 心跳

- `POST /api/acquire` 拿控制权（token）；同一时刻只认一个控制方，其他客户端只读。
- 状态推送 `GET /api/events?client_id=...`（SSE，20 Hz）；`/api/state` 可轮询。
- 网页每 200 ms 心跳；心跳断 0.5 s 时运动中止（原地保持）；控制权**不自动释放**（`control_stale_s=0`），正常关闭/刷新页面才主动 release。校准会话在 owner 还在时不会因心跳抖动结束。
- 执行模式 `preview` / `direct`：验收 1–6 期间默认 preview；验收通过后默认改 direct。direct 下点完立即执行，自动检查一项不少；运动中再点桌面被忽略；空格 = 停。
- 中止 = 把每颗目标改成当前位置，保持使能；全部失能只在“已回零且扶住”或通信完全断时。
- **启动容忍**：每段开始时，若某颗起始误差 >5°，允许 **1 s 内最多 3° 的反向空程**（J3 回差）；超过 3° 立即中止，1 s 后恢复原来的 >5°/0.3 s 判据。
- **抬高分支拦截**：抬高 IK 位置容差 0.5 mm；先试锁定/自由偏航和 J1/J3/J5 镜像种子，选连续且单关节跳 ≤30° 的解；仍无解则拒绝生成回零/停机计划。
- **离线直接兜底**：`plan_home/plan_park(..., allow_direct_fallback=True)` 才允许不走抬高的关节空间兜底；真机默认关闭，不能靠它绕过搁架/碰撞风险。
- **5° 目标拆段**：所有大动作自动拆成每段 ≤5° 的目标，避免驱动 0x0200“位置模式阶跃过大”。

## 接口

`GET /api/config`、`GET /api/state`、`GET /api/events`、`GET /api/kt/points`、
`POST /api/acquire|heartbeat|release|connect|enable|click|plan_click|execute|stop|jog|home|move_joints|move_tcp|move_through|tcp|yaw|exec_mode|calib/*`，
18 节新增：`POST /api/end_effector`、`/api/park`、`/api/park/unpark`、`/api/park/support`、`/api/recover`、
`/api/kt/goto`、`/api/kt/sample`、`/api/kt/fit`、`/api/kt/reset`、
`POST /api/trace/start`、`POST /api/trace/stop`、`GET /api/trace/status`。

运动接口（`move_joints`、`move_tcp`、`move_through`、click/jog/home）都由执行器重新检查软件限位、围栏、速度上限，不信任客户端。

## 高频采样（诊断，默认不常开）

网页左侧“高频采样（诊断）”按钮：默认 **六颗 × 100 Hz × 10 s**，写 `~/robot-arm-data/runs/trace_YYYYmmdd_HHMMSS.csv`。
每行一个关节：位置、目标、电流、速度（每 2 个样本）、错误（每 5 个样本）。

- 按需开 5–10 s；**不要常开**。ECB/CAN 是共享总线，100 Hz×六颗会占满带宽，
  运动/停止命令可能排队，反而影响安全和跟踪。
- 100 Hz 是目标值，实际取决于总线；网页会显示 `实际 Hz`，可能只有 40–60 Hz。
- 常开日志会很大：约 600 行/s，几百 MB/小时；网页本身只按 20 Hz 显示，用不到这么高。
- 采样时会和运动循环抢 `EcbTransport` 锁；诊断时人要在空开旁，随时准备按停。

## 24 节 A 组（2026-11-17）

- **A2 读数路径**：执行器运行期间只有它和 ECB 通信；`EcbTransport` 一把锁串行化请求，
  收到应答后丢掉紧跟的重复回包，超时之后先等 30 ms 再读空（`resync`）。trace 也不再直接
  抢 `link`，走 `JointBus.read_many_raw`（同一把总线锁）。工具（只读参数等）走执行器 HTTP 接口。
- **A3 读数合理性**：`JointBus.read_all` 记住每颗“上一次可信读数 + 时间”，新值超过
  `70°/s × 间隔 + 2°` 就单独再读一次；还不合理就标 `pos_invalid`，**不当保持目标/规划起点**，
  原始回包十六进制记进 CSV（`read_anomaly`）。第一次读数要两次一致才建立基准；连续 5 次
  新值彼此一致（臂被移走又停住）才重新锚定。`/api/state` 每颗带 `pos_read_at/pos_age_s/
  pos_invalid/mode_age_s`，网页超 0.5 s 灰显。
- **A3b 保持失效**：保持状态下偏 >3° 且 0.3 s 内继续远离 → 重发一次“模式 6 + 保持目标”；
  0.5 s 后还远离 → `hold_failure`：网页红色横幅 + 声音、停止接受新运动命令、其余照常保持、
  **不自动失能**；只有报失效的那颗有“单颗失能（二次确认）”按钮。
- **A4 clear_errors**：已使能的只清报警，不切模式、不失能；电源状态读不到（3 次）就不动这颗并
  报出来；只有确认电源≠1 或模式≠6 才置 `startup_done=False`。
- **A5 记录**：CSV 每行是 `cmd`（时间/关节/指令/值/回包）、`poll`、`status`（0x2B/0x55/0xFF
  5 Hz，节拍 <15 Hz 自动降到 2 Hz）、`read_anomaly`、`hold_resend`/`hold_failure` 等。
- **A6 报警锁存**：每次真机启动和每次“恢复”前逐颗读报警，非 0 先清再读，还不 0 拒绝运动并点名。
- **A7 使能重试**：某颗第一次使能无应答，单独再试一次，第二次才判失败。
- **A8 只读工具**：`tools/readonly_params.py`（走执行器接口）；读环路 P/I/D、滤波开关/带宽、
  位置环输出上下限、梯形速度/加速度、堵转能量、限幅相关量，原始值+IQ24/int 都记。
- **A9 停机侧**：收拢点/预停机点的 q1 取教的停机位置 q1（现在 92.181°），`park_side` 由它的
  符号推出来，配置里另存的相反就拒绝停机；接住高度记 `contact_j4_z`，以后差 >5 mm 原地保持；
  到预停机点静置 1 s 再采 I₀。

自检：`tools/read_path_check.py`（A2/A3，10 万次）、`tools/hold_fail_check.py`（A3b）、
`tools/a4_clear_check.py`（A4）、`tools/a6_latch_check.py`（A6）、`tools/park_side_check.py`（A9）、
`tools/readback_tick_check.py`（A5 节拍）。

## 26.2 / 26.7（2026-11-19）

- **读数**：运动/保持期间用 0x94 一条指令取位置/速度/电流（六颗一轮约 146 Hz）；
  没有 0x94 的段（22.2 扫描 read_full）用最近两次位置差分估速度。
- **趋势保护**（取代 16.4 第 7 条“落后应到位置”判法）：每拍算剩余距离 d、趋近速度 u、
  电流占比 ρ；u ≥ u_min 只记不中止；背离（u ≤ −1°/s 持续 0.3 s）分“没抵抗 / 被推走”；
  不动（|u| < u_min 0.5 s 且 |d| > 0.8°）分“卡住或力矩不够 / 不动”；兜底落后
  max(15°, v×2 s) 0.3 s；下探和停机贴搁架段仍用 max(3°, v×0.5 s)。每段 CSv 写
  `trend_segment` 一行（最大落后/最小 u/最大 ρ/触发类型）。
- **写目标**：走单独发送口（不排在读重试后面），0.06 s 后看速度是否朝目标起来，
  没起来重发一次并记 `write_resend`。
- **链路诊断**：`tools/link_quality_check.py`（抓包核对用）。实测 ECB 回包 0.43 ms，
  18000 请求 0 丢/0 迟到/0 重复；此前的“重试 2588 次”是读法造成的。

## 自检 / 模型

```bash
python3 tools/kinematics_selfcheck.py
python3 tools/gravity_selfcheck.py
python3 tools/task21_selfcheck.py     # 21.1 运动循环按停回归（segment/chunks/到位等待/停机/心跳）
python3 tools/task21_mode6_test.py --yes  # 21.3 真机模式 6 单目标大角度试验（用户在场）
python3 tools/ik_analytic_check.py    # 22.1 解析逆解：2000 随机回代/漏解/数值对比
python3 tools/j3_hold_stress.py --yes --cycles 20  # J3-HOLD 压测（真机）
PYTHONPATH=../旧资料/innfos-backup/_tools/pylibs python3 tools/probe_model.py
```

- URDF 自检 A/B/C/D/B′ + gripper_center：最大偏差 0.0051 mm（要求 ≤0.05 mm）。B′ = (0,85,0,0,0,0)，探针尖 (453.97, 234.0, 160.22)。
- 探针 `models/probe_L90.step` / `.stl`：包围盒 x/z ±20.000，y −2.5…90.000，体积 22.113 cm³，单实体有效。
- 夹爪 ψ：**70.8° 是托杯孔位，不是 ψ**。K 在 +y_f=90°、开合方向与 K 差 19.2°、开合方向偏 +x_f 侧为 70.8°，TCP x=开合方向−90°=**−19.2°**。已写进 `gripper_tip` / `gripper_center`，待 B1 现场复核。

大样本离线扫描（不连真机，只报失败点）：

```bash
python3 tools/roundtrip_sweep.py --points 10000 --workers 9
python3 tools/lift_audit.py --dir ~/robot-arm-data/runs/_sim/sweep_YYYYmmdd_HHMMSS
python3 tools/pair_reach.py --dir ~/robot-arm-data/runs/_sim/sweep_YYYYmmdd_HHMMSS --pairs 5000
```

- `roundtrip_sweep`：随机取六关节姿态，逐点规划“抬高→回零”和“抬高→收拢→预停机→1 mm 分步下降到 `descent_min_j4_z`”，不放 `allow_direct_fallback`；多进程、可 `--resume`。产物在 `~/robot-arm-data/runs/_sim/sweep_*/`：`failures_compact.txt`（一行一点）、`failures_by_point.*`、`failures.csv`、`summary.json`。
- `lift_audit`：把抬高 IK 每种子迭代 80→300 重搜失败点，分 `branch`（有精确解但单关节跳 >30°）和 `infeasible`（无解）。
- `pair_reach`：从点集里随机抽点对，A→B、B→A 各按 `move_joints` 规划一遍（关节空间直线、5° 拆段、起点围栏、目标/中间点围栏+力矩）；产物 `pair_failures_compact.txt`、`pair_failures.csv`、`pair_summary.json`。

## 迁移到 Linux 小主机

- 只依赖 Python 3、numpy；没有 macOS 专有调用。
- 改 `config/executor.json` 的 `bind_host`（例如 `0.0.0.0`）、`ecb_ip`、目录；网页地址改成小主机 IP。
- `serve_web: false` 可以只跑 API，由别的前端连接。
- 日志在**项目外**的 `~/robot-arm-data/runs/`（2026-12-12 起，用户定；`config/executor.json` 的 `runs_dir` 写绝对路径；不写时默认 `~/robot-arm-data/runs`，可用环境变量 `ROBOT_ARM_DATA` 改）。每次连接一个 CSV；每条命令和每次轮询都记录。仓库里的 `runs/` 不再产生。

## 18 保护与停机（2026-11-09，P05–P07 / v8）

- **18.2 力矩模型**：`arm/gravity.py` 按 18.2 质点表算 J2–J5 的静态重力力矩（J1/J6 不检查），
  核对值表 8 行全部在 ±0.05 N·m 内（`python3 tools/gravity_selfcheck.py`，实测最大 0.005）。
  容量：J2 = min(支架, 回读限流×1.91)，支架 = `j2_bracket` 为 PLA 时 **8**、PETG100 时 12
  （P08-9；4 A 时仍是 7.64）；J3 = 6.5，J4/J5 = 2.3（Kt 标定后改 min(2.3, Kt_eff×限流)）。
- **预检**：每条路径的起点、终点、10 个插补点都查；任一点 |τ| > 0.8×容量 → 拒绝并写明关节/N·m。
  被拒绝时先试“远端先收”（先 q4–q6 到目标，再走 q1–q3），还不过再反序试一次
  （先 q1–q3，再 q4–q6），两次都不过才拒绝（P08-10）。点动、回零、停机同一套检查。
  保持中 τ/容量 >70% 连续 30 s → 网页提醒。`end_effector = gripper` 且 J2 回读 ≤4.5 A → 警告，
  容量仍按 7.64 算，所以带爪、前臂水平的姿态会被拒绝（故意）。
- **18.1 搁架**：v9/P08 起以 Mac 本地模型为正式版（`结构件/老搁架/park_rest_local.*`）：底座本体
  **100（沿管）×96**，4 个 16×16 脚耳在 ±x 侧（孔位沿管 ±35、横向 ±56；横向实际 122），
  顶部 80×44、高 127、V 槽尖 109/口宽 36；网页按 `config/park.json` 画占位（100×122），
  位置由 `park_side` 决定（−1 → (37.3, −290)）。围栏不把搁架当障碍。18.1a 腕托暂不建。
- **18.3 停机**：网页“停机”取代“全部失能”。前提三项勾选 + J2 限流与末端匹配；
  **只对 `end_effector = flange` 开放**（18.1a：带爪等腕托，先用扶持停机）。
  序列：抬高 → 收拢+折腕+转 J1（−90,30,30,90,0,0）→ 预停机点（−90,76.5,13.5,90,0,0，
  停 1 s 读 I₀）→ **1 mm/步分步下降找接触**（q2+q3=90，每步读 J2；J2 电流 ≤0.5·I₀ 算接住，
  再多走一步、读 I₁；最低到 J4 轴 z=130.5，仍没接住就回预停机点保持、不失能）
  → 写 `parked_q`（失能前最后一次读到的值）→ 按 J6→J5→J4→J3→J2→J1 每 0.5 s 失能一颗，
  每颗之后读**其余还使能的**关节，任一变化 >1° 就把刚失能的这颗重新使能到保持并停止。
  “扶持停机”仍保留（零位 + 扶住 + 二次确认）。启动后和 `parked_q` 差 >2° → **硬拦**：
  拒绝一切运动，网页点“已确认”才解除；“抬回预停机点”把 J2/J3 抬离搁架。
  中止保持状态只有三个出口：**恢复**（`/api/recover`，网页按钮）、停机、扶持停机；不先恢复，
  普通运动命令会被拒绝。
- **18.4 Kt**：网页“Kt 标定向导”。标定点（J2 4 点；J3/J4 共用 (0,0,90,0,0,0) 挂 0/0.25/0.5/1 kg；
  J5 等夹爪装回）。每个点零速保持 **2 s** 后取 20 个样本；同时记 **0x53 原始满量程**、
  **0x04/0x59 的原始 24 位计数**、0x59×0x53 换算的限流、以及该点的 **(目标−实际) 位置误差**
  （18.4 的 J4 1 kg <0.5° 用）。拟合带符号，拟出负 Kt 记 `kt_sign=-1`，不取绝对值。
  `τ = Kt_eff·I + b` 线性拟合，结果写 `config/kt.json`，J4/J5 容量改成 min(2.3, Kt_eff×回读限流)。
  **状态：代码完成，等硬件。**
- **16.4 随 P05/P06 改**：中止阈值改成“误差 >5° 且 0.3 s 不再下降”（驱动不返回内部插补目标，
  所以按“误差不再下降”判）；回零去掉“先收 J5 / 收臂到 (0,30,30)”两段，抬高后一步插补回零位；
  围栏水平半径 480 → 490；新增**起点围栏检查**（起点在外只允许零扭矩拖动或先竖直抬高再回零，
  抬高段在 TCP z<100 时放宽离地检查）。

## 当前状态（2026-11-09）

- 16.1 自检通过；16.2 模型通过（用户还没打印）；16.3 J6 已设零但方向未核对，其余未做；硬件当前离线（ping 192.168.1.30 不通）。
- 16.4 零扭矩启动/成链检查代码已写，等硬件上电、并先在 B4AE 台架验证；16.4/16.6 实机验收未做。
- 16.5 网页、点击、预演、直接执行、SSE、控制权、心跳、空格停已实现；3 点实机验收未做。
- 18.1 网页占位已画（100×122）；18.2 模型/预检/自检通过（mock + 离线模型）；18.3 停机
  （含 1 mm 分步下降、J2 判定、重启硬拦 + 已确认、扶持停机）在 mock 上跑通（mock 电流恒 0，
  接住判定只验证流程）；18.4 Kt 采样（0x53/原始计数/err_deg）/带符号拟合代码完成。
  **18.2 实机核对、18.3 实机停机、18.4 挂重标定都还没做**（等硬件；18.3 要等 16.4 跑通）。


## 2026-11-07 补丁 P02 / P03 对应

- **P03 J2 限位**：EEPROM ±95°、软件 ±90°（机械限位 ±100°）。`config/joints.json`、URDF、`kinematics._limit_arrays` 已改；电机里的旧值如果是 ±110°，用网页“按配置写限位/限速（不动零位）”或 `tools/write_limits.py --joint J2 --yes` 写一次。
- **P03 B′**：实物核对用 q2=85°，探针尖 (453.97, 234.0, 160.22)，不再用 q2=90 的 B 做实物核对（B 仍保留给 FK 自检）。
- **P03 方向简化说法**：J2/J3/J4/J6 轴沿 y，上面一头往 +x = 正；J1/J5 从上往下看逆时针 = 正；夹爪张开 = 正。校准面板已显示。
- **P02 夹爪**：`config/gripper.json` + `tools/gripper_zero.py`（read/zero/sign/status）。B4AE 装好、且在第十一节 B4AE Homing 试验之后才读零点；贴软垫之前读；装滑块后只允许零扭矩读，不发位置/速度/电流指令。B4AE 现在不在总线上（scan 6 颗），未实测。

## 网页三维拖动 / 手动测量

- **3D 拖动末端**：勾选后 TCP 处出现三轴抓手（红 x、绿 y、蓝 z，1 mm 一格）。拖动改 TCP 的三维位置，工具轴保持 −z、偏航用滑块；松手后预演模式只画预览，直接执行模式立即下发。抓手位置在选中时取当前 TCP，“抓手回到当前 TCP”可复位。
- **手动测量**：零扭矩拖动（所有关节 0 A）时用手把末端拉到已知点，网页实时显示由电机读数算出的 TCP；可填实际 x/y/z 记录偏差，表格保留最近 20 条，CSV 在 `~/robot-arm-data/runs/measure.csv`。
- 三维/二维切换：勾选 3D 时网格点击被忽略，关掉后仍可点网格（z=20）。

## 网页左栏分块

- 左栏每块标题右侧有箭头：点标题或箭头收起/展开该块；顶部 **全部收起 / 全部展开** 一键切换。
- 收起只隐藏控件，按钮原有的亮/灰、快捷键（空格停）和控制权不受影响。
- 收起状态记在浏览器 `localStorage`（键 `gluon.left.collapsed.v1`），刷新后保持；换浏览器或清缓存后回到全部展开。
