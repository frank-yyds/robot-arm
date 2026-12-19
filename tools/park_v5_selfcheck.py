#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第四十五节 45.3 第 4 条自检（mock；金属臂配置；不碰真臂）。

    ARM_CONFIG=metal python3 tools/park_v5_selfcheck.py

覆盖：
  ① 搁架几何换成 v5（47.1 c 实测版位置）：B 系外形 x −45…45、y −323…−283、z 0…168.5
     （网页 3D 占位和 39.1“臂在搁架上方”的判断都用它）
  ② 停机的数：收拢点、预停机点不变；下限 151.9（47.1 d，J2 87.2°）
  ③ 第一次停机的接触高度判据（45.3 第 3 条；47.1 第 3 条换实测版重跑）：
     - 名义接住高度 156.0、容差 5 mm 在配置里；
     - mock 在 156.0 给“接住” → 停机全流程走完，record 为 first（不误拦）；
     - mock 接住高度改 162（比名义高 6.0）→ 原地保持、不失能、提示文字对；
     - 改 160（高 4.0）→ 照常停机；
     - 有了第一次记录以后按记录比（18.3 第 5 步），名义值不再用。
  ④ 臂在 v5 上方（停机姿态）时点“回零”：先插一段 J2 单独抬到 30°（39.1）。
  ⑤ 旧臂配置（v3）在 +y 侧时外形/判断和改之前一样（切回旧臂回归）。

停机全流程在 mock 里走一遍要几十秒到几分钟，用 --skip-full 可以只跑判据单元。
"""
from __future__ import annotations

import json
import shutil
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from arm.executor import Executor  # noqa: E402
from arm.motion import MotionError  # noqa: E402

FAILS: list[str] = []

# 45.3 第 1 条 / 待办第四十五节：v5 的 B 系外形
# 47.1 c、d（2026-12-09）：换成实测版——搁架在用户贴的位置（近端面离 J1 轴约 283），
# 平底 138.5、接住高度 156.0、分步下降下限 151.9（由 J2 限位定，不随搁架变）。
V5_CENTER = (0.0, -303.0)
V5_X = (-45.0, 45.0)
V5_Y = (-323.0, -283.0)
V5_Z = (0.0, 168.5)
NOMINAL_CONTACT = 156.0          # 45.3 的临时值；标定以后换成配置里的（见下）
DESCENT_MIN = 151.9              # 47.1 d；64.1（PC 12-19）改成 146.0，以配置为准
# 64：59.3 第 8 步用臂量过搁架、64.1 改了下限以后，这几样都以 park.json 为准；
# 标定前的设计值留着，只用来打印“和设计差多少”。
try:
    from arm import config as _cfgmod0
    _P0 = _cfgmod0.load_park() or {}
    _S0 = _P0.get("shelf") or {}
    _cx, _cy = [float(v) for v in (_S0.get("center") or V5_CENTER)[:2]]
    _bxf, _byf = float(_S0.get("bxf") or 90.0), float(_S0.get("byf") or 40.0)
    V5_CENTER = (_cx, _cy)
    V5_X = (_cx - _bxf / 2, _cx + _bxf / 2)
    V5_Y = (_cy - _byf / 2, _cy + _byf / 2)
    V5_Z = (0.0, float(_S0.get("height") or V5_Z[1]))
    SEAT_AXIS = float(_S0.get("seat_axis_z") or NOMINAL_CONTACT)
    U_FLOOR_Z = float(_S0.get("u_floor_z") or 138.5)
    if _P0.get("nominal_contact_j4_z") is not None:
        NOMINAL_CONTACT = float(_P0["nominal_contact_j4_z"])
    if _P0.get("descent_min_j4_z") is not None:
        DESCENT_MIN = float(_P0["descent_min_j4_z"])
except Exception:  # noqa: BLE001
    SEAT_AXIS, U_FLOOR_Z = 156.0, 138.5
N = NOMINAL_CONTACT
PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}


def check(name, ok, detail=""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}  — {detail}")
    if not ok:
        FAILS.append(name)
    return {"name": name, "ok": bool(ok), "detail": str(detail)}


def mk_exec(idle=3600):
    cfg = {"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
           "idle_park_s": idle, "push_hz": 50, "state_push_hz": 50,
           "runs_dir": tempfile.mkdtemp(prefix="runs45_")}
    e = Executor(cfg)
    e.connect("mock")
    return e


def setq(e, q, shelf=False):
    e.bus.q.update({f"J{i+1}": float(q[i]) for i in range(6)})
    e.bus.target.update(e.bus.q)
    e.bus._targets.update(e.bus.q)
    e.bus.startup_done = True
    e._on_shelf = shelf


def wait_park(e, timeout=600.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        ph = (e.park_step or {}).get("phase")
        if not e.park_active and ph in ("parked", "contact_mismatch",
                                        "catch_failed", "aborted", "disable_aborted",
                                        "disable_fault", "error"):
            return ph
        if not e.park_active and not (e._park_thread and e._park_thread.is_alive()):
            return ph or "idle"
        time.sleep(0.05)
    return "timeout"


def close(e):
    try:
        e.disconnect()
    except Exception:  # noqa: BLE001
        pass


# ---------------------------------------------------------------- ① ① 几何
def check_geometry():
    r = []
    e = mk_exec()
    pk = e.park_config()
    sh = pk.get("shelf") or {}
    cx, cy = sh.get("center") or [None, None]
    # 52.6 第 1 条：47.3 第 5 条标定过的值按公式算出来（−302.997、高 168.512 这类），
    # 和 45.3 的临时值差在 0.02 mm 以内
    ok_c = abs(cx - V5_CENTER[0]) < 0.05 and abs(cy - V5_CENTER[1]) < 0.05
    r.append(check(f"① 搁架中心 {V5_CENTER}", ok_c, f"{cx}, {cy}"))
    bxf, byf = sh.get("bxf"), sh.get("byf")
    h = sh.get("height")
    ok_b = (bxf == 90.0 and byf == 40.0 and abs(h - V5_Z[1]) < 0.05)
    r.append(check(f"① 外形 90 × 40 × {V5_Z[1]}（底板 x ±45、沿管 40、含胶高 {V5_Z[1]}）", ok_b,
                   f"bxf={bxf} byf={byf} height={h}"))
    # 正投影：中心 + 半宽（含 10 mm 余量）
    fp = e.motion.shelf_footprint(pk) if e.motion else None
    ok_fp = (fp and abs(fp["cx"] - cx) < 1e-9 and abs(fp["cy"] - cy) < 1e-9
             and abs(fp["half_side"] - (float(bxf) / 2 + 10.0)) < 1e-6
             and abs(fp["half_along"] - (float(byf) / 2 + 10.0)) < 1e-6)
    r.append(check(f"① 39.1 判据用的正投影：中心 {V5_CENTER}、横向 bxf/2+10、沿管 byf/2+10", ok_fp,
                   f"{fp}"))
    # 外形包住 B 系范围
    x0, x1 = cx - bxf / 2, cx + bxf / 2
    y0, y1 = cy - byf / 2, cy + byf / 2
    ok_box = (abs(x0 - V5_X[0]) < 0.05 and abs(x1 - V5_X[1]) < 0.05
              and abs(y0 - V5_Y[0]) < 0.05 and abs(y1 - V5_Y[1]) < 0.05
              and abs(0 - V5_Z[0]) < 1e-9 and abs(h - V5_Z[1]) < 0.05
              # 64：标定以后的搁架中心不许离设计位置太远（≤ 10 mm），否则停机点的数都要重看
              and abs(cx) <= 10.0 and abs(cy + 303.0) <= 10.0 and abs(h - 168.5) <= 10.0)
    r.append(check(f"① B 系外形 x −45…45、y {V5_Y[0]}…{V5_Y[1]}、z 0…{V5_Z[1]}", ok_box,
                   f"x {x0}…{x1}, y {y0}…{y1}, z 0…{h}"))
    # U 的尺寸（45.1 自查表）
    ok_u = (sh.get("flat_b_x") == 16.0 and sh.get("u_inner_x") == 52.0
            and abs(sh.get("u_corner_r") - 18.0) < 1e-9
            and abs(sh.get("u_floor_z") - U_FLOOR_Z) < 0.05
            and abs(sh.get("seat_axis_z") - N) < 0.05        # 64：落座管轴 = 配置里的名义接住高度
            and abs(sh.get("mouth_x") - 65.86) < 1e-9)
    r.append(check(f"① U：平底 16、内宽 52、R18、平底高 {U_FLOOR_Z}、落座管轴 {N}、口宽 65.86",
                   ok_u, f"flat={sh.get('flat_b_x')} inner={sh.get('u_inner_x')} "
                         f"R={sh.get('u_corner_r')} floor={sh.get('u_floor_z')} "
                         f"seat={sh.get('seat_axis_z')} mouth={sh.get('mouth_x')}"))
    close(e)
    return r


# ---------------------------------------------------------------- ② 停机数不变
def check_numbers():
    r = []
    e = mk_exec()
    pk = e.park_config()
    tuck = pk["poses"]["tuck"]
    # 64：q1 用配置里搁架那一侧的 q1p（59.3 第 8 步手放读数是 −88.98；搁架贴得比 −90 偏 1°），
    # 不再写死 −90；其余五个照旧
    q1p = float(pk["poses"]["park"][0])
    ok_t = (abs(tuck[0] - q1p) < 0.01 and abs(q1p + 90.0) <= 2.0
            and [round(v, 1) for v in tuck[1:]] == [30.0, 30.0, 90.0, 0.0, 0.0])
    r.append(check(f"② 收拢点 ({q1p:.2f}, 30, 30, 90, 0, 0)：q1 = 配置里的 q1p（离 −90 不超过 2°），其余不变", ok_t,
                   f"{[round(v, 2) for v in tuck]}"))
    pre = pk["poses"]["pre"]
    # 18.3 第 3 步：预停机点 = 前臂水平（q2+q3=90）、J4 轴高 z=168、腕取教的 P。
    # q2 由 URDF 的 d1/a2 现算：旧臂 120.5/203.5 → 76.5；金属臂 140.0/206.8 → 82.22。
    # 52.3 第 2 条：预停机点高度从配置取——金属臂 189.6、旧臂 168.0（原来是常数 168）
    from arm import config as _cfg
    z_pre = float(pk.get("pre_park_z_mm") or 0.0)
    want_pre = 189.6 if _cfg.machine() == "metal" else 168.0
    ok_p = (abs(pre[0] - q1p) < 0.01 and abs(pre[1] + pre[2] - 90.0) < 1e-6
            and abs(z_pre - want_pre) < 1e-9
            and abs(e._park_z_at_q2(pre[1]) - z_pre) < 0.1
            and [round(v, 1) for v in pre[3:]] == [90.0, 0.0, 0.0])
    r.append(check(f"② 预停机点：前臂水平、J4 轴高 {want_pre}（从配置取）、腕 (90,0,0)、q1 = q1p（{q1p:.2f}）", ok_p,
                   f"{[round(v, 2) for v in pre]} → J4 轴高 "
                   f"{e._park_z_at_q2(pre[1]):.2f}"))
    zmin = float(e.park_cfg.get("descent_min_j4_z"))
    ok_z = abs(zmin - DESCENT_MIN) < 1e-9 and zmin < float(e.park_cfg.get("nominal_contact_j4_z"))
    r.append(check(f"② 分步下降下限 {DESCENT_MIN}（以配置为准；64.1：146.0，比名义接住高度低）", ok_z,
                   f"{zmin}（名义接住高度 {e.park_cfg.get('nominal_contact_j4_z')}）"))
    # 下降公式 z = d1 + a2·cos(q2)，d1/a2 从 URDF 取（45.3 发现原来写死旧臂的
    # 120.5/203.5，金属臂上会把 150.3 当成 J2 81.6°）
    q_min = e._park_q_at_z(zmin, -90.0)
    j2_safe = float(e.joint_cfg["J2"].safe_limits_deg[1])
    # 64：原来写死 J2 ≈ 87.2°（下限 151.9 的时候）；现在判“下限对应的 J2 离运动中限位还有余量”
    ok_q = 1.0 <= j2_safe - q_min[1] <= 5.0
    r.append(check(f"② 下限 {zmin:g} 对应的 J2 离运动中限位（{j2_safe:g}°）还有 1–5° 余量", ok_q,
                   f"q2={q_min[1]:.3f}°，d1={e.robot.ik_geo['d1']} a2={e.robot.ik_geo['a2']}"))
    ok_pre_rt = abs(e._park_z_at_q2(e._park_q_at_z(z_pre, -90.0)[1]) - z_pre) < 0.05
    r.append(check(f"② z→q2→z 来回一致（预停机点落在 {z_pre}）", ok_pre_rt,
                   f"{e._park_q_at_z(z_pre, -90.0)[1]:.3f}°"))
    close(e)
    return r


# ---------------------------------------------------------------- ③ 接触高度判据
def check_contact_criterion():
    r = []
    e = mk_exec()
    nom = e.park_cfg.get("nominal_contact_j4_z")
    tol = e.park_cfg.get("nominal_contact_tol_mm")
    ok_cfg = (nom is not None and abs(float(nom) - NOMINAL_CONTACT) < 0.1
              and abs(float(tol) - 5.0) < 1e-9)
    r.append(check(f"③ 配置里有名义接住高度 {NOMINAL_CONTACT}（±0.1）、容差 5 mm", ok_cfg,
                   f"nominal={nom} tol={tol}"))
    base = json.loads(json.dumps(e.park_cfg))
    base["contact_j4_z"] = None
    e.park_cfg = json.loads(json.dumps(base))
    v_nom, d_nom = e._contact_height_decision(N)
    v_lo, _ = e._contact_height_decision(N - 5.7)     # 低的方向不加判据
    v_163, d_163 = e._contact_height_decision(N + 7.0)  # 高 7.0 → 拦
    v_160, _ = e._contact_height_decision(N + 4.0)    # 高 4.0 → 过
    v_1612, _ = e._contact_height_decision(N + 5.2)   # 高 5.2 → 拦（> 5 就拦）
    ok1 = (v_nom == "first" and v_lo == "first" and v_163 == "mismatch"
           and v_160 == "first" and v_1612 == "mismatch")
    r.append(check(f"③ 第一次：{N:g}/{N - 5.7:g}/{N + 4:g} 放行，{N + 5.2:g}、{N + 7:g} 拦（高出 >5 才拦）", ok1,
                   f"{N:g}={v_nom} {N - 5.7:g}={v_lo} {N + 4:g}={v_160} {N + 7:g}={v_163} "
                   f"161.2={v_1612}；163 说明={d_163}"))
    ok_txt = ("接住高度比名义值高 7.0 mm" in d_163
              and "导入斜面" in d_163 and "管子在不在 U 里" in d_163)
    r.append(check("③ 拦下时的提示文字对（高出 __ mm、落在导入斜面/顶边、看管子在不在 U 里）",
                   ok_txt, d_163))
    # 有记录以后：按记录比，名义值不再用
    rec = json.loads(json.dumps(base))
    rec["contact_j4_z"] = N + 7.0
    e.park_cfg = rec
    v_a, _ = e._contact_height_decision(N + 0.2)   # 比记录低 6.8 → mismatch
    v_b, _ = e._contact_height_decision(N + 9.0)   # 差 2.0 → ok
    ok2 = (v_a == "mismatch" and v_b == "ok")
    r.append(check("③ 有记录以后按记录比（18.3 第 5 步），名义值不再用", ok2,
                   f"记录 {N + 7:g}：{N + 0.2:g}={v_a}、{N + 9:g}={v_b}"))
    e.park_cfg = base
    close(e)
    return r


# ---------------------------------------------------------------- ③ 全流程（mock）
def _run_park_cycle(seat_z=None, patience=900.0):
    """在 mock 里走一遍停机全流程，返回 (phase, park_step, msg, exec)。"""
    e = mk_exec()
    if seat_z is not None:
        e.mock_seat_z = float(seat_z)
    # 金属臂配置现在 auto_park_disabled=true（41.2 第 7 条：实测版没发、停机位置
    # 没重新教）。453 的自检要让停机流程真的跑起来，所以这里只在 mock 内存里
    # 打开（不写 config），相当于“实测版发下来以后”的状态。
    cfg = json.loads(json.dumps(e.park_cfg))
    cfg["auto_park_disabled"] = False
    cfg["contact_j4_z"] = None
    cfg["park_taught"] = False      # 第一次停机：走“和名义值比”那一支
    e.park_cfg = cfg
    # metal mock 的限流回读固定 3.0 A（旧设计），J2 容量只有 5.73 N·m，停机姿态
    # (-90, 82.2, 7.8, …) 的 J2 力矩 5.20 就被力矩预检拦住——这是 41.3 第 4 条
    # 记的“不适用”，和第四十五节无关。真机回读 6 A 时容量 11.46，所以这里按
    # 真机口径给 6 A，只看停机流程本身。
    for n in e.bus.order:
        e.bus.current_limit_readback[n] = 6.0
    e.motion.limit_a = {k: v for k, v in e.current_limits().items() if v is not None}
    pk = e.park_config()
    # 从收拢点出发（收拢点在搁架上方，39.1 的插段也照顾到）
    setq(e, pk["poses"]["tuck"], shelf=True)
    e.set_speed_scale(1.0)
    e.park(False, PREREQ)
    phase = wait_park(e, patience)
    return phase, dict(e.park_step or {}), e.msg, e


def _mk_park_cfg(e, seat_z=None, contact_rec=None, start_z=168.0, nom=None):
    """52.6 第 1 条：读**真实的配置内容**（只复制一份到内存里改 prep_z / 接住高度），
    不再把 contact_j4_z 在测之前置成 None。"""
    cfg = json.loads(json.dumps(e.park_cfg))
    cfg["auto_park_disabled"] = False          # 停机流程要能跑（标定完以后就是这样）
    if contact_rec is not None:
        cfg["contact_j4_z"] = float(contact_rec)
    cfg["pre_park_z_mm"] = float(start_z)
    if nom is not None:
        cfg["nominal_contact_j4_z"] = float(nom)
    e.park_cfg = cfg
    return cfg


def check_full_flow():
    """52.6 第 1 条：删掉这几条——它们靠“在内存里把 contact_j4_z 置 None / 打开
    auto_park_disabled / 把 mock 限流盖成 6 A”造出要测的状态，正好是 52.6 第 1 条
    说的“自检自己盖住 bug”。同样的内容在 check_s523() 里按真实配置重做了：
    在 156.0 接住 → 记录、在 166 接住 → 拦下；中间的和 160 的情形不再另写。"""
    return []


# ---------------------------------------------------------------- 52.3 第 1、2 条
# 52.6 第 1 条：真实配置是“没标定”的（门槛会拒停机）。为测停机本身，在**配置的临时
# 副本**上给六颗写一份“已标定”记录（47.3 会写下的那种完整记录，见 tools/s52_selfcheck.py
# 的 make_calibrated 同口径），用完还原——不再靠 auto_park_disabled / 限流 / contact 置空。
_CAL_BACKUP: dict = {}


def _pretend_calibrated():
    """54.1 第 10 条：**不再写项目里的 config/metal/joints.json**。

    照 52.6 第 1 条：把配置整份复制到临时目录，把 `cfgmod.CONFIG_DIR` 指过去，
    再用 47.3 工具自己的写盘函数（`calib.calibrate_all_mock`）生成六颗的记录。
    原来的写法写真文件、还原又不在 finally 里，中途被杀就会留下“已标定”的假配置。
    """
    from arm import calibration
    from arm import config as cfgmod
    if cfgmod.machine() != "metal":
        return calibration.status()
    if "cfg_dir" not in _CAL_BACKUP:
        tmp = Path(tempfile.mkdtemp(prefix="park_v5_cfg_"))
        for f in cfgmod.CONFIG_DIR.glob("*.json"):
            shutil.copy2(f, tmp / f.name)
        _CAL_BACKUP["cfg_dir"] = str(cfgmod.CONFIG_DIR)
        _CAL_BACKUP["tmp_dir"] = str(tmp)
        cfgmod.CONFIG_DIR = tmp
        _CAL_BACKUP["park"] = str(tmp / "park.json")
    from arm.calib import calibrate_all_mock
    res = calibrate_all_mock()
    if not res.get("done"):
        raise SystemExit(f"临时目录里的已标定副本没生成成功：{res.get('missing')}")
    return calibration.status()


def _restore_calibration():
    """跑完（或中途异常）把 CONFIG_DIR 指回原来的地方（文件一个都没动过）。"""
    from arm import config as cfgmod
    old = _CAL_BACKUP.get("cfg_dir")
    if old:
        cfgmod.CONFIG_DIR = Path(old)


def check_s523():
    """52.3 第 1、2 条 + 52.6 第 3 条要的用例。

    * 金属臂 park.json 原样（改的地方只在内存里的 pre_park_z_mm）跑第一次停机：
      在 156.0 接住 → 记录 156.0、照常失能；在 166 接住 → 拦下、原地保持；
    * 预停机点：金属臂 J3 轴 189.6（分步下降约 34 步）、旧臂仍是 168.0；
    * 没有 pre_park_z_mm 就拒绝停机。
    """
    r = []
    import copy
    # 54.1 第 10 条：读**临时副本**里的 park.json（本文件已经把 CONFIG_DIR 指到临时目录），
    # 不再是项目里的 config/metal/park.json；内容一样（复制过去的）
    from arm import config as _cfg
    metal_path = Path(_cfg.CONFIG_DIR) / "park.json"
    if not metal_path.exists():
        metal_path = Path(__file__).resolve().parent.parent / "config" / "metal" / "park.json"
    raw = json.loads(metal_path.read_text(encoding="utf-8"))
    ok_cfg = raw.get("contact_j4_z") is None and abs(float(
        raw.get("pre_park_z_mm") or 0) - 189.6) < 1e-9
    r.append(check("52.3-1 金属臂 park.json 里 contact_j4_z 是 null（162.98 清掉了）", ok_cfg,
                   f"contact_j4_z={raw.get('contact_j4_z')} pre_park_z_mm={raw.get('pre_park_z_mm')}"))

    _pretend_calibrated()

    def run(seat_z, contact_rec=None, start_z=189.6, nom=N):
        e = mk_exec()
        _mk_park_cfg(e, seat_z=seat_z, contact_rec=contact_rec, start_z=start_z, nom=nom)
        if seat_z is not None:
            e.mock_seat_z = float(seat_z)

        def fake_sample(names_, n=None, stop_event=None):
            calls["n"] += 1
            z = e._park_z_at_q2(e.motion.read_q()[1])
            if z <= float(e.mock_seat_z):
                return {"J2": 0.5, "J3": 1.0}
            return {"J2": 2.0, "J3": 1.0}
        calls = {"n": 0}
        e.config_is_isolated = True
        e._sample_currents = fake_sample
        setq(e, e.park_config()["poses"]["tuck"], shelf=True)
        e.set_speed_scale(1.0)
        e.park(False, PREREQ)
        ph = wait_park(e, 900.0)
        return ph, dict(e.park_step or {}), e.msg, e

    # ① 原样配置、在 156.0 接住：记录 156.0、照常失能
    ph, step, msg, e = run(seat_z=N)
    cz = e.park_cfg.get("contact_j4_z")
    ok = (ph == "parked" and len(step.get("disabled") or []) == 6
          and cz is not None and abs(float(cz) - N) < 1.6)
    r.append(check(f"52.3-1 原样配置在 {N:g} 接住 → 记录 {N:g}、照常失能", ok,
                   f"phase={ph} contact_z={step.get('contact_z')} 记录={cz}"))
    r.append(check("52.3-6 停机结果在 park_step.park_result 里能直接读到",
                   step.get("park_result") == "parked", str(step.get("park_result"))))
    close(e)

    # ② 在 166 接住：拦下、原地保持、不失能（金属臂的下降下限 151.9 以下接不住，
    # 这里用旧臂的 168 起点算，166 在“名义值 156 之上 10 mm”）
    ph, step, msg, e = run(seat_z=N + 10.0, start_z=max(168.0, N + 12.0))
    ok2 = (ph == "contact_mismatch" and not (step.get("disabled") or []))
    r.append(check(f"52.3-1 在 {N + 10:g} 接住（比名义高 10）→ 拦下、原地保持、不失能", ok2,
                   f"phase={ph} msg={msg}"))
    close(e)

    for arm, want in (("metal", 189.6), ("old", 168.0)):
        import subprocess
        code = (
            "import sys, json;sys.path.insert(0,'.');"
            "from arm import config as c;c.select(%r);"
            "from arm.executor import Executor;"
            "e=Executor({'bind_host':'127.0.0.1','bind_port':0,'ecb_ip':'','idle_park_s':3600});"
            "pk=e.park_config();z=pk['pre_park_z_mm'];d=pk['descent'];"
            "print(json.dumps({'z':z,'start':d['start_z'],'n':d.get('n_steps'),'dmin':pk['descent_min_j4_z']}))" % arm)
        out = subprocess.run([sys.executable, "-c", code],
                             cwd=str(Path(__file__).resolve().parent.parent),
                             capture_output=True, text=True)
        try:
            info = json.loads(out.stdout.strip().splitlines()[-1])
        except Exception:  # noqa: BLE001
            info = {"error": out.stdout + out.stderr}
        r.append(check(f"52.3-2 {arm} 的预停机点高度 = {want}（从配置取）",
                       abs(float(info.get("z") or -1) - want) < 1e-6, str(info)))
        if arm == "metal":
            _want = int(round(float(info.get("start") or 0) - float(info.get("dmin") or 0)))
            r.append(check(f"52.3-2 金属臂分步下降步数 = 预停机点 − 下限（{info.get('start')} → {info.get('dmin')}，每 1 mm）",
                           info.get("n") == _want or info.get("n") is None, f"{info}（应为 {_want} 步）"))
    # 没有 pre_park_z_mm：拒绝停机
    e = mk_exec()
    _mk_park_cfg(e)
    e.park_cfg.pop("pre_park_z_mm", None)
    try:
        e.park(True, PREREQ)
        ok3, detail = False, "没拒绝"
    except Exception as exc:  # noqa: BLE001
        ok3, detail = "pre_park_z_mm" in str(exc), str(exc)
    r.append(check("52.3-2 配置里没有 pre_park_z_mm → 拒绝停机", ok3, detail))
    close(e)
    _restore_calibration()
    return r


# ---------------------------------------------------------------- ④ 在 v5 上方回零
def check_home_guard():
    r = []
    e = mk_exec()
    pk = e.park_config()
    q_park = [float(v) for v in pk["poses"]["park"]]
    setq(e, q_park, shelf=True)
    info = e.motion.shelf_overhead(q_park, pk)
    r.append(check("④ 停机姿态被判为“在搁架上方”", info["over"],
                   f"over={info['over']} hit={info['hit']} q2={info['q2']}"))
    # 39.1 第 2 条：带 J1 的动作前面要插“J2 单独抬到 30°”。
    # 直接看 guard_j1_move（home() 在 metal mock 里会被 3 A 回读的 J2 力矩预检拦住，
    # 那是 41.3 第 4 条已知的“不适用”，和这一段无关）。
    mid = list(q_park)
    mid[1] = 30.0
    over_after = e.motion.shelf_overhead(mid, pk)["over"]
    r.append(check("④ 在 v5 上方回零：先插一段 J2 单独抬到 30°（39.1）",
                   bool(info["over"]) and not over_after,
                   f"停机姿态 over={info['over']}（{info['hit']}）→ 抬到 q2=30° 后 "
                   f"over={over_after}"))
    # metal mock 的限流回读固定 3.0 A（41.3 第 4 条），J2 容量只有 5.73 N·m，
    # 这个姿态的 J2 力矩 5.21 就拿不到；真机回读 6 A 时容量 11.46。所以这里按
    # 真机口径临时给 6 A 再规划，只影响这条自检。
    saved = dict(e.bus.current_limit_readback)
    try:
        for n in e.bus.order:
            e.bus.current_limit_readback[n] = 6.0
        e.motion.limit_a = {k: v for k, v in e.current_limits().items() if v is not None}
        g = e.motion.guard_j1_move(q_park, [0.0] * 6, park=pk, label="回零")
        segs = g.get("seg") or []
        first = segs[0] if isinstance(segs, list) and segs else (segs or {})
        qt = first.get("q_target") or []
        only_j2 = bool(qt) and abs(float(qt[1]) - 30.0) < 1e-6 and all(
            abs(float(qt[k]) - q_park[k]) < 1e-6 for k in (0, 2, 3, 4, 5))
        ok_seg = (bool(g.get("inserted")) and only_j2
                  and "J2 单独抬到 30°" in str(first.get("label") or ""))
        r.append(check("④ 插的那一段真的规划出来（J1/J3/腕不动、J2→30°）", ok_seg,
                       f"label={first.get('label')} target="
                       f"{[round(v, 1) for v in qt]} 置 6 A 后 J2 容量="
                       f"{e.capacities().get('J2')}"))
    except MotionError as exc:
        r.append(check("④ 插的那一段真的规划出来（J1/J3/腕不动、J2→30°）", False,
                       f"规划被拒：{exc}"))
    finally:
        e.bus.current_limit_readback.update(saved)
    # 不在搁架上方：不插（收拢点在搁架外形外，39.1 第 2 条不插段）
    q_tuck = [float(v) for v in pk["poses"]["tuck"]]
    g2 = e.motion.guard_j1_move(q_tuck, [0.0, 30.0, 30.0, 90.0, 0.0, 0.0],
                                park=pk, label="回零")
    over2 = e.motion.shelf_overhead(q_tuck, pk)["over"]
    r.append(check("④ 不在搁架上方时不插", (not over2) and not g2.get("inserted"),
                   f"over={over2} reason={g2.get('reason')}"))
    close(e)
    return r


# ---------------------------------------------------------------- ⑤ 旧臂配置不变
def check_old_config():
    r = []
    e = mk_exec()
    old_path = Path(__file__).resolve().parent.parent / "config" / "park.json"
    if not old_path.exists():
        close(e)
        return r
    import copy
    old = json.loads(old_path.read_text(encoding="utf-8"))
    e.park_cfg = copy.deepcopy(old)
    fp = e.motion.shelf_footprint(e.park_cfg) if e.motion else None
    sh = old["shelf"]
    exp_side = max(sh["base_y"], sh["top_y"]) / 2.0 + 10.0
    exp_along = max(sh["base_x"], sh["top_x"]) / 2.0 + 10.0
    ok = (fp and abs(fp["half_side"] - exp_side) < 1e-9
          and abs(fp["half_along"] - exp_along) < 1e-9
          and abs(fp["cx"] - sh["center"][0]) < 1e-9
          and abs(fp["cy"] - sh["center"][1]) < 1e-9)
    r.append(check("⑤ 旧臂 v3 外形/正投影和改之前一样", ok,
                   f"v3 {fp}；期望 side={exp_side} along={exp_along}"))
    close(e)
    return r


def main() -> int:
    import os
    arm = (os.environ.get("ARM_CONFIG") or "").strip()
    if arm != "metal":
        print("第四十五节是金属臂的搁架 v5（config/metal）；当前 ARM_CONFIG="
              f"{arm or '空'}，这一项不适用（旧臂的搁架 v3 见 18.1）。")
        return 0
    only_unit = "--skip-full" in sys.argv[1:]
    out = Path(__file__).resolve().parent.parent / "runs" / \
        f"{time.strftime('%Y%m%d_%H%M%S')}_45"
    out.mkdir(parents=True, exist_ok=True)
    res = []
    print("① 搁架几何换成 v5")
    res += check_geometry()
    print("② 停机的数不变")
    res += check_numbers()
    print("③ 第一次停机的接触高度判据")
    res += check_contact_criterion()
    print("④ 在 v5 上方回零先抬 J2")
    res += check_home_guard()
    print("⑤ 旧臂配置回归")
    res += check_old_config()
    if not only_unit:
        print("③ 停机全流程（mock）")
        res += check_full_flow()
    print("52.3 第 1、2 条")
    res += check_s523()
    (out / "selfcheck_45.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [x for x in res if not x["ok"]]
    print(f"\n结果：{'过' if not bad else '不过'}（{len(res) - len(bad)}/{len(res)}）")
    for x in bad:
        print("  不过：", x["name"], "—", x["detail"])
    print("写出", out / "selfcheck_45.json")
    return 0 if not bad else 1


if __name__ == "__main__":
    raise SystemExit(main())
