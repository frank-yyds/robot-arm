#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十五节（P41）55.1 自检：55.1 第 1–5 条每条都有用例，名字带条号。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s55_selfcheck.py

做法和 s54 一样（54.6 第 2 条：**不拿 grep 源码当用例**）：
  * J1、J6 在 mock 里从核方向一路走到写限位，每一步读数、写出的三层限位都打出来（L1）；
  * HTTP 接口起**真的** Server 发请求（phase 传下去、搁架读数存在执行器里、/api/state 里在）；
  * prepare 的失败出口用假的 EcbTransport / ScaMotor 走真的 CalibSession.prepare，
    看每个出口以后那一颗电机是不是失能了；
  * 空格键在 node 里测（tools/s55_1_5_space_selfcheck.mjs）。
整份配置复制到临时目录再跑，不写项目里的 config/（54.1 第 10 条）。
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from arm import calib as C                     # noqa: E402
from arm import config as cfgmod               # noqa: E402
from arm import executor as exmod              # noqa: E402
from arm import mock as mockmod                # noqa: E402
from arm.executor import Executor, MotionError  # noqa: E402
from arm.sca import MODE_CURRENT, MODE_PROFILE_POSITION  # noqa: E402

ARM = cfgmod.machine()
METAL = ARM == "metal"

_TMP = Path(tempfile.mkdtemp(prefix=f"s55_cfg_{ARM}_"))
for _f in cfgmod.CONFIG_DIR.glob("*.json"):
    shutil.copy2(_f, _TMP / _f.name)
cfgmod.CONFIG_DIR = _TMP
cfgmod.BACKUP_DIR = Path(tempfile.mkdtemp(prefix="s55_bak_"))

FAILS: list[str] = []
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


class _Bad(str):
    """抛了、但原文不对：能当字符串切片拿去显示，bool() 是假（用例不会因此假通过）。"""
    __bool__ = lambda self: False      # noqa: E731


_LAST = {"msg": ""}


def raises(fn, want: str) -> str:
    """调 fn，应当抛异常且异常里有 want；返回异常原文（没抛 / 原文不对 → bool() 为假）。"""
    try:
        fn()
    except Exception as exc:  # noqa: BLE001
        _LAST["msg"] = str(exc)
        if want and want not in str(exc):
            return _Bad(f"<<抛了但原文不对：{exc}>>")
        return str(exc)
    _LAST["msg"] = "（没抛）"
    return _Bad("<<没有抛异常>>")


def mk_exec() -> Executor:
    return Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
                     "idle_park_s": 3600, "push_hz": 10, "state_push_hz": 10,
                     "runs_dir": tempfile.mkdtemp(prefix="s55_runs_")})


def wipe_calibration() -> None:
    raw = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))
    for _n, j in raw["joints"].items():
        j["sign"] = None
        j["eeprom_limits_deg"] = None
        j["zero_date"] = ""
        j["sign_checked"] = False
        j["offset_deg"] = 0.0
    raw["calibration"] = {"state": "uncalibrated", "j4_has_stop": True}
    (cfgmod.CONFIG_DIR / "joints.json").write_text(
        json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")


def sign_in(m, bus, j):
    """47.3 第 3 条 a：起点 → 往正方向拨两次（方向一样才记）。"""
    for q in (0.0, 15.0, 30.0):
        bus.q[j] = q
        m.measure_sign()


def eyeball(m, bus, j):
    """47.3 第 3 条 b、c：目测设零 → +10 复核 → 转回复核（55.1 第 2 条的两步）。"""
    bus.q[j] = 0.0
    try:
        m.eyeball_zero()
    except C.CalibError:
        bus.q[j] = -float(bus.calibration_bias.get(j, 0.0))
        m.eyeball_zero()
    bus.q[j] = 10.0
    m.eyeball_check()
    bus.q[j] = 0.0
    m.eyeball_check()


# =====================================================================
def put(bus, j, q) -> None:
    """手摆位置：mock 使能着，每次总线操作都会让关节朝 target 走一点（amax 40°/s²）。
    机器慢的时候“摆到 −150°”到“读数”之间隔得久，读数就不是摆的那个数（12-13 夜回归里
    J1 记成 −149.6°，偶发）。所以 target 跟着摆过去、速度清零，读数才是确定的。"""
    bus.q[j] = float(q)
    bus.target[j] = float(q)
    bus.v[j] = 0.0


def s55_1_1_and_2() -> None:
    print("\n== 55.1 第 1、2 条：J1、J6 从核方向走到写限位（mock）==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = True
    m = e.calib.m47
    walk = {}

    for j, plus, minus, want in (("J1", 150.0, -150.0, [-140.0, 140.0]),
                                 ("J6", 175.0, -172.0, [-162.0, 170.0])):
        e.prepare_calib_m47(j, True, j4_has_stop=True)
        sign_in(m, bus, j)
        steps = []
        steps.append(f"a 核方向 sign={m.sign_chosen:+d}")
        # 55.1 第 2 条：没设零不许记两头
        put(bus, j, plus)
        r1 = raises(lambda: m.measure_limit("plus"), "还没设零并过复核")
        check(f"s55_1_2_{j}_before_zero 没设零就记两头 → 拒", bool(r1), r1[:40])
        put(bus, j, 0.0)
        try:
            m.eyeball_zero()
        except C.CalibError:
            put(bus, j, -float(bus.calibration_bias.get(j, 0.0)))
            m.eyeball_zero()
        steps.append(f"b 目测设零 zero_ok={m.zero_ok}")
        # 只做第一步复核还不行
        put(bus, j, 10.0)
        s1 = m.eyeball_check()
        steps.append(f"c① +10 复核 读数 {s1['eyeball_checks'][-1]['signed_deg']}° verified={s1['eyeball_verified']}")
        put(bus, j, plus)
        r2 = raises(lambda: m.measure_limit("plus"), "还没设零并过复核")
        check(f"s55_1_2_{j}_half_check 只做了第一步复核就记两头 → 拒", bool(r2), r2[:40])
        # 第二步：转回来。先故意没转回来（还差得远）→ 不对
        put(bus, j, 3.0)
        r3 = raises(lambda: m.eyeball_check(), "转回来”不对")
        put(bus, j, plus)
        r3b = raises(lambda: m.measure_limit("plus"), "还没设零并过复核")
        check(f"s55_1_2_{j}_back_far 没转回来就点第二次 → 复核不过、还是不许记两头",
              bool(r3) and bool(r3b), f"{r3[:34]} / {r3b[:24]}")
        # 哪一步不对，下一次从第 1 步重来：再点一次（关节已在 0）应当被当成“出去”而不对
        put(bus, j, 0.0)
        r3c = raises(lambda: m.eyeball_check(), "正方向约 +10°”不对")
        check(f"s55_1_2_{j}_restart_from_out 复核不对以后下一次从第 1 步重来（在 0 点点 → 按“出去 +10”判、不对）",
              bool(r3c), r3c[:40])
        put(bus, j, 10.0)
        m.eyeball_check()
        put(bus, j, 0.0)
        s2 = m.eyeball_check()
        steps.append(f"c② 转回复核 读数 {s2['eyeball_checks'][-1]['signed_deg']}° verified={s2['eyeball_verified']}")
        check(f"s55_1_2_{j}_verified 两步都过 → eyeball_verified", bool(s2["eyeball_verified"]))
        # 记两头：记反了边要拒（关节在负方向那头，却点“记 q+”）
        put(bus, j, minus)
        r4 = raises(lambda: m.measure_limit("plus"), "记反了边")
        check(f"s55_1_2_{j}_wrong_side 负方向的位置点“记 q+” → 拒（原来 abs() 摆正）",
              bool(r4), r4[:44])
        if j == "J1":
            # 记两头的时候读数就是用户扶稳时的一次读数：mock 噪声关掉，数字才好对
            bus.calib_noise = False
            put(bus, j, plus)
            m.measure_limit("plus")
            steps.append(f"d q+ = {m.q_plus:+.2f}°（线绷紧）")
        else:
            # J6：转到 +175° 线还没绷紧 → 记成“没绷紧”
            put(bus, j, 175.0)
            bus.calib_noise = False
            s = m.measure_limit("plus", "first", no_tension=True)
            steps.append(f"d q+ = 没绷紧（读到 {175.0:+.0f}°）→ 这一头用 §7 170")
            check("s55_1_2_J6_no_tension “没绷紧”记下来：q+ 是空、wire_none.plus 是真",
                  s["q_plus"] is None and s["wire_none"]["plus"] is True, str(s["wire_none"]))
        put(bus, j, minus)
        m.measure_limit("minus")
        steps.append(f"d q− = {m.q_minus:+.2f}°")
        # 55.1 第 1 条：J1、J6 不复测
        r5 = raises(lambda: m.measure_limit("minus", "remeasure"), "不复测")
        check(f"s55_1_1_{j}_remeasure_refused J1、J6 记复测的两头 → 直接拒绝（复测那组还是空）",
              bool(r5) and m.re is None, r5[:40])
        # 55.1 第 1 条：算 offset 的 remeasure() 本身也拒绝——经旧接口直接传两个数也不许写 offset
        r5b = raises(lambda: m.remeasure(10.0, -10.0), "不算 offset")
        raw_j = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))["joints"][j]
        check(f"s55_1_1_{j}_remeasure_api_refused J1、J6 调 remeasure（连传两个数）→ 拒，配置里 offset 还是 0",
              bool(r5b) and float(raw_j.get("offset_deg") or 0.0) == 0.0 and m.re is None,
              f"{r5b[:36]} offset={raw_j.get('offset_deg')}")
        # 不传 phase（auto）也记进第一组：设零以后的 stage 是 zeroed_m47 / eyeball_checked，
        # 原来后端靠 stage 猜，会把 J1、J6 设零以后记的两头猜成“复测”
        s = m.measure_limit("minus")
        check(f"s55_1_1_{j}_auto_is_first 不传 phase 也记进第一组（q− 更新、复测那组还是空）",
              s["q_minus"] is not None and s["remeasure"] is None,
              f"q−={s['q_minus']} re={s['remeasure']}")
        put(bus, j, 0.0)
        out = m.write_limits()          # “写前写后位置差 ≤0.05°”：上面已经关了 mock 噪声
        lim = out["limits"]
        soft, safe = lim["soft_deg"], lim["safe_deg"]
        steps.append(f"第 4 条 三层限位 EEPROM {lim['eeprom_deg']} / 软件 {soft} / 运动中 {safe}")
        check(f"s55_1_1_{j}_write_limits 设零+复核+两头都有 → 能写；EEPROM {want}",
              [float(x) for x in lim["eeprom_deg"]] == want, str(lim["eeprom_deg"]))
        check(f"s55_1_2_{j}_soft_safe 软件 = EEPROM 收 5°、运动中再收 2°（两头各自）",
              all(abs(x) < 1e-6 for x in (
                  soft[0] - lim["eeprom_deg"][0] - 5.0, lim["eeprom_deg"][1] - soft[1] - 5.0,
                  safe[0] - soft[0] - 2.0, soft[1] - safe[1] - 2.0)), f"{soft} {safe}")
        raw = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))["joints"][j]
        check(f"s55_1_2_{j}_offset_zero J1、J6 不算 offset：配置里 offset_deg 还是 0",
              float(raw.get("offset_deg") or 0.0) == 0.0, f"offset={raw.get('offset_deg')}")
        walk[j] = steps
        e.calib.abort(quiet=True)

    # ---- 去掉 abs() 以后两头不对称的那一头也要对（负方向那一头是带负号记的）----
    e.prepare_calib_m47("J1", True, j4_has_stop=True)
    sign_in(m, bus, "J1")
    eyeball(m, bus, "J1")
    put(bus, "J1", 150.0)
    m.measure_limit("plus")
    put(bus, "J1", -145.0)
    m.measure_limit("minus")
    put(bus, "J1", 0.0)
    bus.calib_noise = False
    lim = m.write_limits()["limits"]
    print(f"    [J1 不对称] q+ = 150 → 140（§7 封顶）；q− = −145 → 135 ｜ EEPROM {lim['eeprom_deg']} "
          f"/ 软件 {lim['soft_deg']} / 运动中 {lim['safe_deg']}")
    check("s55_1_2_J1_asymmetric 两头不一样：q+ 150 → +140，q− −145 → −135（不是 −155："
          "负方向那一头带负号，要按幅度减 10°）",
          [round(float(x), 3) for x in lim["eeprom_deg"]] == [-135.0, 140.0], str(lim["eeprom_deg"]))
    e.calib.abort(quiet=True)

    for j, steps in walk.items():
        print(f"    [{j} 走一遍] " + " ｜ ".join(steps))

    # ---- 55.1 第 2 条：重新设零要清掉两头（原来先记、后设零，限位按旧零点算）----
    e.prepare_calib_m47("J6", True, j4_has_stop=True)
    sign_in(m, bus, "J6")
    eyeball(m, bus, "J6")
    put(bus, "J6", 150.0)
    m.measure_limit("plus")
    put(bus, "J6", -150.0)
    m.measure_limit("minus")
    before = (m.q_plus, m.q_minus)
    put(bus, "J6", 0.0)
    m.eyeball_zero()
    snap = m.snapshot()
    check("s55_1_2_rezero_clears 重新“目测设零” → 两头清空、复核要重做",
          before[0] is not None and snap["q_plus"] is None and snap["q_minus"] is None
          and not snap["eyeball_verified"], f"之前 {before} → 之后 q+={snap['q_plus']} verified={snap['eyeball_verified']}")
    r = raises(lambda: m.measure_limit("plus"), "还没设零并过复核")
    check("s55_1_2_rezero_clears 重新设零以后直接记两头 → 拒", bool(r), r[:36])
    e.calib.abort(quiet=True)
    e.disconnect()


# =====================================================================
class _Srv:
    """真的 Server（随机端口）+ 一个控制方的 token。"""

    def __init__(self, e: Executor):
        exmod.EXEC = e
        self.e = e
        self.srv = exmod.Server(("127.0.0.1", 0), exmod.Handler)
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.srv.server_address[1]}"
        self.token = e.acquire("s55_selfcheck", e.config_version)["token"]

    def post(self, path: str, body: dict | None = None) -> dict:
        b = dict(body or {})
        b["token"] = self.token
        req = urllib.request.Request(self.base + path, data=json.dumps(b).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=30) as r:
                return {"status": r.status, **json.loads(r.read().decode("utf-8"))}
        except urllib.error.HTTPError as exc:
            try:
                return {"status": exc.code, **json.loads(exc.read().decode("utf-8"))}
            except Exception:  # noqa: BLE001
                return {"status": exc.code}

    def get(self, path: str) -> dict:
        with urllib.request.urlopen(self.base + path, timeout=30) as r:
            return json.loads(r.read().decode("utf-8"))

    def close(self):
        self.srv.shutdown()
        self.srv.server_close()


def s55_1_1_http_and_1_3() -> None:
    print("\n== 55.1 第 1 条（HTTP）+ 第 3 条：搁架读数存在执行器里 ==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    bus = e.bus
    bus.calib_noise = True
    m = e.calib.m47
    srv = _Srv(e)

    # ---- phase 传下去 ----
    e.prepare_calib_m47("J1", True, j4_has_stop=True)
    sign_in(m, bus, "J1")
    r = srv.post("/api/calib/m47/measure_limit", {"which": "plus", "phase": "remeasure"})
    check("s55_1_1_http_phase J1 经 HTTP 传 phase=remeasure → 拒（原来 phase 在路由上丢了）",
          r.get("status", 500) != 200 and "不复测" in json.dumps(r, ensure_ascii=False),
          json.dumps(r, ensure_ascii=False)[:70])
    r = srv.post("/api/calib/m47/measure_limit", {"which": "plus", "phase": "bogus"})
    check("s55_1_1_http_phase_bad phase 不是 auto/first/remeasure → 拒", r.get("status") != 200,
          json.dumps(r, ensure_ascii=False)[:50])
    r = srv.post("/api/calib/m47/measure_limit", {"which": "plus", "phase": "first"})
    check("s55_1_2_http_gate 没设零经 HTTP 记两头 → 400、msg 里有原文",
          r.get("status") == 400 and "还没设零并过复核" in json.dumps(r, ensure_ascii=False),
          json.dumps(r, ensure_ascii=False)[:70])
    eyeball(m, bus, "J1")
    r = srv.post("/api/calib/m47/measure_limit", {"which": "plus", "phase": "first"})
    snap = (r.get("m47") or {})
    check("s55_1_1_http_first 设零+复核以后 phase=first → 记进第一组",
          r.get("status") == 200 and snap.get("q_plus") is not None and snap.get("remeasure") is None,
          f"status={r.get('status')} q+={snap.get('q_plus')}")
    e.calib.abort(quiet=True)

    # ---- 55.1 第 3 条：读数存在执行器里 ----
    from arm.calib import calibrate_all_mock
    calibrate_all_mock()
    # calibrate_all_mock 走了 mock 的启动序列：读搁架位置要求“六颗失能、没在保持里”
    bus.startup_done = False
    bus.enabled = False
    bus.off = set(JOINTS)
    q_hand = [-90.0, 86.0, 4.0, 90.0, 0.0, 0.0]
    for n, q in zip(JOINTS, q_hand):
        bus.q[n] = float(q)
    got = {}
    for n in JOINTS:
        r = srv.post("/api/calib/m47/start_reading", {"joint": n})
        got[n] = ((r.get("record") or {}).get("q_deg"))
    st = srv.get("/api/state")
    pr = (((st.get("calib") or {}).get("m47") or {}).get("park_readings")) or {}
    check("s55_1_3_read_stored “读六个位置”以后六个读数在执行器里、进了 /api/state",
          len(pr) == 6 and all((pr.get(n) or {}).get("q_deg") is not None for n in JOINTS),
          f"{ {n: (pr.get(n) or {}).get('q_deg') for n in JOINTS} }")
    time.sleep(0.6)                       # 20 Hz 推送过了十几帧
    pr2 = (((srv.get("/api/state").get("calib") or {}).get("m47") or {}).get("park_readings")) or {}
    check("s55_1_3_survives_push 推送十几帧以后 /api/state 里还在（网页只显示，不再自己存）",
          pr2 == pr, f"帧后 {len(pr2)} 颗")

    r = srv.post("/api/park/calib47", {"q": q_hand, "h3_mm": 40.4, "h4_mm": 19.6, "apply": True})
    check("s55_1_3_web_q_refused “算并保存”带网页传来的 q → 拒（只用执行器自己存的读数）",
          r.get("status") != 200 and "不收网页传来的 q" in json.dumps(r, ensure_ascii=False),
          json.dumps(r, ensure_ascii=False)[:60])
    for n in JOINTS:
        bus.q[n] = float(q)
    r = srv.post("/api/park/calib47", {"h3_mm": 40.4, "h4_mm": 19.6, "apply": True})
    park = json.loads((cfgmod.CONFIG_DIR / "park.json").read_text(encoding="utf-8"))
    pq = (park.get("parked_q") or {}).get("q") or []
    stored = [round(float((pr[n] or {}).get("q_deg")), 1) for n in JOINTS]
    check("s55_1_3_apply 不带 q 的“算并保存”→ 用执行器存的读数算，parked_q 写进 park.json",
          bool(r.get("ok")) and len(pq) == 6 and [round(float(v), 1) for v in pq] == stored,
          f"ok={r.get('ok')} parked_q={pq}")
    pr3 = (((srv.get("/api/state").get("calib") or {}).get("m47") or {}).get("park_readings")) or {}
    check("s55_1_3_after_apply 保存以后读数还在（刷新网页能看到用的是哪六个数）", pr3 == pr)
    r = srv.post("/api/calib/m47/park_clear", {})
    pr4 = (((srv.get("/api/state").get("calib") or {}).get("m47") or {}).get("park_readings"))
    check("s55_1_3_clear “清空”清的是执行器里那份", r.get("status") == 200 and pr4 is None, f"{pr4}")
    r = srv.post("/api/park/calib47", {"h3_mm": 40.4, "h4_mm": 19.6, "apply": True})
    check("s55_1_3_apply_no_readings 没读六颗就“算并保存”→ 拒、什么都不存",
          r.get("status") != 200 and "六颗都要读到" in json.dumps(r, ensure_ascii=False),
          json.dumps(r, ensure_ascii=False)[:60])
    srv.close()
    e.disconnect()


# =====================================================================
class FakeMotor:
    """假的单颗电机：故障用 f 里的开关注入。"""

    def __init__(self, mid: int, f: dict):
        self.mid = mid
        self.f = f
        self.enabled = False
        self.disables = 0
        self.enables = 0

    def disable(self, tries: int = 3):
        self.disables += 1
        if self.f.get("disable_raise"):
            raise OSError("0x2A 超时")
        if self.f.get("disable_false"):
            return False
        self.enabled = False
        return True

    def power(self, timeout: float = 0.25, retries=None):
        if self.f.get("power_stuck"):
            return 1
        if self.f.get("power_none"):
            return None
        return 1 if self.enabled else 0

    def enable(self, tries: int = 5):
        self.enables += 1
        self.enabled = True                       # 回读丢了，电机其实已经使能了
        return not self.f.get("enable_false")

    def mode(self, timeout=0.25, retries=None):
        if "mode" in self.f:
            return self.f["mode"]
        return MODE_CURRENT

    def error(self, timeout=0.25, retries=None):
        return self.f.get("error", 0)

    def current_a(self, timeout=0.25, retries=None):
        if "current" in self.f:
            return self.f["current"]
        return 0.0

    def pos_turns(self, timeout=0.25, retries=None):
        return self.f.get("pos", 0.0)

    def voltage_v(self): return 48.0
    def battery_v(self): return 3.7

    def set_mode(self, m_): return True
    def set_current_a(self, a): return True


def _fake_world(faults: dict):
    cfg = C.load_joint_configs()
    made: dict[int, FakeMotor] = {}

    class T:
        def __init__(self, *a, **k): pass
        def hello(self): return True
        def scan(self, to): return {c.id: int(c.sn4, 16) for c in cfg.values()}
        def close(self): pass

    def mk(t, mid):
        m_ = FakeMotor(mid, dict(faults.get(mid, {})))
        made[mid] = m_
        return m_

    return T, mk, cfg, made


def s55_1_4() -> None:
    print("\n== 55.1 第 4 条：使能失败的出口先失能 ==")
    e = mk_exec()
    cfg = C.load_joint_configs()
    ids = {n: c.id for n, c in cfg.items()}
    tgt = "J6"
    cases = [
        ("enable_no_reply_but_on", {ids[tgt]: {"enable_false": True}}, "使能无应答", True, False),
        ("mode_none", {ids[tgt]: {"mode": None}}, "不在电流模式", True, False),
        ("error_none", {ids[tgt]: {"error": None}}, "读不到报警码", True, False),
        ("current_none", {ids[tgt]: {"current": None}}, "读不到电流", True, False),
        ("pos_none", {ids[tgt]: {"pos": None}}, "读不到位置", True, False),
        ("current_high", {ids[tgt]: {"current": 0.8}}, "> 0.3 A", True, False),
        ("alarm", {ids[tgt]: {"error": 0x0004}}, "报警 0x0004", True, False),
        ("mode_stuck", {ids[tgt]: {"mode": MODE_PROFILE_POSITION}}, "不在电流模式", True, False),
    ]
    real_t, real_m = C.EcbTransport, C.ScaMotor
    try:
        for name, flt, want, was_on, ok_off in cases:
            T, mk, _cfg, made = _fake_world(flt)
            C.EcbTransport, C.ScaMotor = T, mk
            sess = C.CalibSession(e)
            msg = raises(lambda: sess.prepare(tgt, True), want)
            mot = made[ids[tgt]]
            off_now = (not mot.enabled) and mot.disables > 0
            check(f"s55_1_4_{name} {want} → 拒，而且这一颗已经失能（disable 调了 {mot.disables} 次）",
                  bool(msg) and not msg.startswith("<<") and off_now and sess.motor is None,
                  msg[:60] if msg else "没拒")
        # 失能回读不是 0 → 屏幕上写“可能还使能着，请拉空开”
        T, mk, _cfg, made = _fake_world({ids[tgt]: {"mode": None, "disable_false": True, "power_stuck": True}})
        C.EcbTransport, C.ScaMotor = T, mk
        sess = C.CalibSession(e)
        msg = raises(lambda: sess.prepare(tgt, True), "可能还使能着，请拉空开")
        check("s55_1_4_cannot_disable 失能回读不是 0 → “J6 可能还使能着，请拉空开”写在屏幕上（stage=error）",
              bool(msg) and not msg.startswith("<<") and sess.stage == "error" and "可能还使能着" in str(sess.msg),
              f"stage={sess.stage} msg={str(sess.msg)[:70]}")
        # “其余关节都失能”那一项：disable() 返回 False 就停下，不去使能这一颗
        T, mk, _cfg, made = _fake_world({ids["J1"]: {"disable_false": True}})
        C.EcbTransport, C.ScaMotor = T, mk
        sess = C.CalibSession(e)
        msg = raises(lambda: sess.prepare(tgt, True), "没有确认失能：J1")
        check("s55_1_4_others_not_off 其余关节 disable() 返回 False → 停下提示（原来没应答就当失能了），J6 根本没被使能",
              bool(msg) and not msg.startswith("<<")
              and ids[tgt] not in made or (bool(msg) and ids[tgt] in made and made[ids[tgt]].enables == 0),
              msg[:50])
        # 对照：都没故障 → 正常进入零扭矩会话
        T, mk, _cfg, made = _fake_world({})
        C.EcbTransport, C.ScaMotor = T, mk
        sess = C.CalibSession(e)
        out = sess.prepare(tgt, True)
        check("s55_1_4_healthy_control 对照：回读都正常 → 进入零扭矩会话（mode = 电流、电流 0）",
              out.get("power") == 1 and out.get("mode") == MODE_CURRENT and float(out.get("current_a")) == 0.0,
              f"mode={out.get('mode')} I={out.get('current_a')}")
        sess.abort(quiet=True)
    finally:
        C.EcbTransport, C.ScaMotor = real_t, real_m

    # ---- read_park_q_raw 照 prepare 做（mock 总线上走真的函数）----
    wipe_calibration()
    e2 = mk_exec()
    e2.connect("mock")
    bus = e2.bus
    bus.startup_done = False             # 没在使能保持里（mock 连上以后的默认状态要显式摆出来）
    bus.off = set(JOINTS)
    bus.enabled = True                      # 五颗“使能着”（不在 off 里）→ 先被“其余关节还使能着”拦
    bus.off = {"J1"}
    msg = raises(lambda: e2.read_park_q_raw("J1"), "还使能着")
    check("s55_1_4_read_others_on 其余关节还使能着 → 拒", bool(msg), msg[:40])
    bus.enabled = False
    for n in JOINTS:
        bus.off.add(n)
    real_power = bus.motors["J2"].power
    bus.motors["J2"].power = lambda **k: None       # 没应答
    msg = raises(lambda: e2.read_park_q_raw("J1"), "没应答")
    check("s55_1_4_read_others_no_reply 其余关节**没应答** → 也拒（原来 None ≠ 1 就当失能了）",
          bool(msg), msg[:44])
    bus.motors["J2"].power = real_power
    bus.current_override["J1"] = 1.0               # 使能以后电流不是 0
    msg = raises(lambda: e2.read_park_q_raw("J1"), "电流回读")
    check("s55_1_4_read_current 使能以后电流不是 0 → 拒，而且读完失能（J1 在 off 里）",
          bool(msg) and "J1" in bus.off, msg[:60])
    del bus.current_override["J1"]
    # 这一颗使能以后回读不是电流模式 → 拒，而且已失能
    real_mode1 = bus.motors["J1"].mode
    bus.motors["J1"].mode = lambda **k: MODE_PROFILE_POSITION
    msg = raises(lambda: e2.read_park_q_raw("J1"), "模式回读")
    bus.motors["J1"].mode = real_mode1
    check("s55_1_4_read_mode 这一颗使能以后回读不是电流模式 → 拒，而且已失能",
          bool(msg) and "J1" in bus.off, msg[:60])
    bus.q["J1"] = 12.5
    bus.off.discard("J1")
    rec = e2.read_park_q_raw("J1")
    check("s55_1_4_read_ok_control 对照：回读都正常 → 读到位置，读完失能",
          rec.get("raw_deg") is not None and abs(rec["raw_deg"] - 12.5) < 0.3 and "J1" in bus.off,
          f"raw={rec.get('raw_deg')} off={'J1' in bus.off}")
    e2.disconnect()


def s55_found_deadlock() -> None:
    """查出来的死锁（55.1 以外，见回报 L4）：873fd40 上就能复现。

    47.3 面板的操作先拿 m47 锁、里面 _set() 再拿会话锁；状态推送 / 看门狗 abort 走
    CalibSession.snapshot()，原来是在会话锁里面再拿 m47 锁。两边对头等。
    """
    print("\n== 查出来的：状态推送 / 看门狗撞上 47.3 的长操作（死锁）==")
    wipe_calibration()
    e = mk_exec()
    e.connect("mock")
    e.bus.calib_noise = False
    e.start_watchdog()                  # 和 main() 一样开轮询、看门狗
    e.start_poll()
    srv = _Srv(e)
    bus = e.bus
    m = e.calib.m47
    r = srv.post("/api/calib/m47/prepare", {"joint": "J6", "confirmed_supported": True})
    for q in (0.0, 15.0, 30.0):
        bus.q["J6"] = q
        srv.post("/api/calib/m47/measure_sign", {})
    bus.q["J6"] = 0.0
    stop = threading.Event()
    pushes = {"n": 0}

    def pusher():
        # 模拟网页连着时的状态推送（≥10 Hz）：每帧一次 CalibSession.snapshot()
        while not stop.is_set():
            try:
                e.calib.snapshot()
                pushes["n"] += 1
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.02)

    th = threading.Thread(target=pusher, daemon=True)
    th.start()
    box = {}

    def run():
        try:
            srv.post("/api/calib/m47/eyeball_zero", {})
            box["done"] = True
        except Exception as exc:  # noqa: BLE001
            box["err"] = repr(exc)[:80]
    t0 = time.time()
    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(12)
    stop.set()
    took = time.time() - t0
    alive = srv.get("/api/state").get("mode") if t.is_alive() is False else None
    check("s55_found_lock_order 推送撞在“目测设零”中间：请求 12 s 内返回（原来对头等死）、"
          "/api/state 之后还能答", not t.is_alive() and bool(alive),
          f"用时 {took:.1f} s，期间推送 {pushes['n']} 帧，state={alive}")
    srv.close()
    e.disconnect()


# =====================================================================
def s55_1_5() -> None:
    print("\n== 55.1 第 5 条：空格键（node）==")
    r = subprocess.run(["node", str(ROOT / "tools" / "s55_1_5_space_selfcheck.mjs")],
                       capture_output=True, text=True)
    out = (r.stdout or r.stderr).strip().splitlines()
    for ln in out:
        print("    " + ln)
    check("s55_1_5_space 空格在任何焦点下都是停；确认框开着按空格 = 停 + 取消（node，含 56.2 第 1 条）",
          r.returncode == 0, out[-1][:60] if out else "")


def main() -> int:
    if not METAL:
        print("55.1 是金属臂 47.3 的改动：ARM_CONFIG=old 下不适用（门槛、J1/J6 校准都只给金属臂）")
        s55_1_5()
        print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
        return 1 if FAILS else 0
    s55_1_1_and_2()
    # 59.1：47.3 的 HTTP 面板/搁架标定接口已删，这一条（s55_1_1_http_and_1_3）一起删。
    s55_1_4()
    s55_found_deadlock()
    s55_1_5()
    print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
    for f in FAILS:
        print("  没过：" + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
