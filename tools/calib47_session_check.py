#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""47.3 校准会话的写路径自检（假电机，不碰真臂）。

47.1 第 3 条要求“校准工具在 mock 里用假读数走一遍：记正负限位、算中点、设零后复测
两头算软件 offset；按第 4 条算三层限位”。calib47_selfcheck.py 验的是计算；
这里把 Calib473 整段代码路径跑一遍（设零、写 EEPROM、写配置、回读比对），
电机换成 FakeMotor —— 和真机 ScaMotor 同样的方法名，记录每一次写。

跑法：cd arm-control && ARM_CONFIG=metal python3 tools/calib47_session_check.py
重要：会在 config/metal/joints.json 上真写（标定结果），跑完自动恢复原文件。
"""
from __future__ import annotations

import copy
import json
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm import calib as C          # noqa: E402
from arm import config as cfgmod    # noqa: E402
from arm.sca import MODE_CURRENT, MODE_HOMING, MODE_PROFILE_POSITION  # noqa: E402

FAILS: list[str] = []
JOINTS = Path(__file__).resolve().parent.parent / "config" / "metal" / "joints.json"


def check(name, ok, detail=""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


class FakeMotor:
    """和 ScaMotor 同名方法的假电机：位置 = 输出端角度（零点设完就变 0）。"""

    def __init__(self, raw_deg=0.0):
        self.raw = float(raw_deg)          # 电机自己的读数（输出端角度单位）
        self.limits = (-140.0, 140.0)
        self.cur = 8.0
        self.writes = []

    def pos_turns(self, timeout=None, retries=None):
        return self.raw / C.DEG_PER_MOTOR_TURN

    def set_mode(self, mode):
        self.writes.append(("mode", mode))
        self._mode = int(mode)
        return True

    # 54.1 第 7、8 条：设零以后要回读模式、中止要回读电源状态
    def mode(self, timeout=None, retries=None):
        return getattr(self, "_mode", C.MODE_PROFILE_POSITION)

    def power(self, timeout=None, retries=None):
        return 0 if getattr(self, "off", False) else 1

    def disable(self):
        self.off = True
        self.writes.append(("disable",))
        return True

    def set_current_a(self, amp):
        return True

    def clear_homing(self):
        self.writes.append(("clear_homing",))
        return True

    def set_home_turns(self, turns=0.0):
        self.writes.append(("set_home", turns))
        # 真机：把当前位置变成 0
        self.raw = 0.0
        return True

    def set_pos_limits_turns(self, lo, hi):
        self.limits = (lo * C.DEG_PER_MOTOR_TURN, hi * C.DEG_PER_MOTOR_TURN)
        self.writes.append(("limits", self.limits))
        return True

    def pos_limits_turns(self):
        return (self.limits[0] / C.DEG_PER_MOTOR_TURN,
                self.limits[1] / C.DEG_PER_MOTOR_TURN)

    def current_limit_a(self):
        return self.cur

    def set_current_limit_a(self, amp):
        self.cur = float(amp)
        return True

    def speed_limit_rpm(self):
        return 360.0

    def set_speed_limit_out_deg_s(self, deg_s):
        return True

    def save(self):
        self.writes.append(("save",))
        return True

    def error(self):
        return 0

    def battery_v(self):
        return 3.7


class FakeEx:
    def __init__(self):
        self.calls = 0

    def refresh_config_version(self):
        self.calls += 1


class FakeSession:
    def __init__(self, joint="J4"):
        self.joint = joint
        self.power = 1
        self.stage = "ready"
        self.msg = ""
        self.ex = FakeEx()
        self._set = lambda **kw: self.__dict__.update(kw)
        self.j2_6a_confirmed = False

    def snapshot(self):
        return {"stage": self.stage, "msg": self.msg}


def main() -> int:
    from arm import config as _cfg
    if _cfg.machine() != "metal":
        # 47 节是金属臂的；旧臂配置下这一项不适用（不能算“旧臂结果变了”，16.4a 的要求）
        print(f"47.3 校准会话自检是金属臂的；当前 ARM_CONFIG={_cfg.machine()}，不适用。")
        return 0
    # 54.1 第 10 条：**不再改真的 config/metal/joints.json**（原来改完在 finally 里还原，
    # 被 runner 超时杀掉时 finally 不跑，真配置就留下假标定）。现在整份复制到临时目录、
    # CONFIG_DIR 指过去，项目里的配置文件一个字节都不动。
    global JOINTS
    tmp = Path(tempfile.mkdtemp(prefix="calib_session_cfg_"))
    for f in _cfg.CONFIG_DIR.glob("*.json"):
        shutil.copy2(f, tmp / f.name)
    _cfg.CONFIG_DIR = tmp
    JOINTS = tmp / "joints.json"
    print(f"（配置副本：{tmp}；项目里的 config/metal/ 不动）")
    return _run()


def _run() -> int:
    raw0 = json.loads(JOINTS.read_text(encoding="utf-8"))
    # 测试起点：J4 按 47.1 b 的状态（sign 空、没零点）
    raw = copy.deepcopy(raw0)
    j4 = raw["joints"]["J4"]
    j4.update({"sign": None, "sign_checked": False, "zero_date": "",
               "offset_deg": 0.0, "eeprom_limits_deg": [-140.0, 140.0],
               "raw_q_plus_deg": None, "raw_q_minus_deg": None, "offset_new_deg": None})
    JOINTS.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    s = FakeSession("J4")
    m = FakeMotor(raw_deg=1.2)     # 旧零点偏 +1.2°（输出端）
    s.motor = m
    m47 = C.Calib473(s)
    m47.reset_joint(j4_has_stop=True)

    info = m47.info()
    check("S1 关节信息：J4 有机械限位 ±146°、两侧是 #86 凸块 ↔ 挡块",
          info["has_mech"] and info["design_deg"] == 146.0 and "挡块" in info["pair"],
          f"{info['design_deg']} / {info['pair']}")

    # a. 手拨两次：电机读数 —（sign 待定）；用输出端“真实”读数模拟
    #    真实正方向 = 读数变大；sign 真值 = +1（读数为正 = 输出端正）
    # 54.1 第 5 条：起点 + 拨两次，两次方向一样才算 sign（这里共记三次读数）
    m.raw = 1.2
    m47.measure_sign()                       # 起点
    m.raw = 8.0
    r1 = m47.measure_sign()                  # 第 1 次：+6.8
    check("S2a 只拨一次：sign 还不算数（sign_chosen 还是空）",
          r1["sign_chosen"] is None, f"sign_chosen={r1['sign_chosen']}")
    m.raw = 15.0
    r = m47.measure_sign()                   # 第 2 次：+7.0 → 两次一致 → sign +1
    check("S2 两次手拨方向一致 → sign = +1（起点 + 两次）",
          r["sign_chosen"] == 1, str(r["sign_votes"]))
    # 方向冲突一份：故意反向再拨一次
    try:
        m.raw = -5.0
        m47.measure_sign()
        check("S3 两次方向相反 → 拒绝记 sign（16.7 停下）", False, "没有报错")
    except C.CalibError as exc:
        check("S3 两次方向相反 → 拒绝记 sign（16.7 停下）", "方向不一致" in str(exc), str(exc))
    # 重新核一遍方向：起点 + 两次正向（54.1 第 5 条：两次一致才置 sign_chosen）
    m47.sign_votes = []
    m47.sign_steps = []
    m47.sign_chosen = None
    m47.sign_pending = None
    m.raw = 1.2
    m47.measure_sign()
    m.raw = 8.0
    m47.measure_sign()
    m.raw = 16.0
    m47.measure_sign()
    check("S4 重拨两次又回到 sign = +1", m47.sign_chosen == 1)
    # 54.1 第 5 条：只拨一次时，记 q± 和设零都要被拒
    m47.sign_votes = [1.2]
    m47.sign_steps = [1]
    m47.sign_chosen = None
    m47.sign_pending = 1
    blocked = []
    for name, fn in (("记 q+", lambda: m47.measure_limit("plus")),
                     ("设零", lambda: m47.set_zero_midpoint()),
                     ("目测设零", lambda: m47.eyeball_zero())):
        try:
            fn()
            blocked.append(f"{name}=没拦")
        except C.CalibError:
            blocked.append(name)
    check("S4b 只拨一次：记 q± / 设零 / 目测设零都被拒",
          all("没拦" not in b for b in blocked), "；".join(blocked))
    m47.sign_votes, m47.sign_steps = [], []
    m47.sign_chosen = None
    m.raw = 1.2
    m47.measure_sign()
    m.raw = 8.0
    m47.measure_sign()
    m.raw = 16.0
    m47.measure_sign()

    # b. 量两头：真零点 +1.2，±146
    m.raw = 1.2 + 146.0
    m47.measure_limit("plus")
    m.raw = 1.2 - 146.0
    r = m47.measure_limit("minus")
    mid = (r["q_plus"] + r["q_minus"]) / 2.0
    check("S5 两头量出来：q+ = 147.2、q− = −144.8、中点 +1.20",
          abs(r["q_plus"] - 147.2) < 1e-6 and abs(r["q_minus"] + 144.8) < 1e-6
          and abs(mid - 1.2) < 1e-6, f"q+={r['q_plus']} q−={r['q_minus']} m={mid:.2f}")

    # c. 不在中点时必须拒绝设零
    m.raw = 20.0
    try:
        m47.set_zero_midpoint()
        check("S6 离中点远时拒绝设零", False, "没有报错")
    except C.CalibError as exc:
        check("S6 离中点远时拒绝设零", "还差" in str(exc), str(exc))

    # 转到中点附近（|读数−m| ≤ 0.5）
    m.raw = 1.2 + 0.2
    g = m47.zero_guide()
    check("S7 转到中点附近：指南显示 |读数 − m| ≤ 0.5", g["ok"] and abs(g["delta_deg"]) <= 0.5,
          f"delta={g['delta_deg']}")
    before = m.writes[:]
    r = m47.set_zero_midpoint()
    kinds = [w[0] for w in m.writes]
    check("S8 设零：清 Homing → 设零 → 回读 |q|<0.05 →（这一版不在这里写 EEPROM）",
          "clear_homing" in kinds[len(before):] and "set_home" in kinds[len(before):]
          and any(w[0] == "mode" and w[1] == MODE_HOMING for w in m.writes[len(before):])
          and m.raw == 0.0,
          f"writes={m.writes[len(before):]}")
    cfg = json.loads(JOINTS.read_text(encoding="utf-8"))["joints"]["J4"]
    check("S9 设零后配置：sign=+1、zero_date 写上、offset_deg 仍为 0（不叠零位）",
          cfg["sign"] == 1 and cfg["zero_date"] != "" and cfg["offset_deg"] == 0.0,
          f"sign={cfg['sign']} zero_date={cfg['zero_date']} offset={cfg['offset_deg']}")

    # d. 复测两头：设零后读数就是输出端角度，±146（重复性 0.1）
    r = m47.remeasure(146.1, -145.9)
    check("S10 复测：offset 0.10°、行程 292.0°（重复性 0.0°）→ 过",
          r["remeasure"]["ok"] and abs(r["remeasure"]["travel_new_deg"] - 292.0) < 0.2,
          f"offset={r['remeasure']['offset_deg']} 行程={r['remeasure']['travel_new_deg']} "
          f"重复性={r['remeasure']['repeat_diff_deg']}")
    # 52.2 第 2 条：复测读数由程序读（复测那一组另存），传进来的数只作对照
    m.raw = 147.5
    m47.measure_limit("plus", "remeasure")
    m.raw = -146.0
    m47.measure_limit("minus", "remeasure")
    r_bad = m47.remeasure(147.5, -146.0)
    check("S11 复测不过（offset 0.75° > 0.5）→ 不算 OK", not r_bad["remeasure"]["ok"],
          str(r_bad["remeasure"]["problems"]))
    m.raw = 146.1
    m47.measure_limit("plus", "remeasure")
    m.raw = -145.9
    m47.measure_limit("minus", "remeasure")
    m47.remeasure(146.1, -145.9)
    m.raw = 0.0                        # 写限位前把关节放回零点（52.2 第 6 条：写前写后位置一致）

    # 47.3 第 4 条：写三层限位
    r = m47.write_limits()
    lim = r["limits"]
    check("S12 三层限位：EEPROM ±140、软件 ±135、运动中 ±133",
          lim["eeprom_deg"] == [-140.0, 140.0] and lim["soft_deg"] == [-135.0, 135.0]
          and lim["safe_deg"] == [-133.0, 133.0],
          f"{lim['eeprom_deg']}/{lim['soft_deg']}/{lim['safe_deg']}")
    # 55.4 第 6 条：两头读数 = sign × 原始读数，offset（0.10）只来自这一次复测；写进电机的是
    # “关节坐标 ±140 换到电机坐标”，所以跨度仍是 280、整体挪了一个 offset
    check("S13 电机里真的写了：位置限位跨度 280°（关节坐标 ±140，电机坐标整体挪 offset）、存了 EEPROM",
          abs((m.limits[1] - m.limits[0]) - 280.0) < 1e-6
          and abs((m.limits[0] + m.limits[1]) / 2.0) < 0.2
          and ("save" in [w[0] for w in m.writes]),
          f"limits={m.limits} writes={[w[0] for w in m.writes][-6:]}")
    cfg = json.loads(JOINTS.read_text(encoding="utf-8"))["joints"]["J4"]
    check("S14 配置里三层限位都写进去了",
          cfg["eeprom_limits_deg"] == [-140.0, 140.0]
          and cfg["soft_limits_deg"] == [-135.0, 135.0]
          and cfg["safe_limits_deg"] == [-133.0, 133.0],
          # 52.2 第 2 条：raw_q_plus_deg 是手填年代的字段，现在读数只记进 47.3 的记录
          f"eeprom={cfg['eeprom_limits_deg']} soft={cfg['soft_limits_deg']} "
          f"safe={cfg['safe_limits_deg']} raw_q_plus={cfg.get('raw_q_plus_deg')}")

    # J2 限流 6 A 要用户点头：不点头就不写
    s2 = FakeSession("J2")
    m2 = FakeMotor(0.0)
    m2.cur = 3.0
    s2.motor = m2
    m2_ = C.Calib473(s2)
    m2_.reset_joint()
    m2_.sign_votes, m2_.sign_chosen = [0.0, 12.0], 1
    m2_.q_plus, m2_.q_minus = 100.0, -100.0
    m2_.remeasure(100.0, -100.0)
    # 52.2 第 6 条：写限位要乘 sign（sign 是空的就拒绝）——这里把配置里 J2 的 sign
    # 临时填上（自检最后会把 joints.json 恢复原样）
    from arm.calib import patch_joint as _pj
    _pj("J2", sign=1, sign_checked=True)
    m2_.limits = C.limits_from_measure("J2", 200.0)
    s2.j2_6a_confirmed = False
    try:
        m2_.write_limits()
        j2_blocked = False
    except C.CalibError as exc:
        j2_blocked = "J2 限流" in str(exc)
    check("S15 J2 用户没说“换 6 A” → 写限位被拒、限流不动（回读还是 3.0 A）",
          j2_blocked and abs(m2.cur - 3.0) < 1e-9, f"被拒={j2_blocked} cur={m2.cur}")
    s2.j2_6a_confirmed = True
    m2_.write_limits()
    check("S16 J2 用户说“换” → 限流写成 6 A", abs(m2.cur - 6.0) < 1e-9, f"cur={m2.cur}")

    # 47.3 第 5 条：记读数
    s3 = FakeSession("J3")
    m3 = FakeMotor(0.0)
    s3.motor = m3
    m3_ = C.Calib473(s3)
    m3_.sign_chosen = 1                 # 55.4 第 1 条：sign 没定就不记（不再当 +1）；这里先核过方向
    rec = m3_.record_raw("搁架 H3 那侧")["row"]
    check("S17 记读数（搁架标定用）：有时间和 q", rec["label"] == "搁架 H3 那侧" and "q_deg" in rec,
          str(rec))

    print()
    print(f"结果：{'全部通过' if not FAILS else '有 ' + str(len(FAILS)) + ' 项没过'}")
    for f in FAILS:
        print("  - " + f)
    return 0 if not FAILS else 1


if __name__ == "__main__":
    raise SystemExit(main())
