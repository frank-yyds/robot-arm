#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第六十四节（P50）自检：64.1 第 1、3、4 条，每条带条号。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s64_selfcheck.py

用**真机那份配置**（59.3 标定后的 config/metal/joints.json、park.json 的临时副本）：
h = 149.592、下限 146.0、J2 ±92。做法照 52.6 / 54.6：临时配置副本、mock 执行器、真的函数。
"""
from __future__ import annotations


import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import shutil as _shutil
import tempfile as _tempfile
from arm import config as cfgmod    # noqa: E402

# 64.1 第 4 条要的是**真机那份配置**（已标定）：只把 config/metal 拷到临时目录、CONFIG_DIR 指过去，
# **不调 calibrate_all_mock**（它会把 J2 的三层写回设计值 ±95/±90/±88，s64 就测不到 ±92）。
_TMP = Path(_tempfile.mkdtemp(prefix="s64_cfg_"))
for _f in cfgmod.CONFIG_DIR.glob("*.json"):
    _shutil.copy2(_f, _TMP / _f.name)
cfgmod.CONFIG_DIR = _TMP
cfgmod.BACKUP_DIR = Path(_tempfile.mkdtemp(prefix="s64_bak_"))

import time as _time                    # noqa: E402
import copy as _copy                    # noqa: E402
from arm import calibration as CAL  # noqa: E402
from arm.executor import Executor       # noqa: E402

PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}


def new_exec() -> Executor:
    ex = Executor()
    ex.connect("mock")
    base = _copy.deepcopy(ex.park_cfg)
    base["park_taught"] = True
    base["auto_park_disabled"] = False      # 自检里让停机跑得起来
    base["contact_j4_z"] = None
    ex.park_cfg = _copy.deepcopy(base)
    ex.bus.clear_faults()
    return ex


def run_park(ex: Executor, wait_s: float = 120.0) -> dict:
    ex.park(False, dict(PREREQ))
    t0 = _time.monotonic()
    while _time.monotonic() - t0 < wait_s:
        if (ex.park_step or {}).get("phase") in ("parked", "aborted", "catch_failed",
                                                 "contact_mismatch", "disable_aborted", "error",
                                                 "disable_failed"):
            break
        _time.sleep(0.1)
    _time.sleep(0.2)
    return dict(ex.park_step or {})


class _P:                     # s64 里用到的 park_272_check 的那两个函数（不 import 它，见上）
    new_exec = staticmethod(new_exec)
    run_park = staticmethod(run_park)


FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def _park(e, seat_z: float, z_min: float) -> dict:
    e.park_cfg = dict(e.park_cfg, descent_min_j4_z=z_min)
    e.mock_seat_z = float(seat_z)
    return run_park(e)


def main() -> int:
    print("\n== 64.1 第 1、3 条：配置里的数 ==")
    raw = cfgmod.load_joints()
    j2 = raw["joints"]["J2"]
    check("s64_1_j2_limits J2 三层 = EEPROM ±99 / 软件 ±94 / 运动中 ±92",
          j2["eeprom_limits_deg"] == [-99.0, 99.0] and j2["soft_limits_deg"] == [-94.0, 94.0]
          and j2["safe_limits_deg"] == [-92.0, 92.0]
          and (raw["calibration"]["m59"]["limits"]["J2"] == {"eeprom": [-99.0, 99.0], "soft": [-94.0, 94.0], "safe": [-92.0, 92.0]}),
          f"{j2['eeprom_limits_deg']} {j2['soft_limits_deg']} {j2['safe_limits_deg']}")
    from arm import calib59 as C59
    check("s64_1_design_cap calib59.DESIGN_CAP['J2'] = 99、J2 判据 90°",
          C59.DESIGN_CAP["J2"] == 99.0 and C59.J2_SAFE_MIN_DEG == 90.0,
          f"DESIGN_CAP J2={C59.DESIGN_CAP['J2']} J2_SAFE_MIN_DEG={C59.J2_SAFE_MIN_DEG}")
    pk = cfgmod.load_park()
    check("s64_3_park_json park.json：descent_min_j4_z = 146.0、名义接住高度 149.592",
          float(pk["descent_min_j4_z"]) == 146.0 and abs(float(pk["nominal_contact_j4_z"]) - 149.592) < 1e-6,
          f"下限 {pk.get('descent_min_j4_z')} h {pk.get('nominal_contact_j4_z')}")
    # PC 12-22：教停机位置时 nominal_contact_j4_z 自动按教的 J2 重算（141.6 + 206.6·cos q2）并留痕
    _e_t = new_exec()
    _q_t = [-89.4013, 87.8428, 1.0809, 66.8524, 0.0006, 0.0043]
    for _k, _v in zip(_e_t.bus.order, _q_t):
        _e_t.bus.q[_k] = _v
    _q_before_t = list(_e_t.motion.read_q())
    _r_t = _e_t.teach_park()
    _nom_t = _e_t.park_cfg.get("nominal_contact_j4_z")
    _q_t_taught = _r_t.get("q") or []
    _exp_t = round(141.6 + 206.6 * __import__("math").cos(__import__("math").radians(float(_q_t_taught[1]))), 3) if len(_q_t_taught) == 6 else None
    check("s64_teach_nominal 教停机位置后 nominal_contact_j4_z 按教的 J2 重算（141.6+206.6·cos q2）、来源留痕",
          _r_t.get("ok") is True and _nom_t is not None and _exp_t is not None and abs(float(_nom_t) - _exp_t) < 0.01
          and abs(float(_nom_t) - 149.377) < 0.5
          and "141.6 + 206.6" in str(_e_t.park_cfg.get("nominal_contact_j4_z_source") or ""),
          f"nominal={_nom_t} 教的J2={_q_t_taught[1] if len(_q_t_taught)==6 else None} -> 期望 {_exp_t}")
    _e_t.disconnect()
    # PC 12-22：_sample_currents 只读要的那几颗（0x94 read_cvp_all(names=…)），不再 read_all(full=True)
    _e_s = new_exec()
    _seen = {}
    _orig_cvp = _e_s.bus.read_cvp_all
    def _cvp(names=None, **kw):
        _seen["names"] = list(names or [])
        return _orig_cvp(names=names)
    _e_s.bus.read_cvp_all = _cvp
    _orig_raw = _e_s.bus.read_all
    _e_s.bus.read_all = lambda full=False, **kw: (_seen.__setitem__("full_read", full), _orig_raw(full=full))[1]
    _cur = _e_s._sample_currents(["J2", "J3"], n=3)
    check("s64_sample_currents_fast _sample_currents([J2,J3]) 走 0x94 只读这两颗、不调 read_all(full=True)、平均值有数",
          sorted(_seen.get("names") or []) == ["J2", "J3"] and not _seen.get("full_read")
          and set(_cur) == {"J2", "J3"} and _cur.get("J2") is not None,
          f"names={_seen.get('names')} full={_seen.get('full_read')} cur={_cur}")
    _e_s.disconnect()
    st = CAL.status()
    check("s64_1_gate 门槛照旧开着（calibration.state = calibrated、status.done 是真、门槛不重新关）",
          st["done"] and raw["calibration"].get("state") == "calibrated", f"done={st['done']} missing={st['missing']}")

    print("\n== 64.1 第 4 条：真机配置停两次 ==")
    h = float(pk["nominal_contact_j4_z"])
    e = new_exec()
    step = _park(e, h, 146.0)
    ok_a = step.get("phase") == "parked" and step.get("park_result") == "parked"
    check("s64_4_parked_146 下限 146.0：要接住、park_result = parked", ok_a,
          f"phase={step.get('phase')} park_result={step.get('park_result')} z={step.get('z')} contact_z={step.get('contact_z')}")
    e.disconnect()

    e = new_exec()
    step = _park(e, h, 151.9)
    ok_b = step.get("phase") == "catch_failed"
    check("s64_4_catch_failed_151_9 对照：下限改回 151.9 → 走到 catch_failed（证明改对了地方）", ok_b,
          f"phase={step.get('phase')} park_result={step.get('park_result')} z={step.get('z')}")
    e.disconnect()

    print("\n== 64.3 第 4 条：围栏 --check ==")
    import subprocess
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "fence_bodies_from_urdf.py"), "--check"],
                       capture_output=True, text=True, env={**__import__("os").environ, "ARM_CONFIG": "metal"})
    out = r.stdout or ""
    check("s64_3_4_fence_check --check 退出 0：漏拦没有、乐观没有；假拦只报个数",
          r.returncode == 0 and "漏拦：没有" in out and "乐观（围栏体比 URDF 高" not in out
          and "假拦 " in out and "不算不过" in out,
          " | ".join(x.strip()[:60] for x in out.strip().splitlines()[-5:]))

    print("\n== 64.3 第 1 条：使能报告进 events、非零报警触发快照 ==")
    import json as _json
    import os as _os
    import time as _time
    import tempfile as _tf
    from arm.executor import Executor as _Ex
    rd = _tf.mkdtemp(prefix="s64_runs_")
    ex = _Ex({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "", "idle_park_s": 3600,
              "push_hz": 10, "state_push_hz": 10, "runs_dir": rd})
    ex.connect("mock")
    ev_path = ex.session.events_path
    # (1) 报告格式化：mock 的 enable_all 不出真机那份报告，这里照 JointBus.enable_all 的格式造一份
    rep = {"elapsed_s": 3.2, "warnings": ["J2 限流 4.00 A ≠ 要求 6.00 A（启动不改写，记录）"],
           "zero_torque": [{"name": "J4", "mode": 1, "current_a": 0.0, "alarm": 0x0200,
                            "pos_deg": 0.006, "pos_before_deg": 0.007}],
           "hold_switch": [{"name": "J4",
                            "before": {"pos_deg": 0.006, "target_deg": None, "mode": 1, "alarm": 0x0200},
                            "after": {"pos_deg": 0.006, "target_deg": 0.006, "mode": 6, "alarm": 0x0200}}]}
    ex._log_enable_report(rep, "成功")
    ex._log_enable_report({"zero_torque": [{"name": "J6", "mode": 1, "alarm": None,
                                            "pos_deg": 1.0, "pos_before_deg": None}]},
                          "被拒（J6 启动核对不合格）")
    _time.sleep(0.5)                      # 事件是攒着落盘的（0.1 s 一批），等一下再读
    ev = [_json.loads(l) for l in open(ev_path, encoding="utf-8") if l.strip()]
    er = [e for e in ev if e["kind"] == "enable_report"]
    j4 = " ".join(e["text"] for e in er if e.get("joint") == "J4")
    j2 = " ".join(e["text"] for e in er if e.get("joint") == "J2")
    j6 = [e["text"] for e in er if e.get("joint") == "J6" and "被拒" not in e["text"]]
    heads = [e["text"] for e in er if not e.get("joint")]
    check("s64_3_1_enable_report 每次使能写一条总览 + 每颗一条（零扭矩后 / 切保持前后 的位置、目标、模式、报警）",
          len(er) >= 14 and "用时 3.2 s" in heads[0] and "J2 限流 4.00 A" in heads[0]
          and "零扭矩使能后 模式 1 报警 0x0200 位置 0.006°（使能前 0.007°）" in j4
          and "切保持前 位置 0.006° 模式 1 报警 0x0200" in j4
          and "切保持后 位置 0.006° 目标 0.006° 模式 6 报警 0x0200" in j4
          and "切保持 没走到这一颗" in j2
          and "报警 读不到" in j6[0] and "使能前 None°" in j6[0]
          and any("使能被拒（J6 启动核对不合格）" in h for h in heads),
          f"enable_report 事件 {len(er)} 条；首条：{heads[0][:90]}")
    # (2) 非零报警 → 事故快照（直接调状态回读那一拍）
    # mock 总线没有 read_status（状态回读那一拍只在真机总线上跑），这里照它的返回格式喂进去
    import types as _types
    ex._last_states = {n: _types.SimpleNamespace(mode=6, error=0, enabled=True, mode_read_at=0.0)
                       for n in ex.bus.order}
    ex.bus.read_status = lambda timeout=0.08: {
        n: {"mode": 6, "error": (0x0004 if n == "J3" else 0), "power": 1} for n in ex.bus.order}
    ex._last_status_at = 0.0
    ex.bus.startup_done = True
    from unittest import mock as _mock
    with _mock.patch("arm.executor.JointBus", object):      # 那一拍只对真机总线跑；mock 总线放进去
        ex._status_tick(ex._last_states)
    _time.sleep(0.2)
    inc_dir = ex.session.incidents_dir
    incs = sorted((d.name, sorted(_os.listdir(inc_dir / d.name)))
                  for d in _os.scandir(inc_dir) if d.is_dir()) if inc_dir.exists() else []
    trig = ""
    if incs:
        trig = (inc_dir / incs[-1][0] / "trigger.json").read_text(encoding="utf-8")
    ev2 = [_json.loads(l) for l in open(ev_path, encoding="utf-8") if l.strip()]
    chg = [e["text"] for e in ev2 if e["kind"] == "alarm_change" and e.get("joint") == "J3"]
    check("s64_3_1_alarm_incident 任一颗报非零报警 → 记 alarm_change 事件 + 存一份事故快照（trigger 里带原文）",
          bool(incs) and "报警码非 0" in trig and "0x0004" in trig
          and any("0x0004" in c for c in chg),
          f"快照 {len(incs)} 份 {incs[-1][1] if incs else ''}；事件 {chg[:1]}")
    ex.disconnect()

    print("\n== 64.2 第 2 条：空闲提示照实说使能着还是失能着 ==")
    e = new_exec()
    _pk = cfgmod.load_park()
    _q = list(_pk["poses"]["park"])
    for n, v in zip(e.bus.order, _q):
        e.bus.q[n] = float(v)
    e.bus.target = {n: float(v) for n, v in zip(e.bus.order, _q)}
    e.bus.startup_done = True
    e.idle_park_s = 1.0
    e._last_op_at = _time.monotonic() - 100.0
    e._idle_tick()
    m_on = str(e.msg)
    e.bus.disable_all(True, "自检：先全部失能")
    e.bus.startup_done = False
    e._last_op_at = _time.monotonic() - 100.0
    e._idle_triggered = False                 # 这条只记一次；第二次调用前清掉
    e._idle_tick()
    m_off = str(e.msg)
    check("s64_2_2_idle_text 臂在搁架上、六颗使能着 → 提示写“还使能保持着（电源=1）…先点紧急全部失能再拉空开”；失能着 → 写“六颗失能着”",
          "还使能保持着" in m_on and "失能着），不做动作" not in m_on
          and "失能着" in m_off and "还使能保持着" not in m_off, f"使能着：{m_on[:70]} | 失能着：{m_off[:40]}")
    e.disconnect()

    print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
    for f in FAILS:
        print("  没过：" + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
