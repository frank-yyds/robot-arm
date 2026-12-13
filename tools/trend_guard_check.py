

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""26.2 第 8 条：运动趋势保护 mock 自检（五种注入各 20 次）+ 11-17 停机 CSV 离线重判。"""
from __future__ import annotations

import json
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# 54.2 第 12 条：金属臂下这些自检要在**临时目录里的已标定副本**上真跑
# （52.6 第 1 条：不许写项目里的 config/；门槛按记录判，未标定会全被拦）。
import shutil as _shutil
import tempfile as _tempfile


def _use_temp_calibrated_if_metal():
    """金属臂：把 config/ 整份复制到临时目录、CONFIG_DIR 指过去、生成 47.3 记录。"""
    from arm import config as _cfg
    if _cfg.machine() != "metal":
        return None
    tmp = Path(_tempfile.mkdtemp(prefix="s54_cfg_"))
    for f in _cfg.CONFIG_DIR.glob("*.json"):
        _shutil.copy2(f, tmp / f.name)
    _cfg.CONFIG_DIR = tmp
    _cfg.BACKUP_DIR = Path(_tempfile.mkdtemp(prefix="s54_bak_"))
    from arm.calib import calibrate_all_mock as _mk
    _mk()
    return tmp

_use_temp_calibrated_if_metal()


def _reset_still_for_check(bus, allow_restart: bool = True):
    """52.3 第 3 条：自检里“模拟断电后六颗都失能了”，再走启动序列。

    enable_all 现在要求六颗读回都是失能（有在保持的会拒绝，安全修正）；自检在
    memory 里造的 mock 是“直接使能着”的，所以先在 mock 上失能，再调 enable_all。
    """
    try:
        bus.enabled = False
        bus.off = set(getattr(bus, "order", []) or [])
        bus.startup_done = False
    except Exception:  # noqa: BLE001
        pass
    return allow_restart
from arm import config as cfgmod  # noqa: E402
from arm.executor import Executor  # noqa: E402

# 37.3（2026-11-26）：自检自己在一进程里连/断 100 次 Executor，量出来三个问题：
#   1) Executor.disconnect() 不 clear _poll_stop，每个实例漏一个 20 Hz 的
#      _poll_loop 线程；断开以后它继续按“零位预演”算 FK/围栏。
#   2) 每次 connect 都起一个 enforce_quota 线程全量扫 runs/；笔记本上 runs/ 有
#      14.9 GB / 1346 个目录，0.5 s/次，几十个扫描线程叠起来吃满 CPU。
#   3) 结果：用例越靠后越慢（第 1 个用例 20/20，到第 5 个只过 1/20），
#      不是保护判据的问题，是自检自己把机器拖垮了。
# 这里让自检用一个小 runs 目录，并在每轮结束显式收线程。判据、观察窗口、
# 注入时刻一概不改。执行器那两个清理 bug 仍要 PC 在 arm/executor.py 修。
TRIAL_RUNS_DIR = Path("/tmp/trend_guard_trial_runs")
_CFG = dict(cfgmod.load_executor())
_CFG["runs_dir"] = str(TRIAL_RUNS_DIR)


def wait_done(ex, timeout=8.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        ph = ex.motion.status.get("phase")
        if ph in ("done", "aborted", "error"):
            return ph, ex.motion.status.get("reason", "")
        time.sleep(0.02)
    return "timeout", ""


def run_case(move, faults, inject_after=1.2, trial_time=6.0):
    ex = Executor(_CFG)
    ex.connect("mock")
    ex.motion.speed_scale = 0.5
    # 52.3 第 3 条：自检里模拟“断电后六颗都失能了”（有在保持的会被拒）
    ex.bus.enable_all(True, allow_restart=_reset_still_for_check(ex.bus))
    ex.bus.set_targets_q({n: 0.0 for n in ex.bus.order}, confirm=False)
    ex.bus.target = {n: 0.0 for n in ex.bus.order}
    # 等 mock 真的停在 0（慢机器上规划到执行之间臂还在动，会被"姿态和预演不一致"拦掉）
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 3.0:
        if max(abs(ex.bus.q[n]) for n in ex.bus.order) < 0.3:
            break
        time.sleep(0.05)
    try:
        ex.exec_mode = "direct"
    except Exception:  # noqa: BLE001
        pass
    th = threading.Thread(target=lambda: _safe_move(ex, move), daemon=True)
    th.start()
    # 慢机器上线程起来≠运动真的开始：等运动层进入 running/starting 再计时，
    # 否则注入可能落在起步 1 s 的容忍窗口里，判成"启动反向"而不是"背离"
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 3.0:
        st = ex.motion.status
        if st.get("busy") or st.get("phase") in ("running", "starting"):
            break
        time.sleep(0.02)
    time.sleep(inject_after)
    t_inj = time.monotonic()
    if faults:
        ex.bus.set_faults(**faults)
    t_abort = None
    reason = ""
    t0 = time.monotonic()
    while time.monotonic() - t0 < trial_time:
        if ex.motion.status.get("phase") in ("aborted", "error"):
            t_abort = time.monotonic()
            reason = ex.motion.status.get("reason", "")
            break
        if ex.motion.status.get("phase") == "done":
            break
        time.sleep(0.02)
    ph = ex.motion.status.get("phase")
    ex.bus.clear_faults()
    ex.disconnect()
    # 37.3：把这一轮漏下的 _poll_loop 线程收掉（见文件头注释）。
    try:
        ex._poll_stop.set()
        if getattr(ex, "_poll_thread", None):
            ex._poll_thread.join(timeout=0.5)
    except Exception:  # noqa: BLE001
        pass
    dt = None if t_abort is None else round(t_abort - t_inj, 2)
    return {"phase": ph, "reason": reason, "dt_s": dt}


def _safe_move(ex, q):
    try:
        ex.move_joints(q)
    except Exception:  # noqa: BLE001
        pass


def main():
    import shutil
    shutil.rmtree(TRIAL_RUNS_DIR, ignore_errors=True)
    TRIAL_RUNS_DIR.mkdir(parents=True, exist_ok=True)
    results = {}
    # 55.2 第 8 条：用例 3–5 注入的 J2 4 A 是按旧 mock 的 3 A 限流定的（ρ = 4/3）。
    # 金属臂 J2 现在回读 6 A，同样的 4 A 只到 ρ = 67%，到不了“卡住”的 90%。
    # 这里按这一颗配置的限流把注入电流等比放大（ρ 不变），判据一概不改。
    _j2 = ((cfgmod.load_joints().get("joints") or {}).get("J2") or {})
    _j2lim = float(_j2.get("required_current_limit_a") or 3.0)
    _i_j2 = round(4.0 * _j2lim / 3.0, 3)
    print(f"  （注入电流按 J2 限流缩放：限流 {_j2lim:g} A → 注入 {_i_j2:g} A，ρ 仍是 4/3）")
    cases = [
        ("1 落后 8° 但一直在追", [0, 60, 0, 0, 0, 0],
         {"slow": {"J2": 8.0}}, "no_abort"),
        ("2 J3 背离 13°/s 电流 0", [0, 0, 60, 0, 0, 0],
         {"drift": {"J3": -13.0}, "currents": {"J3": 0.0}}, "away0"),
        ("3 J2 被推 5°/s ρ=4/3", [0, 60, 0, 0, 0, 0],
         {"drift": {"J2": -5.0}, "currents": {"J2": _i_j2}}, "away1"),
        ("4 J2 堵住不动 ρ=4/3", [0, 60, 0, 0, 0, 0],
         {"stuck": ["J2"], "currents": {"J2": _i_j2}}, "stuck"),
        ("5 落后 22° 但仍在追", [0, 60, 0, 0, 0, 0],
         {"slow": {"J2": 3.0}}, "fallback"),
    ]
    ok_all = True
    for name, move, faults, kind in cases:
        ok = 0
        details = []
        for _ in range(20):
            r = run_case(move, faults, trial_time=(5.0 if kind == "fallback" else 3.0))
            good = False
            if kind == "no_abort":
                good = not ("背离" in r["reason"] or "卡住" in r["reason"]
                            or "不动" in r["reason"] or "落后" in r["reason"])
            elif kind == "away0":
                good = r["phase"] == "aborted" and "背离" in r["reason"] and "没抵抗" in r["reason"] and (r["dt_s"] or 9) <= 0.6
            elif kind == "away1":
                good = r["phase"] == "aborted" and "背离" in r["reason"] and "被推走" in r["reason"]
            elif kind == "stuck":
                good = r["phase"] == "aborted" and "卡住或力矩不够" in r["reason"] and (r["dt_s"] or 9) <= 0.8
            elif kind == "fallback":
                good = r["phase"] == "aborted" and "落后" in r["reason"]
            ok += 1 if good else 0
            if not good and len(details) < 2:
                details.append({**r, "raw": r["reason"][:90]})
        results[name] = {"pass": ok, "fail": 20 - ok, "samples": details}
        ok_all &= ok == 20
        print(f"  {'过' if ok == 20 else '没过'}：{name}  {ok}/20")
        for d in details:
            print("      ", d)
    # 11-17 停机 CSV 离线重判
    replay = replay_incidents()
    for k, v in replay.items():
        print(f"  离线重判 {k}: {v}")
    print("结果：", "过" if ok_all else "没过")
    Path("runs").mkdir(exist_ok=True)
    (Path("runs") / f"trend_guard_{time.strftime('%Y%m%d_%H%M%S')}.json").write_text(
        json.dumps({"results": results, "replay": replay}, ensure_ascii=False, indent=1),
        encoding="utf-8")
    return 0 if ok_all else 1


def replay_incidents():
    """按新判法离线重放 11-17 的两次异常（无电流，ρ 记“无”）。"""
    import csv
    path = "runs/incident_20261117_J3/20261117_225853_run.csv"
    out = {}
    if not Path(path).exists():
        return out
    rows = list(csv.DictReader(open(path)))
    windows = [
        ("11-17 回零抬高段（J3）", "J3", "23:07:33.5", "23:07:38"),
        ("11-17 停机 50%（J2）", "J2", "23:07:40", "23:09:30"),
    ]
    for label, joint, t0, t1 in windows:
        polls = [r for r in rows if r.get("kind") == "poll" and r.get("joint") == joint
                 and t0 <= r["time"][11:] <= t1]
        samples = []
        for k in range(1, len(polls)):
            try:
                p0, p1 = float(polls[k-1]["pos_deg"]), float(polls[k]["pos_deg"])
                tgt = float(polls[k]["target_deg"]) if polls[k]["target_deg"] else None
                a, b = float(polls[k-1]["t_rel"]), float(polls[k]["t_rel"])
            except Exception:  # noqa: BLE001
                continue
            if tgt is None or b <= a:
                continue
            d = tgt - p1
            u = (1 if d >= 0 else -1) * (p1 - p0) / (b - a)
            samples.append({"d": d, "u": u})
        if not samples:
            continue
        away = sum(1 for x in samples if x["u"] <= -1.0)
        stuck = sum(1 for x in samples if abs(x["u"]) < 0.5 and abs(x["d"]) > 0.8)
        chase = sum(1 for x in samples if x["u"] >= 0.5)
        if away > len(samples) * 0.2:
            cat = "背离（ρ 无，不能分没抵抗/被推走）"
        elif stuck > len(samples) * 0.2:
            cat = "不动（ρ 无）"
        else:
            cat = "慢但在追（新判法不中止）"
        out[label] = {
            "category": cat,
            "samples": len(samples),
            "away": away, "stuck": stuck, "chasing": chase,
            "min_u": round(min(x["u"] for x in samples), 2),
            "max_lag_deg": round(max(abs(x["d"]) for x in samples), 2),
        }
    return out


if __name__ == "__main__":
    raise SystemExit(main())
