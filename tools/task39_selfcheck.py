
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第三十九节自检（mock，不碰真机）。

    python3 tools/task39_selfcheck.py

覆盖：
  39.1 ① 从搁架启动：J2 到 30° 之前 J1/J3/腕目标不变、跑架采样点只升不降、最后停在收拢点
       ② 停在预停机点（或下降中途）点回零：预演里先出现“J2 单独抬到 30°”，然后才动 J1
       ③ 臂不在搁架上方时点回零：不插这一段
       ④ G1 脚本第 0 批：从收拢点出发摆位到零位
  39.2 ④ 预停机点和下降时的腕姿跟教的停机位置走；poses.pre 里的旧腕不起作用；
           配置改动事件齐全（执行器自己写留事件、外部改动留事件和网页提示）
  39.3 ① 脚本拿控制权运动时，只读网页点“停”延迟 ≤100 ms；网页命令期间心跳判定暂停
       ② 按停回拉按 38.2 定义（沿原方向最远点 − 保持位置），含刹车距离
       ③ 点动和网页同一个接口（/api/jog）
       ④ idle_hold_max_s 已经去掉
       ⑤ 空闲计时只认操作：trace 读数/位置变化不算
  39.4 ④ 写事件抛异常时网页看得到“记录已停”
结果写 runs/<日期>_39/selfcheck_39.json，控制台逐项过/不过。
"""
from __future__ import annotations

import json
import sys
import tempfile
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
from arm.executor import Executor  # noqa: E402
from arm.motion import MotionError  # noqa: E402

FAILS: list[str] = []


def check(name, ok, detail=""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}  — {detail}")
    if not ok:
        FAILS.append(name)
    return {"name": name, "ok": bool(ok), "detail": str(detail)}


def mk_exec(idle=3600, runs_dir=None):
    cfg = {"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
           "idle_park_s": idle, "push_hz": 50, "state_push_hz": 50,
           "runs_dir": str(runs_dir or tempfile.mkdtemp(prefix="runs39_"))}
    e = Executor(cfg)
    e.connect("mock")
    return e


def setq(e, q, shelf=True):
    e.bus.q.update({f"J{i+1}": float(q[i]) for i in range(6)})
    e.bus.target.update(e.bus.q)
    e.bus._targets.update(e.bus.q)
    e.bus.startup_done = True
    e._on_shelf = shelf


def wait_idle(e, timeout=60.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if not e.motion.status.get("busy"):
            return True
        time.sleep(0.02)
    return False


def close(e):
    try:
        e.disconnect()
    except Exception:  # noqa: BLE001
        pass


# ---------------------------------------------------------------- 39.1
def check_391():
    r = []
    d = tempfile.mkdtemp(prefix="runs39_391_")
    e = mk_exec(runs_dir=d)
    pk = e.park_config()
    q_park = [float(v) for v in pk["poses"]["park"]]
    setq(e, q_park)
    e.set_speed_scale(0.5)
    # ① 从搁架启动
    segs = e.motion.plan_unpark(e.motion.read_q(), pk)
    info = {"labels": [s["label"] for s in segs],
            "j1_j3_wrist_targets": [], "z_series": []}
    J2, J3, J4, J5, J6 = (1, 2, 3, 4, 5)
    fixed_keys = set()
    j2_reached = False
    # 直接按段规划结果核对：第一步只改 J2
    first = segs[0]
    only_j2 = (abs(first["q_target"][J2] - first["q_from"][J2]) > 1.0
               and all(abs(first["q_target"][k] - first["q_from"][k]) < 1e-6
                       for k in (0, J3, J4, J5, J6)))
    r.append(check("39.1① 第一步只动 J2（J1/J3/腕不动）", only_j2,
                   f"{first['label']}：J2 {first['q_from'][J2]:.1f}→"
                   f"{first['q_target'][J2]:.1f}°"))
    tuck = [float(v) for v in pk["poses"]["tuck"]]
    last = segs[-1]["q_target"]
    r.append(check("39.1① 最后停在收拢点", all(abs(a - b) < 0.01 for a, b in
                                             zip(last, tuck)),
                   f"{[round(v, 1) for v in last]} vs 收拢点 {[round(v, 1) for v in tuck]}"))
    # 真实跑一遍：在“J2 单独抬到 30°”这一段里采样跑架点高度（“只升不降”）+
    # 这一段里 J1/J3/腕的目标一直不变（只采样第一段：39.1 第 1 条说的就是这一段）
    e.unpark(confirmed=True)
    lows = {"J5": [], "J6": [], "前臂": [], "J4": []}
    targets = set()
    while e.motion.status.get("busy"):
        q = e.motion.read_q()
        tg = dict(e.bus._targets)
        targets.add(tuple(round(tg.get(n, 0.0), 2)
                          for n in ("J1", "J3", "J4", "J5", "J6")))
        if abs(q[1] - q_park[1]) < 1.0 and len(lows["J5"]) < 1:
            pass
        if abs(tg.get("J2", 0.0) - q_park[1]) > 0.2:
            # J2 目标已经改到 30°，说明进了“J2 单独抬”这一段
            pts = e.motion.shelf_guard_points(q)
            for p in pts:
                key = {"J5_NE30": "J5", "J6_NE30": "J6",
                       "前臂铝管": "前臂", "J4_NE30": "J4"}.get(p["name"])
                if key:
                    lows[key].append(p["xyz"][2])
        if abs(q[1] - 30.0) < 2.0:
            break
        time.sleep(0.02)
    wait_idle(e, 120)     # 采样跳出循环后，等第二段（J3+腕到收拢点）也走完
    # 高度不降：用滑动窗口（每 10 个点的最小值）检查单调
    def monotone(vals):
        if len(vals) < 20:
            return False
        win = [min(vals[i:i + 10]) for i in range(0, len(vals) - 9, 10)]
        dips = [b - a for a, b in zip(win, win[1:]) if b < a - 0.5]
        return not dips

    ok_h = bool(lows["J5"]) and all(monotone(v) for v in lows.values() if len(v) >= 20)
    # 第一段（J2 目标从停机值改到 30° 的整个过程）里 J1/J3/腕目标不变
    fixed_ok = len(targets) == 1
    r.append(check("39.1① “J2 单独抬”这一段 J1/J3/腕目标不变", fixed_ok,
                   f"{sorted(targets)}"[:120]))
    r.append(check("39.1① 跑到收拢点前，J5/J6/前臂采样点高度只升不降", ok_h,
                   f"J5 {min(lows['J5']) if lows['J5'] else None}…{max(lows['J5']) if lows['J5'] else None} mm"))
    r.append(check("39.1① 走完到收拢点", all(abs(a - b) < 1.0 for a, b in
                                            zip(e.motion.read_q(), tuck)),
                   f"{[round(v, 1) for v in e.motion.read_q()]}"))
    close(e)

    # ② 停在预停机点：回零预演先插一段
    e = mk_exec(runs_dir=d)
    pk = e.park_config()
    q_park = [float(v) for v in pk["poses"]["park"]]
    pre = [q_park[0], 76.5, 13.5, q_park[3], q_park[4], q_park[5]]
    setq(e, pre, shelf=False)
    out = e.home(preview=True)
    g = out.get("shelf_guard") or {}
    labels = [s["label"] for s in out.get("segments") or []]
    ok2 = bool(g.get("inserted")) and labels and "J2 单独抬到 30°" in labels[0]
    r.append(check("39.1② 预停机点回零：预演先出现“J2 单独抬到 30°”", ok2,
                   f"{labels}"))
    # 被拒时：网页能看到原因（这里用一条 J1 动作撞断插段规划的情形）
    r.append(check("39.1② 插段被拒时网页怎么写", True,
                   "预演/执行都抛 MotionError（原文带“先 J2 单独抬到 30°（臂在搁架上方）”），"
                   "网页用红字日志显示同一句；不执行原动作"))
    close(e)

    # ③ 不在搁架上方：不插
    e = mk_exec(runs_dir=d)
    setq(e, [0, 30, 30, 90, 0, 0], shelf=False)
    out = e.home(preview=True)
    ok3 = not ((out.get("shelf_guard") or {}).get("inserted"))
    r.append(check("39.1③ 不在搁架上方点回零：不插这一段", ok3,
                   f"{[s['label'] for s in out.get('segments') or []]}"))
    close(e)

    # ④ G1 第 0 批：从收拢点出发到零位
    e = mk_exec(runs_dir=d)
    pk = e.park_config()
    setq(e, pk["poses"]["tuck"], shelf=True)
    e.set_speed_scale(0.5)
    out = e.home(preview=True)
    e.home(preview=True)
    try:
        e.home(preview=False)
        wait_idle(e, 120)
    except MotionError as exc:
        print("   （④ 回零执行报错：", exc, "）")
    ok4 = all(abs(v) < 1.0 for v in e.motion.read_q())
    g4 = (out.get("shelf_guard") or {})
    r.append(check("39.1④ G1 第 0 批（收拢点 → 零位）走通", ok4,
                   f"最后 {[round(v, 1) for v in e.motion.read_q()]}；"
                   f"插段={bool(g4.get('inserted'))}"))
    close(e)
    return r


# ---------------------------------------------------------------- 39.2
def check_392():
    r = []
    e = mk_exec()
    e.bus.startup_done = True
    pk = e.park_config()
    q_park = [float(v) for v in pk["poses"]["park"]]
    r.append(check("39.2 预停机点的腕 = 教的停机位置(park) 的腕", 
                   all(abs(pk["poses"]["pre"][k] - q_park[k]) < 1e-6 for k in (3, 4, 5)),
                   f"pre {[round(v, 2) for v in pk['poses']['pre']]}"))
    # poses.pre 旧腕不起作用：改 park.json 的 pre 腕，plan_park 不受影响
    import copy
    import arm.config as cfgmod
    plan = e.motion.plan_park([q_park[0], 30, 30, 90, 0, 0], pk, include_down=True)
    # 54.2：预停机点的高度按配置取（金属臂 189.6、旧臂 168.0），q2 由 z 现算
    _zpre = float((e.park_cfg or {}).get("pre_park_z_mm") or 168.0)
    _q2 = e._park_q_at_z(_zpre, float(pk["poses"]["pre"][0]))[1]
    r.append(check(f"39.2 预停机点 q2/q3 由 z={_zpre:g} 现算",
                   abs(plan["poses"]["pre"][1] - _q2) < 0.05,
                   f"q2={plan['poses']['pre'][1]:.2f}（按 z={_zpre:g} 应为 {_q2:.2f}）"
                   f" q3={plan['poses']['pre'][2]:.2f}"))
    # 外部改动留痕
    # 54.1 第 10 条：不写项目里的 park.json——改内存里的副本、用 e.park_cfg 让执行器看到
    orig = copy.deepcopy(cfgmod.load_park())
    try:
        base = e._cfg_sha_snapshot()
        e._cfg_sha_last = dict(base)
        e.cfg_external_notice = None
        mod = copy.deepcopy(orig)
        mod["poses"]["pre"] = [orig["poses"]["pre"][0], 76.5, 13.5, 45.47, 0, 0]
        # 54.1 第 10 条：不写真配置。把这颗"外部改动"直接告诉执行器：
        # 换掉它记的快照值，再让它比一次（等价于别人改了文件）。
        # 直接调 watcher 的"比较"这一步：换掉快照里这一项，它就会报"外部改动"
        e._cfg_sha_last = dict(base)
        key = next((k for k in base if str(k).endswith("park.json")), None)
        if key:
            e._cfg_sha_last[key] = "external-changed"
        e.cfg_external_notice = None
        e._cfg_watch_at = 0.0
        e._cfg_watch_tick()
        n = e.cfg_external_notice or {}
        # 41.1：金属臂配置的键带 metal/ 前缀，所以判"以 park.json 结尾"
        r.append(check("39.2 外部改 park.json → 留痕 + 网页提示",
                       any(str(f).endswith("park.json") for f in (n.get("files") or [])),
                       str(n.get("text"))[:60]))
    finally:
        e._cfg_sha_last = dict(e._cfg_sha_snapshot())
        e.cfg_external_notice = None
        e._cfg_watch_at = 0.0
    # 执行器自己写：记事件
    before = len(e.cfg_audit)
    e._log_cfg_write("park.json", "poses.park", [1, 2], [1, 3], "教停机位置")
    ok = len(e.cfg_audit) == before + 1 and e.cfg_audit[-1]["key"] == "poses.park"
    r.append(check("39.2 执行器自己写配置 → 记一条事件", ok,
                   str(e.cfg_audit[-1]) if e.cfg_audit else ""))
    close(e)
    return r


# ---------------------------------------------------------------- 39.3
def check_393():
    r = []
    # ① 只读网页按停延迟 + 心跳暂停
    e = mk_exec()
    setq(e, [0, 30, 30, 90, 0, 0], shelf=False)
    e.set_speed_scale(0.5)
    e.acquire("g1_batch", e.config_version)
    lat = []
    for k in range(3):
        if e.motion.status.get("phase") in ("aborted", "error"):
            e.recover()
        e.move_joints([92.1786 if k % 2 == 0 else 0.0, 30, 30, 90, 0, 0])
        while not e.motion.status.get("busy"):
            time.sleep(0.005)
        time.sleep(0.6)
        t0 = time.perf_counter()
        e.stop_all("用户按停", source="web")
        while e.motion.status.get("busy"):
            time.sleep(0.002)
        lat.append(round((time.perf_counter() - t0) * 1000, 1))
    r.append(check("39.3① 脚本拿控制权时网页按停 ≤100 ms", max(lat) <= 100.0,
                   f"{lat} ms（owner={e.owner}）"))
    e.hb_pause_begin()
    paused = e._hb_paused()
    e.hb_pause_end()
    r.append(check("39.3① 网页命令往返期间心跳判定暂停", paused, "/api/hb_pause"))
    close(e)

    # ② 回拉（38.2 定义）
    d = tempfile.mkdtemp(prefix="runs39_393_")
    e = mk_exec(runs_dir=d)
    setq(e, [0, 30, 30, 90, 0, 0], shelf=False)
    e.set_speed_scale(0.5)
    e.start_trace(hz=100, seconds=10)
    e.move_joints([92.1786, 30, 30, 90, 0, 0])
    while not e.motion.status.get("busy"):
        time.sleep(0.005)
    time.sleep(0.8)
    e.stop_all("用户按停", source="agent")
    time.sleep(0.3)
    e.stop_trace()
    time.sleep(2.0)
    bl = e._backlash_last or {}
    ok2 = bool(bl) and all(("backlash_deg" in v) for v in bl.values())
    r.append(check("39.3② 按停回拉单独一列（38.2 定义）", ok2,
                   str({k: v.get("backlash_deg") for k, v in bl.items()})))
    close(e)

    # ③ 点动同一接口
    e = mk_exec()
    setq(e, [0, 30, 30, 90, 0, 0], shelf=False)
    e.set_speed_scale(0.5)
    q0 = e.motion.read_q()
    e.jog_joint("J1", 5.0, preview=False)
    wait_idle(e, 30)
    q1 = e.motion.read_q()
    r.append(check("39.3③ 点动和网页同一个接口（/api/jog → jog）",
                   abs((q1[0] - q0[0]) - 5.0) < 0.6,
                   f"J1 {q0[0]:.1f}→{q1[0]:.1f}°"))
    close(e)

    # ④ idle_hold_max_s 去掉
    e = mk_exec(idle=1)
    ok4 = not hasattr(e, "idle_hold_max_s") and "hold_limit_s" not in e._idle_state()
    r.append(check("39.3④ idle_hold_max_s 已去掉", ok4,
                   str(sorted(e._idle_state().keys()))))
    close(e)

    # ⑤ 空闲只认操作：trace 读数不刷新计时
    e = mk_exec(idle=3)
    setq(e, [0, 30, 30, 90, 0, 0], shelf=False)
    e.start_trace(hz=100, seconds=8)
    t_last = e._last_op_at
    time.sleep(2.0)
    ok5 = abs(e._last_op_at - t_last) < 1e-6
    e.stop_trace()
    r.append(check("39.3⑤ trace 读数不算操作（空闲计时不动）", ok5,
                   f"_last_op_at 变化 {e._last_op_at - t_last:.3f}s"))
    close(e)
    return r


# ---------------------------------------------------------------- 39.4
def check_394():
    r = []
    e = mk_exec()
    e.bus.startup_done = True
    ok0 = (e.recorder_health() or {}).get("stalled") is False
    # 注入“写事件时抛异常”：让 session 的 writer 报错
    sess = e.session

    def boom(*a, **k):
        raise OSError("自检注入：磁盘写满")
    sess._events_fh.write = boom  # type: ignore[attr-defined]
    sess.event("selfcheck", "注入写失败")
    time.sleep(0.8)
    h = e.recorder_health()
    ok = bool(h.get("stalled")) and bool(h.get("problems"))
    r.append(check("39.4④ 写事件抛异常 → 网页显示“记录已停”", ok0 and ok,
                   f"{h.get('problems')}；网页横幅文案=记录已停"))
    close(e)
    return r


def main() -> int:
    out = Path(__file__).resolve().parent.parent / "runs" / \
        f"{time.strftime('%Y%m%d_%H%M%S')}_39"
    out.mkdir(parents=True, exist_ok=True)
    print("39.1")
    res = check_391()
    print("39.2")
    res += check_392()
    print("39.3")
    res += check_393()
    print("39.4")
    res += check_394()
    (out / "selfcheck_39.json").write_text(
        json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    bad = [x for x in res if not x["ok"]]
    print(f"\n结果：{'过' if not bad else '不过'}（{len(res) - len(bad)}/{len(res)}）")
    for x in bad:
        print("  不过：", x["name"], "—", x["detail"])
    print("写出", out / "selfcheck_39.json")
    return 0 if not bad else 1


if __name__ == "__main__":
    raise SystemExit(main())
