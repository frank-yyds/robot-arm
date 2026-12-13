
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""46.1 第 4 条：零重力模块（arm/gravity_drag.py）的单元测试，放进 16.4a。

不连 ECB、不 import MuJoCo：只用 18.2 的模型（金属臂质点表、空法兰）和配置。
跑法：cd arm-control && ARM_CONFIG=metal python3 tools/gravity_drag_selfcheck.py
"""
from __future__ import annotations

import sys
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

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

from arm import config as cfgmod                         # noqa: E402
from arm import gravity, gravity_drag as gd             # noqa: E402
from arm.fence import Fence                              # noqa: E402
from arm.kinematics import RobotModel                    # noqa: E402

RESULTS: list[tuple[str, bool, str]] = []


def check(label: str, ok: bool, detail: str = "") -> bool:
    RESULTS.append((label, bool(ok), detail))
    print(f"  {'OK ' if ok else 'BAD'}  {label}" + (f"   {detail}" if detail else ""))
    return bool(ok)


def section(title: str) -> None:
    print(f"\n{title}")


def main() -> int:
    try:
        cfgmod.select_from_env()
    except cfgmod.MachineNotSelected as exc:
        print(f"✗ {exc}")
        return 2
    if cfgmod.machine() != "metal":
        # 46.1：零重力只做金属臂（旧臂没有 gravity_drag 这一组）；旧臂上这一项“不适用”，
        # 不是失败——退出码 0，结论里写清楚（runner 里 rc 非 0 会被当成没过）。
        print("不适用：46.1 只做金属臂配置（旧臂没有 gravity_drag），这一项在旧臂上跳过")
        return 0

    robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
    joints_cfg = cfgmod.load_joints()
    tcp_cur = cfgmod.load_tcp().get("default", "flange")
    model = gravity.model_of("metal")
    limits = cfgmod.soft_limits()
    limits = ([float(v) for v in limits[0]], [float(v) for v in limits[1]])

    # 限流：金属臂配置里的数值（还没上真机，没有回读）；按 16.4 第 1 条的保守值
    cur_lim = {"J1": 3.0, "J2": 6.0, "J3": 8.0, "J4": 3.0, "J5": 3.0, "J6": 3.0}
    ws = cfgmod.load_joints().get("fence_workspace") or {
        "x": [-200.0, 600.0], "y": [-400.0, 400.0], "enabled": False}
    fb = cfgmod.load_joints().get("fence_bodies")
    # 46.2 第 4 条 d：围栏半径 = 姿态 1 的 TCP 水平半径 + 10 mm（空法兰够不着 490）
    r1 = Fence(robot, workspace=ws, bodies=fb).check((0, 60, 30, 0, -90, 0),
                                                      preset="flange").max_reach_mm
    # min_ground 设大一点：这条用例只挡“TCP 出围栏”，姿态 2 前臂伸平会顺带被离地规则挡
    fence = Fence(robot, reach_mm=r1 + 10.0, ground_mm=-1e6, workspace=ws, bodies=fb)
    print(f"  出围栏用例的临时围栏半径 {r1 + 10.0:.1f} mm（姿态 1 TCP 水平半径 {r1:.1f} + 10）")

    print("重力补偿拖动 模块自检（46.1 第 4 条，metal）")
    print(f"  配置：{cfgmod.CONFIG_DIR}；末端 {tcp_cur}；软限位 J1–J3 "
          f"{limits[0][:3]}…{limits[1][:3]}；限流（配置值）{cur_lim}")

    gcfg = gd.config_from(joints_cfg.get("gravity_drag"))
    print(f"  gravity_drag 配置：k {gcfg['k']}，速度阈值 {gcfg['speed_limit_deg_s']}°/s，"
          f"离限位 {gcfg['limit_margin_deg']}°，应答超时 {gcfg['reply_timeout_s']} s，"
          f"放开 {gcfg['active_joints']}，Kt {gcfg['kt_eff']}"
          f"（{gcfg['kt_source']}）")

    def ctl(cfg=None, limits_=limits, cur=cur_lim, fence_=fence):
        c = dict(gcfg)
        c.update(cfg or {})
        return gd.GravityDragController(robot, end_effector=tcp_cur, payload_kg=0.0,
                                        cfg=c, soft_limits=limits_,
                                        current_limit_a=cur, fence=fence_,
                                        model=model)

    def tel(q, vel=(0,) * 6, **kw):
        return gd.Telemetry(q_deg=list(q), qvel_deg_s=list(vel), **kw)

    # ------------------------------------------------------------ ① 电流
    section("① 5 个姿态的电流（k = 0.9，和 46.2 第 3 条的表换算对照）")
    # 前两列是 PC 46.2 第 3 条的表（重力力矩，负 = 往下掉）；我们的模型给保持力矩，整体差一个负号
    TABLE = [
        ((0, 60, 30, 0, -90, 0), (-4.94, -1.80)),
        ((0, 30, 60, 0, 0, 0), (-3.62, -1.80)),
        ((90, 45, 0, 0, 0, 0), (-3.84, -1.28)),
        ((0, -40, -30, 0, 0, 0), (4.02, 1.70)),
        ((-45, 20, 90, 0, 90, 0), (-2.93, -1.69)),
    ]
    TABLE = [(q, (-a, -b)) for q, (a, b) in TABLE]
    c90 = ctl()
    worst = 0.0
    for q, (tau2, tau3) in TABLE:
        cur, clipped, tau = c90.currents(q)
        exp2 = 0.9 * tau2 / gcfg["kt_eff"]["J2"]
        exp3 = 0.9 * tau3 / gcfg["kt_eff"]["J3"]
        d2, d3 = cur["J2"] - exp2, cur["J3"] - exp3
        worst = max(worst, abs(d2), abs(d3))
        # 电流 = k × (我们自己算的 τ) / Kt；τ 本身和 PC 的表在 0.006 内（46.2 第 3 条核过）
        tau_ours = (tau[1], tau[2])
        # 46.2 第 3 条：我们的 18.2 模型给的是“保持力矩”，PC 46.2 表是“重力力矩”，整体差一个负号
        # （这里已经把表取负；逐姿态 τ 的核对在 Z2 / 46.2 第 3 条的自检里做）
        ok = (abs(cur["J2"] - exp2) <= 0.01 and abs(cur["J3"] - exp3) <= 0.01
              and abs(tau_ours[0] - tau2) <= 0.02 and abs(tau_ours[1] - tau3) <= 0.02
              and cur["J1"] == 0.0 and not clipped)
        check(f"姿态 {q}", ok,
              f"J2 {cur['J2']:+.3f} A（表 τ {tau2:+.2f} → {exp2:+.3f}，差 {d2:+.4f}）"
              f"；J3 {cur['J3']:+.3f} A（表 τ {tau3:+.2f} → {exp3:+.3f}，差 {d3:+.4f}）")
    check("5 个姿态 J2/J3 电流最大差 ≤ 0.01 A", worst <= 0.01, f"{worst:.4f} A")

    cur1, clipped1, _ = ctl({"k": 1.0}).currents((0, 60, 30, 0, -90, 0))
    check("k = 1.0 电流 = τ/Kt（τ 用我们模型的 +4.94）", abs(cur1["J2"] - (4.94 / 1.91)) <= 0.02,
          f"J2 {cur1['J2']:+.3f} A（4.94/1.91 = {4.94 / 1.91:+.3f}）")

    section("② J1 恒为 0，J4–J6 不出电流")
    qs = [(0, 60, 30, 0, -90, 0), (0, -40, -30, 0, 0, 0), (-45, 20, 90, 0, 90, 0),
          (0, 85, 5, 90, 0, 0), (0, -85, 120, -90, 0, 0)]
    j1_zero = all(ctl({"k": kk}).currents(q)[0]["J1"] == 0.0
                  for kk in (0.0, 0.9, 1.0) for q in qs)
    rest_zero = all(all(ctl({"k": kk}).currents(q)[0][n] == 0.0
                        for n in ("J4", "J5", "J6"))
                    for kk in (0.9, 1.0) for q in qs)
    check("J1 电流恒为 0（k = 0 / 0.9 / 1.0，5 个姿态）", j1_zero)
    check("J4–J6 电流恒为 0（第一版只放开 J1–J3）", rest_zero)

    section("③ 限幅到该关节限流的 80%")
    c_hi = ctl({"k": 1.0}, cur={"J1": 3.0, "J2": 2.0, "J3": 8.0,
                                 "J4": 3.0, "J5": 3.0, "J6": 3.0})
    cur_lim80, clipped80, tau_hi = c_hi.currents((0, 85, 5, 90, 0, 0))
    check("J2 限流 2.0 A → 电流 ≤ 1.6 A 且被标限幅", abs(cur_lim80["J2"]) <= 1.6 + 1e-9
          and "J2" in clipped80,
          f"τ2 {tau_hi[1]:+.3f} N·m → {cur_lim80['J2']:+.3f} A（限幅 {clipped80}）")
    c_neg = ctl({"k": 1.0}, cur={"J1": 3.0, "J2": 2.0, "J3": 8.0,
                                  "J4": 3.0, "J5": 3.0, "J6": 3.0})
    cur_neg, clipped_neg, _ = c_neg.currents((0, -40, -30, 0, 0, 0))
    check("反向同样限幅（J2 负向 → −1.6 A）", abs(cur_neg["J2"] + 1.6) <= 1e-9
          and "J2" in clipped_neg, f"{cur_neg['J2']:+.3f} A")
    check("限幅只有超的关节算（J3 未超）", "J3" not in clipped80)

    section("④ 退出条件（22.5 第 4 条，各一个用例 + 循环内异常）")
    q1 = (0, 60, 30, 0, -90, 0)
    base = dict(age_s={n: 0.01 for n in gd.JOINTS}, alarm={n: 0 for n in gd.JOINTS},
                hb_age_s=0.01, stop=False)

    def run(tel_kw, c=None):
        fence_ = tel_kw.pop("fence", "keep")
        c = c or (ctl() if fence_ == "keep" else ctl(fence_=None))
        t = dict(base)
        t.update(tel_kw)
        return c.step(gd.Telemetry(q_deg=t.pop("q", q1), **t), now=10.0)

    d = run({})
    check("无故障 → 补偿", d.active and d.reason == "", gd.describe(d))
    d = run({}, ctl({"k": 1.0}))
    check("正常松开、k = 1.0 → 补偿", d.active)

    cases = [
        ("速度 > 40°/s", dict(qvel_deg_s=[0, 41.0, 0, 0, 0, 0]), gd.REASON_SPEED),
        ("速度正好 40°/s 不算", dict(qvel_deg_s=[0, 40.0, 0, 0, 0, 0]), None),
        ("离软限位 < 5°（J3 123°）", dict(q=[0, 60, 123.0, 0, 0, 0], fence=None),
         gd.REASON_LIMIT),
        ("电机报警（J2）", dict(alarm={"J2": 1}), gd.REASON_ALARM),
        ("应答超时（J3 0.31 s 没回）", dict(age_s={"J3": 0.31}), gd.REASON_TIMEOUT),
        ("应答正好 0.3 s 不算超时", dict(age_s={"J3": 0.3}), None),
        ("控制方心跳断开", dict(hb_age_s=0.31), gd.REASON_HEARTBEAT),
        ("用户按停", dict(stop=True), gd.REASON_STOP),
    ]
    for label, kw, want in cases:
        if "alarm" in kw:
            a = {n: 0 for n in gd.JOINTS}
            a.update(kw["alarm"])
            kw = {"alarm": a}
        d = run(kw)
        if want is None:
            check(label, d.active, "仍补偿" if d.active else f"误切：{d.reason}")
        else:
            check(label, (not d.active) and d.reason == want,
                  f"active={d.active} reason={d.reason!r}")
    d = run({"q": [0, 85, 0, 0, 0, 0]})
    check("TCP 出围栏（临时围栏 = 姿态 1 半径 438.5 + 10；姿态 (0,85,0,0,0,0) 伸到 502）",
          (not d.active) and gd.REASON_FENCE in d.reason,
          f"active={d.active} reason={d.reason!r}；"
          f"伸手水平半径 {fence.check((0, 85, 0, 0, 0, 0), preset='flange').max_reach_mm:.1f} mm")
    d = run({"q": [0, 60, 30, 0, -90, 0]})
    check("同一围栏、姿态 1 在圈里 → 不误切", d.active, f"active={d.active}")

    d = ctl().step(gd.Telemetry(q_deg=[0, 60]), now=10.0)      # 只给 2 个关节 → 抛异常
    check("循环里抛异常 → 不补偿 + 原因", (not d.active)
          and d.reason.startswith(gd.REASON_EXCEPTION), d.reason)

    section("⑤ 切回保持（safe_hold）")
    sh = ctl().safe_hold(q1)
    check("保持目标 = 当前姿态", all(abs(a - b) < 1e-9 for a, b in zip(sh.q_hold_deg, q1)))
    check("保持目标加 MuJoCo 的重力力矩（J2/J3 和 qfrc_bias 同号：+4.94 / +1.80）",
          abs(sh.feedforward_nm[1] - 4.941) <= 0.01 and abs(sh.feedforward_nm[2] - 1.805) <= 0.01,
          f"J2 {sh.feedforward_nm[1]:+.3f} J3 {sh.feedforward_nm[2]:+.3f} N·m")
    check("切回时六颗都写 0 A", all(v == 0.0 for v in sh.current_a.values()))

    section("⑥ 进入顺序（22.5 第 3 条）")
    ent = ctl().enter(q1)
    same = ent["prewrite_a"] == ent["after_mode_a"]
    check("三次写：① 当前姿态重力电流 ② 切电流模式 ③ 再写一次", len(ent["order"]) == 3 and same,
          " / ".join(ent["order"]) + f"；两次电流一致 {same}")
    check("进入写的电流 = 补偿那一拍的电流",
          abs(ent["prewrite_a"]["J2"] - c90.currents(q1)[0]["J2"]) < 1e-12)
    bad = ctl().enter_precheck(enabled=True, alarms={"J3": 1},
                               kt_qualified={"J2": False, "J3": True},
                               user_confirmed=False)
    check("进入前提：报警 / Kt 未标定 / 用户没确认 → 拦", len(bad) >= 3, "；".join(bad))

    section("⑦ 配置来源")
    check("config/metal/joints.json 有 gravity_drag、旧臂没有",
          bool(joints_cfg.get("gravity_drag")) and
          "gravity_drag" not in cfgmod.load_json(
              cfgmod.MACHINES["old"][0] / "joints.json", {}))
    check("k 0.9 / 速度 40 / 余量 5° / 超时 0.3 s",
          (gcfg["k"], gcfg["speed_limit_deg_s"], gcfg["limit_margin_deg"],
           gcfg["reply_timeout_s"]) == (0.9, 40.0, 5.0, 0.3),
          f"{gcfg['k']} / {gcfg['speed_limit_deg_s']} / {gcfg['limit_margin_deg']} / {gcfg['reply_timeout_s']}")
    check("Kt 名义 J1/J2 1.91、J3 1.35，c = 0",
          gcfg["kt_eff"]["J1"] == 1.91 and gcfg["kt_eff"]["J2"] == 1.91
          and gcfg["kt_eff"]["J3"] == 1.35 and all(v == 0.0 for v in gcfg["c"].values()))

    section("⑧ 模块边界（46.1 第 1、2 条）")
    src = (ROOT / "arm" / "gravity_drag.py").read_text(encoding="utf-8")
    imports = [ln.strip() for ln in src.splitlines()
               if ln.strip().startswith(("import ", "from "))]
    forbidden = [ln for ln in imports
                 if any(k in ln for k in ("mujoco", "ecblock", "transport", "joints",
                                          "server", "web", "session", "executor",
                                          "socket", "open("))]
    check("不 import MuJoCo / ECB / 执行器 / 网页，不读写文件", not forbidden,
          "；".join(imports))
    ex = (ROOT / "arm" / "executor.py").read_text(encoding="utf-8")
    check("执行器没有接这个模块", "gravity_drag" not in ex)

    fails = [r for r in RESULTS if not r[1]]
    print(f"\n结论：{len(RESULTS) - len(fails)}/{len(RESULTS)} 过"
          + ("" if not fails else "；不过的：" + "；".join(r[0] for r in fails)))
    return 0 if not fails else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        print("结论：自检本身出错")
        sys.exit(1)
