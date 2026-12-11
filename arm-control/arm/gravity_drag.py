#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""22.5 重力补偿拖动（46.1）：只做计算的零重力模块。

数据源：Mac_agent待办.md §22.5 第 1、2、3、4 条 + §46.1。

**这一版只算，不连任何东西**：
  * 不连 ECB、不 import MuJoCo、不读写文件、不碰网页；
  * 不判断“现在是真机还是仿真”；执行器的真机路径、网页、API 都不接它
    （真机 22.5 等 G3 以后 PC 另出任务，接的时候再加 22.5 第 3 条的进入前提）；
  * 这一节里它只给 `结构件/仿真/mujoco/零重力/` 的试验台用。

约定（和 gravity.py 一样）：
  * 角度 deg，速度 deg/s，电流 A，力矩 N·m；
  * 力矩、电流都是 **16.1 关节表正方向** 同向为正；
  * 换成电机方向（关节配置里的 sign）放在下面那一层，这里不做。

控制律（22.5 第 1、2 条）：
  * 每一拍用 18.2 的重力模型算 τ（金属臂质点表、空法兰）；
  * J1 = 0；J2–J5 电流 = k × τ / Kt_eff + c，限幅到该关节限流的 80%；
    22.5 第 2 条：第一版只放开 J1–J3，J4–J6 不出电流、留在位置保持；
  * 补偿比例 k < 1 是故意欠补偿：模型有误差时臂只会慢慢往下沉，不会自己往上跑；
  * **不加阻尼项**（46 开头的 PC 试验：加速度阻尼项会振）。

退出条件（22.5 第 4 条，任何一条触发就立刻切回位置保持、不失能）：
  任一关节速度 > 阈值 / 离软限位 < 余量 / TCP 出围栏 / 电机报警 /
  任一颗应答超时 / 控制方心跳断开 / 用户按停。
循环不管怎么退出（包括异常）都要先切回保持：`step()` 里抛异常时直接返回 reason="异常"，
实际切回保持在调用方（试验台 / 以后的执行器）的 finally 里做，`SafeHold` 给出要写的目标。
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from typing import Iterable

import numpy as np

from . import gravity

# 触发原因（字符串要能被试验台/网页原样显示，顺序 = 同一拍里多条同时成立时的优先级）
REASON_SPEED = "速度超阈值"
REASON_LIMIT = "离软限位太近"
REASON_FENCE = "TCP 出围栏"
REASON_ALARM = "电机报警"
REASON_TIMEOUT = "应答超时"
REASON_HEARTBEAT = "控制方心跳断开"
REASON_STOP = "用户按停"
REASON_EXCEPTION = "循环内异常"
REASON_NONE = ""

# 22.5 第 3 条：进入顺序的三步（试验台按这个顺序做，进入函数返回给两层各写一次电流）
STEP_HELD_CURRENT = "写当前姿态的重力电流"
STEP_CURRENT_MODE = "切电流模式"

JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")

# 金属臂配置（config/metal/joints.json）里加的一组；旧臂不加
DEFAULT_CFG = {
    "k": 0.9,                    # 补偿比例
    "speed_limit_deg_s": 40.0,   # 任一关节速度上限
    "limit_margin_deg": 5.0,     # 离软限位的最小余量
    "reply_timeout_s": 0.3,      # 任一颗 0.3 s 没应答
    "current_ratio": 0.8,        # 限幅到限流的 80%
    # 46.1 第 1 条 / 22.5 第 2 条：第一版只放开 J1–J3；J1 恒 0，所以真正出电流的是 J2、J3
    "active_joints": ["J2", "J3"],
    # 名义值，等 22.2 标定（22.5 第 1 条：J1、J2 1.91，J3 1.35）
    "kt_eff": {"J1": 1.91, "J2": 1.91, "J3": 1.35,
               "J4": 1.91, "J5": 1.91, "J6": 1.91},
    "c": {"J1": 0.0, "J2": 0.0, "J3": 0.0,
          "J4": 0.0, "J5": 0.0, "J6": 0.0},
    "kt_source": "名义，等 22.2",
}


def config_from(d: dict | None) -> dict:
    """把配置字典补全成完整的一份（缺的用默认值）。"""
    out = {k: (v.copy() if isinstance(v, (dict, list)) else v)
           for k, v in DEFAULT_CFG.items()}
    for key, val in (d or {}).items():
        if key in ("kt_eff", "c"):
            out[key].update(val or {})
        else:
            out[key] = val
    return out


@dataclass
class Telemetry:
    """每一拍的输入（46.1 第 1 条）。"""
    q_deg: list[float]              # 6 个关节位置（deg）
    qvel_deg_s: list[float] = field(default_factory=lambda: [0.0] * 6)
    age_s: dict = field(default_factory=dict)         # 每颗离上次应答过了多久（s）
    alarm: dict = field(default_factory=dict)         # 每颗的报警标志（0 = 无）
    hb_age_s: float = 0.0           # 控制方心跳离上次过了多久（s）
    stop: bool = False              # 停止标志（用户按停 / 控制方请求停）


@dataclass
class Decision:
    """每一拍的输出（46.1 第 1 条）。"""
    active: bool                              # True = 还在补偿；False = 切回保持
    reason: str = REASON_NONE                 # 切回保持的原因（active 时为 ""）
    current_a: dict = field(default_factory=dict)    # J1–J6 的电流指令（关节方向，A）
    tau: list[float] = field(default_factory=lambda: [0.0] * 6)  # 这一拍算的重力力矩
    trigger_ms: float | None = None           # 触发这一拍的时刻（monotonic，s）

    def as_dict(self) -> dict:
        return {
            "active": self.active,
            "reason": self.reason,
            "current_a": {k: round(float(v), 4) for k, v in self.current_a.items()},
            "tau": [round(float(v), 4) for v in self.tau],
            # 16.1 约定是“力矩和关节正方向同向为正”，给电机的量要乘关节配置的 sign；
            # 这一层拿不到配置，所以由调用方再乘
            "note": "current_a 是关节正方向；电机方向 = sign × 它",
        }


@dataclass
class SafeHold:
    """切回位置保持要写的东西（22.5 第 4 条：不失能）。"""
    q_hold_deg: list[float]                   # 保持目标 = 切换那一拍的位置
    feedforward_nm: list[float]               # 保持目标上再加的重力力矩（替位置环的积分）
    current_a: dict = field(default_factory=dict)   # 切回时写的 0 A


def check_reasons(tel: Telemetry, cfg: dict, soft_limits: tuple[list[float], list[float]],
                  fence_ok: bool | None = None) -> list[str]:
    """22.5 第 4 条：逐条查，返回所有成立的原因（空 = 可以继续补偿）。

    fence_ok=None 表示这一拍不做围栏检查（调用方没给）；
    safe_limits：软件限位（deg），按 J1…J6。
    """
    reasons: list[str] = []
    vmax = float(cfg["speed_limit_deg_s"])
    vel = np.abs(np.asarray(tel.qvel_deg_s, float))
    if vel.size and float(vel.max()) > vmax:
        reasons.append(REASON_SPEED)

    lo, hi = (np.asarray(soft_limits[0], float), np.asarray(soft_limits[1], float))
    margin = float(cfg["limit_margin_deg"])
    q = np.asarray(tel.q_deg, float)
    dist = np.minimum(q - lo, hi - q)
    if dist.size and float(dist.min()) < margin:
        reasons.append(REASON_LIMIT)

    if fence_ok is False:
        reasons.append(REASON_FENCE)

    for name in JOINTS:
        if int(tel.alarm.get(name) or 0) != 0:
            reasons.append(REASON_ALARM)
            break

    tmo = float(cfg["reply_timeout_s"])
    for name in JOINTS:
        age = tel.age_s.get(name)
        if age is not None and float(age) > tmo:
            reasons.append(REASON_TIMEOUT)
            break

    if tel.hb_age_s is not None and float(tel.hb_age_s) > tmo:
        reasons.append(REASON_HEARTBEAT)

    if tel.stop:
        reasons.append(REASON_STOP)
    return reasons


def combine_reasons(reasons: Iterable[str]) -> str:
    """同一拍多条成立时：按优先级取第一条，其余附在后面（“用户按停；电机报警”）。"""
    order = [REASON_STOP, REASON_ALARM, REASON_TIMEOUT, REASON_HEARTBEAT,
             REASON_SPEED, REASON_LIMIT, REASON_FENCE, REASON_EXCEPTION]
    rs = [r for r in reasons if r]
    if not rs:
        return REASON_NONE
    rs.sort(key=lambda r: order.index(r) if r in order else len(order))
    return "；".join(rs)


def active_mask(cfg: dict) -> list[bool]:
    """22.5 第 2 条：只放开 J1–J3；J1 恒为 0。返回 J1…J6 是否出电流。"""
    names = set(cfg.get("active_joints") or [])
    return [(n in names) and n != "J1" for n in JOINTS]


def compensate(tau: list[float], cfg: dict, current_limit_a: dict) -> tuple[dict, list[str]]:
    """22.5 第 1 条：τ → 电流指令（关节方向，A）。

    J1 = 0；J2–J5 = k·τ/Kt_eff + c，限幅到该关节限流的 80%；J6 = 0（第一版不放开）。
    读不到限流的关节按 3.0 A（J2 保守值）算，和 16.4 第 1 条一致。
    返回 (电流, 被限幅的关节名)。
    """
    k = float(cfg["k"])
    ratio = float(cfg["current_ratio"])
    mask = active_mask(cfg)
    out: dict[str, float] = {}
    clipped: list[str] = []
    for i, name in enumerate(JOINTS):
        if not mask[i]:
            out[name] = 0.0
            continue
        kt = float(cfg["kt_eff"].get(name) or 0.0)
        c = float(cfg["c"].get(name) or 0.0)
        if kt <= 0.0:
            out[name] = 0.0
            continue
        ia = k * float(tau[i]) / kt + c
        lim = current_limit_a.get(name)
        lim = 3.0 if lim is None else float(lim)
        hi = ratio * abs(lim)
        if ia > hi:
            ia, _ = hi, clipped.append(name)
        elif ia < -hi:
            ia, _ = -hi, clipped.append(name)
        out[name] = ia
    return out, clipped


class GravityDragController:
    """每一拍调用一次 `step()`。没有状态：进入/退出都由调用方按返回决定。

    enter() 给 22.5 第 3 条顺序要写的东西：
      ① 先把当前姿态的重力电流算出来（写进去）；
      ② 切电流模式（调用方做）；
      ③ 再写一次同样的电流。
    """

    def __init__(self, robot, end_effector: str = "flange", payload_kg: float = 0.0,
                 cfg: dict | None = None, soft_limits: tuple | None = None,
                 current_limit_a: dict | None = None, fence=None,
                 model: dict | None = None):
        self.robot = robot
        self.end_effector = end_effector
        self.payload_kg = float(payload_kg or 0.0)
        self.cfg = config_from(cfg)
        if soft_limits is None:
            raise ValueError("soft_limits 必须给（J1…J6 的软件限位，deg）")
        self.soft_limits = ([float(v) for v in soft_limits[0]],
                            [float(v) for v in soft_limits[1]])
        self.current_limit_a = dict(current_limit_a or {})
        self.fence = fence
        self.model = model or gravity.model_of("metal")

    # ------------------------------------------------------------ 计算
    def torques(self, q_deg) -> list[float]:
        t = gravity.torques(self.robot, q_deg, self.end_effector,
                            self.payload_kg, self.model)
        return [float(v) for v in t]

    def currents(self, q_deg) -> tuple[dict, list[str], list[float]]:
        tau = self.torques(q_deg)
        cur, clipped = compensate(tau, self.cfg, self.current_limit_a)
        return cur, clipped, tau

    def fence_ok(self, q_deg) -> bool | None:
        if self.fence is None:
            return None
        r = self.fence.check(q_deg, preset=self.end_effector)
        return bool(r.ok)

    def enter(self, q_deg) -> dict:
        """22.5 第 3 条进入顺序（前提检查另做，见 `enter_precheck`）。"""
        cur, clipped, tau = self.currents(q_deg)
        return {
            "order": [STEP_HELD_CURRENT, STEP_CURRENT_MODE, STEP_HELD_CURRENT + "一次"],
            "prewrite_a": dict(cur),
            "after_mode_a": dict(cur),
            "tau": tau,
            "clipped": clipped,
        }

    def enter_precheck(self, enabled: bool = True, alarms: dict | None = None,
                       kt_qualified: dict | None = None, user_confirmed: bool = True) -> list[str]:
        """22.5 第 3 条的进入前提；返回不满足的项（空 = 可以进入）。

        22.2 结果里 J2、J3 的 Kt 合格（kt_qualified={"J2": true, "J3": true}），
        现在还没标定，试验台传全 False 或者干脆不拦（只在回报里写）。
        """
        bad = []
        if not enabled:
            bad.append("没有使能")
        for name in JOINTS:
            if int((alarms or {}).get(name) or 0) != 0:
                bad.append(f"{name} 有报警")
        for name in ("J2", "J3"):
            if kt_qualified is not None and not kt_qualified.get(name):
                bad.append(f"{name} 的 Kt 还没标定合格（22.2）")
        if not user_confirmed:
            bad.append("用户没确认人在旁边")
        return bad

    def step(self, tel: Telemetry, now: float | None = None) -> Decision:
        """每一拍：位置、速度、故障 → 电流，或者切回保持 + 原因。

        速度用调用方给的回读速度；围栏用这一拍的位置现查（给了 fence 才查）。
        """
        now = time.monotonic() if now is None else float(now)
        try:
            q = [float(v) for v in tel.q_deg]
            if len(q) != 6:
                raise ValueError(f"q 要 6 个，给了 {len(q)}")
            reasons = check_reasons(tel, self.cfg, self.soft_limits,
                                    self.fence_ok(q))
            if reasons:
                return Decision(active=False, reason=combine_reasons(reasons),
                                trigger_ms=now)
            cur, _, tau = self.currents(q)
            return Decision(active=True, current_a=cur, tau=tau, trigger_ms=now)
        except Exception as exc:  # noqa: BLE001  循环里抛异常 = 也要切回保持
            return Decision(active=False,
                            reason=f"{REASON_EXCEPTION}（{type(exc).__name__}: {exc}）",
                            trigger_ms=now)

    def safe_hold(self, q_deg) -> SafeHold:
        """切回保持：目标 = 这一拍位置，再加 MuJoCo/显式模型给的重力力矩。"""
        q = [float(v) for v in q_deg]
        tau = self.torques(q)
        return SafeHold(q_hold_deg=q, feedforward_nm=tau,
                        current_a={n: 0.0 for n in JOINTS})


def limit_headroom_deg(q_deg, soft_limits) -> float:
    """离软限位的余量（deg，最近的那个关节）。"""
    q = np.asarray(q_deg, float)
    lo, hi = np.asarray(soft_limits[0], float), np.asarray(soft_limits[1], float)
    return float(np.min(np.minimum(q - lo, hi - q)))


def describe(d: Decision) -> str:
    if d.active:
        cur = " ".join(f"{n} {d.current_a.get(n, 0.0):+.2f}" for n in JOINTS)
        return f"补偿中  {cur} A"
    return f"切回保持：{d.reason}"

