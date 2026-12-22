#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无硬件模拟：和 JointBus 同接口，按梯形速度把关节推向目标。

用于网页/运动层离线测试（--mock），不连接 ECB。

20.0：MockJointBus 带故障注入（仅 mock）：
    silent        某一颗完全不应答
    drop_prob     指定指令回包按概率丢（R_POSITION/R_POWER/R_MODE/...）
    delay_rounds  指定指令的回包延迟一轮，下一轮恢复
    error_bits    某一颗报警位非零
    limits        限流回读值（A）
    force_mode    模式回读值（默认 6）
"""
from __future__ import annotations

import math
import random
import threading
import time

from .joints import JointState, load_joint_configs
from .sca import (MODE_PROFILE_POSITION, MODE_CURRENT, R_CURRENT_LIMIT, R_ERROR, R_MODE,
                  R_POSITION, R_POWER)


class VirtualJointBus:
    """离线预演用的假总线：六轴固定在 q=0，只读不算写。

    电机没连/没使能时，网页显示零位姿态、IK/围栏照常预演；执行会被执行器拒绝。
    """

    is_mock = False
    is_virtual = True

    def __init__(self, cfg=None):
        self.cfg = cfg or load_joint_configs()
        self.order = list(self.cfg)
        self.startup_done = False
        self.q = {n: 0.0 for n in self.order}

    def read_all(self, full: bool = False):
        out = {}
        for n in self.order:
            c = self.cfg[n]
            out[n] = JointState(name=n, id=c.id, enabled=False,
                                pos_turns=0.0, out_deg=0.0, target_deg=0.0,
                                error=0, error_text="",
                                current_a=None, voltage_v=None, temp_c=None,
                                mode=None, current_limit_a=None,
                                speed_limit_rpm=None,
                                # 52.1 第 3 条：金属臂没标定完时配置里是 null（列表里不能乘）
                                pos_limit_lo_r=(-1e9 if not c.eeprom_limits_deg
                                                else c.eeprom_limits_deg[0] / 10.0),
                                pos_limit_hi_r=(1e9 if not c.eeprom_limits_deg
                                                else c.eeprom_limits_deg[1] / 10.0))
        return out

    def set_targets_q(self, targets):
        return {n: True for n in targets}

    def set_profiles_q(self, vel, acc=None):
        return None

    def set_stream_mode(self, mode: int) -> bool:
        self.force_mode = {n: mode for n in self.order}
        return True

    def hold_all(self):
        return {"ok": True, "held": dict(self.q),
                "unconfirmed": [], "unreadable": []}

    def stats(self):
        return {"virtual": True}


def _mock_limit_a(cfg, machine: str) -> float:
    """52.5 第 2 条：mock 的限流回读按配置的目标值给。

    金属臂：J1 3 A、J2 6 A、J3 8 A、J4–J6 用配置里的 required_current_limit_a（出厂值，
    配置里是空就按 3.0 A——和旧臂一样，最保守）。旧臂：照旧六颗 3.0 A。
    """
    try:
        if str(machine) == "metal":
            want = cfg.required_current_limit_a
            if want is not None:
                return float(want)
            return 8.0 if cfg.name == "J3" else 3.0
    except Exception:  # noqa: BLE001
        pass
    return 3.0


def _mock_limit_a_ext(cfg, machine: str) -> float:
    """52.5 第 2 条：金属臂 J4–J6 的“出厂值”取配置里的 factory_current_limit_a（J3 是 8 A），
    没有这个字段就 J3 按 8 A、别的按 3.0 A；旧臂照旧 3.0 A。"""
    if str(machine) != "metal":
        return 3.0
    want = getattr(cfg, "factory_current_limit_a", None)
    if want is not None:
        return float(want)
    if getattr(cfg, "required_current_limit_a", None) is not None:
        return float(cfg.required_current_limit_a)
    return 3.0


class MockJointBus:
    is_mock = True

    def __init__(self, initial_deg=None):
        self.cfg = load_joint_configs()
        self.order = list(self.cfg)
        # 41.1：按哪套配置起的，决定限流回读的口径（52.5 第 2 条）
        try:
            from . import config as _cfgmod
            self.machine = _cfgmod.machine()
        except Exception:  # noqa: BLE001
            self.machine = "old"
        # 35.2 第 3 条：规划速度残留模型（默认关，只给自检用）
        self.residual_model = False
        self.residual = {}
        self._plan_vel = {}
        self._prev_plan_vel = {}   # 上一段写入的规划速度（残留按它算）
        self._plan_acc = {}
        self._prev_dir = {}
        self._residual_log = []
        # 36.1 第 4 条：减速度是否写负数（正常流程 True）。对照测试置 False 走旧模型。
        self.decel_negative = True
        self._dec_sign = {n: (-1.0 if self.decel_negative else 1.0) for n in self.order}
        # 从正数刚换成负数的那一段仍带上一段残留：只在切换后的第一次写目标时放行
        self._carry_residual = {n: False for n in self.order}
        self.q = {n: float((initial_deg or {}).get(n, 0.0)) for n in self.order}
        self.target = dict(self.q)
        self._targets = dict(self.q)
        self.v = {n: 0.0 for n in self.order}
        self.vmax = {n: self.cfg[n].motion_speed_deg_s for n in self.order}
        self.amax = {n: self.cfg[n].motion_speed_deg_s / self.cfg[n].motion_accel_time_s
                     for n in self.order}
        self.enabled = True
        self.connected = True
        self.startup_done = True
        self.discovered = {self.cfg[n].id: int(self.cfg[n].sn4, 16) for n in self.order}
        self.startup_report = {"ok": True, "mock": True}
        self._lock = threading.RLock()
        self._t = time.monotonic()
        self._errors = {n: 0 for n in self.order}
        self.writes = 0
        self.off = set()          # 18.3：被单独失能的关节
        # 20.0 故障注入（仅 mock）
        self.silent: set[str] = set()
        self.drop_prob: dict[int, float] = {}
        self.delay_rounds: dict[tuple[str, int], int] = {}
        self.error_bits: dict[str, int] = {}
        self.force_mode: dict[str, int] = {}
        self.current_override: dict[str, float] = {}
        # 22.2 自检：按已知 Kt/摩擦/零偏生成电流。fn(name, q_dict, v_dict) -> A
        self.current_fn = None
        # 52.5 第 2 条（48.1 第 7 条，M8）：限流回读按配置的目标值给——
        # 金属臂 J1 3 A、J2 6 A、J3 8 A、J4–J6 出厂值（配置里是空就按 3.0 A，和旧臂一样）。
        # 以前六颗一律 3.0 A，金属臂 J2 容量只按 5.73 N·m 算，预检被误拦。
        self.current_limit_readback: dict[str, float | None] = {
            n: _mock_limit_a_ext(self.cfg[n], self.machine) for n in self.order}
        # 47.3 自检：mock 的 EEPROM 位置限位（电机圈数，+ 方向）。初始取配置里的值
        self.pos_limits_turns_rb: dict[str, tuple[float, float]] = {}
        for n in self.order:
            c = self.cfg[n]
            if c.eeprom_limits_deg:
                sign = c.sign if c.sign in (-1, 1) else 1
                off = float(getattr(c, "offset_deg", 0.0) or 0.0)
                a = sign * (float(c.eeprom_limits_deg[0]) + off) / 10.0
                b = sign * (float(c.eeprom_limits_deg[1]) + off) / 10.0
                self.pos_limits_turns_rb[n] = (a, b) if a <= b else (b, a)
            else:
                self.pos_limits_turns_rb[n] = (-14.0, 14.0)
        # 47.3 自检：设零前后 homing 数据的留痕
        self.homing_clears: list[str] = []
        self.homing_sets: list[tuple[str, float]] = []
        self.saves: list[str] = []
        # 30.1：0x53 满量程（mock 固定 33 A，和真机口径一致：0x94 电流按满量程换）
        self.current_full_scale_readback: dict[str, float | None] = {
            n: 33.0 for n in self.order}
        self.mock_fault_log: list[str] = []
        # A4/A6：给按颗操作的代码（clear_errors / check_alarm_latch）一个电机代理
        self.motors = {n: MockMotor(self, n) for n in self.order}
        self.mode_writes = 0
        self.mode_set_log: list[tuple[str, int]] = []
        self.disable_calls = 0
        self.enable_calls = 0
        self.drift: dict[str, float] = {}
        # 52.6 第 2 条：47.3 在 mock 里的读数噪声 / 设零基准（默认关，校准自检打开）
        self.calib_noise = False
        # 52.5 第 6 条：sign=空 时 read_cvp_all 默认报错；纯规划类自检可打开这个开关
        self.cvp_sign_null_ok = False
        self.calibration_bias: dict[str, float] = {}
        self._homing_just_set: set[str] = set()
        self.stuck: set[str] = set()
        self.lag_offset: dict[str, float] = {}
        self.slow: dict[str, float] = {}
        # 26.7 7：写目标丢包注入 + 统计
        self.drop_write_prob = 0.0
        self.write_dropped = 0
        self.write_resent = 0
        # 37.1 第 2 条自检：按颗注入“写目标丢失”次数（确定性，不用概率）
        self.drop_targets: dict[str, int] = {}
        # 37.1 第 2 条自检：默认像真机一样“丢一次就重发”；设 False 模拟真丢
        self.auto_resend_on_drop = True
        # 37.1 第 2 条自检：和真机同量级的读数噪声（36.3 第 2 条量到的）
        self.pos_noise_deg = 0.0      # 位置 ±0.005°
        self.vel_noise_std = 0.0      # 速度标准差 0.7°/s
        self._noise_rng = random.Random(20261126)
        # 记录的梯形参数写入（mock 不真发 0x1F/20/21，这里留给 0x21 符号自检用）
        self.last_profiles: dict[str, tuple[float, float, float]] = {}
        # 30.5 第 3 条：只在“使能过、之后又失能”时才置锁存
        self._ever_enabled = True if self.enabled else False
        # 59：标定模式点动不受旧软限位夹紧（范围由标定模块控制）
        self.calibration_mode = False
        # 59.4 第 4 条：mock 挡块，{关节: 角度上限} / 下限
        self.block_hi: dict[str, float] = {}
        self.block_lo: dict[str, float] = {}
        # 60.3 第 1 条：标定用的“更像真机”行为（旧自检默认不开，标定模式打开）。
        self.profile_applies = False
        self.drive_lag_s = 0.0
        self.realistic = False
        self.gravity_drop = False
        self.gravity_rate_deg_s = 15.0
        self._profile_change_t: dict[str, float] = {}
        self._target_change_t: dict[str, float] = {}
        self._trust: dict[str, tuple[float, float]] = {}
        self._invalid_streak: dict[str, int] = {}
        self._invalid_candidate: dict[str, float] = {}
        # 27.2 第 3 条：失能后这一次上电不再使能（mock 不写真实配置文件）
        self.disabled_latch = False
        self.disabled_latch_at = None
        self.disabled_latch_reason = ""
        # 27.2 第 6 条自检注入：使能后这颗“带着旧目标/旧模式使劲”
        self.enable_fault_mode: dict[str, int] = {}
        self.enable_fault_drift: dict[str, float] = {}
        self.enable_fault_current: dict[str, float] = {}
        self.enable_call_log: list[str] = []
        self.enable_refused_log: list[str] = []
        # 29.6：mock 下没有真抓包，用它自己的“实际发出去的写命令”日志代替
        self.write_log_path = None
        self.write_log_count = 0
        self.event_hook = None

    def _emit_event(self, joint: str, cmd: int, value, src: str = "executor"):
        """29.1：执行器“记了”这条写命令（会话事件）。"""
        hook = getattr(self, "event_hook", None)
        if hook is not None:
            try:
                hook(joint, cmd, value)
            except Exception:  # noqa: BLE001
                pass

    def _emit_write(self, joint: str, cmd: int, value, src: str = "executor"):
        """mock 电机真正收下这条写命令：记“实际发出去”的日志 + 会话事件。"""
        self.log_write(joint, cmd, value, src=src)
        self._emit_event(joint, cmd, value, src=src)

    def log_write(self, joint: str, cmd: int, value, src: str = "executor"):
        """29.6：记一条“实际发出去的写命令”，供 pcap_check 对账。"""
        self.write_log_count += 1
        if not self.write_log_path:
            return
        try:
            import json as _json
            rec = {"mono": round(time.monotonic(), 4), "wall": time.strftime(
                "%Y-%m-%dT%H:%M:%S"), "joint": joint,
                "cmd": int(cmd), "value": value, "src": src}
            with open(self.write_log_path, "a", encoding="utf-8") as fh:
                fh.write(_json.dumps(rec, ensure_ascii=False) + "\n")
        except Exception:  # noqa: BLE001
            pass

    def latch_disabled(self, reason: str = ""):
        if not self._ever_enabled:
            return False
        if not self.disabled_latch:
            self.disabled_latch = True
            self.disabled_latch_at = time.strftime("%Y-%m-%dT%H:%M:%S")
            self.disabled_latch_reason = str(reason or "")
        return self.disabled_latch

    def latch_status(self):
        return {"disabled_latch": bool(self.disabled_latch),
                "park_stop": bool(getattr(self, "park_stop_latch", False)),
                "park_stop_at": getattr(self, "park_stop_at", None),
                "at": self.disabled_latch_at,
                "reason": self.disabled_latch_reason,
                "msg": ("已经失能过：这一次上电里不再使能任何关节，请拉空开断电后重上电"
                        if self.disabled_latch else "")}

    def clear_latch_on_power_cycle(self):
        self.disabled_latch = False
        self.disabled_latch_at = None
        self.disabled_latch_reason = ""
        self.park_stop_latch = False
        self.park_stop_at = None
        self.park_stop_reason = ""
        self._ever_enabled = False

    # ---------------- 生命周期 ----------------
    def preflight(self):
        self.connected = True
        self.discovered = {self.cfg[n].id: int(self.cfg[n].sn4, 16) for n in self.order}
        return {"ok": True, "mock": True, "handshake": True,
                "scan": self.discovered, "mismatch": []}

    def enable_all(self, confirmed_supported: bool = False,
                   power_cycle_confirmed: bool = False,
                   allow_restart: bool = False,
                   calibration_mode: bool = False):
        from .joints import StartupRefused, startup_enable_issues, validate_eeprom_limits
        self.enable_call_log.append("enable_all")
        if not confirmed_supported:
            raise StartupRefused("没有确认臂已支撑，拒绝使能")
        if self.startup_done and self.enabled and not allow_restart:
            raise StartupRefused(
                "六颗已经在使能保持里（startup_done=True），不要重跑启动序列："
                "启动序列会把电机里存着的旧目标当阶跃，可能报 0x0200。"
                "要重新启动，请先正常停机、拉空开断电、再上电")
        # 52.3 第 3 条：六颗读回都是失能才能启动（mock 也照做）
        still_on = self.still_enabled()
        if still_on:
            raise StartupRefused(
                "还有 " + "、".join(still_on) + " 在保持：请用户扶住臂 → 点“全部失能” → "
                "拉空开断电 ≥10 s → 上电 → 再启动")
        if self.disabled_latch:
            if not power_cycle_confirmed:
                self.enable_refused_log.append("latch")
                raise StartupRefused(
                    "已经失能过（" + (self.disabled_latch_reason or "原因没记")
                    + "）：27.2 第 3 条规定这一次上电里不再使能任何关节。"
                    "请拉空开断电、重新上电，再勾选“已经断电重上电”后启动")
            self.clear_latch_on_power_cycle()
        # 27.2 第 6 条：逐颗模拟“使能 0.3 s 后读模式/位置/电流/ρ”的核对
        for n in reversed(self.order):
            mode = int(self.enable_fault_mode.get(n, 1))
            cur = float(self.enable_fault_current.get(n, 0.0))
            drift = float(self.enable_fault_drift.get(n, 0.0))
            pos = self.q[n] / 10.0
            pos_before = pos - (drift * 0.3 / 10.0)
            issues = startup_enable_issues(
                self.cfg[n], n, mode=mode, cur=cur, pos=pos,
                pos_before=pos_before,
                limit_a=self.current_limit_readback.get(n),
                pos_move_tol_deg=(2.0 if calibration_mode else 0.5))
            lim_rb = self.pos_limits_turns_rb.get(n)
            issues += validate_eeprom_limits(
                self.cfg[n],
                None if not lim_rb else lim_rb[0],
                None if not lim_rb else lim_rb[1],
                calibration_mode=calibration_mode)
            if issues:
                self.enabled = True
                self.off.add(n)
                self.startup_done = False
                self.enabled = False
                self.latch_disabled(f"{n} 启动核对不合格")
                raise StartupRefused(
                    f"{n} 启动核对不合格，已把这颗失能并停下："
                    + "；".join(issues))
        self.enabled = True
        self.startup_done = True
        # 启动序列成功后六颗都使能；之前单独失能留下的 off 要清掉（60.3：mock 更像真臂）。
        self.off.clear()
        self._ever_enabled = True
        # 54.2 第 3 条：park_stop 标记在启动序列走完、成功以后才清（和 JointBus 一致）
        self.park_stop_latch = False
        self.park_stop_at = None
        self.park_stop_reason = ""
        self._persist_latch()
        for n in self.order:
            self.current_limit_readback.setdefault(n, 3.0)
        enabled = [{"name": n, "out_deg": round(self.q[n], 3),
                    "pos_turns": round(self.q[n] / 10.0, 5),
                    "current_limit_a": self.current_limit_readback.get(n),
                    "speed_limit_rpm": 360.0,
                    # 52.1 第 3 条：金属臂没标定完时是 null（启动序列照样能跑，读回给空）
                    "pos_limits_deg": (None if not self.cfg[n].eeprom_limits_deg
                                       else list(self.cfg[n].eeprom_limits_deg)),
                    "voltage_v": 24.0, "profile_deg_s": 20.0} for n in reversed(self.order)]
        return {"ok": True, "mock": True, "enabled": enabled,
                "zero_torque": [{"name": n, "mode": 1, "current_a": 0.0}
                                for n in reversed(self.order)],
                "chain": {"max_v": 24.0, "voltages": {n: 24.0 for n in self.order}},
                "warnings": []}

    def still_enabled(self) -> list[str]:
        """52.3 第 3 条：还使能着的关节（mock 的“关掉的几颗”算失能）。"""
        if not self.enabled:
            return []
        return [n for n in self.order if n not in self.off]

    def _persist_latch(self) -> None:
        """52.3 第 3 条：受控停机（park_stop）只在 mock 里记内存；真机的锁存文件由
        JointBus 管。这里留个钩子，mock 在内存里记。"""
        return None

    def disable_all(self, confirmed: bool = False, reason: str = ""):
        if not confirmed:
            from .joints import StartupRefused
            raise StartupRefused("全部失能要二次确认")
        self.enabled = False
        self.startup_done = False
        # 54.2 第 3 条：和 JointBus 一致——紧急全部失能 / 扶持停机 / 通信中断失能
        # 都置 27.2 第 3 条的真锁存（要断电 ≥10 s、重新上电才能再启动）。
        self.latch_disabled(reason or "全部失能")
        return True

    def try_takeover(self):
        """30.6 第 4 条（mock）：六颗使能着、模式 6、报警 0 → 接管，只写目标=当前位。"""
        import time as _time
        if self.disabled_latch:
            return {"took_over": False, "enabled_count": 0, "blocked": "latch",
                    "msg": "已经失能过：请拉空开断电后重上电"}
        enabled = [n for n in self.order if n not in self.off and self.enabled]
        if not enabled:
            return {"took_over": False, "enabled_count": 0,
                    "msg": "六颗都是失能状态：等正常启动序列"}
        bad = []
        for n in self.order:
            mode = self.force_mode.get(n, MODE_PROFILE_POSITION)
            err = self.error_bits.get(n, self._errors.get(n, 0))
            if mode != MODE_PROFILE_POSITION:
                bad.append(f"{n} 模式={mode}")
            if err:
                bad.append(f"{n} 报警 0x{int(err):04X}")
            if n in self.silent:
                bad.append(f"{n} 读不到")
        if bad:
            return {"took_over": False, "enabled_count": len(enabled), "bad": bad,
                    "msg": ("臂还使能着，但不能接管：" + "，".join(bad)
                            + "。先扶住臂（或确认臂在搁架上），再拉空开断电")}
        before = {n: self.q[n] for n in self.order}
        # 只发 0x0A：目标=当前位置（mock 的 set_target_turns 记 0x0A，不碰模式/使能）
        for n in self.order:
            self.motors[n].set_target_turns(self.cfg[n].turns(before[n]))
        _time.sleep(0.05)
        moved = {n: round(abs(self.q[n] - before[n]), 3) for n in self.order
                 if abs(self.q[n] - before[n]) > 0.2}
        if moved:
            return {"took_over": False, "enabled_count": len(enabled),
                    "moved": moved,
                    "msg": f"接管时这些关节位置变了 {moved}°：请先扶住臂再拉空开"}
        self.startup_done = True
        self._ever_enabled = True
        positions = {n: round(before[n], 3) for n in self.order}
        for n in self.order:
            self._targets[n] = before[n]
        self.startup_report = {"ok": True, "took_over": True,
                               "positions": positions,
                               "msg": "已接管（本来就在使能保持里）：没有重跑启动序列"}
        return {"took_over": True, "enabled_count": len(enabled),
                "positions": positions,
                "msg": "已接管（本来就在使能保持里）：没有重跑启动序列，原地保持"}

    def close(self):
        pass

    def read_inverter_temps(self) -> dict[str, float | None]:
        """52.5 第 7 条：mock 也报逆变器温度（固定 40 ℃），让脚本的这条路径在 mock 里也能走。"""
        return {n: 40.0 for n in self.order}

    # ---------------- 仿真 ----------------
    def _tick(self):
        now = time.monotonic()
        dt = min(0.1, max(0.0, now - self._t))
        self._t = now
        if not self.enabled:
            if self.gravity_drop:
                for n in ("J2", "J3"):
                    self.q[n] -= self.gravity_rate_deg_s * dt
                    self.v[n] = -self.gravity_rate_deg_s
            return
        for n in self.order:
            if n in self.stuck:
                self.v[n] = 0.0
                continue
            fall = (n in ("J2", "J3") and self.gravity_drop
                    and (n in self.off or (
                        self.force_mode.get(n, MODE_PROFILE_POSITION) == MODE_CURRENT
                        and abs(float(self.current_override.get(n, 0.0))) < 0.3)))
            if fall:
                self.q[n] -= self.gravity_rate_deg_s * dt
                self.v[n] = -self.gravity_rate_deg_s
                continue
            if n in self.drift:
                # A3b 自检：这颗不听目标，按给定 °/s 往一个方向走
                self.q[n] += float(self.drift[n]) * dt
                self.v[n] = float(self.drift[n])
                continue
            # 60.3 第 1 条：写完目标到驱动开始走有 0.6 s 滞后（只在标定模式里开）。
            if (self.profile_applies and self.drive_lag_s > 0.0
                    and now - self._target_change_t.get(n, 0.0) < self.drive_lag_s):
                self.v[n] = 0.0
                continue
            if n in getattr(self, "residual", {}):
                res = self.residual[n]
                v0 = float(res["v"])
                a = float(res["a"])
                if v0 <= a * dt:
                    move_res = v0 * v0 / (2.0 * a) if a > 0 else 0.0
                    res["v"] = 0.0
                else:
                    move_res = v0 * dt - 0.5 * a * dt * dt
                    res["v"] = v0 - a * dt
                self.q[n] += float(res["dir"]) * move_res   # 残留速度沿上一段方向继续走
                res["moved"] += move_res
                self.v[n] = 0.0
                if res["v"] <= 0.0:
                    del self.residual[n]
                continue
            err = self.target[n] - self.q[n]
            dist = abs(err)
            # 允许的最高速度同时受减速距离限制
            v_allow = math.sqrt(max(0.0, 2.0 * self.amax[n] * dist))
            cap = min(self.vmax[n], self.slow.get(n, self.vmax[n]))
            desired = min(cap, v_allow) * (1.0 if err >= 0 else -1.0)
            dv = desired - self.v[n]
            step = self.amax[n] * dt
            self.v[n] += max(-step, min(step, dv))
            move = self.v[n] * dt
            if abs(move) >= dist:
                self.q[n] = self.target[n]
                self.v[n] = 0.0
            else:
                self.q[n] += move
            # 59.4 第 4 条：mock 挡块（到挡块就停，目标仍在外面）
            if n in getattr(self, "block_lo", {}):
                b = float(self.block_lo[n])
                if self.q[n] < b:
                    self.q[n] = b
                    self.v[n] = 0.0
            if n in getattr(self, "block_hi", {}):
                b = float(self.block_hi[n])
                if self.q[n] > b:
                    self.q[n] = b
                    self.v[n] = 0.0
        # 26.2 自检：让这颗固定落后目标 offset 度，但仍在“追”
        for n, off in self.lag_offset.items():
            if n in self.stuck or n in self.drift:
                continue
            err = self.target[n] - self.q[n]
            sgn = 1.0 if err >= 0 else -1.0
            self.q[n] = self.target[n] - sgn * abs(float(off))
            self.v[n] = sgn * max(1.0, abs(self.v[n]))

    # ---------------- 20.0 故障注入 ----------------
    def _lost(self, name: str, cmd: int) -> bool:
        """按概率丢包；delay_rounds 让这一轮丢、下一轮恢复。"""
        if name in self.silent:
            return True
        key = (name, cmd)
        if self.delay_rounds.get(key, 0) > 0:
            self.delay_rounds[key] -= 1
            self._fault_log(f"delay {name} cmd=0x{cmd:02X}")
            return True
        p = float(self.drop_prob.get(cmd, 0.0))
        if p > 0 and random.random() < p:
            self._fault_log(f"drop {name} cmd=0x{cmd:02X}")
            return True
        return False

    def _fault_log(self, msg: str):
        # 长跑时每次丢包都记一条会无限涨内存；只留最近 2000 条
        self.mock_fault_log.append(msg)
        if len(self.mock_fault_log) > 2000:
            del self.mock_fault_log[:-2000]

    def set_faults(self, silent=None, drop=None, delay=None, error_bits=None,
                   limits=None, mode=None, currents=None, drift=None,
                   stuck=None, lag_offset=None, slow=None):
        """drop: {"position"/"power"/"mode"/"error"/"current": 概率}；
        delay: {"J4": 1} 或 1（所有关节位置延迟轮数）；
        error_bits: {关节: 位}；limits: {关节: A}；mode: {关节: 模式}。"""
        if silent is not None:
            self.silent = {str(x).upper() for x in silent}
        if drop is not None:
            names = {"position": R_POSITION, "power": R_POWER,
                     "mode": R_MODE, "error": R_ERROR, "current": R_CURRENT_LIMIT}
            self.drop_prob = {names[k]: float(v) for k, v in drop.items() if k in names}
        if delay is not None:
            if isinstance(delay, dict):
                self.delay_rounds = {(str(k).upper(), R_POSITION): int(v)
                                     for k, v in delay.items()}
            else:
                self.delay_rounds = {(n, R_POSITION): int(delay) for n in self.order}
        if error_bits is not None:
            self.error_bits = {str(k).upper(): int(v) for k, v in error_bits.items()}
        if limits is not None:
            for k, v in limits.items():
                self.current_limit_readback[str(k).upper()] = None if v is None else float(v)
        if mode is not None:
            self.force_mode = {str(k).upper(): int(v) for k, v in mode.items()}
        if currents is not None:
            self.current_override = {str(k).upper(): float(v) for k, v in currents.items()}
        if drift is not None:
            self.drift = {str(k).upper(): float(v) for k, v in drift.items()}
        if stuck is not None:
            self.stuck = {str(x).upper() for x in stuck}
        if lag_offset is not None:
            self.lag_offset = {str(k).upper(): float(v) for k, v in lag_offset.items()}
        if slow is not None:
            self.slow = {str(k).upper(): float(v) for k, v in slow.items()}

    def clear_faults(self):
        self.silent = set()
        self.drop_prob = {}
        self.delay_rounds = {}
        self.error_bits = {}
        self.force_mode = {}
        self.current_override = {}
        self.drift = {}
        self.stuck = set()
        self.lag_offset = {}
        self.slow = {}
        self.mock_fault_log = []

    def mock_faults(self):
        return {"silent": sorted(self.silent),
                "drop_prob": {f"0x{k:02X}": v for k, v in self.drop_prob.items()},
                "delay_rounds": {f"{k[0]}:0x{k[1]:02X}": v
                                 for k, v in self.delay_rounds.items()},
                "error_bits": dict(self.error_bits),
                "force_mode": dict(self.force_mode),
                "limits": dict(self.current_limit_readback),
                "drift": dict(self.drift),
                "stuck": sorted(self.stuck),
                "lag_offset": dict(self.lag_offset),
                "slow": dict(self.slow)}

    # ---------------- 读 ----------------
    def read_all(self, full: bool = False):
        with self._lock:
            self._tick()
            out = {}
            for n in self.order:
                c = self.cfg[n]
                err = self.error_bits.get(n, self._errors.get(n, 0))
                pos_lost = self._lost(n, R_POSITION)
                power_lost = self._lost(n, R_POWER)
                mode_lost = self._lost(n, R_MODE)
                error_lost = self._lost(n, R_ERROR)
                enabled = (self.enabled and n not in self.off)
                cur_a = self.current_override.get(n)
                if cur_a is None and self.current_fn is not None:
                    try:
                        cur_a = float(self.current_fn(n, dict(self.q), dict(self.v)))
                    except Exception:  # noqa: BLE001
                        cur_a = 0.0
                if cur_a is None:
                    cur_a = 0.0
                full_scale = 33.0
                # 54.1 第 2 条：sign 是空的（还没标定方向）不换算、也不当 +1；
                # 这颗报"读不到位置"（执行器/门槛会先拦住，走到这里就是配置漏了）
                unc = c.sign is None
                out[n] = JointState(
                    name=n, id=c.id,
                    enabled=None if power_lost else enabled,
                    pos_turns=None if (pos_lost or unc) else c.turns(self.q[n]),
                    out_deg=None if (pos_lost or unc) else self.q[n],   # q 本来就是关节角
                    target_deg=self.target[n],
                    error=None if error_lost else err,
                    error_text="" if error_lost else ("报警" if err else "正常"),
                    current_a=(None if full and self._lost(n, R_CURRENT_LIMIT)
                               else cur_a),
                    current_raw=int(round(cur_a / full_scale * (1 << 24))),
                    current_full_scale_a=full_scale,
                    # PC 12-22（G1 温度）：mock_full_only_telemetry=True 时模拟真机：快读
                    # （full=False）的 temp_c / voltage_v 是 None、只有全量读（full=True）有值。
                    voltage_v=(None if (not full and getattr(self, "mock_full_only_telemetry", False))
                               else 24.0),
                    temp_c=(None if (not full and getattr(self, "mock_full_only_telemetry", False))
                            else 30.0),
                    mode=None if mode_lost or (not full and getattr(
                        self, "mock_full_only_telemetry", False)) else self.force_mode.get(
                        n, MODE_PROFILE_POSITION),
                    current_limit_a=self.current_limit_readback.get(n),
                    speed_limit_rpm=360.0,
                    # 52.1 第 3 条：没标定完时配置里是 null（不能直接索引）
                    pos_limit_lo_r=(-1e9 if not c.eeprom_limits_deg
                                    else c.eeprom_limits_deg[0] / 10.0),
                    pos_limit_hi_r=(1e9 if not c.eeprom_limits_deg
                                    else c.eeprom_limits_deg[1] / 10.0))
            if self.realistic:
                now = time.monotonic()
                for n, st in out.items():
                    if st.out_deg is None:
                        continue
                    q = float(st.out_deg)
                    prev = self._trust.get(n)
                    if (prev is not None and now - prev[1] <= 5.0
                            and abs(q - prev[0]) > 70.0 * (now - prev[1]) + 2.0):
                        st.pos_invalid = True
                        st.out_deg = None
                        self._invalid_streak[n] = self._invalid_streak.get(n, 0) + 1
                        self._invalid_candidate[n] = q
                    else:
                        self._trust[n] = (q, now)
                        self._invalid_streak[n] = 0
                        self._invalid_candidate.pop(n, None)
            if self.pos_noise_deg or self.vel_noise_std:
                for st in out.values():
                    if st.out_deg is not None and self.pos_noise_deg:
                        st.out_deg += self._noise_rng.uniform(
                            -self.pos_noise_deg, self.pos_noise_deg)
                    if st.velocity_deg_s is not None and self.vel_noise_std:
                        st.velocity_deg_s += self._noise_rng.gauss(
                            0.0, self.vel_noise_std)
            return out

    # ---------------- 写 ----------------
    def read_cvp_all(self, timeout=None, retries=None, names=None):
        with self._lock:
            states = self.read_all(full=True)
            out = {}
            for n in ([str(x).upper() for x in names] if names else self.order):
                st = states[n]
                # 52.5 第 6 条：sign 是空的（还没标定方向）就报原文，不要当成 +1。
                # 例外：44.1 第 2 条那种“B 只做 FK、不碰电机”的自检会拿 sign=空 的配置直接
                # 建 Motion（没有执行器的启动门槛），那里要的是读数，所以由调用方打开
                # `cvp_sign_null_ok`（默认关：执行器/脚本这一侧照 §52.5 第 6 条拒绝）。
                if self.cfg[n].sign is None and not getattr(self, "cvp_sign_null_ok", False):
                    out[n] = {"ok": False, "reason": "sign_null",
                              "error": f"{n} 还没标定方向（sign 是空的）"}
                    continue
                lim = self.current_limit_readback.get(n) or self.cfg[n].required_current_limit_a
                out[n] = {"ok": st.out_deg is not None,
                          "pos_deg": st.out_deg,
                          "vel_deg_s": self.v[n],
                          "current_a": st.current_a,
                          "limit_a": lim,
                          "rho": None if (not lim or st.current_a is None)
                          else abs(st.current_a) / lim}
            return out

    def read_errors(self, timeout=None, retries=None):
        with self._lock:
            return {n: self.error_bits.get(n, self._errors.get(n, 0))
                    for n in self.order}

    def set_targets_q(self, targets, confirm: bool = True):
        dropped = []
        with self._lock:
            self.writes += 1
            self._tick()
            for n, q in targets.items():
                turns = round(float(q) / 10.0, 6)
                # 执行器的记录（发之前就记：丢了以后要能对出“记了没发”）
                self._emit_event(n, 0x0A, turns)
                if self.drop_write_prob and random.random() < self.drop_write_prob:
                    dropped.append(n)
                    self.write_dropped += 1
                    continue
                self.log_write(n, 0x0A, turns)
                # 37.1 第 2 条自检：这一颗的“写目标丢失”注入
                if self.drop_targets.get(n, 0) > 0:
                    self.drop_targets[n] -= 1
                    dropped.append(n)
                    self.write_dropped += 1
                    continue
                lo, hi = self.cfg[n].soft_limits_deg
                new_t = max(lo, min(hi, float(q)))
                old_t = self.target[n]
                dir_new = 1.0 if new_t >= old_t else -1.0
                # 36.1 第 4 条：减速度为负时，每段走完规划速度归零，下一段不带残留；
                # 只有“刚由正数换成负数”的那一段还带上一段的残留（_carry_residual）。
                dec_neg = float(self._dec_sign.get(n, -1.0)) < 0.0
                allow_res = (not dec_neg) or self._carry_residual.get(n, False)
                if (getattr(self, "residual_model", False) and abs(new_t - old_t) > 1e-6
                        and self._prev_dir.get(n) is not None
                        and dir_new != self._prev_dir[n] and allow_res):
                    v_prev = float(self._prev_plan_vel.get(n) or 0.0)
                    a_new = float(self._plan_acc.get(n) or 40.0)
                    self._carry_residual[n] = False
                    if v_prev > 0.2:
                        rev = v_prev * v_prev / (2.0 * a_new)
                        self.residual[n] = {"v": v_prev, "dir": self._prev_dir[n],
                                            "a": a_new, "moved": 0.0, "rev": rev}
                        self._residual_log.append(
                            {"joint": n, "predicted_rev_deg": round(rev, 3),
                             "v_prev": round(v_prev, 3), "a_new": round(a_new, 3)})
                self.target[n] = new_t
                self._targets[n] = self.target[n]
                self._target_change_t[n] = time.monotonic()
                self._prev_dir[n] = dir_new
        if confirm and dropped and self.auto_resend_on_drop:
            # 行为确认：丢了的这颗速度/位置不会朝目标走，重发一次
            time.sleep(0.06)
            resent = []
            with self._lock:
                for n in dropped:
                    q = float(targets[n])
                    d = q - self.q[n]
                    u = (1.0 if d > 0 else -1.0) * self.v[n]
                    if abs(d) > 0.8 and u < 0.5:
                        self.target[n] = q
                        self._targets[n] = q
                        resent.append(n)
                        self.write_resent += 1
            self.last_resend = resent
        else:
            self.last_resend = []
        return {n: True for n in targets}

    def set_decel_negative(self, on: bool = True):
        """36.1 第 4 条：对照测试切换减速度符号。

        由正数换成负数时，按实测规则放行“切换那一段”的上一段残留一次；
        切回正数时清掉放行标记，走旧的每段都带残留的模型。
        """
        old = bool(getattr(self, "decel_negative", True))
        self.decel_negative = bool(on)
        for n in self.order:
            new_sign = -1.0 if on else 1.0
            if not on:
                self._carry_residual[n] = False
            elif not old:
                self._carry_residual[n] = True
            self._dec_sign[n] = new_sign

    def set_profiles_q(self, vel, acc=None, disp=None):
        self.writes += 1
        acc = acc or {}
        for n in self.order:
            if n in vel:
                self.vmax[n] = max(0.2, abs(float(vel[n])))
                a = abs(float(acc.get(n, vel[n] / max(self.cfg[n].motion_accel_time_s, 0.05))))
                if disp is not None and abs(float(disp.get(n, 0.0))) <= 0.8:
                    floor = self.cfg[n].motion_speed_deg_s / max(
                        self.cfg[n].motion_accel_time_s, 0.05)
                    a = max(a, floor)
                self.amax[n] = max(0.2, a)
                # 37.1 第 5 条：mock 也记下正常流程写入的梯形参数（减速度写负数）
                try:
                    self.last_profiles[n] = (float(vel[n]), float(a), -float(a))
                    self.log_write(n, 0x1F, float(vel[n]))
                    self.log_write(n, 0x20, float(a))
                    self.log_write(n, 0x21, -float(a))
                except Exception:  # noqa: BLE001
                    pass
                self._prev_plan_vel[n] = float(self._plan_vel.get(n) or 0.0)
                self._plan_vel[n] = abs(float(vel[n]))
                self._plan_acc[n] = a
                # 36.1 第 4 条：记下这一颗当前减速度的符号；由正变负时放行一次残留
                new_sign = -1.0 if getattr(self, "decel_negative", True) else 1.0
                if float(self._dec_sign.get(n, new_sign)) > 0.0 and new_sign < 0.0:
                    self._carry_residual[n] = True
                self._dec_sign[n] = new_sign

    def hold_all(self):
        """20.1：和真机 JointBus 同返回结构；silent 关节算“读不到”。"""
        with self._lock:
            self.writes += 1
            self._tick()
            states = self.read_all(full=False) if self.realistic else None
            held = {}
            kept = {}
            unconfirmed = []
            unreadable = []
            for n in self.order:
                if n in self.silent:
                    unreadable.append(n)
                    unconfirmed.append({"name": n, "reason": "读不到位置"})
                    continue
                st = states.get(n) if states else None
                if states is not None and (st is None or st.pos_invalid or st.out_deg is None):
                    unreadable.append(n)
                    unconfirmed.append({"name": n, "reason": "读数异常"})
                    continue
                q = float(st.out_deg) if st is not None else float(self.q[n])
                # 35.2 第 1 条：到位窗口内的关节不改写目标、不清速度
                tgt_now = self._targets.get(n)
                if tgt_now is not None and abs(q - float(tgt_now)) <= 0.8:
                    kept[n] = float(tgt_now)
                    held[n] = q
                    continue
                self.target[n] = q
                self.v[n] = 0.0
                self._targets[n] = q
                self._target_change_t[n] = time.monotonic()
                held[n] = q
                if not self.enabled:
                    unconfirmed.append({"name": n, "reason": "读到了但 power=0"})
            for name, why in self.verify_ready():
                if not any(x["name"] == name for x in unconfirmed):
                    unconfirmed.append({"name": name, "reason": why})
            return {"ok": not unconfirmed, "held": held, "kept": kept,
                    "unconfirmed": unconfirmed, "unreadable": unreadable}

    # ---------------- 18.3 单颗失能 / 重新使能 ----------------
    def read_positions_turns(self):
        with self._lock:
            self._tick()
            out = {}
            for n in self.order:
                if n in self.silent:
                    continue
                if self.cfg[n].sign is None:
                    continue      # 54.1 第 2 条：还没标定方向，不换算、就当读不到
                out[n] = self.cfg[n].turns(self.q[n])
            return out

    def disable_one(self, name, park_stop: bool = False):
        with self._lock:
            self.off.add(name)
            self.target[name] = self.q[name]
            self.v[name] = 0.0
            self.disable_calls += 1
            if park_stop:
                # 18.3 受控停机：只记“这次上电正常停机过”，不置真锁存
                self.park_stop_latch = True
                self.park_stop_at = time.strftime("%Y-%m-%dT%H:%M:%S")
                self.park_stop_reason = f"停机流程失能 {name}"
            else:
                self.latch_disabled(f"{name} 失能")
            return True

    def enable_one_hold(self, name, pos_turns):
        with self._lock:
            if name in self.silent:
                return False
            self.off.discard(name)
            self.q[name] = self.cfg[name].out_deg(pos_turns)
            self.target[name] = self.q[name]
            self.v[name] = 0.0
            return True

    def current_limit_a(self, name):
        return self.current_limit_readback.get(name)

    def current_full_scale_a(self, name):
        return 33.0

    def current_raw_counts(self, name):
        return (0, 0)

    def verify_ready(self, names=None):
        names = list(names or self.order)
        if not self.enabled:
            return [(n, "读到了但 power=0") for n in names]

        def read12(n, cmd):
            # 20.2：和真机 JointBus 一样，单颗最多 12 次短重试
            for _ in range(12):
                if not self._lost(n, cmd):
                    return 1 if cmd == R_POWER else self.force_mode.get(
                        n, MODE_PROFILE_POSITION)
            return None

        bad = []
        for n in names:
            if n in self.silent:
                bad.append((n, "读不到电源(0x2B)和模式(0x55)"))
                continue
            p = read12(n, R_POWER)
            m = read12(n, R_MODE)
            if p is None and m is None:
                bad.append((n, "读不到电源(0x2B)和模式(0x55)"))
            elif p is None:
                bad.append((n, "读不到电源(0x2B)"))
            elif m is None:
                bad.append((n, "读不到模式(0x55)"))
            elif p != 1 or m != MODE_PROFILE_POSITION:
                bad.append((n, f"读到了但 power={p},mode={m}"))
        return bad

    def stats(self):
        return {"tx": 0, "rx": 0, "mock": True, "faults": self.mock_faults()}


class MockMotor:
    """MockJointBus 的单颗代理：只给 clear_errors / check_alarm_latch 用。"""

    def __init__(self, bus, name):
        self.bus = bus
        self.name = name
        self.mid = bus.cfg[name].id
        self._profile_out = None

    def power(self, timeout=None, retries=None):
        b = self.bus
        if b._lost(self.name, R_POWER):
            return None
        return 1 if (b.enabled and self.name not in b.off) else 0

    def error(self, timeout=None, retries=None):
        if self.bus._lost(self.name, R_ERROR):
            return None
        return self.bus.error_bits.get(self.name, self.bus._errors.get(self.name, 0))

    def current_a(self, timeout=None, retries=None):
        # 55.1 第 4 条：read_park_q_raw 使能以后要回读电流（真机 ScaMotor.current_a）。
        # 电流模式下给的是 0 A，回读就是 0（自检可以用 currents={J: x} 注入）；
        # 别的模式下按 mock 原来的电流模型（current_fn）给。
        if self.bus.force_mode.get(self.name) == MODE_CURRENT:
            v = self.bus.current_override.get(self.name)
            return 0.0 if v is None else float(v)
        v = self.bus.current_override.get(self.name)
        if v is None and self.bus.current_fn is not None:
            try:
                v = float(self.bus.current_fn(self.name, dict(self.bus.q), dict(self.bus.v)))
            except Exception:  # noqa: BLE001
                v = None
        return None if v is None else float(v)

    def clear_error(self):
        self.bus._errors[self.name] = 0
        self.bus.error_bits.pop(self.name, None)
        return True

    def mode(self, timeout=None, retries=None):
        if self.bus._lost(self.name, R_MODE):
            return None
        return self.bus.force_mode.get(self.name, MODE_PROFILE_POSITION)

    def set_mode(self, mode):
        if int(mode) not in (0x08,):
            self.bus._homing_just_set.discard(self.name)
        self.bus._emit_write(self.name, 0x07, int(mode))
        self.bus.mode_writes += 1
        self.bus.mode_set_log.append((self.name, int(mode)))
        # 真机写 0x07 以后回读会跟着变成新模式（54.1 第 7 条要回读模式）；mock 以前
        # 这份“回读值”一直是 6，切回电流模式后回读还是 6，被当成没切成功。
        try:
            self.bus.force_mode[self.name] = int(mode)
        except Exception:  # noqa: BLE001
            pass
        return True

    def set_current_a(self, amp):
        self.bus._emit_write(self.name, 0x08, float(amp))
        return True

    def enable(self):
        self.bus.enable_calls += 1
        self.bus._emit_write(self.name, 0x2A, 1)
        return True

    def disable(self):
        self.bus.disable_calls += 1
        self.bus.off.add(self.name)
        self.bus._emit_write(self.name, 0x2A, 0)
        return True

    # ---- 47.3 自检用：位置限位 / 设零 / 存储（真机是 ScaMotor 的对应方法）----
    def pos_limits_turns(self):
        return self.bus.pos_limits_turns_rb.get(self.name)

    def set_pos_limits_turns(self, lo, hi):
        self.bus.pos_limits_turns_rb[self.name] = (float(lo), float(hi))
        self.bus._emit_write(self.name, 0x1C, (float(lo), float(hi)))
        return True

    def current_limit_a(self):
        return self.bus.current_limit_readback.get(self.name)

    def set_current_limit_a(self, amp):
        self.bus.current_limit_readback[self.name] = float(amp)
        self.bus._emit_write(self.name, 0x08, float(amp))
        return True

    def speed_limit_rpm(self):
        return 360.0

    def set_speed_limit_out_deg_s(self, deg_s):
        return True

    def set_home_turns(self, turns=0.0):
        self.bus.homing_sets.append((self.name, float(turns)))
        # 52.6 第 2 条：记下“设零这一刻的真实位置”，以后读数相对它算（带漂移和噪声）
        try:
            self.bus.calibration_bias[self.name] = float(self.bus.q[self.name])
            self.bus._homing_just_set.add(self.name)
        except Exception:  # noqa: BLE001
            pass
        return True

    def clear_homing(self):
        self.bus.homing_clears.append(self.name)
        return True

    def save(self):
        self.bus.saves.append(self.name)
        return True

    def battery_v(self):
        return 3.7

    def voltage_v(self):
        return 24.0

    def pos_turns_now(self):
        return self.pos_turns()

    def pos_turns(self, timeout=None, retries=None):
        if self.bus._lost(self.name, R_POSITION):
            return None
        cfg = self.bus.cfg[self.name]
        q = float(self.bus.q[self.name])
        # 54.1 第 2 条：sign 是空的（还没标定方向）——电机本身只报“电机圈数”，
        # 换算要 sign，`cfg.turns` 会抛 CalibPending。47.3 的“核方向”这一步正是在
        # sign 还没定的时候读原始读数，所以这里退回“按电机正方向”（= 乘 +1），
        # 并且**只给 47.3 的读数路径用**：别的地方（执行器/门槛）先被拦住，走不到这里。
        if getattr(cfg, "sign", None) is None:
            if getattr(self.bus, "_homing_just_set", set()) & {self.name}:
                return 0.0                # 刚设过零：驱动自己报 0
            raw = q / 10.0                # 电机圈数，按 +1 报
            if getattr(self.bus, "calib_noise", False):
                raw += self.bus._noise_rng.uniform(-0.01, 0.01)
            return raw
        # 52.2 第 4 条（真机行为）：设零以后驱动自己报的位置就是 0（设零后回读
        # 必须在 0.05° 以内才写配置），噪声只加在“之后的读数”上。
        if getattr(self.bus, "_homing_just_set", set()) & {self.name}:
            return cfg.turns(0.0)
        # 52.6 第 2 条：设零以后不要把读数永远固定在 0——带一点漂移和噪声（±0.1°）。
        # calibration_bias 是“设零那一刻的真实位置”（set_home_turns(0) 时记下），
        # 之后读数 = 真实位置 − bias + 漂移 + 噪声。
        # 只在 47.3 校准自检里打开（calib_noise）：运动/停机的其它自检要的是干净的物理，
        # 那一套 0.05° 级的判据（到位、落后兜底、按停回拉）不能被 ±0.1° 噪声搅乱。
        if getattr(self.bus, "calib_noise", False):
            bias = float((getattr(self.bus, "calibration_bias", {}) or {}).get(self.name, 0.0))
            # sign 已经定下来的关节：零位 = 设零那一刻
            rng = self.bus._noise_rng
            drift = float(self.bus.drift.get(self.name, 0.0) or 0.0)
            n = rng.uniform(-0.1, 0.1)
            return cfg.turns(q - bias + drift + n)
        # 54.1 第 2 条：关节角 = sign·raw − offset，反过来 raw = sign·(q + offset)；
        # q 在这本 mock 里就是关节角，所以直接 turns(q) 是对的。
        return cfg.turns(q)

    def set_target_turns(self, turns, priority: bool = False):
        self.bus._emit_write(self.name, 0x0A, float(turns))
        # 37.1 第 2 条自检：重发也可以被“写丢”注入（连丢两次才会走到 target_lost）
        if self.bus.drop_targets.get(self.name, 0) > 0:
            self.bus.drop_targets[self.name] -= 1
            self.bus.write_dropped += 1
            return True
        # 37.1 第 2 条：重发走的是单颗 set_target_turns，mock 必须真的改目标
        cfg = self.bus.cfg[self.name]
        q = cfg.out_deg(float(turns))   # turns 是电机圈数，输出端角度要按 sign 换算
        lo, hi = cfg.soft_limits_deg
        if getattr(self.bus, "calibration_mode", False):
            # 59：标定模式的 ±30° / 测限位由标定模块自己管；mock 不再用旧软限位夹
            lo, hi = -10000.0, 10000.0
        self.bus.target[self.name] = max(lo, min(hi, q))
        self.bus._targets[self.name] = self.bus.target[self.name]
        self.bus._target_change_t[self.name] = time.monotonic()
        return True

    def set_profile_out(self, *a, **kw):
        # 37.1 第 5 条：mock 也记下写入的梯形参数（0x1F/20/21），供“0x21 全负数”自检
        try:
            vel, acc, dec = (list(a) + [None, None, None])[:3]
            self.bus.last_profiles[self.name] = (float(vel), float(acc), float(dec))
            self._profile_out = (float(vel), float(acc), float(dec))
            if getattr(self.bus, "profile_applies", False):
                self.bus.vmax[self.name] = float(vel)
                if acc is not None:
                    self.bus.amax[self.name] = abs(float(acc))
            self.bus._profile_change_t[self.name] = time.monotonic()
            self.bus.log_write(self.name, 0x1F, float(vel))
            self.bus.log_write(self.name, 0x20, float(acc))
            self.bus.log_write(self.name, 0x21, float(dec))
        except Exception:  # noqa: BLE001
            pass
        return True

    def profile(self):
        if self._profile_out is not None:
            vel, acc, dec = self._profile_out
        else:
            v = float(self.bus.vmax.get(self.name, 0.0))
            a = float(self.bus.amax.get(self.name, 0.0))
            vel, acc, dec = v, a, -a
        # 和真机 profile() 一样返回电机 RPM / RPM/s。
        k = 60.0 / 10.0
        return (vel * k, acc * k, dec * k)
