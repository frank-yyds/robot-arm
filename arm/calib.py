#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""16.3 网页校准会话：设零 + 方向核对；47.3 扩展：从零完整校准。

设计成执行器里的一个“会话”，网页通过 /api/calib/* 驱动：
    prepare      其余关节全部失能 → 目标关节零扭矩使能 → 可手动摆
    set_zero     清 Homing → 当前位置设零 → 回读 |q|<0.05° → 写限位/限流/限速
                 → 存 EEPROM → 全部回读比对（不符就恢复原值、不保存）
    jog          电机正方向 +5°（输出端），保持住给用户看
    confirm_sign 用户选 ±1，写配置；回 raw 0 并失能
    return_zero  不写 sign，先回 raw 0（可重点动）
    abort        失能目标关节，结束会话

47.3（2026-12-09 加）——金属臂从零完整校准，全部用**手拨**，电机全程零扭矩：
    joint_info       47.3 第 3 条：这颗的类别（有机械限位 / 没有）、设计限位、设计行程
    measure_sign     47.3 第 3 条 a：记一次手拨读数（用户把关节往正方向拨 10–20°）
    measure_limit    47.3 第 3 条 b：记两头机械限位 q+ / q−（轻轻碰到就停）
                     → 算中点 m、行程、和设计比的差（J2 200、J3 274、J4 292、J5 290，容差 4）
    set_zero_midpoint 47.3 第 3 条 c：以中点为零设零（清 Homing → 设零 → 回读 → 存 EEPROM）
    remeasure        47.3 第 3 条 d：设零后复测两头 → 软件零位 offset、重复性 ≤0.3°
    limits_plan      47.3 第 4 条：算三层限位（EEPROM / 软件 / 运动中，两边可不同）
    write_limits     → 按计划写 EEPROM 限位、回读比对、写进配置（47.3 第 4 条）
    record_raw       47.3 第 5 条：记当前 q 读数（搁架标定“手放读数”）或一行文本
    finish           六颗都标完后把配置标“已标定”，放开门槛（47.3 第 4 条末）

47.3 第 3 条“J4 没装挡块”：J4 走“没有机械限位”那组（目测零点 + 线限位），见 J4_NO_STOP。
**当前是“装了”**（用户 2026-12-12 说装了、走机械限位分支）：J4 按 ±146° 两头量，
档块是 47.2 第 3 条装的打印件。这个选择存在 config/metal/joints.json 的 calibration.j4_has_stop。
"""
from __future__ import annotations

import datetime as _dt
import json
import threading
import time
from pathlib import Path

from . import config as cfgmod
from .joints import load_joint_configs
from .sca import (DEG_PER_MOTOR_TURN, MODE_CURRENT, MODE_HOMING,
                  MODE_PROFILE_POSITION, ScaMotor, describe_error, out_deg_to_turns)
from .transport import EcbTransport

REFERENCE = {
    "J6": ("探针刻槽 / K 孔在 12 点钟方向（+z，竖直向上）。这是最里面的一颗，"
           "先做 J6。"),
    "J5": ("J6 电机轴平行 J4 电机轴，J6 法兰朝 +y（和 J4 法兰同向）。"
           "从上往下看 J4、J6 两个 Ø52 圆筒外形平行；目测 ±1°。"),
    "J4": ("J5 电机圆筒竖直。手机测角 App 贴 J5 电机 Ø52 圆筒侧面，"
           "在 x–z 平面内读竖直，±0.3°。"),
    "J3": ("前臂铝管竖直。手机测角 App 贴前臂铝管，在 x–z 平面内读竖直，"
           "±0.3°。"),
    "J2": ("上臂铝管竖直。手机测角 App 贴铝管，在 x–z 平面内读竖直，"
           "±0.3°。"),
    "J1": ("J2 电机轴平行 y；面向 +x 时上臂在左手边（+y 侧）。"
           "用 #32 的边当参照，目测 ±1° 即可，剩余误差以后标定吸收。"),
}
EXPECTED = {
    "J1": "从上往下看，整臂逆时针转",
    "J2": "上臂向 +x（工作区方向）倾倒",
    "J3": "前臂相对上臂向 +x 方向弯",
    "J4": "J5 电机向 +x 方向倾",
    "J5": "从上往下看，J6 电机连探针逆时针转",
    "J6": "站在 +y 侧正对法兰看，K 孔从 12 点往你的左手边（+x）转",
}


def busy_op(fn):
    """标记校准会话正在执行一条长命令；这期间心跳超时先不中止。"""
    def wrapper(self, *args, **kwargs):
        self.busy = True
        try:
            return fn(self, *args, **kwargs)
        finally:
            self.busy = False
    return wrapper


def patch_joint(name: str, **kw):
    """原子地改 config/joints.json（单关节字段）。"""
    path = cfgmod.CONFIG_DIR / "joints.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw["joints"][name].update(kw)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


class CalibSession:
    def __init__(self, ex):
        self.ex = ex
        self.lock = threading.RLock()
        self.transport: EcbTransport | None = None
        self.motor: ScaMotor | None = None
        self.joint: str | None = None
        self.stage = "idle"          # idle/ready/zeroed/jogged/done/error
        self.msg = ""
        self.pos_turns: float | None = None
        self.out_deg: float | None = None
        self.power: int | None = None
        self.error: int | None = None
        self.battery_v: float | None = None
        self.mode: int | None = None
        self.current_a: float | None = None
        self.params: dict | None = None
        self.sign_pending: int | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._jog_from: float | None = None
        self.busy = False
        # 47.3：从零完整校准的测量状态（同一会话里共用 motor/transport）
        self.m47 = Calib473(self)
        self.j2_6a_confirmed = False

    # ---------------- 状态 ----------------
    @property
    def active(self) -> bool:
        return self.joint is not None and self.transport is not None

    def snapshot(self) -> dict:
        with self.lock:
            cfg = load_joint_configs()
            done = {n: bool(c.zero_date and c.sign_checked) for n, c in cfg.items()}
            return {
                "active": self.active,
                "busy": bool(self.busy),
                "joint": self.joint,
                "stage": self.stage,
                "msg": self.msg,
                "pos_turns": None if self.pos_turns is None else round(self.pos_turns, 6),
                "out_deg": None if self.out_deg is None else round(self.out_deg, 3),
                "power": self.power,
                "error": self.error,
                "error_text": describe_error(self.error or 0),
                "battery_v": None if self.battery_v is None else round(self.battery_v, 2),
                "mode": self.mode,
                "current_a": None if self.current_a is None else round(self.current_a, 3),
                "params": self.params,
                "reference": REFERENCE.get(self.joint or "", ""),
                "expected": EXPECTED.get(self.joint or "", ""),
                "done": done,
                "all_done": all(done.values()),
                "order": ["J6", "J5", "J4", "J3", "J2", "J1"],
                "zeroed": {n: bool(c.zero_date) for n, c in cfg.items()},
                "sign_checked": {n: bool(c.sign_checked) for n, c in cfg.items()},
                "signs": {n: c.sign for n, c in cfg.items()},
                # 47.3：从零标定的测量状态
                "m47": self.m47.snapshot(),
                "calibrated": {n: bool(c.zero_date and c.sign_checked
                                       and c.sign is not None and c.eeprom_limits_deg)
                               for n, c in cfg.items()},
            }

    def _set(self, **kw):
        with self.lock:
            for k, v in kw.items():
                setattr(self, k, v)

    # ---------------- 连接/准备 ----------------
    @busy_op
    def prepare(self, joint: str, confirmed_supported: bool) -> dict:
        if not confirmed_supported:
            raise RuntimeError("没有确认臂已支撑，拒绝使能")
        if self.ex.mode == "mock":
            raise RuntimeError("模拟模式不能做真机校准；请用真机执行器")
        if self.ex.motion and self.ex.motion.status.get("busy"):
            raise RuntimeError("执行器正在运动，先停")
        if self.ex.bus and getattr(self.ex.bus, "startup_done", False):
            raise RuntimeError("执行器的关节还处于使能状态，先全部失能再校准")
        joint = joint.upper()
        if joint not in load_joint_configs():
            raise RuntimeError(f"未知关节 {joint}")
        self.abort(quiet=True)

        t = EcbTransport(self.ex.ecb_ip, self.ex.ecb_port)
        if not t.hello():
            t.close()
            raise RuntimeError(f"ECB {self.ex.ecb_ip}:{self.ex.ecb_port} 没有握手应答")
        disc = t.scan(2.0)
        cfg = load_joint_configs()
        if not disc:
            t.close()
            raise RuntimeError("ECB 没发现执行器")
        # 全部 ID↔SN 核对，任何不符拒绝
        bad = []
        for n, c in cfg.items():
            sn = disc.get(c.id)
            if sn is None:
                bad.append(f"{n} ID {c.id} 没找到")
            elif f"{sn:08X}"[-4:] != c.sn4:
                bad.append(f"{n} ID {c.id} SN {f'{sn:08X}'[-4:]} ≠ {c.sn4}")
        if bad:
            t.close()
            raise RuntimeError("ID↔SN 不一致：" + "；".join(bad))
        target = cfg[joint]
        target_mid = target.id

        # 其余关节全部失能
        still_on = []
        for n, c in cfg.items():
            if n == joint:
                continue
            om = ScaMotor(t, c.id)
            try:
                om.disable()
                if om.power() == 1:
                    still_on.append(n)
            except Exception:  # noqa: BLE001
                still_on.append(n)
        if still_on:
            t.close()
            raise RuntimeError("这些关节没有确认失能：" + ", ".join(still_on)
                               + "；先手动/用网页全部失能再校准")
        m = ScaMotor(t, target_mid)
        # 零扭矩使能：先尽量把模式设成电流、电流 0，再使能；使能后立刻再给 0 A
        try:
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
        except Exception:  # noqa: BLE001
            pass
        if not m.enable():
            t.close()
            raise RuntimeError(f"{joint} 使能无应答")
        time.sleep(0.3)                 # 使能后给驱动一点时间再读
        m.set_mode(MODE_CURRENT)
        m.set_current_a(0.0)
        time.sleep(0.2)

        def read_pos(tries: int = 10):
            for _ in range(tries):
                try:
                    p = m.pos_turns(timeout=0.25, retries=2)
                except Exception:  # noqa: BLE001
                    p = None
                if p is not None:
                    return p
                time.sleep(0.15)
            return None

        def diag_text() -> str:
            pw = m.power()
            md = m.mode()
            er = m.error()
            vv = m.voltage_v()
            bt = m.battery_v()
            err = "读不到" if er is None else f"0x{er:04X}"
            volt = "读不到" if vv is None else f"{vv:.1f}V"
            batt = "读不到" if bt is None else f"{bt:.2f}V"
            return f"power={pw}, mode={md}, error={err}, 母线={volt}, 电池={batt}"

        pos = read_pos()
        if pos is None:
            # 个别驱动清报警后会短暂不回答位置；先看错误位，再清一次并重试
            er0 = m.error()
            if er0:
                m.clear_error()
                time.sleep(0.3)
                pos = read_pos(8)
        if pos is None:
            info = diag_text()
            m.disable()
            t.close()
            raise RuntimeError(
                f"{joint} 零扭矩使能后读不到位置（{info}）；"
                "先检查这颗的 CAN/编码器线是否插好，必要时断电重插后再试")
        mode = m.mode()
        cur = m.current_a()
        if mode is not None and mode != MODE_CURRENT:
            # 再试一次切电流模式
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
            time.sleep(0.1)
            mode = m.mode()
        if mode is not None and mode != MODE_CURRENT:
            m.disable()
            t.close()
            raise RuntimeError(f"{joint} 切不到电流模式（当前 {mode}），不能保证零扭矩")
        if cur is not None and abs(cur) > 0.3:
            m.disable()
            t.close()
            raise RuntimeError(f"{joint} 零扭矩时电流 {cur:.2f} A > 0.3 A，拒绝继续")
        time.sleep(0.1)
        pos2 = read_pos(6)
        if pos2 is not None:
            pos = pos2
        batt = m.battery_v()
        if batt is not None and batt < 2.5:
            m.disable()
            t.close()
            raise RuntimeError(f"电池 {batt:.2f} V < 2.5 V，先通电充电，不做")
        self.transport = t
        self.motor = m
        self.joint = joint
        # 47.3：每颗关节重新开始测。J4 有没有挡块（47.2 第 3 条 f）由之前设过的值带过来，默认有
        self.m47.reset_joint(j4_has_stop=self.m47.j4_has_stop)
        self.stage = "ready"
        self.msg = (f"{joint} 已零扭矩使能（电流模式 0 A），输出端可用手转动。"
                    "把关节摆到参考姿态后点“设为零位”。")
        self.pos_turns = pos
        self.out_deg = None if pos is None else pos * DEG_PER_MOTOR_TURN
        self.power = 1
        self.error = 0
        self.battery_v = batt
        self.mode = mode
        self.current_a = cur
        self.params = None
        self._stop.clear()
        self._thread = threading.Thread(target=self._poll, daemon=True)
        self._thread.start()
        self.ex._calib_active = True
        return self.snapshot()

    def _poll(self):
        while not self._stop.is_set():
            m = self.motor
            if not m:
                break
            try:
                p = m.pos_turns(timeout=0.2, retries=1)
                pw = m.power(timeout=0.2, retries=1)
                err = m.error(timeout=0.2, retries=1) if pw == 1 else None
                md = m.mode(timeout=0.2, retries=1) if pw == 1 else None
                cu = m.current_a() if pw == 1 else None
                with self.lock:
                    self.power = pw
                    self.pos_turns = p
                    self.out_deg = None if p is None else p * DEG_PER_MOTOR_TURN
                    self.error = err
                    self.mode = md
                    self.current_a = cu
                if pw == 0:
                    self._set(msg="关节已失能（可能是掉线/保护），校准中止", stage="error")
                    break
            except Exception:  # noqa: BLE001
                pass
            time.sleep(0.15)

    # ---------------- 设零 ----------------
    @busy_op
    def set_zero(self, joint: str) -> dict:
        self._require(joint, ("ready", "zeroed", "jogged"))
        m = self.motor
        cfg = load_joint_configs()[self.joint]
        assert m is not None
        p = m.pos_turns()
        if p is None:
            raise RuntimeError("读不到位置")
        old = {"limits": m.pos_limits_turns(),
               "current": m.current_limit_a(),
               "speed": m.speed_limit_rpm()}
        # 0x88/0x87 这套 Homing 命令只在 homing 模式（0x08）下可靠生效；
        # 电流模式 0 A 下实测 0x87 不改变读数。切 homing 再设零，输出端仍是自由的。
        m.set_mode(MODE_HOMING)
        time.sleep(0.25)
        if not m.clear_homing():
            raise RuntimeError("清除 Homing 数据发送失败；不继续")
        time.sleep(0.1)
        ok_zero = m.set_home_turns(0.0)
        time.sleep(0.1)
        p = m.pos_turns()
        if p is None:
            raise RuntimeError("设零后读不到位置")
        out = p * DEG_PER_MOTOR_TURN
        if not ok_zero or abs(out) >= 0.05:
            m.disable()
            self._set(stage="error",
                      msg=f"设零后回读 {out:.3f}°，未到 0（要求 |q|<0.05°），不写 EEPROM")
            raise RuntimeError(self.msg)

        lim = cfg.eeprom_limits_deg
        hi_t, lo_t = out_deg_to_turns(lim[1]), out_deg_to_turns(lim[0])
        m.set_pos_limits_turns(lo_t, hi_t)
        if cfg.required_current_limit_a is not None:
            m.set_current_limit_a(cfg.required_current_limit_a)
        m.set_speed_limit_out_deg_s(cfg.eeprom_speed_limit_out_deg_s)
        m.save()
        time.sleep(0.4)
        lim2 = m.pos_limits_turns()
        cur2 = m.current_limit_a()
        spd2 = m.speed_limit_rpm()
        pos2 = m.pos_turns()
        problems = []
        if lim2 is None or abs(lim2[0] - lo_t) > 0.01 or abs(lim2[1] - hi_t) > 0.01:
            problems.append(f"限位回读 {lim2}")
        if cfg.required_current_limit_a is not None and (
                cur2 is None or abs(cur2 - cfg.required_current_limit_a) > 0.05):
            problems.append(f"限流回读 {cur2}")
        if spd2 is None or abs(spd2 - 360.0) > 1.0:
            problems.append(f"速度限制回读 {spd2}")
        if pos2 is None or abs(pos2 * DEG_PER_MOTOR_TURN) >= 0.05:
            problems.append(f"位置回读 {pos2}")
        if problems:
            # 恢复原值，不保留新参数
            try:
                if old["limits"]:
                    m.set_pos_limits_turns(*old["limits"])
                if old["current"] is not None and cfg.required_current_limit_a is not None:
                    m.set_current_limit_a(old["current"])
                if old["speed"] is not None:
                    m.set_speed_limit_out_deg_s(old["speed"] * DEG_PER_MOTOR_TURN / 60.0)
                m.save()
            except Exception:  # noqa: BLE001
                pass
            m.disable()
            self._set(stage="error", msg="回读不符，已恢复原值：" + "；".join(problems))
            raise RuntimeError(self.msg)

        today = _dt.date.today().isoformat()
        patch_joint(self.joint, zero_date=today)
        self.ex.refresh_config_version()
        if cur2 is not None and getattr(self.ex, "bus", None) is not None:
            try:
                self.ex.bus.current_limit_readback[self.joint] = float(cur2)
            except Exception:  # noqa: BLE001
                pass
        self.params = {
            "limits_deg": [lim[0], lim[1]],
            "current_limit_a": None if cur2 is None else round(cur2, 3),
            "speed_limit_rpm": None if spd2 is None else round(spd2, 1),
            "zero_date": today,
        }
        # 进入位置模式，准备方向核对（20.9.1：先写目标，再切模式，再写一次）
        pos_now = m.pos_turns() or 0.0
        m.set_target_turns(pos_now)
        m.set_profile_out(5.0, 5.0, -5.0)  # 36.1：减速度写负数
        m.set_mode(MODE_PROFILE_POSITION)
        m.set_target_turns(pos_now)
        self._set(stage="zeroed",
                  msg=f"{self.joint} 零位已存（{today}）。下一步：按电机正方向点动 +5°。")
        return self.snapshot()

    # ---------------- 方向核对 ----------------
    @busy_op
    def jog(self, delta: float = 5.0) -> dict:
        self._require(self.joint, ("zeroed", "jogged"))
        m = self.motor
        assert m is not None
        p0 = m.pos_turns()
        if p0 is None:
            raise RuntimeError("读不到位置")
        # 20.9.1：先写目标=当前位置，再切模式，再写一次
        m.set_target_turns(p0)
        m.set_profile_out(5.0, 5.0, -5.0)  # 36.1：减速度写负数
        m.set_mode(MODE_PROFILE_POSITION)
        m.set_target_turns(p0)
        time.sleep(0.2)
        p0 = m.pos_turns() or p0
        target = p0 + delta / DEG_PER_MOTOR_TURN
        m.set_target_turns(target)
        t0 = time.monotonic()
        last = p0
        while time.monotonic() - t0 < 5.0:
            time.sleep(0.1)
            p = m.pos_turns(timeout=0.2, retries=1)
            if p is None:
                continue
            last = p
            if abs(p - target) < 0.02:
                break
        e = m.error() or 0
        self._jog_from = p0
        self._set(stage="jogged", pos_turns=last,
                  out_deg=last * DEG_PER_MOTOR_TURN, error=e,
                  msg=f"已按电机正方向走 {delta:+.1f}°（实际 {(last-p0)*DEG_PER_MOTOR_TURN:+.2f}°）。"
                      f"请判断方向；错误 0x{e:04X}")
        if e:
            raise RuntimeError(f"点动后报警 0x{e:04X} {describe_error(e)}；先停下处理")
        return self.snapshot()

    @busy_op
    def confirm_sign(self, sign: int) -> dict:
        self._require(self.joint, ("jogged",))
        if sign not in (-1, 1):
            raise RuntimeError("sign 只能是 +1 或 -1")
        patch_joint(self.joint, sign=int(sign), sign_checked=True)
        self.ex.refresh_config_version()
        m = self.motor
        assert m is not None
        # 回 raw 0，失能
        try:
            # 20.9.1：先写目标=0，再切模式，再写一次
            m.set_target_turns(0.0)
            m.set_profile_out(5.0, 5.0, -5.0)  # 36.1：减速度写负数
            m.set_mode(MODE_PROFILE_POSITION)
            m.set_target_turns(0.0)
            t0 = time.monotonic()
            while time.monotonic() - t0 < 5.0:
                time.sleep(0.1)
                p = m.pos_turns(timeout=0.2, retries=1)
                if p is not None and abs(p) < 0.02:
                    break
        finally:
            m.disable()
        self._set(stage="done", sign_pending=int(sign),
                  msg=f"{self.joint} 完成：sign = {sign:+d}，已回零位并失能。")
        self._stop.set()
        self._close_transport()
        self.ex._calib_active = False
        return self.snapshot()

    @busy_op
    def return_zero(self) -> dict:
        self._require(self.joint, ("jogged", "zeroed"))
        m = self.motor
        assert m is not None
        m.set_mode(MODE_PROFILE_POSITION)
        m.set_profile_out(5.0, 5.0, -5.0)  # 36.1：减速度写负数
        m.set_target_turns(0.0)
        t0 = time.monotonic()
        p = None
        while time.monotonic() - t0 < 5.0:
            time.sleep(0.1)
            p = m.pos_turns(timeout=0.2, retries=1)
            if p is not None and abs(p) < 0.02:
                break
        self._set(stage="zeroed", pos_turns=p,
                  out_deg=None if p is None else p * DEG_PER_MOTOR_TURN,
                  msg="已回零位。可以再次点动 +5° 或选方向。")
        return self.snapshot()

    def abort(self, quiet: bool = False, reason: str = "用户中止校准") -> dict:
        self._stop.set()
        m = self.motor
        if m is not None:
            try:
                m.disable()
            except Exception:  # noqa: BLE001
                pass
        self._close_transport()
        self.ex._calib_active = False
        if not quiet:
            self._set(stage="idle", msg=reason)
        return self.snapshot()

    def _close_transport(self):
        t = self.transport
        self.transport = None
        self.motor = None
        if t is not None:
            try:
                t.close()
            except Exception:  # noqa: BLE001
                pass

    def _require(self, joint, stages):
        if not self.active or not self.joint:
            raise RuntimeError("没有活动的校准会话；先点该关节右侧的“开始（零扭矩使能）”")
        if joint and joint.upper() != self.joint:
            raise RuntimeError(f"当前校准的是 {self.joint}")
        if self.stage not in stages:
            raise RuntimeError(f"当前步骤 {self.stage}，不允许这个操作")
        if self.power != 1:
            raise RuntimeError("关节没有使能")


# =====================================================================
# 47.3 从零完整校准（2026-12-09）
# =====================================================================
# 47.3 第 3 条：哪颗有机械限位、设计限位多少、行程容差多少（从零标定，不抄旧臂）
JOINT_MECH = {
    "J2": {"has_mech": True, "design_deg": 100.0, "travel_tol": 4.0,
           "pair": "A 板舌头 ↔ 前墙 2 颗 M6 紧定螺钉",
           "care": "臂伸出去重，两手托住；J3 弯到前臂朝上（J2 往 + 时 J3 约 −90，"
                   "往 − 时约 +90），免得前臂碰木板；先看清臂扫过的地方没有东西"},
    "J3": {"has_mech": True, "design_deg": 137.0, "travel_tol": 4.0,
           "pair": "F3 上 M6 紧定螺钉 ↔ A3 侧边",
           "care": "上臂扶竖直；再过 3° 前臂管会碰叉底板"},
    "J4": {"has_mech": True, "design_deg": 146.0, "travel_tol": 4.0,
           "pair": "#86 凸块 ↔ J4 挡块的两个角（47.2 第 3 条装的打印挡块）",
           "care": "都是打印件，只轻碰；碰上的应当是挡块的角，不是别的东西先碰"},
    "J5": {"has_mech": True, "design_deg": 145.0, "travel_tol": 4.0,
           "pair": "#101 凸块 ↔ #86 挡块", "care": "都是打印件，只轻碰"},
    "J6": {"has_mech": False, "design_deg": None, "travel_tol": None,
           "pair": "没有机械限位", "care": "转到线开始绷紧就停"},
    "J1": {"has_mech": False, "design_deg": None, "travel_tol": None,
           "pair": "没有机械限位（只受线）", "care": "转到线开始绷紧就停"},
}
WIRE_SCAN_DEG = {"J1": 150.0, "J6": 175.0}   # 47.3 第 3 条 d：线先转到这，绷紧就停

# 47.3 第 3 条 a / 16.1 §3：正方向的物理表现
POSITIVE_DIR = {
    "J2": "轴沿 y：上面那一头往 +x 走 = 正",
    "J3": "轴沿 y：上面那一头往 +x 走 = 正",
    "J4": "轴沿 y：上面那一头往 +x 走 = 正",
    "J6": "轴沿 y：上面那一头往 +x 走 = 正",
    "J1": "轴竖直：从上往下看，逆时针 = 正",
    "J5": "轴竖直：从上往下看，逆时针 = 正",
}

# 47.3 第 3 条，没有机械限位的 J1、J6 照 §2 目测
EYEBALL_REF = {
    "J6": "K 孔朝前臂往外的方向（零位时就是朝上，12 点钟）",
    "J1": "肩部横梁的 ±x 两个侧面和箭头垂直，手腕在 +y，±1°",
}
# 47.3 第 3 条末尾：J4 没装挡块时改按“没有机械限位”那组做
J4_NO_STOP = {
    "has_mech": False, "design_deg": 146.0, "travel_tol": None,
    "pair": "（没装挡块：只转到 ±140°，再转下去就是线在受力）",
    "care": "零点：J5 电机 Ø52 圆筒和前臂管平行（从 +x、−x 两侧各看一眼），目测 ±2°；"
            "线：只转到 ±140°",
}

# 47.3 第 4 条：和 §7 的 EEPROM 那一列比，取较窄的
EEPROM_CAP_DEG = {"J1": 140.0, "J2": 95.0, "J3": 140.0, "J4": 140.0, "J5": 140.0, "J6": 170.0}
WIRE_MARGIN_DEG = 10.0   # 线绷紧的角度往里收 10°
SOFT_INSET_DEG = 5.0     # 软件限位比 EEPROM 再往里 5°
SAFE_INSET_DEG = 2.0     # 运动中安全限位再往里 2°（§7 的规则）
MIDPOINT_TOL_DEG = 0.5   # 47.3 第 3 条 c：|读数 − m| ≤ 0.5°
REPEAT_TOL_DEG = 0.3     # 47.3 第 3 条 d：两次行程差 ≤ 0.3°
ZERO_REQ_DEG = 0.05      # 16.3 第 5 条：设零回读 |q| < 0.05°


def _r2(x):
    return None if x is None else round(float(x), 2)


def _r3(x):
    return None if x is None else round(float(x), 3)


def _assert_metal_config():
    """47.3 只对金属臂：任何写盘前确认，防止旧臂配置被标定数据污染（2026-12-11 踩过）。"""
    if cfgmod.machine() != "metal":
        raise CalibError(
            f"47.3 校准工具只许在金属臂配置下写盘；当前 ARM_CONFIG={cfgmod.machine()}")


def _patch_calibration(**kw):
    """原子地改 joints.json 顶层的 calibration 块（47.3 的状态和 J4 挡块记录）。"""
    _assert_metal_config()
    path = cfgmod.CONFIG_DIR / "joints.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw.setdefault("calibration", {})
    raw["calibration"].update(kw)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    tmp.replace(path)


def _j4_has_stop_from_cfg() -> bool:
    """47.3：J4 有没有打印挡块，从配置读（默认有：用户 2026-12-12 说装了）。"""
    try:
        raw = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))
        return bool((raw.get("calibration") or {}).get("j4_has_stop", True))
    except Exception:  # noqa: BLE001
        return True


def joint_mech(name: str, j4_has_stop: bool = True) -> dict:
    """47.3 第 3 条：这颗按哪组做、设计限位多少。"""
    name = name.upper()
    if name == "J4" and not j4_has_stop:
        return dict(J4_NO_STOP)
    base = dict(JOINT_MECH[name])
    if not base["has_mech"]:
        base["wire_stop_deg"] = WIRE_SCAN_DEG[name]
    return base


def limits_from_measure(name: str, travel: float, wire_stop: float | None = None,
                        j4_has_stop: bool = True) -> dict:
    """47.3 第 4 条：按实测算三层限位（两边可以不一样，和 §7 比取较窄的）。

    - 有机械限位的 J2–J5：EEPROM = ±(行程/2 − 5°)；
    - J1、J6：线绷紧角度 wire_stop − 10°；没给 wire_stop 就用 §7 的；
    再各和 §7 的 EEPROM_CAP 比取较窄的一边；软件再收 5°，运动中再收 2°。
    """
    name = name.upper()
    mech = joint_mech(name, j4_has_stop)
    cap = float(EEPROM_CAP_DEG[name])
    notes = []
    if mech["has_mech"]:
        half = float(travel) / 2.0
        eeprom_abs = min(half - SOFT_INSET_DEG, cap)
        notes.append(f"行程 {float(travel):.2f}°/2 − 5° = {half - SOFT_INSET_DEG:.2f}°，"
                     f"§7 {cap}°，取 {eeprom_abs:.2f}°")
    else:
        if wire_stop is not None:
            eeprom_abs = min(float(wire_stop) - WIRE_MARGIN_DEG, cap)
            notes.append(f"线绷紧 {float(wire_stop):.2f}° − 10° = "
                         f"{float(wire_stop) - WIRE_MARGIN_DEG:.2f}°，§7 {cap}°，"
                         f"取 {eeprom_abs:.2f}°")
        else:
            eeprom_abs = cap
            notes.append(f"线没到 {cap + WIRE_MARGIN_DEG}°，用 §7 {cap}°")
    soft_abs = eeprom_abs - SOFT_INSET_DEG
    safe_abs = soft_abs - SAFE_INSET_DEG
    return {
        "eeprom_deg": [-eeprom_abs, eeprom_abs],
        "soft_deg": [-soft_abs, soft_abs],
        "safe_deg": [-safe_abs, safe_abs],
        "wire_stop_deg": None if wire_stop is None else float(wire_stop),
        "notes": notes,
    }


class CalibError(RuntimeError):
    pass


class Calib473:
    """47.3 的测量与写参数。由 CalibSession 持有（共用同一个 motor/transport）。"""

    def __init__(self, session):
        self.s = session
        self.lock = threading.RLock()
        # 当前这颗的测量结果（一次会话里逐颗清）
        # J4 有没有打印挡块：用户 2026-12-12 说装了、走机械限位分支；以配置里的记录为准
        self.j4_has_stop = _j4_has_stop_from_cfg()
        self.sign_votes: list[float] = []
        self.sign_chosen: int | None = None
        self.q_plus: float | None = None
        self.q_minus: float | None = None
        self.limits: dict | None = None
        self.re: dict | None = None
        self.records: list[dict] = []

    # ---------- 工具 ----------
    def _motor(self):
        m = self.s.motor
        if m is None or self.s.power != 1:
            raise CalibError("没有零扭矩使能的关节；先“开始（零扭矩使能）”再操作")
        return m

    def _read_raw(self) -> float:
        m = self._motor()
        for _ in range(10):
            p = m.pos_turns(timeout=0.25, retries=2)
            if p is not None:
                return float(p) * DEG_PER_MOTOR_TURN
            time.sleep(0.1)
        raise CalibError("读不到位置")

    def _out(self, raw_deg: float, sign: int | None = None, offset: float = 0.0) -> float:
        s = self.sign_chosen if sign is None else sign
        return (1 if s is None else int(s)) * raw_deg + offset

    def reset_joint(self, j4_has_stop: bool = True):
        with self.lock:
            self.j4_has_stop = bool(j4_has_stop)
            self.sign_votes = []
            self.sign_chosen = None
            self.q_plus = None
            self.q_minus = None
            self.limits = None
            self.re = None

    def info(self) -> dict:
        j = self.s.joint
        if not j:
            return {}
        mech = joint_mech(j, self.j4_has_stop)
        out = {
            "joint": j,
            "has_mech": mech["has_mech"],
            "design_deg": mech["design_deg"],
            "travel_tol": mech["travel_tol"],
            "pair": mech["pair"],
            "care": mech["care"],
            "positive": POSITIVE_DIR[j],
            "eyeball": EYEBALL_REF.get(j, ""),
            "wire_stop_deg": mech.get("wire_stop_deg"),
        }
        return out

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "sign_votes": [_r2(v) for v in self.sign_votes],
                "sign_chosen": self.sign_chosen,
                "q_plus": _r2(self.q_plus),
                "q_minus": _r2(self.q_minus),
                "limits": self.limits,
                "remeasure": self.re,
                "records": list(self.records)[-40:],
                "info": self.info(),
                "j4_has_stop": self.j4_has_stop,
            }

    # ---------- 47.3 第 3 条 a：手拨核方向 ----------
    def measure_sign(self) -> dict:
        """记一次手拨读数。用户把关节往正方向拨 10–20°，点一次。

        和上一次的读数比：变大 → +1，变小 → −1。转两次，两次一样才记（47.3 第 3 条 a）。
        """
        with self.lock:
            raw = self._read_raw()
            if not self.sign_votes:
                self.sign_votes.append(raw)
                self.s._set(msg=(f"起点读数 {raw:+.2f}°（电机原始方向）。现在把 {self.s.joint} "
                                 f"按正方向慢慢拨 10–20°，然后点“记第二次”"),
                            stage="sign1")
                return self.snapshot()
            prev = self.sign_votes[-1]
            d = raw - prev
            if abs(d) < 3.0:
                raise CalibError(f"只转了 {d:+.2f}°（< 3°）：按 47.3 第 3 条 a 要转 10–20°，"
                                 f"再拨一次，读数没记")
            vote = 1 if d > 0 else -1
            self.sign_votes.append(raw)
            votes = [1 if self.sign_votes[i + 1] - self.sign_votes[i] > 0 else -1
                     for i in range(len(self.sign_votes) - 1)]
            if len(set(votes)) > 1:
                self.sign_votes = [raw]
                self.s._set(msg=(f"两次方向相反（{votes}）：既不像正也不像反，"
                                 f"照 16.7 停下。读数已清，重新拨"),
                            stage="sign_conflict")
                raise CalibError("两次手拨方向不一致：停下检查（16.7），不要猜 sign")
            self.sign_chosen = vote
            self.s._set(msg=(f"方向：读数{'变大' if vote > 0 else '变小'} {d:+.2f}° → "
                             f"sign = {vote:+d}。再拨一次确认，或者直接“按两头限位量行程”"),
                        stage="signed")
            return self.snapshot()

    def confirm_sign2(self) -> dict:
        """第二次手拨再核一遍（拨完点这里）。"""
        return self.measure_sign()

    # ---------- 47.3 第 3 条 b：量两头 ----------
    def measure_limit(self, which: str) -> dict:
        """记一头机械限位读数（轻轻碰到就停，不要压）。

        which = "plus" / "minus"，相对**当前零点**的读数（乘过 sign），这是 47.3 第 3 条 b 的 q+、q−。
        """
        which = str(which).lower()
        if which not in ("plus", "minus"):
            raise CalibError('which 只能是 "plus" 或 "minus"')
        if self.sign_chosen is None:
            raise CalibError("还没核方向：先做 47.3 第 3 条 a（手拨两次记方向）")
        with self.lock:
            raw = self._read_raw()
            val = self._out(raw)
            if which == "plus":
                self.q_plus = val
            else:
                self.q_minus = val
            msg = f"{self.s.joint} {which} 读数 {val:+.2f}°"
            mid = None
            if self.q_plus is not None and self.q_minus is not None:
                mid = (self.q_plus + self.q_minus) / 2.0
                travel = self.q_plus - self.q_minus
                mech = joint_mech(self.s.joint, self.j4_has_stop)
                msg += f"；两端都量了：行程 {travel:.2f}°，中点 {mid:+.2f}°"
                if mech["design_deg"]:
                    design = 2 * mech["design_deg"]
                    tol = mech["travel_tol"] or 4.0
                    dd = travel - design
                    msg += f"（设计 {design:g}°，差 {dd:+.2f}°{'' if abs(dd) <= tol else '，超了：再碰一次；还超就照实记下接着做、回报'}）"
                if self.s.joint in ("J1", "J6"):
                    msg += "（线量：和线的角度比，按 47.3 第 4 条）"
            self.s._set(msg=msg, stage="limits" if mid is not None else "limit_one")
            return self.snapshot()

    # ---------- 47.3 第 3 条 c：以中点设零 ----------
    def zero_guide(self) -> dict:
        """给网页显示“读数 − m”，并按 16.3 第 3–7 条把当前位置设为零。"""
        with self.lock:
            if self.q_plus is None or self.q_minus is None:
                raise CalibError("还没量两头：先记 q+ 和 q−")
            m = (self.q_plus + self.q_minus) / 2.0
            raw = self._read_raw()
            return {"midpoint_deg": _r3(m), "raw_out_deg": _r3(self._out(raw)),
                    "delta_deg": _r3(self._out(raw) - m),
                    "ok": abs(self._out(raw) - m) <= MIDPOINT_TOL_DEG,
                    "msg": f"把 {self.s.joint} 转到 读数 − m = "
                           f"{self._out(raw) - m:+.2f}°（|…| ≤ {MIDPOINT_TOL_DEG}°），"
                           f"扶住不动，再点“以中点设零”"}

    def set_zero_midpoint(self) -> dict:
        _assert_metal_config()
        with self.lock:
            if self.q_plus is None or self.q_minus is None:
                raise CalibError("还没量两头：先记 q+ 和 q−")
            m = (self.q_plus + self.q_minus) / 2.0
            raw = self._read_raw()
            delta = self._out(raw) - m
            if abs(delta) > MIDPOINT_TOL_DEG:
                raise CalibError(f"现在离中点还差 {delta:+.2f}°（> {MIDPOINT_TOL_DEG}°）："
                                 f"请把关节转到显示 |读数 − m| ≤ {MIDPOINT_TOL_DEG}° 再点")
            mtr = self._motor()
            try:
                mtr.set_mode(MODE_HOMING)
                time.sleep(0.25)
                if not mtr.clear_homing():
                    raise CalibError("清除 Homing 数据发送失败；不继续")
                time.sleep(0.1)
                if not mtr.set_home_turns(0.0):
                    raise CalibError("设零命令发送失败")
                time.sleep(0.15)
                p = mtr.pos_turns()
                if p is None:
                    raise CalibError("设零后读不到位置")
                out = p * DEG_PER_MOTOR_TURN
                if abs(out) >= ZERO_REQ_DEG:
                    self.s._set(stage="error",
                                msg=f"设零后回读 {out:.3f}°，未到 0（要求 |q|<{ZERO_REQ_DEG}°），不存")
                    raise CalibError(f"设零后回读 {out:.3f}°，未到 0，不存 EEPROM")
                mtr.set_mode(MODE_CURRENT)
                mtr.set_current_a(0.0)
            finally:
                try:
                    self._motor().set_mode(MODE_CURRENT)
                    self._motor().set_current_a(0.0)
                except Exception:  # noqa: BLE001
                    pass
            today = _dt.date.today().isoformat()
            patch_joint(self.s.joint, zero_date=today, sign=int(self.sign_chosen))
            self.s.ex.refresh_config_version()
            self.s._set(stage="zeroed",
                        msg=f"{self.s.joint} 已按两头中点设零（m = {m:+.2f}°，sign = "
                            f"{self.sign_chosen:+d}，{today}）。下一步复测两头（d）")
            return self.snapshot()

    # ---------- 47.3 第 3 条 d：复测两头 ----------
    def remeasure(self, q_plus_new: float, q_minus_new: float) -> dict:
        """设零后复测两头，算软件零位 offset 和重复性。"""
        _assert_metal_config()
        with self.lock:
            if self.q_plus is None or self.q_minus is None:
                raise CalibError("没有第一次的两头读数")
            qpn, qmn = float(q_plus_new), float(q_minus_new)
            travel1 = self.q_plus - self.q_minus
            travel2 = qpn - qmn
            off = (qpn + qmn) / 2.0
            rep = abs(travel2 - travel1)
            problems = []
            if abs(off) > MIDPOINT_TOL_DEG:
                problems.append(f"offset {off:+.2f}° > {MIDPOINT_TOL_DEG}°")
            if rep > REPEAT_TOL_DEG:
                problems.append(f"两次行程差 {rep:.2f}° > {REPEAT_TOL_DEG}°")
            if qpn <= 0 or qmn >= 0:
                problems.append(f"两头符号不对（q+={qpn:+.2f}，q−={qmn:+.2f}）：方向和零点没对上")
            self.re = {
                "q_plus_new": _r2(qpn), "q_minus_new": _r2(qmn),
                "travel_new_deg": _r2(travel2), "travel_first_deg": _r2(travel1),
                "repeat_diff_deg": _r2(rep), "offset_deg": _r2(off),
                "ok": not problems, "problems": problems,
            }
            if problems:
                self.s._set(stage="remeasure_fail",
                            msg=f"{self.s.joint} 复测不过：" + "；".join(problems)
                                + "。再碰一次；还这样照 47.3 第 3 条 d 停下回报")
                return self.snapshot()
            self.limits = limits_from_measure(
                self.s.joint, travel2,
                wire_stop=min(abs(qpn), abs(qmn)) if self.s.joint in ("J1", "J6") else None,
                j4_has_stop=self.j4_has_stop)
            # 注意：不再写 offset_deg。设零已经把中点写进电机 Homing，配置里的
            # offset_deg 始终 0（16.1：offset 0 就是“零点已按中点设好”）；写进去会和
            # JointConfig.out_deg 再叠一次。复测算出来的 offset 只记在 offset_new_deg。
            patch_joint(self.s.joint,
                        raw_q_plus_deg=_r2(qpn), raw_q_minus_deg=_r2(qmn),
                        sign_checked=True,
                        offset_new_deg=_r2(off))
            self.s.ex.refresh_config_version()
            self.s._set(stage="remeasured",
                        msg=f"{self.s.joint} 复测过：offset = {off:+.2f}°，行程 {travel2:.2f}°，"
                            f"重复性 {rep:.2f}°。下一步算限位、写 EEPROM（47.3 第 4 条）")
            return self.snapshot()

    # ---------- 47.3 第 4 条：写三层限位 ----------
    def write_limits(self) -> dict:
        _assert_metal_config()
        with self.lock:
            if self.re is None or not self.re.get("ok"):
                raise CalibError("还没完成复测（47.3 第 3 条 d）")
            lim = self.limits or limits_from_measure(
                self.s.joint, self.re["travel_new_deg"],
                wire_stop=min(abs(self.re["q_plus_new"]), abs(self.re["q_minus_new"]))
                if self.s.joint in ("J1", "J6") else None,
                j4_has_stop=self.j4_has_stop)
            self.limits = lim
            mtr = self._motor()
            cfg = load_joint_configs()[self.s.joint]
            lo, hi = lim["eeprom_deg"]
            old = {"limits": mtr.pos_limits_turns(),
                   "current": mtr.current_limit_a(),
                   "speed": mtr.speed_limit_rpm()}
            # 47.3 第 4 条：J2 6 A 要用户点头后才写；其余不动
            if self.s.joint == "J2" and not getattr(self.s, "j2_6a_confirmed", False):
                cur_target = cfg.required_current_limit_a if cfg.required_current_limit_a else None
                if cur_target is not None and abs(cur_target - 6.0) < 1e-9:
                    cur_target = None   # 不写 = 出厂值不动
            else:
                cur_target = cfg.required_current_limit_a
            try:
                mtr.set_pos_limits_turns(out_deg_to_turns(lo), out_deg_to_turns(hi))
                if cur_target is not None:
                    mtr.set_current_limit_a(float(cur_target))
                mtr.set_speed_limit_out_deg_s(cfg.eeprom_speed_limit_out_deg_s)
                mtr.save()
                time.sleep(0.4)
                lim2 = mtr.pos_limits_turns()
                pos2 = mtr.pos_turns()
                cur2 = mtr.current_limit_a()
                spd2 = mtr.speed_limit_rpm()
                problems = []
                if (lim2 is None or abs(lim2[0] - out_deg_to_turns(lo)) > 0.01
                        or abs(lim2[1] - out_deg_to_turns(hi)) > 0.01):
                    problems.append(f"限位回读 {lim2}")
                if (cur_target is not None
                        and (cur2 is None or abs(cur2 - float(cur_target)) > 0.05)):
                    problems.append(f"限流回读 {cur2}")
                if spd2 is None or abs(spd2 - 360.0) > 1.0:
                    problems.append(f"速度限制回读 {spd2}")
                if pos2 is None or abs(pos2 * DEG_PER_MOTOR_TURN) >= ZERO_REQ_DEG:
                    problems.append(f"位置回读 {pos2}")
                if problems:
                    if old["limits"]:
                        mtr.set_pos_limits_turns(*old["limits"])
                    if old["speed"] is not None:
                        mtr.set_speed_limit_out_deg_s(old["speed"] * DEG_PER_MOTOR_TURN / 60.0)
                    if cur_target is not None and old["current"] is not None:
                        mtr.set_current_limit_a(old["current"])
                    mtr.save()
                    raise CalibError("回读不符，已恢复原值：" + "；".join(problems))
            except Exception:
                raise
            patch_joint(self.s.joint,
                        sign=int(self.sign_chosen), sign_checked=True,
                        eeprom_limits_deg=[_r2(lo), _r2(hi)],
                        soft_limits_deg=[_r2(lim["soft_deg"][0]), _r2(lim["soft_deg"][1])],
                        safe_limits_deg=[_r2(lim["safe_deg"][0]), _r2(lim["safe_deg"][1])],
                        eeprom_source=f"47.3 实测（行程 {self.re['travel_new_deg']:.2f}°）")
            self.s.ex.refresh_config_version()
            self.s._set(stage="calibrated",
                        msg=(f"{self.s.joint} 三层限位已写：EEPROM {lo:+.1f}…{hi:+.1f}°，"
                             f"软件 {lim['soft_deg'][0]:+.1f}…{lim['soft_deg'][1]:+.1f}°，"
                             f"运动中 {lim['safe_deg'][0]:+.1f}…{lim['safe_deg'][1]:+.1f}°；"
                             f"限流回读 {cur2}。可以合上这颗的会话"))
            return self.snapshot()

    # ---------- 47.3 第 5 条：记读数 ----------
    def set_j4_has_stop(self, has_stop: bool) -> dict:
        """47.3：J4 有没有打印挡块，改了就写进配置留痕（用户 2026-12-12 定为“有”）。"""
        _assert_metal_config()
        with self.lock:
            self.j4_has_stop = bool(has_stop)
            _patch_calibration(j4_has_stop=bool(has_stop),
                               j4_has_stop_at=_dt.date.today().isoformat(),
                               j4_has_stop_source="用户在网页校准面板上选择")
            return self.snapshot()

    def record_raw(self, label: str = "", extra: dict | None = None) -> dict:
        """记当前 q 读数（零扭矩）。搁架标定（47.3 第 5 条）就靠这个记六个读数。"""
        with self.lock:
            raw = self._read_raw()
            cfg = load_joint_configs()[self.s.joint]
            q = self._out(raw, cfg.sign, cfg.offset_deg)
            row = {"at": time.strftime("%Y-%m-%dT%H:%M:%S"), "joint": self.s.joint,
                   "label": label, "raw_out_deg": _r2(raw), "q_deg": _r3(q)}
            if extra:
                row.update(extra)
            self.records.append(row)
            self.s._set(msg=f"{self.s.joint} 记下 {label or ''}：q = {q:+.3f}°")
            return {"row": row, "snapshot": self.snapshot()}

    # ---------- 47.3 第 4 条末：六颗都标完 ----------
    def finish(self, ok: bool) -> dict:
        _assert_metal_config()
        path = cfgmod.CONFIG_DIR / "joints.json"
        raw = json.loads(path.read_text(encoding="utf-8"))
        st = "calibrated" if ok else "uncalibrated"
        raw.setdefault("calibration", {})
        raw["calibration"].update({"state": st,
                                   "finished_at": time.strftime("%Y-%m-%dT%H:%M:%S") if ok else ""})
        for n, j in raw["joints"].items():
            j["_calibrated"] = bool(ok)
            j["_calibrated_at"] = raw["calibration"]["finished_at"] if ok else ""
        tmp = path.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        tmp.replace(path)
        self.s.ex.refresh_config_version()
        return {"state": st, "finished_at": raw["calibration"]["finished_at"]}
