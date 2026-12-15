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

from . import calibration
from . import config as cfgmod
from . import park_calib as park_calib_mod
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


def m47_busy_op(fn):
    """56.2 第 5 条：47.3 面板的慢操作（目测设零、以中点设零、写限位、复测算 offset）执行期间
    把会话标成 busy：看门狗等它做完再判心跳。用户按停走的是 calib.abort()，不看 busy，照旧马上失能。
    """
    def wrapper(self, *args, **kwargs):
        self.s.busy = True
        try:
            return fn(self, *args, **kwargs)
        finally:
            self.s.busy = False
    return wrapper


def patch_joint(name: str, **kw):
    """原子地改 config/joints.json（单关节字段）。"""
    path = cfgmod.CONFIG_DIR / "joints.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw["joints"][name].update(kw)
    tmp = path.with_suffix(".json.tmp")
    cfgmod.guard_write(path)      # 54.1 第 10 条：自检不许写真配置
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def _disable_checked(m, joint: str = "") -> tuple[bool, str]:
    """54.4 第 3 条：失能要**看返回值 + 回读电源**；返回 (ok, 说明)。

    校准、设零、写限位、中止这些入口原来直接 `m.disable()` 不管结果，
    失能没成功也当成功了。这里统一：调两次、再读一次电源状态。
    """
    last = ""
    for _ in range(2):
        try:
            if m.disable():
                last = ""
                break
            last = "disable() 返回 False"
        except Exception as exc:  # noqa: BLE001
            last = f"disable() 抛异常：{exc}"
        time.sleep(0.1)
    try:
        pw = m.power(timeout=0.1, retries=1)
    except Exception:  # noqa: BLE001
        pw = None
    if pw != 0:
        return False, (f"{joint or '这一颗'} 没失能（电源状态 "
                       f"{'读不到' if pw is None else pw}）：{last or '回读不是 0'}；"
                       "请拉空开断电，别用手掰")
    return True, ""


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
        # 查出来的死锁（55.1 做完在浏览器里走 J6 时卡住，873fd40 上就能复现）：
        # 这里原来是在**会话锁里面**调 self.m47.snapshot()（再拿 m47 的锁）；而 47.3 面板的
        # 操作是先拿 m47 的锁、里面 _set() 再拿会话的锁。状态推送（≥10 Hz）、看门狗的 abort
        # 都走这里，只要落在“目测设零”这种 1.5 s 的操作中间，两边就对头等死。
        # 改成进会话锁**之前**先把 m47 的快照取好：全代码只剩“m47 锁 → 会话锁”一个顺序。
        m47_snap = self.m47.snapshot()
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
                # 47.3：从零标定的测量状态（在会话锁外面取好的，见上）
                "m47": m47_snap,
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
        # 55.1 第 4 条：看 disable() 的返回值（它本来就是按 0x2B 回读判的），
        # 返回 False / 抛异常都算没确认失能（原来没应答就当失能了）
        still_on = []
        for n, c in cfg.items():
            if n == joint:
                continue
            om = ScaMotor(t, c.id)
            try:
                if not om.disable():
                    still_on.append(n)
            except Exception:  # noqa: BLE001
                still_on.append(n)
        if still_on:
            t.close()
            raise RuntimeError("这些关节没有确认失能：" + ", ".join(still_on)
                               + "；先手动/用网页全部失能再校准")
        m = ScaMotor(t, target_mid)

        class _Bailed(RuntimeError):
            """_bail 已经失能、回读过了（外面 56.2 第 7 条的 except 不要再接一次）。"""

        def _bail(text: str, stage: str = "error"):
            """55.1 第 4 条：prepare 的**每个**失败出口都先失能（调两次 + 回读电源）。

            使能是看 0x2B 回读判的，回读丢了电机可能其实已经使能了；这时 self.motor
            还没设，按“中止”也够不到它。失能的回读不是 0 就在屏幕上写“可能还使能着，请拉空开”。
            """
            ok_off, why_off = _disable_checked(m, joint)
            t.close()
            self.ex._calib_active = False
            if ok_off:
                full = text
            else:
                # 失不掉：原文里“已失能”那半句去掉，换成“可能还使能着”
                full = (text.replace("，已失能", "").replace("已失能", "")
                        + f"；{joint} 可能还使能着，请拉空开（{why_off}）")
            self._set(stage=stage, msg=full)
            raise _Bailed(full)

        # 零扭矩使能：先尽量把模式设成电流、电流 0，再使能；使能后立刻再给 0 A
        try:
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
        except Exception:  # noqa: BLE001
            pass
        # 56.2 第 7 条：使能以后这一段（切模式、给 0 A、回读模式 / 报警码 / 位置 / 电流）里抛了异常
        # （比如套接字出错），也要先失能、回读，再报原文——不然电机可能留在使能状态。
        try:
            if not m.enable():
                _bail(f"{joint} 使能无应答")
            # 54.1 第 7 条（27.2 第 6 条）：使能以后**马上**给电流模式 0 A，0.1 s 内回读模式，
            # 不是电流模式就失能。原来是 使能 → 等 0.3 s → 再切一次 → 等 0.2 s → 才读。
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
            time.sleep(0.1)
            mode_en = m.mode()
            if mode_en is not None and mode_en != MODE_CURRENT:
                m.set_mode(MODE_CURRENT)
                m.set_current_a(0.0)
                time.sleep(0.1)
                mode_en = m.mode()
            # 55.1 第 4 条：模式读不到（None）也算不过
            if mode_en is None or mode_en != MODE_CURRENT:
                _bail(f"{joint} 使能后不在电流模式（回读 {mode_en}）：不能保证零扭矩，已失能")
            # 54.1 第 7 条（47.3 第 1 条最后一句）：使能以后读一次报警码，不是 0 就记原文、
            # 失能、停下，**不清报警**。55.1 第 4 条：读不到也算不过。
            err_en = m.error()
            if err_en is None:
                _bail(f"{joint} 使能后读不到报警码：不能确认电机没有报警，已失能")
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

            # 52.2 第 9 条：读不到位置时**不要先清报警**，先记下错误原文、停下
            pos = read_pos()
            if pos is None:
                er0 = None
                try:
                    er0 = m.error()
                except Exception:  # noqa: BLE001
                    pass
                info = diag_text()
                err_txt = ("没读回报警码" if er0 is None else
                           f"0x{int(er0):04X} {describe_error(int(er0))}")
                _bail(f"{joint} 零扭矩使能后读不到位置；错误原文：{err_txt}；{info}。"
                      "按 47.3 第 1 条记下错误原文、停下，不要先改电机参数（连报警也不清）")
            mode = m.mode()
            if mode is not None and mode != MODE_CURRENT:
                # 再试一次切电流模式
                m.set_mode(MODE_CURRENT)
                m.set_current_a(0.0)
                time.sleep(0.1)
                mode = m.mode()
            if mode is None or mode != MODE_CURRENT:
                _bail(f"{joint} 切不到电流模式（当前 {mode}），不能保证零扭矩")
            cur = m.current_a()
            # 55.1 第 4 条：电流读不到也算不过（不能确认是零扭矩）
            if cur is None:
                _bail(f"{joint} 读不到电流，不能确认是零扭矩")
            if abs(cur) > 0.3:
                _bail(f"{joint} 零扭矩时电流 {cur:.2f} A > 0.3 A，拒绝继续")
            # 54.1 第 7 条：使能后的报警码不是 0 → 记原文、失能、停下，不清报警
            if int(err_en) != 0:
                info = diag_text()
                _bail(f"{joint} 零扭矩使能后报警 0x{int(err_en):04X} "
                      f"{describe_error(int(err_en))}；{info}；没有清报警，已失能。"
                      "按 47.3 第 1 条记下原文、停下，不要清报警")
            time.sleep(0.1)
            pos2 = read_pos(6)
            if pos2 is not None:
                pos = pos2
            batt = m.battery_v()
            if batt is not None and batt < 2.5:
                _bail(f"电池 {batt:.2f} V < 2.5 V，先通电充电，不做")
        except _Bailed:
            raise
        except Exception as exc:  # noqa: BLE001
            _bail(f"{joint} 零扭矩使能以后出错：{exc!r}")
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
        # 52.1 第 2 条：金属臂下 16.3 的旧流程整个关掉（API 也拒）
        _assert_old_arm_flow("16.3 设零")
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
        _assert_old_arm_flow("16.3 点动")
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
        _assert_old_arm_flow("16.3 方向核对")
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
        """中止这一颗的零扭矩会话：失能、关连接。

        54.1 第 8 条：`disable()` 的返回值要看、失能以后要回读；没失能就再试一次，
        还不行就在屏幕上写“__ 没失能，请拉空开”（原来不看返回值，用户以为扶着的
        这颗已经松了）。
        """
        self._stop.set()
        m = self.motor
        not_off = ""
        if m is not None:
            for _ in range(2):
                try:
                    if m.disable():
                        break
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.1)
            try:
                pw = m.power(timeout=0.1, retries=1)
            except Exception:  # noqa: BLE001
                pw = None
            if pw != 0:
                not_off = (f"{self.joint or '这个关节'} 没失能（电源状态 "
                           f"{'读不到' if pw is None else pw}）：请拉空开断电，别用手掰")
                try:
                    self.ex.msg = not_off
                except Exception:  # noqa: BLE001
                    pass
        self._close_transport()
        self.ex._calib_active = False
        if not quiet:
            self._set(stage="idle", msg=(not_off or reason))
        elif not_off:
            self._set(stage="idle", msg=not_off)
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
WIRE_NONE_MIN_DEG = {"J1": 145.0, "J6": 170.0}   # 56.2 第 3 条：记“没绷紧”要转到的最小幅度（留 5° 手抖）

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
# 52.2 第 6 条（P39）：J3 是 ±132（原来写成 140——行程比设计宽时会写出比 132 宽的限位，
# J3 过了 137° 再转 3°，前臂管就碰叉底板）；其余照 §7。
EEPROM_CAP_DEG = {"J1": 140.0, "J2": 95.0, "J3": 132.0, "J4": 140.0, "J5": 140.0, "J6": 170.0}
WIRE_MARGIN_DEG = 10.0   # 线绷紧的角度往里收 10°
SOFT_INSET_DEG = 5.0     # 软件限位比 EEPROM 再往里 5°
SAFE_INSET_DEG = 2.0     # 运动中安全限位再往里 2°（§7 的规则）
# 2026-12-15 用户现场指令：J5 复测 offset 容差从 0.5° 放宽到 2°（待 PC 确认，见回报）
MIDPOINT_TOL_DEG = 2.0   # 47.3 第 3 条 c/d：复测 offset 容差（原 0.5°）
# 2026-12-15 用户现场指令：J2–J5 “以中点设零”前“离中点”的容差从 0.5° 放宽到 2°（待 PC 确认，见回报）
ZERO_MIDPOINT_TOL_DEG = 2.0
# 2026-12-15 用户现场指令：复测重复性容差从 0.3° 放宽到 2°（待 PC 确认，见回报）
REPEAT_TOL_DEG = 2.0     # 47.3 第 3 条 d：两次行程差（原 0.3°）
ZERO_REQ_DEG = 0.05      # 16.3 第 5 条：设零回读 |q| < 0.05°


# 54.1 第 6 条：设零这一步要往电机里写一份“测量用的宽限位”，比机械限位再外 10°。
# 复测两头（J2 ±100、J3 ±137、J4 ±146、J5 ±145）和 J1/J6 转到 ±150°/±175° 都在它里面；
# 第 4 条再写最终的 §7/实测限位。这一组**不记进配置**，门槛也不认它。
MEASURE_WIDE_DEG = {"J1": 160.0, "J2": 110.0, "J3": 147.0,
                    "J4": 156.0, "J5": 155.0, "J6": 185.0}


def _measure_limits(name: str, j4_has_stop: bool = True) -> tuple[float, float]:
    """设零时写进电机的宽限位（关节角，对称）。J4 没挡块那一支按 ±146 算同一组。"""
    name = str(name).upper()
    mech = joint_mech(name, j4_has_stop)
    base = float(mech.get("design_deg") or 0.0)
    wide = max(float(MEASURE_WIDE_DEG.get(name, 0.0)), base + 10.0)
    return (-wide, wide)


def limits_turns(name: str, joint_lo: float, joint_hi: float,
                 sign: int | None = None, offset: float = 0.0) -> tuple[float, float]:
    """52.2 第 6 条：关节坐标的限位 → 电机坐标的限位（电机圈数，按小、大排好）。

    电机角 = sign × (关节角 + offset)；sign = −1 时上下限对调。
    （以前写 EEPROM 都不乘 sign：两边对称时看不出来，两边不一样时 sign = −1 的
    关节会上下颠倒。）sign 还是 None 就报错，不要当成 +1。
    """
    if sign is None:
        raise CalibError(f"{name} 还没标定方向（sign 是空的），不能写限位")
    t_lo = out_deg_to_turns(int(sign) * (float(joint_lo) + float(offset)))
    t_hi = out_deg_to_turns(int(sign) * (float(joint_hi) + float(offset)))
    return (t_lo, t_hi) if t_lo <= t_hi else (t_hi, t_lo)


def _r2(x):
    return None if x is None else round(float(x), 2)


def _r3(x):
    return None if x is None else round(float(x), 3)


def _assert_old_arm_flow(what: str):
    """52.1 第 2 条：16.3 的旧校准流程在金属臂下整个关掉。"""
    if cfgmod.machine() == "metal":
        raise CalibError(
            f"金属臂不用 {what}（16.3 旧流程）：那会写预填的限位、J2 直接写 6 A、切位置模式"
            "自己转。走 47.3 面板（零扭矩手拨）")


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
    cfgmod.guard_write(path)      # 54.1 第 10 条：自检不许写真配置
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
                        j4_has_stop: bool = True,
                        wire_plus: float | None = None,
                        wire_minus: float | None = None) -> dict:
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
        # 54.1 第 3 条：J1、J6 两边**各自**算（线开始绷紧的角度不一样）：
        # 那一边 = min(绷紧角 − 10°, §7)；转到 ±150°/±175° 还没绷紧，就用 §7 的那一边。
        plus = wire_plus if wire_plus is not None else wire_stop
        minus = wire_minus if wire_minus is not None else wire_stop
        hi_abs = cap if plus is None else min(float(plus) - WIRE_MARGIN_DEG, cap)
        lo_abs = cap if minus is None else min(float(minus) - WIRE_MARGIN_DEG, cap)
        scan = float(WIRE_SCAN_DEG.get(name, cap + WIRE_MARGIN_DEG))    # 转到这儿还没绷紧：J1 150、J6 175
        if plus is None:
            notes.append(f"正方向线没到 {scan:g}°，用 §7 {cap:g}°")
        else:
            notes.append(f"正方向线绷紧 {float(plus):.2f}° − 10° = {hi_abs:.2f}°，"
                         f"§7 {cap}°，取 {hi_abs:.2f}°")
        if minus is None:
            notes.append(f"负方向线没到 {scan:g}°，用 §7 {cap:g}°")
        else:
            notes.append(f"负方向线绷紧 {float(minus):.2f}° − 10° = {lo_abs:.2f}°，"
                         f"§7 {cap}°，取 {lo_abs:.2f}°")
        soft_hi, soft_lo = hi_abs - SOFT_INSET_DEG, lo_abs - SOFT_INSET_DEG
        safe_hi, safe_lo = soft_hi - SAFE_INSET_DEG, soft_lo - SAFE_INSET_DEG
        return {
            "eeprom_deg": [-lo_abs, hi_abs],
            "soft_deg": [-soft_lo, soft_hi],
            "safe_deg": [-safe_lo, safe_hi],
            "wire_stop_deg": None if wire_stop is None else float(wire_stop),
            "wire_plus_deg": None if plus is None else float(plus),
            "wire_minus_deg": None if minus is None else float(minus),
            "notes": notes,
        }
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
    """47.3 的测量与写参数。由 CalibSession 持有（共用同一个 motor/transport）。

    52.2（P39）改的地方：
    * 方向：手拨两次、方向一样才记；两次相反就清掉这一颗已选的方向、从头来；
      屏幕同时给原始读数和乘过 sign 的读数；
    * 记两头、复测两头：q+、q− 都由程序从电机直接读（用户扶住、点“记”），不让手填；
      复测另存一组，不覆盖第一次的（重复性才有意义）；
    * J1、J6（没有机械限位）走“目测设零 → 往正方向转约 10° 复核 → 记两头线绷紧”；
    * 设零：清 Homing → 设零 → 回读 → **存 EEPROM → 回读比对**，全部成功才写配置；
      任何一步失败：这一颗失能、配置不写、屏幕显示错误原文、停在这一颗；
    * offset：复测两头以后 offset = (q+ + q−)/2 写进配置（52.2 第 5 条）；
    * EEPROM 限位：J3 的上限是 ±132（不是 140），换成电机坐标再写（乘 sign、
      减 offset，sign = −1 时上下限对调），写前写后各读一次位置（差 ≤0.05° 才算
      零点没动），失败就这一颗失能、配置不写、停下（不把旧限位写回去）；
    * 搁架标定（52.2 第 7 条）见 park_calib47()；从零开始（第 9 条）见 reset_all()。
    """

    def __init__(self, session):
        self.s = session
        self.lock = threading.RLock()
        # J4 有没有打印挡块：用户 2026-12-12 说装了、走机械限位分支；以配置里的记录为准
        self.j4_has_stop = _j4_has_stop_from_cfg()
        self._park_result: dict | None = None
        self.records: list[dict] = []
        # 55.1 第 3 条：47.3 第 5 条的六个“手放”读数存在这里（进快照），
        # 不再只放在网页的 STATE 里（20 Hz 一推就没了）。逐颗 reset_joint 不清它。
        self.park_readings: dict | None = None
        self._reset_measure()

    # ---------- 工具 ----------
    def _reset_measure(self):
        # 当前这颗的测量结果（一次会话里逐颗清）
        self.sign_votes: list[float] = []      # 起点、第一次、第二次的原始读数
        self.sign_steps: list[int] = []        # 两次增量各自的方向（+1 / −1）
        self.sign_chosen: int | None = None
        self.sign_pending: int | None = None   # 54.1 第 5 条：第一次手拨的暂定方向（不算数）
        self.q_plus: float | None = None       # 第一次两头（乘过初始 sign 才读得到“正负”）
        self.q_minus: float | None = None
        # 55.1 第 2 条：J1、J6 转到 ±150° / ±175° 线还没绷紧的那一头记在这里（那一头用 §7）
        self.wire_none: dict = {"plus": False, "minus": False}
        self.first_pair: dict | None = None    # 第一次两头另存一组
        self.re: dict | None = None            # 复测（第二次两头）结果
        self.limits: dict | None = None
        self.zero_ok = False
        self.eyeball_checks: list[dict] = []
        self.offset_deg: float | None = None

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

    def _sign_for_read(self) -> int | None:
        """读两头用的 sign：还没核方向就先按“选好”的判断来，没选好返回 None。"""
        return self.sign_chosen

    def _out(self, raw_deg: float, sign: int | None = None, offset: float = 0.0) -> float:
        s = self.sign_chosen if sign is None else sign
        return (1 if s is None else int(s)) * raw_deg + offset

    def reset_joint(self, j4_has_stop: bool | None = None):
        with self.lock:
            if j4_has_stop is not None:
                self.j4_has_stop = bool(j4_has_stop)
            self._reset_measure()

    def info(self) -> dict:
        j = self.s.joint
        if not j:
            return {}
        mech = joint_mech(j, self.j4_has_stop)
        return {
            "joint": j,
            "has_mech": mech["has_mech"],
            "design_deg": mech["design_deg"],
            "travel_tol": mech["travel_tol"],
            "pair": mech["pair"],
            "care": mech["care"],
            "positive": POSITIVE_DIR[j],
            "eyeball": EYEBALL_REF.get(j, ""),
            "wire_stop_deg": mech.get("wire_stop_deg"),
            "eeprom_cap_deg": EEPROM_CAP_DEG[j],
            "group": ("has_mech" if mech["has_mech"] else "no_mech"),
        }

    def snapshot(self) -> dict:
        with self.lock:
            raw_now = None
            try:
                if self.s.motor is not None and self.s.power == 1:
                    raw_now = self._raw_out()
            except Exception:  # noqa: BLE001
                raw_now = None
            return {
                "sign_votes": [_r2(v) for v in self.sign_votes],
                "sign_steps": list(self.sign_steps),
                "sign_chosen": self.sign_chosen,
                "raw_now_deg": None if raw_now is None else _r3(raw_now),
                "signed_now_deg": (None if raw_now is None or self.sign_chosen is None
                                   else _r3(self.sign_chosen * raw_now)),
                "q_plus": _r2(self.q_plus),
                "q_minus": _r2(self.q_minus),
                "first_pair": self.first_pair,
                "limits": self.limits,
                "remeasure": self.re,
                "zero_ok": bool(self.zero_ok),
                "offset_deg": self.offset_deg,
                "eyeball_checks": list(self.eyeball_checks),
                "eyeball_verified": self._eyeball_verified(),
                "wire_none": dict(self.wire_none),
                "park_readings": (None if self.park_readings is None
                                  else {k: dict(v) for k, v in self.park_readings.items()}),
                "records": list(self.records)[-40:],
                "info": self.info(),
                "j4_has_stop": self.j4_has_stop,
                "motor_ok": bool(self.s.motor is not None and self.s.power == 1),
            }

    def _raw_out(self) -> float:
        """原始读数换算到输出端（不乘 sign，不减 offset）。"""
        m = self.s.motor
        if m is None:
            raise CalibError("没有零扭矩使能的关节")
        p = m.pos_turns(timeout=0.25, retries=2)
        if p is None:
            raise CalibError("读不到位置")
        return float(p) * DEG_PER_MOTOR_TURN

    # ---------- 47.3 第 3 条 a：手拨核方向 ----------
    def measure_sign(self) -> dict:
        """记一次手拨读数。用户把关节往正方向拨 10–20°，点一次。

        52.2 第 1 条：两次手拨方向一样才记；两次相反就清掉这一颗已选的方向、
        读数也清，从头来（现在只清读数、“记 q±”照样能点）。屏幕同时有原始读数
        （``raw_now_deg``）和乘过 sign 的读数（``signed_now_deg``）。
        """
        with self.lock:
            raw = self._raw_out()
            if not self.sign_votes:
                self.sign_votes = [raw]
                self.s._set(msg=(f"起点读数 {raw:+.2f}°（电机原始方向，sign 还没定，"
                                 f"屏幕上的“乘过 sign 的读数”就是它）。现在把 "
                                 f"{self.s.joint} 按正方向慢慢拨 10–20°，再点“记下一次手拨读数”"),
                            stage="sign_pending")
                return self.snapshot()
            prev = self.sign_votes[-1]
            d = raw - prev
            if abs(d) < 3.0:
                raise CalibError(f"只转了 {d:+.2f}°（< 3°）：按 47.3 第 3 条 a 要转 10–20°，"
                                 f"再拨一次，读数没记")
            vote = 1 if d > 0 else -1
            self.sign_votes.append(raw)
            self.sign_steps.append(vote)
            votes = list(self.sign_steps)
            if len(set(votes)) > 1:
                # 两次相反：既不像正也不像反 —— 这一颗从头来
                self._reset_measure()
                self.s._set(stage="sign_conflict",
                            msg=("两次手拨方向相反：这一颗已选的方向和读数全部清掉，从头来"
                                 "（47.3 第 3 条 a）。先看臂是不是被别的东西挡着；"
                                 "看清以后重新点“记起点读数”"))
                raise CalibError("两次手拨方向不一致：这一颗从头来（16.7），不要猜 sign")
            if len(self.sign_steps) < 2:
                # 54.1 第 5 条：第一次只记“暂定方向”，**不置** sign_chosen——两次一致以后才置，
                # 否则 measure_limit / set_zero_midpoint / eyeball_zero 会只看它非空就放行。
                self.sign_chosen = None
                self.sign_pending = vote
                self.s._set(msg=(f"第 1 次：读数{'变大' if vote > 0 else '变小'} {d:+.2f}° → "
                                 f"暂定 sign = {vote:+d}（还不算数）。再拨一次（同样往正方向 "
                                 f"10–20°），两次一样才记下来"),
                            stage="sign_pending")
                return self.snapshot()
            self.sign_chosen = vote
            self.s._set(msg=(f"方向：两次手拨都是读数{'变大' if vote > 0 else '变小'} "
                             f"→ sign = {vote:+d}（两次数值：["
                             + "，".join(f"{v:+.2f}" for v in self.sign_votes) + "]）"),
                        stage="signed")
            return self.snapshot()

    def confirm_sign2(self) -> dict:
        """（旧接口）等价于再记一次手拨读数。"""
        return self.measure_sign()

    # ---------- 47.3 第 3 条 b / d：记两头（程序读，不手填） ----------
    def measure_limit(self, which: str, phase: str = "auto", no_tension: bool = False) -> dict:
        """记一头的限位读数（轻轻碰到就停，不要压）。

        which = "plus" / "minus"。phase：
          - "first"/"auto"：没复测过就是第一次；设零以后自动记到“复测”那一组；
          - "remeasure"：设零以后的复测（另存一组，不覆盖第一次的）。
        程序直接从电机读（52.2 第 2 条），不让用户手填。

        55.1 第 1、2 条（J1、J6，没有机械限位）：
          - 不复测：phase 传 "remeasure" 直接拒绝，一律记进第一组；
          - 设零并过复核（+10 一次、转回来一次）以后才许记两头；
          - no_tension=True：转到头线还没绷紧，那一头记成“没绷紧”（用 §7）；
          - q+ 必须是正的、q− 必须是负的，不然拒绝（记反了边看得出来）。
        """
        which = str(which).lower()
        if which not in ("plus", "minus"):
            raise CalibError('which 只能是 "plus" 或 "minus"')
        if self.sign_chosen is None:
            raise CalibError("还没核方向：先做 47.3 第 3 条 a（手拨两次、方向一样）")
        j = self.s.joint
        wire_joint = j in EYEBALL_REF
        if wire_joint and phase == "remeasure":
            raise CalibError(f"{j} 不复测、不算 offset（47.3 第 3 条“没有机械限位的”那段）："
                             "两头只记第一组")
        if (not wire_joint) and phase == "first" and self.zero_ok:
            # 56.2 第 2 条：J2–J5 设零以后第一组的两头不能再用新零点覆盖（会变成一头旧零点、一头新零点）
            raise CalibError(f"{j} 已经设零：两头记到复测那一组（phase=remeasure），不要再记第一组")
        with self.lock:
            if wire_joint and not (self.zero_ok and self._eyeball_verified()):
                raise CalibError(
                    f"{j} 还没设零并过复核：先“目测设零”，再往正方向转约 +10° 点一次、"
                    "转回来点一次，两次都过了才能记两头")
            cfg = load_joint_configs().get(self.s.joint)
            # 两头读数用“乘过 sign 的读数 − offset”（offset 之前是 0，复测以后才是算出来的）
            off = (cfg.offset_deg if cfg is not None else 0.0) or 0.0
            val = self._out(self._raw_out(), self.sign_chosen, -off)
            stage = self.s.stage or ""
            is_remeasure = (not wire_joint) and (
                (phase == "remeasure")
                or (phase == "auto" and ("remeasur" in stage or stage == "zeroed_m47")))
            is_none = bool(no_tension) and wire_joint and not is_remeasure
            if is_none and abs(val) < WIRE_NONE_MIN_DEG[j]:
                # 56.2 第 3 条：“没绷紧”是转到 ±150° / ±175° 线还没绷紧；留 5° 手抖
                raise CalibError(
                    f"{j} 还没转到头：读数 {val:+.2f}°，“没绷紧”要 |读数| ≥ {WIRE_NONE_MIN_DEG[j]:g}°"
                    f"（线先转到 {WIRE_SCAN_DEG[j]:g}°）才收；线绷紧了就直接点“记”，不要勾")
            if wire_joint and not is_remeasure:
                if (which == "plus" and not val > 0) or (which == "minus" and not val < 0):
                    raise CalibError(
                        f"{j} 记反了边：q{'+ ' if which == 'plus' else '− '}{val:+.2f}°，"
                        f"q{'+' if which == 'plus' else '−'} 必须是{'正' if which == 'plus' else '负'}的")
            if is_remeasure:
                # 54.4 第 2 条：复测重做时旧的 offset 先当 0（原来会把上一次算出的 offset
                # 再减一遍，读数越做越偏）
                re = dict(self.re or {})
                re["offset_deg"] = 0.0
                re["q_plus_new" if which == "plus" else "q_minus_new"] = round(val, 3)
                self.re = re
            else:
                if is_none:
                    self.wire_none[which] = True
                    if which == "plus":
                        self.q_plus = None
                    else:
                        self.q_minus = None
                else:
                    self.wire_none[which] = False
                    if which == "plus":
                        self.q_plus = val
                    else:
                        self.q_minus = val
                # 55.1 第 3 条：复测那一组只在“另一头也重记”时才算两头都记了
                self.first_pair = None
            msg = (f"{j} {which} 读数 {val:+.2f}°（程序读的）"
                   if not is_none else
                   f"{j} {which} 读数 {val:+.2f}°：记成“线还没绷紧”，这一头用 §7")
            if not is_remeasure:
                plus_v, minus_v = self._wire_values() if wire_joint else (self.q_plus, self.q_minus)
                cap = float(EEPROM_CAP_DEG[j])
                have_plus = self.q_plus is not None or (wire_joint and self.wire_none["plus"])
                have_minus = self.q_minus is not None or (wire_joint and self.wire_none["minus"])
                if have_plus and have_minus:
                    # J1、J6 的两头是“幅度”（_wire_values 给的），负方向那头要带负号；
                    # J2–J5 的 q± 本来就是带符号的读数，原样用
                    if wire_joint:
                        qp = cap if plus_v is None else float(plus_v)
                        qm = -cap if minus_v is None else -float(minus_v)
                    else:
                        qp, qm = float(plus_v), float(minus_v)
                    travel = qp - qm
                    mid = (qp + qm) / 2.0
                    self.first_pair = {"q_plus": None if plus_v is None else _r2(plus_v),
                                       "q_minus": None if minus_v is None else _r2(minus_v),
                                       "travel_deg": _r2(travel),
                                       "midpoint_deg": _r2(mid)}
                    mech = joint_mech(self.s.joint, self.j4_has_stop)
                    msg += f"；行程 {travel:.2f}°，中点 {mid:+.2f}°"
                    if mech["design_deg"]:
                        design = 2 * mech["design_deg"]
                        tol = mech["travel_tol"] or 4.0
                        dd = travel - design
                        msg += (f"（设计 {design:g}°，差 {dd:+.2f}°"
                                f"{'' if abs(dd) <= tol else '，超了：再碰一次；还超就照实记下接着做、回报'}）")
                    self.s._set(stage="limits")
                else:
                    self.s._set(stage="limit_one")
            else:
                have = (self.re or {}).get("q_plus_new") is not None and \
                       (self.re or {}).get("q_minus_new") is not None
                if have:
                    msg += "（复测：两头都记了，点“算 offset 和重复性”）"
                    self.s._set(stage="remeasured_raw")
                else:
                    self.s._set(stage="remeasure_one")
            over_msg = None
            if self.s.joint == "J2" and not is_remeasure and \
                    self.q_plus is not None and self.q_minus is not None:
                if (self.q_plus - self.q_minus) / 2.0 < 88.0:
                    over_msg = ("J2 行程的一半小于 88°：停机分步下降的下限 151.9（J2 87.1°）"
                                "会超，照 47.3 第 4 条的办法照写、但停机一直拒绝、要告诉 PC")
                    self.s._set(msg=msg + "；" + over_msg)
                    return self.snapshot()
            self.s._set(msg=msg)
            return self.snapshot()

    # ---------- 52.2 第 3 条：J1、J6 目测设零 + 复核 ----------
    @m47_busy_op
    def eyeball_zero(self) -> dict:
        """没有机械限位的 J1、J6：用户照 §2 目测摆好，扶住不动，点这里设零。

        流程同 47.3 第 3 条 c：清 Homing → 设零 → 回读 |q| < 0.05° → 存 EEPROM →
        回读比对（52.2 第 4 条）；全部成功才写配置（零点方式“目测 + 日期”）。
        """
        j = self.s.joint
        if j not in EYEBALL_REF:
            raise CalibError(f"{j} 有机械限位，按“记两头 → 以中点设零”做（47.3 第 3 条 c）")
        if self.sign_chosen is None:
            raise CalibError("还没核方向：先做 47.3 第 3 条 a")
        with self.lock:
            self._do_set_zero(scale=1, offset_now=_cfg_offset(j), method="目测（47.3 第 3 条 b）",
                              sign=self.sign_chosen)
            self.drop_park_readings(f"{j} 目测设零")          # 56.2 第 6 条
            # 55.1 第 2 条：零点换了，按旧零点记下的两头、复核就都不算数了
            # （原来先记两头、后设零，限位是按旧零点算的）
            self.q_plus = self.q_minus = None
            self.first_pair = None
            self.limits = None
            self.wire_none = {"plus": False, "minus": False}
            self.eyeball_checks = []
            self.s._set(stage="zeroed_m47",
                        msg=(f"{j} 目测零点已设（{_dt.date.today().isoformat()}）；"
                             "下一步往正方向转约 10° 点“记复核”，转回来再点一次；"
                             "两次都过了再转到两头记线绷紧的角度"))
            return self.snapshot()

    # 55.1 第 2 条：复核分两步——先在 +10 左右点一次，转回来（|读数| ≤ 0.5）再点一次
    # 2026-12-14 用户现场指令：C 复核“转回来”的容差从 0.5° 放宽到 2°（待 PC 确认，见回报）
    EYEBALL_OUT_RANGE = (6.0, 15.0)
    EYEBALL_BACK_TOL = 2.0

    def _eyeball_verified(self) -> bool:
        """复核过了 = 最后两行是“出去（+10 左右）对 → 回来对”，顺序对、都是 ok。"""
        rows = self.eyeball_checks
        return (len(rows) >= 2 and rows[-1].get("kind") == "back" and bool(rows[-1].get("ok"))
                and rows[-2].get("kind") == "out" and bool(rows[-2].get("ok")))

    def eyeball_check(self) -> dict:
        """J1、J6 的复核，两步（55.1 第 2 条）：

        第 1 次点：关节在正方向约 +10°（6…15° 算对）；
        第 2 次点：转回来了，|乘过 sign 的读数| ≤ 0.5°。
        两次都过才算复核过；哪一次不对就报出来，下一次从第 1 步重来。
        """
        j = self.s.joint
        if j not in EYEBALL_REF:
            raise CalibError(f"{j} 不按目测复核做")
        with self.lock:
            if not self.zero_ok:
                raise CalibError("还没设零：先照 §2 目测摆好、点“目测设零”")
            rows = self.eyeball_checks
            # 上一次点的是“出去”而且对了 → 这次要“回来”；其余情况都从“出去”开始
            expect_back = bool(rows) and rows[-1].get("kind") == "out" and bool(rows[-1].get("ok"))
            signed = self._out(self._raw_out(), self.sign_chosen, 0.0)
            lo, hi = self.EYEBALL_OUT_RANGE
            if expect_back:
                ok = abs(signed) <= self.EYEBALL_BACK_TOL
                what = "转回来"
                good = f"|{signed:+.2f}| ≤ {self.EYEBALL_BACK_TOL}°，复核过了"
            else:
                ok = lo <= signed <= hi
                what = "正方向约 +10°"
                good = f"{lo:g}…{hi:g}°，方向对；再转回来点一次“记复核”"
            row = {"kind": "back" if expect_back else "out", "signed_deg": _r2(signed), "ok": ok}
            self.eyeball_checks.append(row)
            if not ok:
                # 这一步不对：重新设零之前不许记两头
                self.s._set(stage="eyeball_bad",
                            msg=(f"{j} 复核“{what}”不对：乘过 sign 的读数 {signed:+.2f}°"
                                 "（方向或零点不对：停下问 PC，别猜；要重做就重新“目测设零”）"))
                raise CalibError(f"{j} 复核“{what}”不对：乘过 sign 的读数 {signed:+.2f}°")
            verified = self._eyeball_verified()
            self.s._set(stage="eyeball_checked" if verified else "eyeball_out_ok",
                        msg=f"{j} 复核“{what}”：乘过 sign 的读数 {signed:+.2f}°，{good}")
            return self.snapshot()

    def _wire_values(self) -> tuple[float | None, float | None]:
        """J1、J6 两头的“线绷紧角”（幅度，约定是正数）；记成“没绷紧”的那一头是 None（= 用 §7）。

        55.1 第 2 条：记两头的时候已经要求 q+ > 0、q− < 0；这里再核一遍，
        记反了边直接报错（不再 abs() 悄悄摆正）。
        """
        if self.q_plus is not None and not self.q_plus > 0:
            raise CalibError(f"{self.s.joint} q+ = {self.q_plus:+.2f}° 不是正的：两头记反了边，重记")
        if self.q_minus is not None and not self.q_minus < 0:
            raise CalibError(f"{self.s.joint} q− = {self.q_minus:+.2f}° 不是负的：两头记反了边，重记")
        return (None if (self.wire_none["plus"] or self.q_plus is None) else self.q_plus,
                None if (self.wire_none["minus"] or self.q_minus is None) else -self.q_minus)

    def zero_guide(self) -> dict:
        """给网页显示“读数 − m”，并按 16.3 第 3–7 条把当前位置设为零（46.3 第 3 条 c）。"""
        with self.lock:
            if self.q_plus is None or self.q_minus is None:
                raise CalibError("还没量两头：先记 q+ 和 q−")
            m = (self.q_plus + self.q_minus) / 2.0
            off = _cfg_offset(self.s.joint)
            val = self._out(self._raw_out(), self.sign_chosen, -off)
            return {"midpoint_deg": _r3(m), "raw_out_deg": _r3(self._raw_out()),
                    "delta_deg": _r3(val - m),
                    "ok": abs(val - m) <= ZERO_MIDPOINT_TOL_DEG,
                    "msg": f"把 {self.s.joint} 转到 读数 − m = {val - m:+.2f}°"
                           f"（|…| ≤ {ZERO_MIDPOINT_TOL_DEG}°），扶住不动，再点“以中点设零”"}

    @m47_busy_op
    def set_zero_midpoint(self) -> dict:
        """47.3 第 3 条 c + 52.2 第 4 条：设零，存 EEPROM 回读比对成功才写配置。"""
        _assert_metal_config()
        if self.s.joint in EYEBALL_REF:
            # 56.2 第 4 条：J1、J6 的零点是目测的，不按两头中点设。网页上没有这个按钮，
            # 但直接发 API 能走到——会把零点挪到两头的中点，复核和两头还留着。
            raise CalibError(f"{self.s.joint} 没有机械限位，不按中点设零（零点是目测的，47.3 第 3 条 b）；"
                             "要重设就重新“目测设零”")
        with self.lock:
            if self.q_plus is None or self.q_minus is None:
                raise CalibError("还没量两头：先记 q+ 和 q−")
            if self.sign_chosen is None:
                raise CalibError("还没核方向：先做 47.3 第 3 条 a")
            m = (self.q_plus + self.q_minus) / 2.0
            off = _cfg_offset(self.s.joint)
            delta = self._out(self._raw_out(), self.sign_chosen, -off) - m
            if abs(delta) > ZERO_MIDPOINT_TOL_DEG:
                raise CalibError(f"现在离中点还差 {delta:+.2f}°（> {ZERO_MIDPOINT_TOL_DEG}°）："
                                 f"请把关节转到显示 |读数 − m| ≤ {ZERO_MIDPOINT_TOL_DEG}° 再点")
            self._do_set_zero(scale=int(self.sign_chosen), offset_now=0.0,
                              method=("中点（两头机械限位，47.3 第 3 条 c）"
                                      if joint_mech(self.s.joint, self.j4_has_stop)["has_mech"]
                                      else "中点（目测两头的线，47.3 第 3 条 d）"),
                              sign=int(self.sign_chosen), midpoint=m)
            self.drop_park_readings(f"{self.s.joint} 以中点设零")   # 56.2 第 6 条
            self.s._set(stage="zeroed_m47",
                        msg=(f"{self.s.joint} 已按两头中点设零（m = {m:+.2f}°，sign = "
                             f"{self.sign_chosen:+d}，{_dt.date.today().isoformat()}；"
                             "EEPROM 已存、回读比对过）。下一步复测两头"))
            return self.snapshot()

    def _do_set_zero(self, scale: int, offset_now: float, method: str, sign: int,
                     midpoint: float | None = None):
        """公共的设零：清 Homing → 设零 → 回读 |q|<0.05° → 存 EEPROM → 回读比对。

        52.2 第 4 条：**全部成功以后**才写配置；任何一步失败：这一颗失能、配置不写、
        屏幕显示错误原文、停在这一颗。
        存 EEPROM 的内容：Homing 数据 + 这一颗的**设计** §7 EEPROM 限位（换成电机坐标）
        + 限流 + 限速。限位等第 4 条按实测再写一次（那时有 offset）。
        """
        j = self.s.joint
        mtr = self._motor()
        cfg = load_joint_configs()[j]
        design = _design_limits(j)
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
                raise CalibError(f"设零后回读 {out:.3f}°，未到 0（要求 |q|<{ZERO_REQ_DEG}°）")
            # 54.1 第 6 条：设零这一步只存 Homing + **测量用的宽限位**（机械限位外 10°），
            # §7 的最终限位要等第 4 条（那时有 offset）再写；这里也**不写限流**
            # （54.1 第 4 条：J2 的 6 A 必须等用户说“换”）。
            wide = _measure_limits(j, self.j4_has_stop)
            cur_target = None
            lo_t, hi_t = limits_turns(j, wide[0], wide[1], sign=sign,
                                      offset=offset_now)
            mtr.set_pos_limits_turns(lo_t, hi_t)
            mtr.set_speed_limit_out_deg_s(cfg.eeprom_speed_limit_out_deg_s)
            mtr.save()
            time.sleep(0.4)
            lim2 = mtr.pos_limits_turns()
            pos2 = mtr.pos_turns()
            cur2 = mtr.current_limit_a()
            probs = []
            if pos2 is None or abs(pos2 * DEG_PER_MOTOR_TURN) >= ZERO_REQ_DEG:
                probs.append(f"位置回读 {pos2}")
            if lim2 is None or abs(lim2[0] - lo_t) > 0.01 or abs(lim2[1] - hi_t) > 0.01:
                probs.append(f"限位回读 {lim2}")
            if cur_target is not None and (cur2 is None or abs(cur2 - float(cur_target)) > 0.05):
                probs.append(f"限流回读 {cur2}")
            if probs:
                raise CalibError("存 EEPROM 后回读不符：" + "；".join(probs))
            # 最后切回电流模式 0 A（零扭矩，让手继续转）；54.1 第 7 条：切完回读一次
            mtr.set_mode(MODE_CURRENT)
            mtr.set_current_a(0.0)
            time.sleep(0.1)
            mode_now = mtr.mode()
            if mode_now != MODE_CURRENT:
                raise CalibError(f"设零后切回电流模式没成功（回读模式 {mode_now}）")
        except Exception as exc:  # noqa: BLE001
            # 52.2 第 4 条：失败 → 这一颗失能、配置不写、停下
            # 54.4 第 3 条：失能要看返回值 + 回读电源
            ok_off, why_off = _disable_checked(mtr, j)
            if not ok_off:
                self.s._set(msg=f"{j} 设零失败，而且{why_off}")
                raise CalibError(f"{j} 设零失败（{exc}），而且{why_off}") from None
            self.s._set(stage="error", msg=f"{j} 设零失败（配置没写，这一颗已失能）：{exc}")
            raise CalibError(f"{j} 设零失败（配置没写，这一颗已失能）：{exc}") from None
        # 全部成功：现在才写配置。设零以后读数就是 0 (q=0)：sign 在这里定下来，
        # 所以先写 sign / sign_checked / zero_date（52.1 第 3 条：这几项也是“设零成功”的一部分）
        today = _dt.date.today().isoformat()
        patch_joint(j, sign=int(sign), sign_checked=True, zero_date=today,
                    zero_source=method)
        _patch_calibration_record(j, sign=int(sign), sign_votes=_sign_votes(self),
                                  zero_method=method, zero_date=today,
                                  zero_midpoint_deg=_r3(midpoint),
                                  zero_offset_deg=_r3(offset_now),
                                  zero_eeprom_at=_now())
        self.zero_ok = True
        self.s.ex.refresh_config_version()
        if cur2 is not None and getattr(self.s.ex, "bus", None) is not None:
            try:
                self.s.ex.bus.current_limit_readback[j] = float(cur2)
            except Exception:  # noqa: BLE001
                pass

    # ---------- 47.3 第 3 条 d：复测两头 ----------
    @m47_busy_op
    def remeasure(self, q_plus_new: float | None = None,
                  q_minus_new: float | None = None) -> dict:
        """设零后复测两头，算软件零位 offset 和重复性（52.2 第 2、5 条）。

        q+、q− 由程序读（上面 measure_limit 的“复测”那一组）；为了兼容旧接口，
        调用时传了数就只用来对照（不再当成读数）。复测另存一组，不覆盖第一次的。
        """
        _assert_metal_config()
        if self.s.joint in EYEBALL_REF:
            # 55.1 第 1 条：J1、J6 不复测、不算 offset。不拦的话，经旧接口直接传两个数进来，
            # 会凭这两个数补一组“第一次两头”再把 offset 写进配置。
            raise CalibError(f"{self.s.joint} 不复测、不算 offset（47.3 第 3 条“没有机械限位的”那段，"
                             "54.1 第 3 条）：offset 固定是 0，两头只记第一组")
        with self.lock:
            if not self.first_pair:
                if q_plus_new is None or q_minus_new is None:
                    raise CalibError("没有第一次的两头读数：先记 q+ / q−（第一次）")
                # 只传数的调用（旧自检）：没有第一次那组，就用传进来的数补上，标清楚
                self.first_pair = {"q_plus": float(q_plus_new), "q_minus": float(q_minus_new),
                                   "travel_deg": float(q_plus_new) - float(q_minus_new),
                                   "midpoint_deg": (float(q_plus_new) + float(q_minus_new)) / 2.0,
                                   "source": "手填（兼容旧接口）"}
            re = dict(self.re or {})
            if re.get("q_plus_new") is None or re.get("q_minus_new") is None:
                if q_plus_new is None or q_minus_new is None:
                    raise CalibError("复测的两头还没记全：请分别点“记 q+”和“记 q−”（复测）")
                # 兼容只传数的调用（旧自检）：按 52.2 第 2 条只留作对照，不算读数
                re["typed_only"] = {"q_plus": q_plus_new, "q_minus": q_minus_new}
                re["q_plus_new"] = float(q_plus_new)
                re["q_minus_new"] = float(q_minus_new)
            qpn = float(re["q_plus_new"])
            qmn = float(re["q_minus_new"])
            if q_plus_new is not None or q_minus_new is not None:
                re["typed_ignored"] = {"q_plus": q_plus_new, "q_minus": q_minus_new,
                                       "note": "52.2 第 2 条：读数由程序读，手填的数只留作对照"}
            travel1 = float(self.first_pair["travel_deg"])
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
            re.update({"q_plus_new": _r2(qpn), "q_minus_new": _r2(qmn),
                       "travel_new_deg": _r2(travel2), "travel_first_deg": _r2(travel1),
                       "repeat_diff_deg": _r2(rep), "offset_deg": _r2(off),
                       "ok": not problems, "problems": problems})
            self.re = re
            if problems:
                self.s._set(stage="remeasure_fail",
                            msg=f"{self.s.joint} 复测不过：" + "；".join(problems)
                                + "。再碰一次；还这样照 47.3 第 3 条 d 停下回报")
                return self.snapshot()
            # 52.2 第 5 条：offset = (q+ + q−)/2 写进配置；以后显示和运动都用
            # “乘过 sign 的读数 − offset”（配置里的 offset_deg 放在这里）
            patch_joint(self.s.joint, offset_deg=_r3(off), sign_checked=True,
                        raw_q_plus_deg=_r2(qpn), raw_q_minus_deg=_r2(qmn),
                        offset_new_deg=_r3(off),
                        travel_first_deg=_r2(travel1), travel_remeasured_deg=_r2(travel2),
                        repeat_diff_deg=_r2(rep))
            _patch_calibration_record(self.s.joint, offsets="47.3 第 3 条 d（复测两头）",
                                      offset_deg=_r3(off),
                                      offset_at=_now(),
                                      first_pair=dict(self.first_pair),
                                      remeasure=dict(re))
            self.offset_deg = _r3(off)
            self.s.ex.refresh_config_version()
            self.limits = self._plan_limits(travel2, qpn, qmn, off)
            self.s._set(stage="remeasured",
                        msg=(f"{self.s.joint} 复测过：offset = {off:+.2f}°（已写进配置），"
                             f"行程 {travel2:.2f}°，重复性 {rep:.2f}°。"
                             "下一步算限位、写 EEPROM（47.3 第 4 条）"))
            return self.snapshot()

    def _plan_limits(self, travel: float, qpn: float, qmn: float, off: float) -> dict:
        """按实测两头算三层限位（47.3 第 4 条）。

        54.1 第 3 条：J1、J6（以及没装挡块的 J4）不按“两次复测里较小的那个”做成对称，
        而是**两边各自**用“线开始绷紧的角度 − 10°”和 §7 比取较窄（两边可以不一样）。
        """
        j = self.s.joint
        if j in ("J1", "J6") or (j == "J4" and not self.j4_has_stop):
            # 55.1 第 2 条：不再 abs()——q+ 是正的、q− 是负的由记两头的时候把关，
            # 这里原样拿（记反了边不会被悄悄摆正）；记成“没绷紧”的那一头是 None（用 §7）
            plus, minus = self._wire_values()
            return limits_from_measure(j, travel, wire_plus=plus, wire_minus=minus,
                                       j4_has_stop=self.j4_has_stop)
        return limits_from_measure(j, travel, j4_has_stop=self.j4_has_stop)

    # ---------- 47.3 第 4 条：写三层限位 ----------
    @m47_busy_op
    def write_limits(self) -> dict:
        """52.2 第 6 条：按“减过 offset 的关节角”写 EEPROM 限位，换到电机坐标再写。

        - 有机械限位：±(行程/2 − 5°)，和 §7 取较窄；J3 的 §7 上限是 ±132；
        - J1、J6（以及没挡块的 J4）：54.1 第 3 条——**不复测、不算 offset**（offset = 0），
          两头各用“线开始绷紧的角度 − 10°”和 §7 比取较窄，两边可以不一样；
        - 写之前、写之后各读一次位置，差 ≤0.05° 才算写的时候零点没动；
        - 失败：这一颗失能、配置不写、停下（**不**把旧限位写回电机、不存储）；
        - J2 的运动中限位 < 88°：照写，但标“下限要重算”，停机一直拒绝、告诉 PC。
        """
        _assert_metal_config()
        with self.lock:
            if self.sign_chosen is None:
                raise CalibError("还没核方向")
            j = self.s.joint
            cfg = load_joint_configs()[j]
            wire_joint = j in ("J1", "J6")
            # J1、J6 不复测、不算 offset（offset = 0）
            # 2026-12-15 用户和 PC 商量：offset/重复性（复测）不做，offset 固定 0，
            # 三层限位直接用第一次记的两头行程算（J1/J6 本来就不复测）。
            off = 0.0
            if j in ("J1", "J6") or (j == "J4" and not self.j4_has_stop):
                # 54.1 第 3 条：J1、J6 照 47.3 第 3 条“没有机械限位的”那段做，
                # **不复测、不算 offset**：用第一次记下的两头（线绷紧角）。
                # 55.1 第 1、2 条：两头要在目测设零、复核（两步）以后才记；记成“没绷紧”的那一头用 §7
                if self.zero_ok is False:
                    raise CalibError("还没目测设零（47.3 第 3 条 b）")
                if not self._eyeball_verified():
                    raise CalibError("还没过复核（47.3 第 3 条 c：正方向约 +10° 一次、转回来一次）")
                plus, minus = self._wire_values()
                if plus is None and not self.wire_none["plus"]:
                    raise CalibError("还没记正方向那一头的线绷紧角度（47.3 第 3 条 d）")
                if minus is None and not self.wire_none["minus"]:
                    raise CalibError("还没记负方向那一头的线绷紧角度（47.3 第 3 条 d）")
                cap = float(EEPROM_CAP_DEG[j])
                qpn = cap if plus is None else float(plus)          # 幅度
                qmn = -cap if minus is None else -float(minus)      # 负方向，带负号
                travel_new = qpn - qmn
                lim = self._plan_limits(travel_new, qpn, qmn, 0.0)
            else:
                # 2026-12-15 用户和 PC 商量：J2–J5 不做复测（offset/重复性），直接用第一次
                # 记的两头算限位；offset 固定 0，未修正的中点偏差留给以后打点标定。
                if self.q_plus is None or self.q_minus is None:
                    raise CalibError("还没记两头（47.3 第 3 条 b）")
                if self.zero_ok is False:
                    raise CalibError("还没以中点设零（47.3 第 3 条 c）")
                travel_new = float(self.q_plus) - float(self.q_minus)
                if travel_new <= 0:
                    raise CalibError(f"两头行程 {travel_new:.2f}° 不是正的：先检查 q+/q− 是否记反")
                lim = self._plan_limits(travel_new, float(self.q_plus),
                                        float(self.q_minus), 0.0)
            self.limits = lim
            lo, hi = lim["eeprom_deg"]
            mtr = self._motor()
            lo_t, hi_t = limits_turns(j, lo, hi, sign=cfg.sign, offset=off)
            cur_target = cfg.required_current_limit_a
            # 52.1 第 2 条 / 47.3 第 4 条：J2 限流要换，要用户先说“换”（网页上勾了才算）
            if j == "J2" and cur_target is not None:
                lim_now = mtr.current_limit_a()
                if (lim_now is None or abs(lim_now - float(cur_target)) > 0.05) \
                        and not bool(getattr(self.s, "j2_6a_confirmed", False)):
                    raise CalibError(
                        f"J2 限流要改成 {float(cur_target):g} A（现在 {lim_now} A）："
                        "先问用户；用户说“换”，在网页上勾上那一项再点“写限位”")
            # 52.2 第 6 条：写之前读一次位置
            p_before = mtr.pos_turns(timeout=0.25, retries=2)
            try:
                mtr.set_pos_limits_turns(lo_t, hi_t)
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
                if p_before is None or pos2 is None:
                    problems.append(f"写限位前后读不到位置（{p_before} → {pos2}）")
                elif abs(pos2 - p_before) * DEG_PER_MOTOR_TURN > ZERO_REQ_DEG:
                    problems.append(
                        f"写限位前后位置变了 {abs(pos2 - p_before) * DEG_PER_MOTOR_TURN:.3f}°"
                        f"（> {ZERO_REQ_DEG}°），写的时候零点动了")
                if (lim2 is None or abs(lim2[0] - lo_t) > 0.01
                        or abs(lim2[1] - hi_t) > 0.01):
                    problems.append(f"限位回读 {lim2}（要写 {[round(lo_t, 4), round(hi_t, 4)]}）")
                if cur_target is not None and (cur2 is None
                                               or abs(cur2 - float(cur_target)) > 0.05):
                    problems.append(f"限流回读 {cur2}")
                if spd2 is None or abs(spd2 - 360.0) > 1.0:
                    problems.append(f"速度限制回读 {spd2}")
                if problems:
                    # 52.2 第 6 条：失败就这一颗失能、配置不写、停下；不把旧限位写回电机
                    raise CalibError("回读不符（不恢复旧值、不存储）：" + "；".join(problems))
            except Exception as exc:  # noqa: BLE001
                ok_off, why_off = _disable_checked(mtr, j)   # 54.4 第 3 条
                if not ok_off:
                    self.s._set(msg=f"{j} 写限位失败，而且{why_off}")
                    raise CalibError(f"{j} 写限位失败（{exc}），而且{why_off}") from None
                self.s._set(stage="error", msg=f"{j} 写限位失败（这一颗已失能，配置没写）：{exc}")
                raise CalibError(f"{j} 写限位失败（这一颗已失能，配置没写）：{exc}") from None
            j2_low_note = None
            if j == "J2" and lim["safe_deg"][1] < 88.0:
                j2_low_note = ("J2 的运动中限位 < 88°：停机分步下降的下限 151.9（J2 87.1°）"
                               "超了，停机一直拒绝，要告诉 PC 重算下限")
            self.drop_park_readings(f"{j} 写了 EEPROM 限位")     # 56.2 第 6 条
            _patch_calibration_record(
                j, sign=int(cfg.sign), sign_votes=_sign_votes(self),
                offset_deg=_r3(off), offsets=str(calib_rec().get("offsets") or "47.3"),
                eeprom_limits_deg=[_r2(lo), _r2(hi)],
                eeprom_turns=[round(lo_t, 5), round(hi_t, 5)],
                eeprom_readback=[round(lim2[0], 5), round(lim2[1], 5)],
                eeprom_written_at=_now(),
                eeprom_current_limit_a=cur2,
                soft_limits_deg=[_r2(lim["soft_deg"][0]), _r2(lim["soft_deg"][1])],
                safe_limits_deg=[_r2(lim["safe_deg"][0]), _r2(lim["safe_deg"][1])],
                travel_deg=_r2(travel_new),
                wire_stop_deg=(None if lim.get("wire_stop_deg") is None
                               else _r2(lim["wire_stop_deg"])),
                j2_descent_limit_blocked=bool(j2_low_note),
                j2_descent_note=j2_low_note or "")
            patch_joint(j, eeprom_limits_deg=[_r2(lo), _r2(hi)],
                        soft_limits_deg=[_r2(lim["soft_deg"][0]), _r2(lim["soft_deg"][1])],
                        safe_limits_deg=[_r2(lim["safe_deg"][0]), _r2(lim["safe_deg"][1])],
                        offset_deg=0.0,
                        eeprom_source=f"47.3 实测（行程 {travel_new:.2f}°）")
            if j2_low_note:
                try:
                    _patch_calibration(j2_descent_limit_blocked=True,
                                       j2_descent_note=j2_low_note)
                except Exception:  # noqa: BLE001
                    pass
            self.s.ex.refresh_config_version()
            self.s._set(stage="calibrated",
                        msg=(f"{j} 三层限位已写：EEPROM {lo:+.1f}…{hi:+.1f}°（电机坐标 "
                             f"{lo_t:+.3f}…{hi_t:+.3f} 圈），软件 "
                             f"{lim['soft_deg'][0]:+.1f}…{lim['soft_deg'][1]:+.1f}°，"
                             f"运动中 {lim['safe_deg'][0]:+.1f}…{lim['safe_deg'][1]:+.1f}°；"
                             f"限流回读 {cur2}"
                             + ("；" + j2_low_note if j2_low_note else "")
                             + "。这一颗完成，可以结束会话"))
            return self.snapshot()

    # ---------- 47.3 第 5 条：记读数 ----------
    def set_j4_has_stop(self, has_stop: bool) -> dict:
        """47.3：J4 有没有打印挡块，改了就写进配置留痕（用户 2026-12-12 定为“有”）。"""
        _assert_metal_config()
        if not has_stop:
            # 54.4 第 6 条：挡块已经装了，那一支（目测零点 + 线限位）没照 47.3 原文修过；
            # 网页上不给选、API 也拒，等 PC 说了再做。
            raise CalibError(
                "J4 现在是装了打印挡块的（用户 2026-12-12 定）：走机械限位 ±146° 那一支。"
                "“J4 没装”这一支还没照 47.3 原文修好（54.4 第 6 条），先不给选")
        with self.lock:
            self.j4_has_stop = bool(has_stop)
            _patch_calibration(j4_has_stop=bool(has_stop),
                               j4_has_stop_at=_dt.date.today().isoformat(),
                               j4_has_stop_source="用户在网页校准面板上选择")
            return self.snapshot()

    def record_raw(self, label: str = "", extra: dict | None = None) -> dict:
        """记当前 q 读数（零扭矩）。搁架标定（47.3 第 5 条）就靠这个记六个读数。"""
        with self.lock:
            raw = self._raw_out()
            cfg = load_joint_configs()[self.s.joint]
            q = self._out(raw, cfg.sign, -float(cfg.offset_deg or 0.0))
            row = {"at": _now(), "joint": self.s.joint, "label": label,
                   "raw_out_deg": _r2(raw), "q_deg": _r3(q)}
            if extra:
                row.update(extra)
            self.records.append(row)
            self.s._set(msg=f"{self.s.joint} 记下 {label or ''}：q = {q:+.3f}°")
            return {"row": row, "snapshot": self.snapshot()}

    # ---------- 47.3 第 4 条末：六颗都标完 ----------
    def finish(self, ok: bool) -> dict:
        """52.1 第 3 条：门槛只认六颗的 47.3 记录，这里不再写 _calibrated 总开关。

        六颗的记录都齐（每颗有 sign、sign 两次一致、零点方式+日期、offset、EEPROM 写入
        和回读日期、三层限位、offset 来源）才算标定完；缺的照实报出来。
        """
        _assert_metal_config()
        st = calibration.status()
        _patch_calibration(state=("calibrated" if st["done"] else "uncalibrated"),
                           checked_at=_now(),
                           checked_by="47.3 finish（按记录判，不写总开关）")
        self.s.ex.refresh_config_version()
        return {"state": "calibrated" if st["done"] else "uncalibrated",
                "missing": st["missing"], "done": st["done"],
                "finished_at": _now() if st["done"] else ""}

    # ---------- 52.2 第 7 条：第 5 条搁架标定 ----------
    # ---------- 55.1 第 3 条：搁架标定的六个读数存在执行器里 ----------
    def set_park_reading(self, joint: str, rec: dict) -> dict:
        """“读六个位置”每读完一颗就存进来（进快照 → /api/state）。"""
        with self.lock:
            n = str(joint or "").upper()
            q = (rec or {}).get("q_deg")
            d = dict(self.park_readings or {})
            d[n] = {"q_deg": None if q is None else round(float(q), 4), "ts": _now()}
            self.park_readings = d
            return dict(self.park_readings)

    def drop_park_readings(self, why: str) -> bool:
        """56.2 第 6 条：零点换了（重新设零、写限位、从零开始），旧的搁架读数不算数，清掉。

        不改屏幕上的 stage / msg（调用方正要写自己的）；返回原来有没有读数。
        """
        had = self.park_readings is not None
        self.park_readings = None
        if had:
            try:
                self.s.ex.session and self.s.ex.session.event("park_readings_dropped", why)
            except Exception:  # noqa: BLE001
                pass
        return had

    def clear_park_readings(self) -> dict:
        with self.lock:
            self.drop_park_readings("网页点了“清空”")
            self.s._set(stage="idle", msg="搁架标定的六个读数已清空")
            return {"park_readings": None}

    def _stored_park_q(self) -> list:
        d = self.park_readings or {}
        miss = [n for n in ("J1", "J2", "J3", "J4", "J5", "J6")
                if (d.get(n) or {}).get("q_deg") is None]
        if miss:
            raise CalibError("六颗都要读到（还没读到：" + "、".join(miss)
                             + "）：先点“读六个位置”，读不到就重读")
        return [float(d[n]["q_deg"]) for n in ("J1", "J2", "J3", "J4", "J5", "J6")]

    def park_calib(self, q: list | None = None, h3_mm: float | None = None,
                   h4_mm: float | None = None, apply: bool = False) -> dict:
        """47.3 第 5 条 + 52.2 第 7 条：手放好以后程序直接读六个位置，用户输两头长度，
        当场算、判、存。

        - q 不给（网页走 HTTP 接口时一律不给，55.1 第 3 条）就用执行器自己存的六个读数；
          直接调用时可以传 q（旧自检）；
        - 算：h、r3、s1、s2、B 系外形（中线方向 = (cos q1, sin q1)，中心 = 中线方向 ×
          (r3 + (s1 + s2)/2)，不再把 x 中心写死成 0）；
        - 判据不过：什么都不存；
        - 过了写入 park.json：poses.park = (q1, q2, q3, 90, 0, 0)、park_taught = true、
          parked_q = 六个读数（标“手放”）、名义接住高度 = h、搁架外形、清掉 contact_j4_z。
        """
        _assert_metal_config()
        if not apply:
            raise CalibError("搁架标定要在网页上点“算并保存”（apply=True）")
        with self.lock:
            if q is None:
                q = self._stored_park_q()
            q = [float(v) for v in q]
            if len(q) != 6:
                raise CalibError(f"要六个读数，现在 {len(q)} 个")
            if h3_mm is None or h4_mm is None:
                raise CalibError("两头长度（H3 那头、H4 那头）都要填")
            res = park_calib_mod.compute_park(q, float(h3_mm), float(h4_mm))
            self._park_result = res
            if not res["verdict"]["ok"]:
                self.s._set(stage="park_fail",
                            msg="搁架标定有一条判据不过：什么都不存，把读数和两个长度报给 PC\n"
                                + "\n".join(res["verdict"]["lines"]))
                return {"ok": False, "result": res}
            self._write_park(res)
            self.s._set(stage="park_done",
                        msg=(f"搁架标定已存：q1p = {q[0]:+.2f}°，接住高度 "
                             f"{res['seat_j3_axis_z']:.2f} mm，外形沿中线 "
                             f"{res['end_faces_mm'][0]:.1f}…{res['end_faces_mm'][1]:.1f}"))
            return {"ok": True, "result": res}

    def _write_park(self, res: dict) -> None:
        # 52.2 第 7 条：配置目录被换到别处（自检）时，park.json 也跟着配置目录走
        path = Path(cfgmod.CONFIG_DIR) / "park.json"
        base = json.loads(path.read_text(encoding="utf-8"))
        q = res["q"]
        poses = dict(base.get("poses") or {})
        poses["park"] = [round(float(q[0]), 4), round(float(q[1]), 4),
                         round(float(q[2]), 4), 90.0, 0.0, 0.0]
        base["poses"] = poses
        base["park_taught"] = True
        base["park_taught_at"] = _now()
        base["park_taught_source"] = "47.3 第 5 条 e：手放读数（用户把臂放到搁架上）"
        base["park_side"] = -1 if float(q[0]) < 0 else 1
        base["parked_q"] = {"q": [round(float(v), 4) for v in q],
                            "source": "手放（47.3 第 5 条 a）", "ts": _now()}
        base["nominal_contact_j4_z"] = res["seat_j3_axis_z"]
        base["nominal_contact_j4_z_source"] = "47.3 第 5 条 e：用臂标定的接住高度"
        base["contact_j4_z"] = None          # 52.3 第 1 条：接住记录等 47.4 第一次停机再写
        base["contact_j4_z_at"] = ""
        sh = dict(base.get("shelf") or {})
        sh.update({
            "height": res["top_z"],
            "center": res["center"],
            "u_floor_z": res["u_floor_z"],
            "seat_axis_z": res["seat_j3_axis_z"],
            "rotate_deg": res.get("rotate_deg", 0.0),
            "place_lines": {"center_x": res["center"][0],
                            "end_faces_y": [res["y_range_mm"][0], res["y_range_mm"][1]]},
            "_calibrated_47_3": True,
            "_source": "47.3 第 5 条 e：用臂标定（q1…q6 手放读数 + 两头长度）",
        })
        base["shelf"] = sh
        base["auto_park_disabled"] = False
        base["auto_park_disabled_reason"] = ("47.1 第 2 条 f / 52.3 第 4 条：搁架标定完以后，"
                                             "空闲 10 分钟回零位等待（金属臂）；47.4 手动停机和"
                                             "47.6 G2 都要能停机")
        tmp = path.with_suffix(".json.tmp")
        cfgmod.guard_write(path)      # 54.1 第 10 条：自检不许写真配置
        tmp.write_text(json.dumps(base, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        tmp.replace(path)
        self.s.ex.park_cfg = base
        try:
            self.s.ex._log_cfg_write("park.json", "poses.park / parked_q / nominal_contact_j4_z",
                                     None, poses.get("park"), "47.3 第 5 条 搁架标定")
        except Exception:  # noqa: BLE001
            pass


# =====================================================================
# 52.2 第 9 条：从零开始（清空要重标的项，先把整份配置备份）
# =====================================================================
TO_CLEAR_JFIELDS = ("sign", "offset_deg", "eeprom_limits_deg", "soft_limits_deg",
                    "safe_limits_deg", "zero_date", "sign_checked", "raw_q_plus_deg",
                    "raw_q_minus_deg", "offset_new_deg", "eeprom_source",
                    "travel_first_deg", "travel_remeasured_deg", "repeat_diff_deg",
                    "_calibrated", "_calibrated_at")
FACTORY_SAFE = {"J1": 133.0, "J2": 88.0, "J3": 125.0, "J4": 133.0, "J5": 133.0,
                "J6": 163.0}


def reset_all(reason: str = "47.3 第 1 条：从零开始") -> dict:
    """52.2 第 9 条：把 47.3 第 1 条列的项在金属臂配置里清空。

    清之前把整份配置备份一份（``backup_<日期时间>_before_47_3/``）；
    清的东西：六颗的 sign / 零点 / offset / EEPROM 限位（设计值留
    ``eeprom_limits_design_deg``）/ 三层限位、47.3 记录、``poses.park``、``parked_q``、
    ``contact_j4_z``、搁架外形的标定值。旧臂配置不动。
    """
    _assert_metal_config()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    bak = cfgmod.BACKUP_DIR / f"backup_{stamp}_before_47_3"
    bak.mkdir(parents=True, exist_ok=True)
    for f in cfgmod.CONFIG_DIR.glob("*.json"):
        if f.is_file():
            (bak / f.name).write_bytes(f.read_bytes())
    for d in cfgmod.CONFIG_DIR.glob("backup_*_before_47_3"):
        # 早先版本把备份放在配置目录里，会让配置改动监控误报；搬去 BACKUP_DIR
        try:
            target = cfgmod.BACKUP_DIR / d.name
            if not target.exists():
                target.parent.mkdir(parents=True, exist_ok=True)
                import shutil as _sh
                _sh.move(str(d), str(target))
        except Exception:  # noqa: BLE001
            pass
    jpath = cfgmod.CONFIG_DIR / "joints.json"
    raw = json.loads(jpath.read_text(encoding="utf-8"))
    for n, j in (raw.get("joints") or {}).items():
        # 54.4 第 1 条：**先取设计值字段**。原来优先取 `eeprom_limits_deg`（47.3 写进去的
        # 实测值），再把它写回 design，等于把 §7 的设计值覆盖掉了。
        design = j.get("eeprom_limits_design_deg") or j.get("eeprom_limits_deg")
        for k in TO_CLEAR_JFIELDS:
            if k in j:
                j[k] = None if k in ("sign", "offset_deg", "eeprom_limits_deg",
                                     "raw_q_plus_deg", "raw_q_minus_deg",
                                     "offset_new_deg") else (
                    "" if k in ("zero_date", "eeprom_source") else
                    (False if k in ("sign_checked", "_calibrated") else None))
        j["eeprom_limits_deg"] = None
        j["offset_deg"] = 0.0
        j["sign"] = None
        j["sign_checked"] = False
        j["zero_date"] = ""
        if design:
            j["eeprom_limits_design_deg"] = list(design)   # 54.4 第 1 条：设计值不许被清/覆盖
        # 门槛不看这几项；启动检查读得懂的值用工厂默认（16.3 会按 §7 的规则再收窄）
        j["soft_limits_deg"] = [-FACTORY_SAFE[n], FACTORY_SAFE[n]]
        j["safe_limits_deg"] = [-FACTORY_SAFE[n], FACTORY_SAFE[n]]
    raw["calibration"] = {"state": "uncalibrated", "started_at": _now(),
                          "finished_at": "", "reset_at": _now(), "reset_reason": reason,
                          "j4_has_stop": bool((raw.get("calibration") or {}).get("j4_has_stop",
                                                                               True)),
                          "j4_has_stop_at": (raw.get("calibration") or {}).get("j4_has_stop_at",
                                                                               _dt.date.today().isoformat()),
                          "note": "52.1 第 3 条：门槛只认六颗 47.3 的记录；这一块不再放总开关"}
    tmp = jpath.with_suffix(".json.tmp")
    cfgmod.guard_write(jpath)      # 54.1 第 10 条：自检不许写真配置
    # 和配置目录里其它文件一个排版（indent=1），免得 git 里整份变样（52.6 第 1 条：读写的都是真文件）
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    tmp.replace(jpath)
    # 配置目录被换成别处（自检）时，PARK 也要跟着换
    ppath = Path(cfgmod.CONFIG_DIR) / "park.json"
    park = json.loads(ppath.read_text(encoding="utf-8"))
    plain = _parked_q_of(park)
    poses = dict(park.get("poses") or {})
    q1 = -90.0 * float(park.get("park_side", -1) or -1)
    poses["park"] = [q1, 85.0, 5.0, 90.0, 0.0, 0.0]
    park["poses"] = poses
    park["park_taught"] = False
    park["park_taught_at"] = ""
    park["parked_q"] = None
    park.pop("parked_q_old_list", None)
    # 52.2 第 9 条：把第一版写错位置（顶层 parked_q 一直是列表）的值也清掉
    if plain is not None and len(plain) == 6:
        park["parked_q_old_list"] = {"q": plain,
                                     "note": "清空前的 parked_q（52.2 第 9 条从零开始时留痕）"}
    park["contact_j4_z"] = None
    park["contact_j4_z_at"] = ""
    sh = dict(park.get("shelf") or {})
    for k in ("_calibrated_47_3",):
        sh.pop(k, None)
    # 外形回到 47.1 第 2 条 c 的临时值（只给 mock 用）
    sh.update({"center": [0.0, -303.0], "height": 168.5, "u_floor_z": 138.5,
               "seat_axis_z": 156.0,
               "place_lines": {"center_x": 0.0, "end_faces_y": [-323.0, -283.0]},
               "_source": "47.1 c 临时值（mock 用）；47.3 第 5 条标定后取代"})
    park["shelf"] = sh
    park["auto_park_disabled"] = True
    park["auto_park_disabled_reason"] = "47.1 第 2 条 f：搁架没标定（47.3 第 5 条）之前不自动停机"
    tmp = ppath.with_suffix(".json.tmp")
    cfgmod.guard_write(ppath)      # 54.1 第 10 条：自检不许写真配置
    tmp.write_text(json.dumps(park, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(ppath)
    return {"backup": str(bak), "joints": str(jpath), "park": str(ppath)}


# =====================================================================
# 52.2 第 8 条：断电重上电以后核零点没丢
# =====================================================================
def check_zero_after_power(q: list | None = None, tol: float = 2.0) -> dict:
    """读六个位置，和 47.3 第 5 条的 ``parked_q``（手放）逐颗比，≤2° 算过，写进会话。

    2026-12-15 用户现场指令：断电重上电核零点的容差从 0.5° 放宽到 2°（待 PC 确认，见回报）。

    q 不给就调用方自己去读（执行器零扭矩读完再传进来）。
    """
    _assert_metal_config()
    # 52.6 第 1 条：读**真实**的 park.json（不经 load_park 的缓存/合并）
    park = json.loads((Path(cfgmod.CONFIG_DIR) / "park.json").read_text(encoding="utf-8"))
    from arm.executor import _parked_q_list  # 52.2 第 7 条：{"q": [...]} 和旧版的 {"list": [...]} 都认
    parked = _parked_q_list(park)
    if not parked:
        raise CalibError("park.json 里没有 parked_q（47.3 第 5 条还没存“手放”读数）：先做第 5 条")
    if q is None:
        raise CalibError("没有读数")
    q = [float(v) for v in q]
    diffs = {f"J{i+1}": round(abs(float(a) - float(b)), 3)
             for i, (a, b) in enumerate(zip(q, parked))}
    worst = max(diffs.values()) if diffs else None
    return {"ok": bool(worst is not None and worst <= float(tol)), "tol_deg": float(tol),
            "q": [round(v, 3) for v in q], "parked_q": [float(v) for v in parked],
            "diffs_deg": diffs, "max_diff_deg": worst}


# =====================================================================
# 2026-12-15 用户现场要求：网页手动改 sign（校准覆盖）
# =====================================================================
def manual_set_signs(changes: dict, note: str = "") -> dict:
    """手动改一颗或多颗的 sign（校准覆盖）。

    只改配置；不碰电机。为了不破坏已有标定，翻 sign 时同时：
      offset → −offset；eeprom/soft/safe 三层限位 → [−hi, −lo]；
      calibration.<关节> 里的 sign/offset/限位同步翻转，并记 sign_manual_at/from。
    这样物理零点和电机坐标里的 EEPROM 限位不变，只是关节角的正方向反过来。
    这是绕开 47.3 核方向的现场覆盖，回报里要写；PC 追认前不算正常标定。
    """
    _assert_metal_config()
    if not isinstance(changes, dict) or not changes:
        raise CalibError("没有要改的 sign")
    path = Path(cfgmod.CONFIG_DIR) / "joints.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    joints = raw.get("joints") or {}
    todo: dict[str, tuple[int, int]] = {}
    for name, want in changes.items():
        j = str(name or "").upper()
        if j not in joints:
            raise CalibError(f"未知关节 {j}")
        if want not in (-1, 1):
            raise CalibError(f"{j} 的新 sign 只能是 +1 或 −1，收到 {want!r}")
        old = joints[j].get("sign")
        if old not in (-1, 1):
            raise CalibError(f"{j} 现在的 sign 还是空的：先用 47.3 核方向定，不能手填")
        if int(old) != int(want):
            todo[j] = (int(old), int(want))
    if not todo:
        return {"ok": True, "changed": {}, "msg": "没有变化"}
    stamp = time.strftime("%Y%m%d_%H%M%S")
    bak = cfgmod.BACKUP_DIR / f"backup_{stamp}_before_sign_manual"
    try:
        bak.mkdir(parents=True, exist_ok=True)
        (bak / "joints.json").write_bytes(path.read_bytes())
    except Exception as exc:  # noqa: BLE001
        raise CalibError(f"改 sign 前备份配置失败：{exc}") from None

    def flip_pair(v):
        if isinstance(v, (list, tuple)) and len(v) == 2:
            try:
                return [round(-float(v[1]), 4), round(-float(v[0]), 4)]
            except (TypeError, ValueError):
                return v
        return v

    now = _now()
    blk = raw.setdefault("calibration", {})
    for j, (old, new) in todo.items():
        cur = joints[j]
        old_off = float(cur.get("offset_deg") or 0.0)
        cur["sign"] = new
        cur["offset_deg"] = round(-old_off, 6)
        for k in ("eeprom_limits_deg", "soft_limits_deg", "safe_limits_deg"):
            if cur.get(k) is not None:
                cur[k] = flip_pair(cur[k])
        rec = blk.get(j)
        if isinstance(rec, dict):
            for k in ("offset_deg", "zero_offset_deg"):
                if rec.get(k) is not None:
                    try:
                        rec[k] = round(-float(rec[k]), 6)
                    except (TypeError, ValueError):
                        pass
            for k in ("eeprom_limits_deg", "soft_limits_deg", "safe_limits_deg"):
                if rec.get(k) is not None:
                    rec[k] = flip_pair(rec[k])
            rec["sign"] = new
            rec["sign_manual_at"] = now
            rec["sign_manual_from"] = old
            rec["sign_manual_note"] = (note or "网页手动改 sign（校准覆盖）")[:300]
            blk[j] = rec
    tmp = path.with_suffix(".json.tmp")
    cfgmod.guard_write(path)
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return {"ok": True, "changed": {j: {"old": o, "new": n} for j, (o, n) in todo.items()},
            "backup": str(bak)}


# =====================================================================
# 小工具
# =====================================================================
def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def _cfg_offset(joint: str) -> float:
    try:
        return float(load_joint_configs()[joint].offset_deg or 0.0)
    except Exception:  # noqa: BLE001
        return 0.0


def _parked_q_of(park: dict) -> list[float] | None:
    """52.2 第 9 条：清空前的“手放”读数（{"q": [...]} 和旧版 {"list": [...]} 都认）。"""
    pq = (park or {}).get("parked_q")
    if isinstance(pq, dict):
        for k in ("q", "list"):
            if isinstance(pq.get(k), (list, tuple)) and len(pq[k]) == 6:
                return [float(v) for v in pq[k]]
        return None
    if isinstance(pq, (list, tuple)) and len(pq) == 6:
        return [float(v) for v in pq]
    return None


def _design_limits(joint: str) -> list[float]:
    """§7 的 EEPROM 那一列（配置里的 eeprom_limits_design_deg；没有就用代码里的上限表）。"""
    try:
        raw = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))
        v = ((raw.get("joints") or {}).get(joint) or {}).get("eeprom_limits_design_deg")
        if v and len(v) == 2:
            return [float(v[0]), float(v[1])]
    except Exception:  # noqa: BLE001
        pass
    cap = float(EEPROM_CAP_DEG[joint])
    return [-cap, cap]


def _sign_votes(m) -> list:
    return [[round(float(v), 3), int(st)] for v, st in zip(m.sign_votes, m.sign_steps)]


def calib_rec() -> dict:
    try:
        raw = json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))
        return dict((raw.get("calibration") or {}).get("_current") or {})
    except Exception:  # noqa: BLE001
        return {}


def _patch_calibration_record(joint: str, **kw) -> None:
    """原子地改 calibration.<关节>（52.1 第 3 条的记录）。每颗独立一块。"""
    _assert_metal_config()
    path = cfgmod.CONFIG_DIR / "joints.json"
    raw = json.loads(path.read_text(encoding="utf-8"))
    blk = raw.setdefault("calibration", {})
    rec = blk.get(joint)
    if not isinstance(rec, dict):
        rec = {}
    rec.update(kw)
    rec["calibrated_by_47_3"] = True
    rec["record_version"] = 1
    blk[joint] = rec
    tmp = path.with_suffix(".json.tmp")
    cfgmod.guard_write(path)      # 54.1 第 10 条：自检不许写真配置
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def write_park_calib_direct(executor, h3_mm: float, h4_mm: float,
                            q: list | None = None) -> dict:
    """52.2 第 7 条：网页“标定搁架”入口的直接实现。

    - q 不给：依次对六颗做零扭矩读一次位置（不使能也能读；真机 uPD 断电也能读），
      读完就失能，**不进位置模式**；
    - 用户输两头长度（H3 那头、H4 那头）；
    - 当场算、判、存（存的东西见 Calib473.park_calib → _write_park：poses.park、
      park_taught、parked_q“手放”、名义接住高度、搁架外形、清掉 contact_j4_z）；
    - --arm old 时拒绝（52.2 第 7 条）。
    """
    _assert_metal_config()
    ex = executor
    if q is None:
        if ex.bus is None:
            raise CalibError("还没连接：先连上（mock 或真机）")
        q = []
        for n in ex.robot.joint_names:
            mm = ex.bus.motors.get(n)
            p = mm.pos_turns(timeout=0.25, retries=2) if mm is not None else None
            if p is None:
                raise CalibError(f"{n} 读不到位置（零扭矩读一次）")
            q.append(float(p) * DEG_PER_MOTOR_TURN)
    res = park_calib_mod.compute_park(q, float(h3_mm), float(h4_mm))
    if not res["verdict"]["ok"]:
        return {"ok": False, "result": res,
                "msg": "搁架标定有一条判据不过：什么都不存\n" + "\n".join(res["verdict"]["lines"])}
    path = Path(cfgmod.CONFIG_DIR) / "park.json"
    base = json.loads(path.read_text(encoding="utf-8"))
    poses = dict(base.get("poses") or {})
    poses["park"] = [round(float(q[0]), 4), round(float(q[1]), 4),
                     round(float(q[2]), 4), 90.0, 0.0, 0.0]
    base["poses"] = poses
    base["park_taught"] = True
    base["park_taught_at"] = _now()
    base["park_taught_source"] = "47.3 第 5 条 e：手放读数（用户把臂放到搁架上）"
    base["park_side"] = -1 if float(q[0]) < 0 else 1
    base["parked_q"] = {"q": [round(float(v), 4) for v in q],
                        "source": "手放（47.3 第 5 条 a）", "ts": _now()}
    base["nominal_contact_j4_z"] = res["seat_j3_axis_z"]
    base["nominal_contact_j4_z_source"] = "47.3 第 5 条 e：用臂标定的接住高度"
    base["contact_j4_z"] = None
    base["contact_j4_z_at"] = ""
    sh = dict(base.get("shelf") or {})
    sh.update({"height": res["top_z"], "center": res["center"],
               "u_floor_z": res["u_floor_z"], "seat_axis_z": res["seat_j3_axis_z"],
               "rotate_deg": res.get("rotate_deg", 0.0),
               "place_lines": {"center_x": res["center"][0],
                               "end_faces_y": [res["y_range_mm"][0], res["y_range_mm"][1]]},
               "_calibrated_47_3": True,
               "_source": "47.3 第 5 条 e：用臂标定（q1…q6 手放读数 + 两头长度）"})
    base["shelf"] = sh
    base["auto_park_disabled"] = False
    base["auto_park_disabled_reason"] = ("47.1 第 2 条 f / 52.3 第 4 条：搁架标定完以后，"
                                         "空闲 10 分钟回零位等待（金属臂）")
    tmp = path.with_suffix(".json.tmp")
    cfgmod.guard_write(path)      # 54.1 第 10 条：自检不许写真配置
    tmp.write_text(json.dumps(base, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    ex.park_cfg = base
    try:
        ex._log_cfg_write("park.json", "parked_q / nominal_contact_j4_z / poses.park",
                          None, poses.get("park"), "47.3 第 5 条 搁架标定")
    except Exception:  # noqa: BLE001
        pass
    return {"ok": True, "result": res, "park": str(path)}



def calibrate_all_mock(j4_has_stop: bool = True) -> dict:
    """52.6 第 1 条：在**临时目录里的配置**上，用 47.3 工具自己的写盘函数生成一份“已标定”。

    只给自检用（自检把 cfgmod.CONFIG_DIR 指向临时目录再调它）。不碰真电机：
    每个关节按 §7 的设计行程造一组记录（sign = +1、offset 0、EEPROM 限位 = §7 和
    行程取较窄、零点日期今天），全部经过 _patch_calibration_record + _patch_drive_fields。

    54.1 第 10 条：这个函数**只在临时目录里能用**——配置目录还是项目里的 `config/`
    （或 `config/metal/`）就直接拒绝，免得自检把真配置弄成“已标定”。
    它写出来的记录不带任何“自检”标记（门槛会因为 `_selfcheck_generated` / “自检”字样
    拒绝），所以临时目录里这份副本是真能过门槛的——54.2 第 12 条要的“真跑”就靠它。
    """
    _assert_metal_config()
    real = (cfgmod.ROOT / "config").resolve()
    try:
        cur = Path(cfgmod.CONFIG_DIR).resolve()
    except Exception:  # noqa: BLE001
        cur = None
    if cur is not None and (cur == real or real in cur.parents):
        raise CalibError(
            f"calibrate_all_mock 只在临时目录里能用（现在指向 {cfgmod.CONFIG_DIR}）。"
            "照 52.6 第 1 条把 config/ 整份复制到临时目录、把 CONFIG_DIR 指过去再调。")
    today = _dt.date.today().isoformat()
    for n in ("J1", "J2", "J3", "J4", "J5", "J6"):
        design = _design_limits(n)
        mech = joint_mech(n, j4_has_stop)
        travel = (2 * mech["design_deg"] if mech["design_deg"] else 350.0)
        lim = limits_from_measure(n, travel, j4_has_stop=j4_has_stop)
        _patch_calibration_record(
            n, sign=1, sign_votes=[[0.0, 1], [15.0, 1]],
            zero_method="中点（两头机械限位）" if mech["design_deg"] else "目测（§2）",
            zero_date=today, zero_midpoint_deg=0.0, zero_offset_deg=0.0,
            zero_eeprom_at=_now(), offset_deg=0.0, offsets="47.3 第 3 条 d（复测两头）",
            offset_at=_now(),
            eeprom_limits_deg=lim["eeprom_deg"], eeprom_turns=list(
                limits_turns(n, lim["eeprom_deg"][0], lim["eeprom_deg"][1], sign=1, offset=0.0)),
            eeprom_readback=list(
                limits_turns(n, lim["eeprom_deg"][0], lim["eeprom_deg"][1], sign=1, offset=0.0)),
            eeprom_written_at=_now(),
            soft_limits_deg=lim["soft_deg"], safe_limits_deg=lim["safe_deg"],
            travel_deg=travel, first_pair={"q_plus": travel / 2, "q_minus": -travel / 2,
                                           "travel_deg": travel, "midpoint_deg": 0.0},
            remeasure={"q_plus_new": travel / 2, "q_minus_new": -travel / 2,
                       "travel_new_deg": travel, "travel_first_deg": travel,
                       "repeat_diff_deg": 0.0, "offset_deg": 0.0, "ok": True,
                       "problems": []})
        patch_joint(n, sign=1, sign_checked=True, offset_deg=0.0,
                    eeprom_limits_deg=[_r2(lim["eeprom_deg"][0]), _r2(lim["eeprom_deg"][1])],
                    soft_limits_deg=[_r2(lim["soft_deg"][0]), _r2(lim["soft_deg"][1])],
                    safe_limits_deg=[_r2(lim["safe_deg"][0]), _r2(lim["safe_deg"][1])],
                    zero_date=today, eeprom_source="52.6 第 1 条：临时目录里的已标定副本")
    st = calibration.status()
    return {"done": st["done"], "missing": st["missing"]}
