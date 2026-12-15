#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五十九节：金属臂新的标定模式（标定页，取代 47.3 的旧工具）。

设计要点（照 59.2 / 59.3）：
- 不做任何自动动作：空闲、搁架上方先抬 J2、围栏、力矩预测、路径碰撞都不管；
  报警码、保持失效、读数异常照开，触发就原地保持。
- 点动只写被点的那一颗；另外五颗的目标不重写。
- 记零、改 sign 只改换算，给电机写命令的数量是 0；执行器里的目标按新换算重算。
- 测限位用电机电流顶设计挡块，挡块外 +10°，5°/s，1 s 内不判碰到。
- 写 EEPROM 前必须“臂在搁架上”且 startup_done 是假。

本模块只用执行器已有的总线（mock 或真机），不自己开 ECB 连接。
"""
from __future__ import annotations

import json
import math
import threading
import time
from pathlib import Path

import numpy as np

from . import calibration
from . import config as cfgmod
from .calib import _disable_checked, limits_turns
from .joints import load_joint_configs
from .sca import (DEG_PER_MOTOR_TURN, MODE_CURRENT, MODE_PROFILE_POSITION,
                  describe_error)

JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
MEASURE_ORDER = ("J5", "J4", "J3", "J2")
DESIGN_TRAVEL = {"J2": 200.0, "J3": 274.0, "J4": 292.0, "J5": 292.0}
# 59.3 第 5 步：目标给到设计挡块再多 10°。
MEASURE_TARGET = {"J2": 110.0, "J3": 147.0, "J4": 156.0, "J5": 156.0}
DESIGN_CAP = {"J1": 140.0, "J2": 95.0, "J3": 132.0, "J4": 140.0,
              "J5": 140.0, "J6": 170.0}
FIXED_LIMITS = {
    "J1": ([140.0, 140.0], [135.0, 135.0], [133.0, 133.0]),
    "J6": ([170.0, 170.0], [165.0, 165.0], [163.0, 163.0]),
}
JOG_MAX_DEG = 30.0
JOG_SPEED = 10.0
MEASURE_SPEED = 5.0
INIT_LIMIT_DEG = 300.0
POLL_S = 0.05
STALL_IGNORE_S = 1.0
STALL_WINDOW_S = 0.3
STALL_DEG = 0.2
ZERO_CHECK_TOL_DEG = 2.0


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def _r(v, n=4):
    return None if v is None else round(float(v), n)


def _pair(v):
    return None if v is None else [round(float(v[0]), 4), round(float(v[1]), 4)]


class Calib59Error(RuntimeError):
    pass


class Calib59:
    def __init__(self, ex):
        self.ex = ex
        self.lock = threading.RLock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._busy = False
        self.moving = False
        self.moving_joint: str | None = None
        self.action = ""
        self.msg = ""
        self._enable_raw: dict[str, float] = {}
        self._zeroed: set[str] = set()
        self._tested: set[str] = set()
        self._last_hold_at = 0.0
        self._zero_scene_key = None
        self._zero_scene = None
        self._zero_check_results: dict | None = None
        self.measure_job: dict | None = None
        self.idle_reminder = False
        self._load_block_into_memory()

    # ------------------------------------------------------------ 配置
    def _raw(self) -> dict:
        return json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))

    def _block(self, raw: dict | None = None) -> dict:
        raw = raw if raw is not None else self._raw()
        blk = (raw.get("calibration") or {}).get("m59")
        return dict(blk) if isinstance(blk, dict) else {}

    def _load_block_into_memory(self) -> None:
        try:
            b = self._block()
            self._zeroed = set(b.get("zeroed") or [])
            self._tested = set(b.get("direction_tested") or [])
        except Exception:  # noqa: BLE001
            pass

    def _backup(self, tag: str) -> Path | None:
        try:
            path = cfgmod.CONFIG_DIR / "joints.json"
            stamp = time.strftime("%Y%m%d_%H%M%S")
            bak = cfgmod.BACKUP_DIR / f"backup_{stamp}_before_{tag}"
            bak.mkdir(parents=True, exist_ok=True)
            (bak / "joints.json").write_bytes(path.read_bytes())
            return bak
        except Exception:  # noqa: BLE001
            return None

    def _save(self, raw: dict, what: str = "59 标定") -> None:
        path = cfgmod.CONFIG_DIR / "joints.json"
        tmp = path.with_suffix(".json.tmp")
        cfgmod.guard_write(path)
        tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        tmp.replace(path)
        try:
            self.ex._log_cfg_write("joints.json", what, None, None, "59 标定模式")
        except Exception:  # noqa: BLE001
            pass
        self._apply_live()

    def _apply_live(self) -> None:
        """标定模式改配置当场生效，不要求重连（重连会失能，臂会倒）。"""
        new_cfg = load_joint_configs()
        self.ex.joint_cfg = new_cfg
        self.ex.limits = (
            [new_cfg[n].safe_limits_deg[0] for n in self.ex.robot.joint_names],
            [new_cfg[n].safe_limits_deg[1] for n in self.ex.robot.joint_names],
        )
        if self.ex.bus is not None:
            self.ex.bus.cfg = new_cfg
        try:
            self.ex.preview_bus.cfg = new_cfg
        except Exception:  # noqa: BLE001
            pass
        # Motion 的 limits 是 np 数组；正常运动时用得到。
        lim_pair = (np.asarray(self.ex.limits[0], float),
                    np.asarray(self.ex.limits[1], float))
        for m in (self.ex.motion, self.ex.preview_motion):
            if m is not None:
                try:
                    m.limits = lim_pair
                except Exception:  # noqa: BLE001
                    pass
        self.ex.config_version = cfgmod.config_version()
        self.ex.config_info = cfgmod.config_versions()
        self.ex.config_stale = False
        self.ex.config_stale_msg = ""
        try:
            self.ex._cfg_sha_last = self.ex._cfg_sha_snapshot()
        except Exception:  # noqa: BLE001
            pass
        try:
            self.ex.calib_gate_cache = calibration.status()
        except Exception:  # noqa: BLE001
            pass

    def _validate_calib_on(self) -> None:
        if not calibration.metal():
            raise Calib59Error("标定模式只给金属臂用")
        if self.ex.bus is None:
            raise Calib59Error("还没连接（mock 也行）")
        if getattr(self.ex, "hold_failure", None):
            raise Calib59Error("保持失效还在：先按提示扶住/处理，不能继续标定动作")
        if self.ex.is_busy():
            raise Calib59Error("正在运动/停机/预演，先停")
        if getattr(self.ex, "drag_active", False):
            raise Calib59Error("零扭矩拖动中")

    def _require_active(self) -> dict:
        b = self._block()
        if not b.get("active"):
            raise Calib59Error("还没开始标定：先点“开始标定”（第 0 步）")
        if not calibration.metal():
            raise Calib59Error("标定模式只给金属臂用")
        return b

    def active(self) -> bool:
        try:
            return bool(self._block().get("active"))
        except Exception:  # noqa: BLE001
            return False

    # ------------------------------------------------------------ 状态
    def snapshot(self) -> dict:
        try:
            raw = self._raw()
            b = self._block(raw)
            cfg = load_joint_configs()
        except Exception as exc:  # noqa: BLE001
            return {"active": False, "msg": f"读配置失败：{exc}"}
        zero_scene = None
        try:
            if b.get("active"):
                key = (self.ex.tcp_preset, self.ex.yaw_deg)
                if self._zero_scene_key != key:
                    self._zero_scene = self.ex.fence.scene([0.0] * 6,
                                                           self.ex.tcp_preset,
                                                           self.ex.yaw_deg)
                    self._zero_scene_key = key
                zero_scene = self._zero_scene
        except Exception:  # noqa: BLE001
            zero_scene = None
        markers = self._markers() if b.get("active") else None
        return {
            "active": bool(b.get("active")),
            "enabled": bool(getattr(self.ex.bus, "startup_done", False))
                       if self.ex.bus is not None else False,
            "step": int(b.get("step") or 0),
            "busy": bool(self._busy or self.moving),
            "moving": bool(self.moving),
            "moving_joint": self.moving_joint,
            "action": self.action,
            "measure_job": self.measure_job,
            "msg": self.msg or str(b.get("msg") or ""),
            "started_at": b.get("started_at") or "",
            "j2_6a": bool(b.get("j2_6a")),
            "signs": {n: cfg[n].sign for n in JOINTS},
            "signs_checked": {n: bool(b.get("sign_checked", {}).get(n))
                              for n in JOINTS},
            "signs_confirmed": bool(b.get("signs_confirmed")),
            "zeroed": {n: bool(b.get("zeroed", {}).get(n) or n in self._zeroed)
                       for n in JOINTS},
            "direction_tested": {n: bool(b.get("direction_tested", {}).get(n)
                                          or n in self._tested)
                                 for n in JOINTS},
            "snapshot_params": b.get("snapshot") or {},
            "measurements": b.get("measurements") or {},
            "limits": b.get("limits") or {},
            "results_warnings": b.get("results_warnings") or [],
            "park_result": b.get("park_result") or None,
            "park_warnings": b.get("park_warnings") or [],
            "zero_check": b.get("zero_check") or self._zero_check_results,
            "done_at": b.get("done_at") or "",
            "idle_reminder": bool(self.idle_reminder),
            "idle_limit_s": float(getattr(self.ex, "idle_park_s", 600.0) or 600.0),
            "zero_scene": zero_scene,
            "markers": markers,
            "limits_deg": {n: (None if cfg[n].eeprom_limits_deg is None
                               else list(cfg[n].eeprom_limits_deg)) for n in JOINTS},
            "soft_limits_deg": {n: list(cfg[n].soft_limits_deg) for n in JOINTS},
            "safe_limits_deg": {n: list(cfg[n].safe_limits_deg) for n in JOINTS},
        }

    def _markers(self) -> dict | None:
        """3D 法兰标记：q6=0 时朝上的那条线；实际姿态和全零姿态各一条。"""
        try:
            robot = self.ex.robot
            q = self.ex.cache.get("q") if self.ex.cache else None
            R0 = np.asarray(robot.flange([0.0] * 6))[:3, :3]
            p00 = np.asarray(robot.flange([0.0] * 6))[:3, 3]
            local_up = R0.T @ np.array([0.0, 0.0, 1.0])
            out = {"zero": [p00.tolist(), (p00 + 40.0 * np.array([0.0, 0.0, 1.0])).tolist()]}
            if q is not None and all(v is not None for v in q):
                F = np.asarray(robot.flange(q))
                p0 = F[:3, 3]
                out["actual"] = [p0.tolist(), (p0 + 40.0 * (F[:3, :3] @ local_up)).tolist()]
            return out
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ 读数/小工具
    def _motors(self):
        if self.ex.bus is None:
            raise Calib59Error("还没连接")
        return self.ex.bus.motors

    def _cfg(self):
        return self.ex.bus.cfg if self.ex.bus is not None else self.ex.joint_cfg

    def _read_raw(self, name: str) -> float | None:
        try:
            if getattr(self.ex.bus, "is_mock", False):
                try:
                    self.ex.bus._tick()
                except Exception:  # noqa: BLE001
                    pass
            return self._motors()[name].pos_turns(timeout=0.2, retries=2)
        except Exception:  # noqa: BLE001
            return None

    def _q_of(self, name: str, raw: float | None = None) -> float | None:
        if raw is None:
            raw = self._read_raw(name)
        if raw is None:
            return None
        try:
            return float(self._cfg()[name].out_deg(raw))
        except Exception:  # noqa: BLE001
            return None

    def _read_q_all(self) -> dict[str, float | None]:
        return {n: self._q_of(n) for n in JOINTS}

    def _read_raw_all(self) -> dict[str, float | None]:
        return {n: self._read_raw(n) for n in JOINTS}

    def _enable_zero(self, name: str) -> tuple[bool, str]:
        m = self._motors()[name]
        try:
            pw = m.power(timeout=0.1, retries=1)
        except Exception:  # noqa: BLE001
            pw = None
        if pw == 1:
            return True, ""
        try:
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
            if not m.enable():
                _disable_checked(m, name)
                return False, f"{name} 使能无应答"
            m.set_mode(MODE_CURRENT)
            m.set_current_a(0.0)
            time.sleep(0.15)
            mode = m.mode()
            err = m.error()
            cur = m.current_a()
            if mode != MODE_CURRENT:
                _disable_checked(m, name)
                return False, f"{name} 零扭矩后模式={mode}，不是电流模式"
            if err:
                _disable_checked(m, name)
                return False, f"{name} 报警 0x{int(err):04X} {describe_error(int(err))}"
            if cur is None or abs(float(cur)) > 0.3:
                _disable_checked(m, name)
                return False, f"{name} 零扭矩电流回读 {cur}"
            return True, ""
        except Exception as exc:  # noqa: BLE001
            try:
                _disable_checked(m, name)
            except Exception:  # noqa: BLE001
                pass
            return False, f"{name} 零扭矩使能失败：{exc}"

    def _disable(self, name: str) -> tuple[bool, str]:
        try:
            return _disable_checked(self._motors()[name], name)
        except Exception as exc:  # noqa: BLE001
            return False, f"{name} 失能失败：{exc}"

    def _read_q_zero(self, name: str) -> float:
        """59.3 第 8/9 步：零扭矩读一颗 q（电流模式 0 A，读完失能）。

        55.5 第 3 条：失能的电机可能不回 0x2B，所以不拿“读不到电源”当还使能着；
        直接切电流 0 A、使能、读、失能。臂在搁架上，这一步不会掉。
        """
        if getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("读位置前要先全部失能、放到搁架上")
        ok, why = self._enable_zero(name)
        if not ok:
            raise Calib59Error(why)
        try:
            raw = self._motors()[name].pos_turns(timeout=0.25, retries=3)
            if raw is None:
                raise Calib59Error(f"{name} 零扭矩读不到位置")
            q = float(self._cfg()[name].out_deg(raw))
        finally:
            ok_off, why_off = self._disable(name)
        if not ok_off:
            raise Calib59Error(f"{name} 读完失能没确认：{why_off}")
        return q

    def _set_profile(self, name: str, speed_deg_s: float) -> None:
        if self.ex.bus is None or getattr(self.ex.bus, "is_mock", False):
            return
        try:
            self._motors()[name].set_profile_out(
                float(speed_deg_s), float(speed_deg_s) / 0.2,
                -float(speed_deg_s) / 0.2)
        except Exception:  # noqa: BLE001
            pass

    def _write_target_raw(self, name: str, raw_turns: float) -> None:
        self._motors()[name].set_target_turns(float(raw_turns))
        cfg = self._cfg()[name]
        try:
            q = float(cfg.out_deg(float(raw_turns)))
            if self.ex.bus is not None:
                self.ex.bus._targets[name] = q
        except Exception:  # noqa: BLE001
            pass

    def _hold_all_now(self) -> None:
        """保护触发/按停：全部目标改成当前位置，不失能。"""
        for n in JOINTS:
            try:
                m = self._motors()[n]
                raw = m.pos_turns(timeout=0.15, retries=2)
                if raw is None:
                    continue
                m.set_target_turns(raw)
                q = self._q_of(n, raw)
                if self.ex.bus is not None and q is not None:
                    self.ex.bus._targets[n] = q
                    try:
                        self.ex.bus.target[n] = q     # mock
                    except Exception:  # noqa: BLE001
                        pass
            except Exception:  # noqa: BLE001
                continue
        self._last_hold_at = time.monotonic()

    def _stamp_msg(self, text: str) -> None:
        self.msg = text
        try:
            self.ex.msg = text
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ 第 0 步
    def start(self, j2_6a: bool = False) -> dict:
        self._validate_calib_on()
        bus = self.ex.bus
        if getattr(bus, "startup_done", False):
            raise Calib59Error("臂还在使能保持里：先把六颗全部失能，放到搁架上再开始")
        # 有任一颗明确使能着就拒绝
        on = []
        for n in JOINTS:
            try:
                pw = bus.motors[n].power(timeout=0.1, retries=1)
            except Exception:  # noqa: BLE001
                pw = None
            if pw == 1:
                on.append(n)
        if on:
            raise Calib59Error("这些关节还使能着：" + "、".join(on)
                               + "：先全部失能、放到搁架上再开始")
        with self.lock:
            if self._busy or self.moving:
                raise Calib59Error("标定正在忙，先等或按停")
            self._busy = True
            self.action = "start"
            self._stop.clear()
        try:
            self._backup("59_start")
            raw = self._raw()
            blk = raw.setdefault("calibration", {})
            # 旧 47.3 记录去掉，避免和新门槛混着
            for n in JOINTS:
                blk.pop(n, None)
            m59 = dict(blk.get("m59") or {})
            m59.update({"active": True, "started_at": _now(), "step": 0,
                        "j2_6a": bool(j2_6a), "measurements": {},
                        "limits": {}, "zeroed": {}, "direction_tested": {},
                        "signs_confirmed": False, "results_warnings": [],
                        "park_result": None, "park_warnings": []})
            m59.pop("done_at", None)
            blk["m59"] = m59
            blk["state"] = "calibrating"
            # 初始 sign 为空时按 +1 开始（第 4 步对方向时再改）
            for n in JOINTS:
                j = raw["joints"][n]
                if j.get("sign") not in (-1, 1):
                    j["sign"] = 1
                if j.get("offset_deg") is None:
                    j["offset_deg"] = 0.0
            self._save(raw, "59 开始标定")
            self._zeroed = set()
            self._tested = set()
            self.msg = "开始标定：零扭矩逐颗读参数、写 EEPROM 限位（当前读数 ±300°）"
            snaps: dict[str, dict] = {}
            rows = []
            for n in JOINTS:
                ok, why = self._enable_zero(n)
                if not ok:
                    raise Calib59Error(why)
                try:
                    m = self._motors()[n]
                    c = self._cfg()[n]
                    rawpos = m.pos_turns(timeout=0.25, retries=3)
                    if rawpos is None:
                        raise Calib59Error(f"{n} 读不到位置")
                    q_now = float(c.out_deg(rawpos))
                    old_lim = m.pos_limits_turns()
                    old_cur = m.current_limit_a()
                    old_spd = m.speed_limit_rpm()
                    volt = None
                    batt = None
                    try:
                        volt = m.voltage_v()
                    except Exception:  # noqa: BLE001
                        pass
                    try:
                        batt = m.battery_v()
                    except Exception:  # noqa: BLE001
                        pass
                    lo, hi = q_now - INIT_LIMIT_DEG, q_now + INIT_LIMIT_DEG
                    lo_t, hi_t = limits_turns(n, lo, hi, sign=int(c.sign),
                                              offset=float(c.offset_deg or 0.0))
                    m.set_pos_limits_turns(lo_t, hi_t)
                    cur_now = old_cur
                    if n == "J2" and j2_6a:
                        m.set_current_limit_a(6.0)
                        time.sleep(0.05)
                        cur_now = m.current_limit_a()
                    m.save()
                    time.sleep(0.3)
                    lim2 = m.pos_limits_turns()
                    if lim2 is None or abs(lim2[0] - lo_t) > 0.01 or abs(lim2[1] - hi_t) > 0.01:
                        raise Calib59Error(f"{n} 限位回读不符：写 {lo_t:.4f}..{hi_t:.4f}，读到 {lim2}")
                    if n == "J2" and j2_6a and (cur_now is None or abs(cur_now - 6.0) > 0.1):
                        raise Calib59Error(f"J2 限流回读 {cur_now}，不是 6 A")
                    snaps[n] = {
                        "id": c.id, "sn": c.sn4, "sign": int(c.sign),
                        "offset_deg": float(c.offset_deg or 0.0),
                        "raw_turns": _r(rawpos, 6), "q_deg": _r(q_now, 4),
                        "eeprom_limits_before_turns": None if old_lim is None else _pair(old_lim),
                        "eeprom_limits_written_deg": [round(lo, 3), round(hi, 3)],
                        "eeprom_limits_readback_turns": _pair(lim2),
                        "current_limit_before_a": _r(old_cur, 3),
                        "current_limit_readback_a": _r(cur_now, 3),
                        "speed_limit_rpm": _r(old_spd, 2),
                        "voltage_v": _r(volt, 2), "battery_v": _r(batt, 2),
                        "written_at": _now(),
                    }
                    rows.append({"joint": n, "q": _r(q_now, 2),
                                 "eeprom": [round(lo, 2), round(hi, 2)],
                                 "current_a": _r(cur_now, 3)})
                    # 配置里那份临时 EEPROM 限位也跟着写，启动序列才核得上
                    raw["joints"][n]["eeprom_limits_deg"] = [round(lo, 3), round(hi, 3)]
                    blk = raw.setdefault("calibration", {})
                    m59 = dict(blk.get("m59") or {})
                    m59["snapshot"] = {**dict(m59.get("snapshot") or {}), n: snaps[n]}
                    m59["step"] = 0
                    m59["prepared_at"] = _now()
                    blk["m59"] = m59
                    self._save(raw, f"59 第 0 步 {n} EEPROM 限位")
                finally:
                    self._disable(n)
            self.msg = "第 0 步完成：参数快照已存，六颗 EEPROM 限位 = 当前读数 ±300°，已失能"
            return {"ok": True, "rows": rows, "snapshot": snaps,
                    "calib59": self.snapshot()}
        except Exception as exc:
            self.msg = f"第 0 步失败：{exc}"
            raise
        finally:
            with self.lock:
                self._busy = False
                self.action = ""

    # ------------------------------------------------------------ 第 1 步之后
    def note_enabled(self) -> None:
        """使能启动序列成功以后：记下每颗的原始位置，供 ±30° 范围使用。"""
        try:
            if getattr(self.ex.bus, "is_mock", False):
                self.ex.bus.calibration_mode = True
        except Exception:  # noqa: BLE001
            pass
        raws = self._read_raw_all()
        self._enable_raw = {n: v for n, v in raws.items() if v is not None}
        self._tested = set()
        self._zeroed = set(self._block().get("zeroed") or [])

    def _base_q(self, name: str) -> float | None:
        if name in self._zeroed or self._block().get("zeroed", {}).get(name):
            return 0.0
        raw = self._enable_raw.get(name)
        if raw is None:
            return self._q_of(name)
        try:
            return float(self._cfg()[name].out_deg(raw))
        except Exception:  # noqa: BLE001
            return None

    # ------------------------------------------------------------ 第 3/4 步：点动
    def jog(self, joint: str, delta: float | None = None,
            target: float | None = None) -> dict:
        self._validate_calib_on()
        self._require_active()
        if self._busy or self.moving:
            raise Calib59Error("正在忙（点动/测限位），先等或按停")
        if not getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("臂还没使能保持：先做第 1 步")
        n = str(joint or "").upper()
        if n not in JOINTS:
            raise Calib59Error(f"未知关节 {n}")
        q0 = self._q_of(n)
        if q0 is None:
            raise Calib59Error(f"{n} 读不到位置")
        base = self._base_q(n)
        if base is None:
            base = q0
        if target is not None:
            qt = float(target)
        else:
            if delta is None:
                raise Calib59Error("点动要给 delta 或 target")
            qt = q0 + float(delta)
        if qt < base - JOG_MAX_DEG - 1e-9 or qt > base + JOG_MAX_DEG + 1e-9:
            qt = max(base - JOG_MAX_DEG, min(base + JOG_MAX_DEG, qt))
            self._stamp_msg(f"{n} 标定点动最多离开基准 ±{JOG_MAX_DEG:g}°，已限制到 {qt:.2f}°")
        if abs(qt - q0) < 1e-6:
            return {"ok": True, "msg": "目标没变", "calib59": self.snapshot()}
        # 只给这一颗写目标；另外五颗一个写命令都不发
        self._set_profile(n, JOG_SPEED)
        raw_t = self._cfg()[n].turns(qt)
        starts = self._read_q_all()
        self._stop.clear()
        with self.lock:
            self.moving = True
            self.moving_joint = n
            self.action = "jog"
        self._write_target_raw(n, raw_t)
        if abs(float(qt - q0)) >= 10.0 - 1e-6:
            self._tested.add(n)
            try:
                self._save_tested()
            except Exception:  # noqa: BLE001
                pass
        th = threading.Thread(target=self._watch_jog,
                              args=(n, qt, float(q0), starts), daemon=True)
        th.start()
        return {"ok": True, "moving": True, "joint": n, "target": qt,
                "calib59": self.snapshot()}

    def _save_tested(self) -> None:
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m["direction_tested"] = {n: (n in self._tested) for n in JOINTS}
        blk["m59"] = m
        self._save(raw, "59 方向点动记录")

    def _watch_jog(self, n: str, qt: float, q0: float, starts: dict) -> None:
        t0 = time.monotonic()
        timeout = abs(qt - q0) / max(JOG_SPEED, 1.0) + 2.5
        try:
            while True:
                if self._stop.is_set():
                    return
                qs = self._read_q_all()
                qn = qs.get(n)
                try:
                    err = self._motors()[n].error()
                except Exception:  # noqa: BLE001
                    err = 0
                if err:
                    self._hold_all_now()
                    self._stamp_msg(f"{n} 报警 0x{int(err):04X} {describe_error(int(err))}，已全部原地保持")
                    return
                if qn is not None and abs(qn - qt) <= 0.3:
                    return
                for other, start in starts.items():
                    if other == n or start is None or qs.get(other) is None:
                        continue
                    if abs(float(qs[other]) - float(start)) > 2.0:
                        self._hold_all_now()
                        self._stamp_msg(
                            f"点动中 {other} 动了 {abs(float(qs[other]) - float(start)):.1f}°，"
                            "已全部原地保持")
                        return
                if time.monotonic() - t0 >= timeout:
                    if qn is not None and abs(qn - qt) > 2.0:
                        self._stamp_msg(f"{n} 没走到，差 {abs(qn - qt):.2f}°")
                    return
                time.sleep(POLL_S)
        finally:
            with self.lock:
                self.moving = False
                self.moving_joint = None
                self.action = ""
        self._tested.add(n)

    # ------------------------------------------------------------ 记零 / 改 sign
    def _capture_q_raw(self) -> tuple[dict, dict]:
        """只读：当前位置/目标的原始单位。用来保证改配置不改电机目标。"""
        oldcfg = self._cfg()
        pos = {}
        tgt = {}
        for n in JOINTS:
            m = self._motors()[n]
            try:
                pos[n] = m.pos_turns(timeout=0.2, retries=2)
            except Exception:  # noqa: BLE001
                pos[n] = None
            q = None
            try:
                q = (self.ex.bus._targets or {}).get(n)
            except Exception:  # noqa: BLE001
                q = None
            if q is not None:
                try:
                    tgt[n] = oldcfg[n].turns(float(q))
                except Exception:  # noqa: BLE001
                    tgt[n] = None
            else:
                tgt[n] = None
        return pos, tgt

    def _apply_raw_after_cfg(self, pos: dict, tgt: dict) -> None:
        """改完配置后，用新换算把 mock 的 q/目标、执行器的目标重算；不给电机写命令。"""
        cfg = self._cfg()
        bus = self.ex.bus
        for n in JOINTS:
            raw = pos.get(n)
            if raw is not None and getattr(bus, "is_mock", False):
                try:
                    bus.q[n] = float(cfg[n].out_deg(raw))
                except Exception:  # noqa: BLE001
                    pass
            rt = tgt.get(n)
            if rt is not None:
                try:
                    qn = float(cfg[n].out_deg(rt))
                    bus._targets[n] = qn
                    if getattr(bus, "is_mock", False):
                        bus.target[n] = qn
                except Exception:  # noqa: BLE001
                    pass
        self._stop.clear()

    def _monitor_after_config(self, n: str, raw0: float | None, q0: float | None) -> None:
        """改完 1 s 内这颗动了 >1°：全部原地保持，提示（只读，不写，除非触发）。"""
        def run():
            time.sleep(1.0)
            try:
                if self._stop.is_set():
                    return
                raw1 = self._read_raw(n)
                q1 = self._q_of(n, raw1)
                if q1 is not None and q0 is not None and raw0 is not None:
                    # 物理位置用原始单位比较（sign 改了也不会把方向算反）
                    moved = abs(float(raw1) - float(raw0)) * DEG_PER_MOTOR_TURN
                    if moved > 1.0:
                        self._hold_all_now()
                        self._stamp_msg(
                            f"{n} 改完 1 s 内动了 {moved:.2f}°（>1°），已全部原地保持")
            except Exception:  # noqa: BLE001
                pass
        threading.Thread(target=run, daemon=True).start()

    def record_zero(self, joint: str) -> dict:
        self._validate_calib_on()
        self._require_active()
        if self._busy or self.moving:
            raise Calib59Error("正在忙（点动/测限位），先等或按停")
        if not getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("臂还没使能保持：先做第 1 步")
        n = str(joint or "").upper()
        if n not in JOINTS:
            raise Calib59Error(f"未知关节 {n}")
        raw0 = self._read_raw(n)
        if raw0 is None:
            raise Calib59Error(f"{n} 读不到位置")
        pos, tgt = self._capture_q_raw()
        raw = self._raw()
        j = raw["joints"][n]
        sign = int(j.get("sign") or 1)
        off = sign * float(raw0) * DEG_PER_MOTOR_TURN
        j["offset_deg"] = round(off, 6)
        j["zero_date"] = time.strftime("%Y-%m-%d")
        j["sign_checked"] = True
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m.setdefault("zeroed", {})[n] = True
        z = dict(m.get("zero") or {})
        z[n] = {"raw_deg": round(float(raw0) * DEG_PER_MOTOR_TURN, 4),
                "sign": sign, "offset_deg": round(off, 6), "at": _now()}
        m["zero"] = z
        m["step"] = max(int(m.get("step") or 0), 3)
        blk["m59"] = m
        self._zeroed.add(n)
        self._save(raw, f"59 记零 {n}")
        self._apply_raw_after_cfg(pos, tgt)
        q0 = 0.0
        self._monitor_after_config(n, raw0, q0)
        self.msg = f"{n} 已记零：offset={off:+.3f}°（电机 Homing 没动、没写任何电机命令）"
        return {"ok": True, "msg": self.msg, "calib59": self.snapshot()}

    def set_sign(self, joint: str, sign: int, note: str = "") -> dict:
        self._validate_calib_on()
        self._require_active()
        if self._busy or self.moving:
            raise Calib59Error("正在忙（点动/测限位），先等或按停")
        n = str(joint or "").upper()
        if n not in JOINTS:
            raise Calib59Error(f"未知关节 {n}")
        if int(sign) not in (-1, 1):
            raise Calib59Error("sign 只能是 +1 或 −1")
        raw = self._raw()
        j = raw["joints"][n]
        old = j.get("sign")
        if old not in (-1, 1):
            raise Calib59Error(f"{n} 现在还没有 sign：先将就按 +1 开始，再改")
        if int(old) == int(sign):
            return {"ok": True, "msg": "sign 没变", "calib59": self.snapshot()}
        self._backup("59_sign")
        pos, tgt = self._capture_q_raw()
        j["sign"] = int(sign)
        j["offset_deg"] = round(-float(j.get("offset_deg") or 0.0), 6)
        def flip(v):
            if isinstance(v, (list, tuple)) and len(v) == 2:
                return [round(-float(v[1]), 4), round(-float(v[0]), 4)]
            return v
        for k in ("eeprom_limits_deg", "soft_limits_deg", "safe_limits_deg"):
            if j.get(k) is not None:
                j[k] = flip(j[k])
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m.setdefault("sign_checked", {})[n] = False
        m.setdefault("direction_tested", {})[n] = False
        m["signs_confirmed"] = False
        try:
            lims = dict(m.get("limits") or {})
            if isinstance(lims.get(n), dict):
                row = dict(lims[n])
                for k in ("eeprom", "soft", "safe"):
                    if row.get(k) is not None:
                        row[k] = flip(row[k])
                lims[n] = row
                m["limits"] = lims
        except Exception:  # noqa: BLE001
            pass
        hist = list(m.get("sign_changes") or [])
        hist.append({"joint": n, "from": old, "to": int(sign), "at": _now()})
        m["sign_changes"] = hist[-30:]
        blk["m59"] = m
        self._save(raw, f"59 改 sign {n}")
        self._apply_raw_after_cfg(pos, tgt)
        self._tested.discard(n)
        raw0 = pos.get(n)
        q0 = self._q_of(n, raw0)
        self._monitor_after_config(n, raw0, q0)
        self.msg = f"{n} sign 改为 {int(sign):+d}（offset/三层限位一起翻，没给电机写命令）"
        return {"ok": True, "msg": self.msg, "calib59": self.snapshot()}

    def confirm_signs(self) -> dict:
        self._require_active()
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m["signs_confirmed"] = True
        m["signs_confirmed_at"] = _now()
        m["step"] = max(int(m.get("step") or 0), 4)
        # 六颗都已经方向确认（页面按钮）；记录下所有 sign
        m["signs_checked"] = {n: True for n in JOINTS}
        blk["m59"] = m
        self._save(raw, "59 方向都对了")
        self.msg = "方向都对了，下一步测限位"
        return {"ok": True, "msg": self.msg, "calib59": self.snapshot()}

    # ------------------------------------------------------------ 第 5 步：测限位
    def measure(self, joint: str) -> dict:
        self._validate_calib_on()
        self._require_active()
        if self._busy or self.moving:
            raise Calib59Error("正在忙（点动/测限位），先等或按停")
        if not getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("臂还没使能保持：先做第 1 步")
        n = str(joint or "").upper()
        if n not in MEASURE_ORDER:
            raise Calib59Error("只测 J5、J4、J3、J2；J1、J6 不测")
        b = self._block()
        if not b.get("signs_confirmed"):
            raise Calib59Error("先把第 4 步“方向都对了”点过，再测限位")
        self._stop.clear()
        with self.lock:
            self._busy = True
            self.moving = True
            self.moving_joint = n
            self.action = "measure"
            self.measure_job = {"joint": n, "phase": "start", "msg": "准备测限位"}
        self.msg = f"开始测 {n} 限位（5°/s，先正后负）"
        th = threading.Thread(target=self._measure_worker, args=(n,), daemon=True)
        self._thread = th
        th.start()
        return {"ok": True, "started": True, "joint": n, "calib59": self.snapshot()}

    def _measure_worker(self, n: str) -> None:
        res: dict = {"plus": None, "minus": None, "no_contact": []}
        try:
            for direction in (1, -1):
                label = "plus" if direction > 0 else "minus"
                if self._stop.is_set():
                    raise Calib59Error("已按停")
                if n == "J2":
                    # J2 往正走时 J3 先到 −90°，往负走时先到 +90°
                    j3q = -90.0 if direction > 0 else 90.0
                    self._measure_job_phase(n, f"先把 J3 转到 {j3q:+.0f}°")
                    ok = self._move_measure("J3", j3q, self._stop)
                    if not ok:
                        raise Calib59Error("J3 预定位没走到/已按停")
                target = direction * float(MEASURE_TARGET[n])
                self._measure_job_phase(n, f"往{'正' if direction > 0 else '负'}方向测 {target:+.0f}°")
                got = self._move_measure(n, target, self._stop, detect_stall=True)
                if got.get("stopped"):
                    raise Calib59Error(got.get("reason") or "已按停")
                if got.get("contact"):
                    ang = got.get("angle")
                    cur = got.get("current")
                    res[label] = {"angle": _r(ang, 3), "current": _r(cur, 3)}
                    self._hold_all_now()
                    # 退回 5°
                    back = float(ang) - direction * 5.0
                    self._measure_job_phase(n, f"碰到 {ang:.2f}°，退回 5°")
                    self._move_measure(n, back, self._stop)
                else:
                    self._hold_all_now()
                    res["no_contact"].append(label)
                    label_cn = "正" if direction > 0 else "负"
                    self._stamp_msg(
                        f"{n} 没碰到挡块（往{label_cn}方向），看一下挡块；这一头不记")
                    break
            # 两端都有记录才回 0；J2 把 J3 一起回 0
            if res.get("plus") is not None and res.get("minus") is not None:
                if n == "J2":
                    self._move_measure("J3", 0.0, self._stop)
                self._move_measure(n, 0.0, self._stop)
            # 写结果
            self._store_measure(n, res)
        except Exception as exc:  # noqa: BLE001
            self._stamp_msg(f"{n} 测限位失败/中断：{exc}")
            try:
                self._hold_all_now()
            except Exception:  # noqa: BLE001
                pass
        finally:
            with self.lock:
                self._busy = False
                self.moving = False
                self.moving_joint = None
                self.action = ""
                job = dict(self.measure_job or {})
                job.update({"phase": "done", "msg": self.msg})
                self.measure_job = job

    def _measure_job_phase(self, n: str, text: str) -> None:
        with self.lock:
            job = dict(self.measure_job or {})
            job.update({"phase": text, "msg": f"{n}: {text}"})
            self.measure_job = job
        self.msg = f"测 {n} 限位：{text}"

    def _move_measure(self, n: str, target_q: float,
                      stop: threading.Event, detect_stall: bool = False) -> dict:
        """以 5°/s 走一颗到目标；detect_stall 时 1 s 后连续 0.3 s 几乎不动算碰到。"""
        q0 = self._q_of(n)
        if q0 is None:
            return {"stopped": True, "reason": f"{n} 读不到位置"}
        self._set_profile(n, MEASURE_SPEED)
        raw_t = self._cfg()[n].turns(target_q)
        self._write_target_raw(n, raw_t)
        t0 = time.monotonic()
        hist: list[tuple[float, float]] = []
        timeout = abs(target_q - q0) / max(MEASURE_SPEED, 1.0) + 3.0
        while True:
            if stop.is_set() or self._stop.is_set():
                return {"stopped": True, "reason": "已按停"}
            q = self._q_of(n)
            now = time.monotonic()
            try:
                err = self._motors()[n].error()
            except Exception:  # noqa: BLE001
                err = 0
            if err:
                self._hold_all_now()
                return {"stopped": True,
                        "reason": f"{n} 报警 0x{int(err):04X} {describe_error(int(err))}"}
            if q is None:
                time.sleep(POLL_S)
                continue
            if abs(q - target_q) <= 0.15:
                return {"contact": False, "angle": q, "current": None}
            if detect_stall and now - t0 >= STALL_IGNORE_S:
                hist.append((now, float(q)))
                while hist and now - hist[0][0] > STALL_WINDOW_S:
                    hist.pop(0)
                if now - t0 >= STALL_IGNORE_S + STALL_WINDOW_S and len(hist) >= 2:
                    vals = [v for _, v in hist]
                    if max(vals) - min(vals) < STALL_DEG:
                        try:
                            cur = self._motors()[n].current_a()
                        except Exception:  # noqa: BLE001
                            cur = None
                        self._hold_all_now()
                        return {"contact": True, "angle": q, "current": cur}
            if now - t0 >= timeout:
                return {"stopped": True, "reason": f"{n} 走到 {q:.2f}° 超时"}
            time.sleep(POLL_S)

    def _store_measure(self, n: str, res: dict) -> None:
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        meas = dict(m.get("measurements") or {})
        plus = res.get("plus")
        minus = res.get("minus")
        entry = {}
        if plus: entry["plus"] = plus
        if minus: entry["minus"] = minus
        if res.get("no_contact"):
            entry["no_contact"] = list(res["no_contact"])
        if plus and minus:
            entry["travel"] = round(float(plus["angle"]) - float(minus["angle"]), 3)
        meas[n] = entry
        m["measurements"] = meas
        try:
            calc = self.compute_limits(meas, overlay_saved=False)
            m["limits"] = calc["limits"]
            m["results_warnings"] = calc["warnings"]
        except Exception:  # noqa: BLE001
            pass
        m["step"] = max(int(m.get("step") or 0), 5)
        blk["m59"] = m
        self._save(raw, f"59 测限位 {n}")
        if not res.get("no_contact"):
            self._stamp_msg(f"{n} 测限位完成")

    # ------------------------------------------------------------ 第 6 步：结果/三层限位
    def compute_limits(self, measurements: dict | None = None,
                       overlay_saved: bool = True) -> dict:
        m = self._block()
        meas = measurements if measurements is not None else (m.get("measurements") or {})
        out: dict[str, dict] = {}
        warnings: list[dict] = []
        # J1、J6 固定
        for n, (e, s, sf) in FIXED_LIMITS.items():
            out[n] = {"eeprom": [-e[0], e[1]], "soft": [-s[0], s[1]],
                      "safe": [-sf[0], sf[1]], "source": "59.3 第 6 步固定值"}
        for n in ("J2", "J3", "J4", "J5"):
            e = meas.get(n) or {}
            p = (e.get("plus") or {}).get("angle")
            q = (e.get("minus") or {}).get("angle")
            if p is None or q is None:
                warnings.append({"joint": n, "level": "red",
                                 "text": f"{n} 两头没有都碰到挡块，限位要手改/重测"})
                continue
            cap = float(DESIGN_CAP[n])
            e_hi = min(cap, float(p) - 5.0)
            e_lo = max(-cap, float(q) + 5.0)
            # 碰到的角度如果已经比设计窄，就往里收；比设计宽就取设计
            if e_hi < -cap + 10 or e_lo > cap - 10 or e_hi - e_lo < 2.0:
                warnings.append({"joint": n, "level": "red",
                                 "text": f"{n} 两头算出来的 EEPROM 限位太窄：{e_lo:.2f}..{e_hi:.2f}°"})
            soft_lo, soft_hi = e_lo + 5.0, e_hi - 5.0
            safe_lo, safe_hi = soft_lo + 2.0, soft_hi - 2.0
            out[n] = {"eeprom": [round(e_lo, 2), round(e_hi, 2)],
                      "soft": [round(soft_lo, 2), round(soft_hi, 2)],
                      "safe": [round(safe_lo, 2), round(safe_hi, 2)],
                      "source": "59.3 第 5、6 步实测接触角内收"}
            travel = float(p) - float(q)
            design = float(DESIGN_TRAVEL[n])
            if abs(travel - design) > 10.0:
                warnings.append({"joint": n, "level": "yellow",
                                 "text": f"{n} 行程 {travel:.1f}° 和设计 {design:.1f}° 差 >10°（可能碰到了别的东西）"})
            entry = dict(e)
            entry["travel"] = round(travel, 3)
            entry["design_travel"] = design
            meas[n] = entry
            if n == "J2" and safe_hi < 88.0:
                warnings.append({"joint": "J2", "level": "red",
                                 "text": "J2 运动中限位小于 88°：停机分步下降的下限要 PC 重算，47.4 先别做"})
        # 用户手改的结果（最终三层限位）可以覆盖
        saved = (m.get("limits") or {}) if overlay_saved else {}
        for n in JOINTS:
            if n in saved:
                out[n] = {**out.get(n, {}), **saved[n]}
        return {"limits": out, "measurements": meas, "warnings": warnings}

    def save_results(self, measurements: dict | None = None,
                     limits: dict | None = None) -> dict:
        self._require_active()
        b = self._block()
        if measurements is None:
            measurements = b.get("measurements") or {}
        if limits is not None:
            # 只收六颗，三层都必须是两个数、从小到大
            clean = {}
            for n in JOINTS:
                row = limits.get(n)
                if not row:
                    continue
                try:
                    cr = {}
                    for k in ("eeprom", "soft", "safe"):
                        v = row.get(k)
                        if v is None:
                            continue
                        lo, hi = float(v[0]), float(v[1])
                        if lo > hi:
                            lo, hi = hi, lo
                        cr[k] = [round(lo, 3), round(hi, 3)]
                    clean[n] = cr
                except Exception:  # noqa: BLE001
                    raise Calib59Error(f"{n} 的限位不是数字对")
            raw = self._raw()
            blk = raw.setdefault("calibration", {})
            m = dict(blk.get("m59") or {})
            if measurements is not None:
                m["measurements"] = measurements
            m["limits"] = clean
            m["step"] = max(int(m.get("step") or 0), 6)
            blk["m59"] = m
            self._save(raw, "59 结果表手改")
            return {"ok": True, "msg": "结果已存", "calib59": self.snapshot()}
        # 按接触角计算，并按 §7 规则 + 手填的测量值重算
        res = self.compute_limits(measurements, overlay_saved=False)
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m["measurements"] = res["measurements"]
        m["limits"] = res["limits"]
        m["results_warnings"] = res["warnings"]
        m["step"] = max(int(m.get("step") or 0), 6)
        blk["m59"] = m
        self._save(raw, "59 结果表存")
        self.msg = "结果已存" + (f"（有 {len(res['warnings'])} 条提示）" if res["warnings"] else "")
        return {"ok": True, "msg": self.msg, "warnings": res["warnings"],
                "calib59": self.snapshot()}

    # ------------------------------------------------------------ 第 7 步：写 EEPROM
    def write_limits(self, on_shelf: bool = False, j2_6a: bool | None = None) -> dict:
        self._validate_calib_on()
        self._require_active()
        bus = self.ex.bus
        if not on_shelf:
            raise Calib59Error("先让臂在搁架上（点“臂在搁架上”）才能写限位")
        if getattr(bus, "startup_done", False):
            raise Calib59Error("臂还在使能保持里（startup_done=True）：写限位要先全部失能、放回搁架")
        if self._busy or self.moving:
            raise Calib59Error("正在忙，先等或按停")
        b = self._block()
        lims = b.get("limits") or {}
        missing = [n for n in JOINTS if not (lims.get(n) or {}).get("eeprom")]
        if missing:
            raise Calib59Error("结果里还缺 EEPROM 限位（先在第 6 步点“存”）：" + "、".join(missing))
        use_j2 = b.get("j2_6a") if j2_6a is None else bool(j2_6a)
        with self.lock:
            self._busy = True
            self.action = "write_limits"
        rows = []
        try:
            for n in JOINTS:
                m = self._motors()[n]
                c = self._cfg()[n]
                lo, hi = lims[n]["eeprom"]
                lo_t, hi_t = limits_turns(n, lo, hi, sign=c.sign,
                                          offset=float(c.offset_deg or 0.0))
                power_note = ""
                try:
                    pw = m.power(timeout=0.1, retries=1)
                    if pw is None:
                        power_note = "电源回读不到，按 55.5 第 3 条照写"
                except Exception:  # noqa: BLE001
                    power_note = "电源回读异常，照写"
                was = False
                try:
                    was = m.power(timeout=0.1, retries=1) == 1
                except Exception:  # noqa: BLE001
                    was = False
                # 臂托在搁架上：切成零扭矩也不会掉。写完再失能。
                try:
                    m.set_mode(MODE_CURRENT)
                    m.set_current_a(0.0)
                    if not was:
                        if not m.enable():
                            rows.append({"name": n, "ok": False,
                                         "error": f"{n} 使能无应答"})
                            continue
                        m.set_mode(MODE_CURRENT)
                        m.set_current_a(0.0)
                        time.sleep(0.1)
                    m.set_pos_limits_turns(lo_t, hi_t)
                    m.set_speed_limit_out_deg_s(60.0)
                    if n == "J2" and use_j2:
                        m.set_current_limit_a(6.0)
                    lim2 = m.pos_limits_turns()
                    if lim2 is None or abs(lim2[0] - lo_t) > 0.01 or abs(lim2[1] - hi_t) > 0.01:
                        rows.append({"name": n, "ok": False,
                                     "error": f"{n} 限位回读不符：{lim2}"})
                        continue
                    cur2 = m.current_limit_a()
                    if n == "J2" and use_j2 and (cur2 is None or abs(cur2 - 6.0) > 0.1):
                        rows.append({"name": n, "ok": False,
                                     "error": f"J2 限流回读 {cur2}，不是 6 A"})
                        continue
                    m.save()
                    time.sleep(0.3)
                    lim3 = m.pos_limits_turns()
                    if lim3 is None or abs(lim3[0] - lo_t) > 0.01 or abs(lim3[1] - hi_t) > 0.01:
                        rows.append({"name": n, "ok": False,
                                     "error": f"{n} 存后限位回读不符：{lim3}"})
                        continue
                    rows.append({"name": n, "ok": True, "eeprom_deg": [lo, hi],
                                 "raw_turns": _pair(lim3), "current_a": _r(cur2, 3),
                                 "power_note": power_note})
                finally:
                    try:
                        self._disable(n)
                    except Exception:  # noqa: BLE001
                        pass
            bad = [r["name"] for r in rows if not r.get("ok")]
            ok_rows = [r for r in rows if r.get("ok")]
            if ok_rows:
                raw = self._raw()
                blk = raw.setdefault("calibration", {})
                m59 = dict(blk.get("m59") or {})
                readback = dict(m59.get("eeprom_readback") or {})
                for r in ok_rows:
                    n = r["name"]
                    raw["joints"][n]["eeprom_limits_deg"] = r["eeprom_deg"]
                    raw["joints"][n]["soft_limits_deg"] = lims[n]["soft"]
                    raw["joints"][n]["safe_limits_deg"] = lims[n]["safe"]
                    readback[n] = r["raw_turns"]
                m59["eeprom_written_at"] = _now()
                m59["eeprom_readback"] = readback
                m59["step"] = max(int(m59.get("step") or 0), 7)
                blk["m59"] = m59
                self._save(raw, "59 写 EEPROM 限位")
            if not bad:
                self.msg = "六颗 EEPROM 限位/速度/限流已写并回读"
            else:
                self.msg = "写限位回读不符：" + "、".join(bad)
            return {"ok": not bad, "rows": rows, "msg": self.msg,
                    "calib59": self.snapshot()}
        finally:
            with self.lock:
                self._busy = False
                self.action = ""

    # ------------------------------------------------------------ 第 8 步：读搁架位置
    def park_read(self, force: bool = False) -> dict:
        self._require_active()
        if getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("读搁架位置前要先全部失能、放回搁架")
        q = {}
        for n in JOINTS:
            try:
                q[n] = self._read_q_zero(n)
            except Exception as exc:  # noqa: BLE001
                raise Calib59Error(f"读 {n} 搁架位置失败：{exc}") from None
        qs = [q[n] for n in JOINTS]
        q1, q2 = qs[0], qs[1]
        h = 141.6 + 206.6 * math.cos(math.radians(q2))
        warnings = []
        if abs(q1 + 90.0) > 10.0:
            warnings.append(f"q1={q1:.2f}° 离 −90° 超过 10°（臂可能没放好）")
        if abs(h - 156.0) > 10.0:
            warnings.append(f"接住高度 h={h:.2f} mm 离 156.0 超过 10 mm（臂可能没放好）")
        if h - 151.9 < 2.5:
            warnings.append(f"h−151.9={h - 151.9:.2f} < 2.5：47.4 先别做，告诉 PC")
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m59 = dict(blk.get("m59") or {})
        m59["park_result"] = {"q": [round(v, 4) for v in qs], "h": round(h, 3),
                              "warnings": warnings, "read_at": _now(),
                              "saved": False}
        m59["park_warnings"] = warnings
        m59["step"] = max(int(m59.get("step") or 0), 8)
        blk["m59"] = m59
        if warnings and not force:
            self._save(raw, "59 读搁架位置（未存）")
            self.msg = "搁架读数有提示：" + "；".join(warnings)
            return {"ok": True, "saved": False, "warnings": warnings,
                    "q": qs, "h": h, "calib59": self.snapshot()}
        # 写 park.json
        path = cfgmod.CONFIG_DIR / "park.json"
        base = json.loads(path.read_text(encoding="utf-8"))
        poses = dict(base.get("poses") or {})
        poses["park"] = [round(qs[0], 4), round(qs[1], 4), round(qs[2], 4),
                         90.0, 0.0, 0.0]
        base["poses"] = poses
        base["park_taught"] = True
        base["park_taught_at"] = _now()
        base["park_taught_source"] = "59.3 第 8 步：零扭矩读的搁架位置"
        base["park_side"] = -1 if q1 < 0 else 1
        base["parked_q"] = {"q": [round(v, 4) for v in qs],
                            "source": "手放（59.3 第 8 步）", "ts": _now()}
        base["nominal_contact_j4_z"] = round(h, 3)
        base["nominal_contact_j4_z_source"] = "59.3 第 8 步：141.6 + 206.6·cos(q2)"
        base["q1p"] = round(q1, 4)
        base["q4p"], base["q5p"], base["q6p"] = 90.0, 0.0, 0.0
        sh = dict(base.get("shelf") or {})
        # 沿 q1 方向、离 J1 轴 283…323，横向 ±45，z 0…h+12.5
        c, sn = math.cos(math.radians(q1)), math.sin(math.radians(q1))
        sh.update({
            "center": [round(303.0 * c, 3), round(303.0 * sn, 3)],
            "bxf": 90.0, "byf": 40.0,
            "height": round(h + 12.5, 3),
            "seat_axis_z": round(h, 3),
            "rotate_deg": round(q1 + 90.0, 3),
            "_calibrated_59": True,
            "_source": "59.3 第 8 步：沿 q1 方向 283…323，z 0…h+12.5",
        })
        base["shelf"] = sh
        tmp = path.with_suffix(".json.tmp")
        cfgmod.guard_write(path)
        tmp.write_text(json.dumps(base, ensure_ascii=False, indent=2) + "\n",
                       encoding="utf-8")
        tmp.replace(path)
        self.ex.park_cfg = base
        try:
            self.ex._log_cfg_write("park.json", "parked_q / nominal_contact_j4_z / shelf",
                                   None, base["parked_q"], "59 第 8 步")
        except Exception:  # noqa: BLE001
            pass
        m59["park_result"]["saved"] = True
        blk["m59"] = m59
        self._save(raw, "59 存搁架位置")
        self.msg = (f"搁架位置已存：q1p={q1:+.2f}°，h={h:.2f} mm"
                    + (f"；提示：{'；'.join(warnings)}" if warnings else ""))
        return {"ok": True, "saved": True, "warnings": warnings,
                "q": qs, "h": h, "calib59": self.snapshot()}

    # ------------------------------------------------------------ 第 9 步：核零点
    def check_zero(self) -> dict:
        self._require_active()
        b = self._block()
        pr = b.get("park_result") or {}
        if not pr.get("saved"):
            raise Calib59Error("搁架位置还没存（第 8 步）：先存了再核零点")
        parked = pr.get("q")
        if not parked or len(parked) != 6:
            raise Calib59Error("还没读/存搁架位置（第 8 步）")
        q = {}
        for n in JOINTS:
            q[n] = self._read_q_zero(n)
        diffs = [abs(q[n] - float(parked[i])) for i, n in enumerate(JOINTS)]
        mx = max(diffs)
        ok = mx <= ZERO_CHECK_TOL_DEG
        res = {"ok": ok, "diffs": {n: round(diffs[i], 3) for i, n in enumerate(JOINTS)},
               "max_diff_deg": round(mx, 3), "tol_deg": ZERO_CHECK_TOL_DEG,
               "q": [round(q[n], 4) for n in JOINTS], "at": _now()}
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m59 = dict(blk.get("m59") or {})
        m59["zero_check"] = res
        m59["step"] = max(int(m59.get("step") or 0), 9)
        if ok:
            m59["done_at"] = _now()
            m59["zero_check_ok"] = True
            blk["state"] = "calibrated"
            blk["calibrated_at"] = _now()
        else:
            m59.pop("done_at", None)
            m59["zero_check_ok"] = False
            blk["state"] = "calibrating"
        blk["m59"] = m59
        self._save(raw, "59 断电核零点")
        self._zero_check_results = res
        self.msg = ("核零点过：最大差 %.2f°（≤%.1f°），配置已标已标定" % (mx, ZERO_CHECK_TOL_DEG)
                    if ok else
                    "核零点不过：最大差 %.2f°（>%.1f°）；先停下报 PC（零点可能丢了）" % (mx, ZERO_CHECK_TOL_DEG))
        return {"ok": ok, **res, "gate": calibration.status(),
                "calib59": self.snapshot()}

    # ------------------------------------------------------------ 按停 / 空闲
    def on_stop(self, reason: str = "") -> None:
        self._stop.set()
        try:
            if self.moving or self._busy:
                self._hold_all_now()
        except Exception:  # noqa: BLE001
            pass
        self.msg = reason or "已按停：原地保持"

    def tick_idle(self) -> None:
        """标定模式：10 分钟不操作只提醒，不自动动、不失能。"""
        try:
            b = self._block()
            if not b.get("active"):
                return
            limit = float(getattr(self.ex, "idle_park_s", 600.0) or 600.0)
            elapsed = time.monotonic() - getattr(self.ex, "_last_op_at",
                                                  time.monotonic())
            if elapsed >= limit and not self.idle_reminder:
                self.idle_reminder = True
                self.msg = ("标定模式：已经 10 分钟没有操作。不会自动动、不会失能；"
                            "臂竖着，注意扶着")
                self.ex.msg = self.msg
                try:
                    if self.ex.recorder:
                        self.ex.recorder.command("idle_alarm", self.msg)
                except Exception:  # noqa: BLE001
                    pass
        except Exception:  # noqa: BLE001
            pass

    def mark_operation(self) -> None:
        self.idle_reminder = False

    def step0_rows(self) -> list[dict]:
        b = self._block()
        snaps = b.get("snapshot") or {}
        return [{"joint": n, **snaps[n]} for n in JOINTS if n in snaps]
