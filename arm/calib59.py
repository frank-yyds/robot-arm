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
# 64.1 第 1 条（PC 12-19 放宽，见第六十四节）：J2 95 → 99（实测挡块 +104.263 / −105.092）
DESIGN_CAP = {"J1": 140.0, "J2": 99.0, "J3": 132.0, "J4": 140.0,
              "J5": 140.0, "J6": 170.0}
FIXED_LIMITS = {
    "J1": ([140.0, 140.0], [135.0, 135.0], [133.0, 133.0]),
    "J6": ([170.0, 170.0], [165.0, 165.0], [163.0, 163.0]),
}
JOG_MAX_DEG = 30.0
JOG_MAX_BEFORE_ZERO_DEG = 5.0
JOG_SPEED = 10.0
JOG_RETURN_SPEED = 5.0
MEASURE_SPEED = 5.0
MEASURE_TOL_DEG = 1.0
INIT_LIMIT_DEG = 300.0
# 64.1 第 1 条：J2 运动中限位的下限判据 88 → 90（新下限 146.0 对应 J2 88.8°，再留 1°）
J2_SAFE_MIN_DEG = 90.0
H_ABOVE_LIMIT_MIN = 2.5


def _descent_min_z() -> float:
    """64.1 第 3 条：停机分步下降的下限，读 park.json 的 descent_min_j4_z（缺就按 PC 12-19 的 146.0）。"""
    try:
        v = (cfgmod.load_park() or {}).get("descent_min_j4_z")
        if v is not None:
            return float(v)
    except Exception:  # noqa: BLE001
        pass
    return 146.0
POLL_S = 0.05
STALL_IGNORE_S = 1.0
STALL_WINDOW_S = 0.3
STALL_DEG = 0.2
ZERO_CHECK_TOL_DEG = 2.0
ENABLE_STOP_GUARD_S = 6.0
STALL_ERROR = 0x0004
MEASURE_LOST_ABORT_S = 0.5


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
        self._last_stop_at = 0.0
        self._disable_req = False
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

    def _save(self, raw: dict, what: str = "59 标定", apply: bool = True) -> None:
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
        if apply:
            self._apply_live()

    def _apply_live(self) -> None:
        """标定模式改配置当场生效，不要求重连（重连会失能，臂会倒）。"""
        self._apply_live_atomic()

    def _apply_live_atomic(self, pos: dict | None = None,
                           tgt: dict | None = None) -> None:
        """60.1 第 8 条：bus.cfg / _targets / _trust 在 bus._lock 里一起换。

        pos、tgt 是改配置前抓下的原始单位读数/目标；给了就按新换算把三者一起重算，
        不给就是普通配置变更（比如写限位只改限位数值，不换换算）。
        """
        new_cfg = load_joint_configs()
        bus = self.ex.bus
        lock = getattr(bus, "_lock", None) if bus is not None else None

        def swap() -> None:
            if bus is None:
                return
            bus.cfg = new_cfg
            if pos is None and tgt is None:
                return
            now = time.monotonic()
            for n in JOINTS:
                raw = pos.get(n) if pos else None
                if raw is not None:
                    try:
                        qn = float(new_cfg[n].out_deg(raw))
                    except Exception:  # noqa: BLE001
                        qn = None
                    if qn is not None:
                        if getattr(bus, "is_mock", False):
                            bus.q[n] = qn
                        try:
                            # 60.1 第 8 条：trust 也要一起换，不然改完 sign/记零
                            # 接着几拍读数会被判异常，保持守护跳过这一颗。
                            bus._trust[n] = (qn, now)
                            bus._invalid_streak[n] = 0
                            bus._invalid_candidate.pop(n, None)
                        except Exception:  # noqa: BLE001
                            pass
                raw_t = tgt.get(n) if tgt else None
                if raw_t is None:
                    raw_t = raw
                if raw_t is not None:
                    try:
                        q_t = float(new_cfg[n].out_deg(raw_t))
                    except Exception:  # noqa: BLE001
                        q_t = None
                    if q_t is not None:
                        try:
                            bus._targets[n] = q_t
                        except Exception:  # noqa: BLE001
                            pass
                        if getattr(bus, "is_mock", False):
                            try:
                                bus.target[n] = q_t
                            except Exception:  # noqa: BLE001
                                pass

        if lock is not None:
            with lock:
                swap()
        else:
            swap()

        self.ex.joint_cfg = new_cfg
        self.ex.limits = (
            [new_cfg[n].safe_limits_deg[0] for n in self.ex.robot.joint_names],
            [new_cfg[n].safe_limits_deg[1] for n in self.ex.robot.joint_names],
        )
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

    def _require_step0(self) -> dict:
        b = self._block()
        snaps = b.get("snapshot") or {}
        missing = [n for n in JOINTS
                   if not (snaps.get(n) or {}).get("eeprom_limits_readback_turns")]
        if missing:
            raise Calib59Error(
                "第 0 步还没做完（快照里没有六颗回读）：先点“开始标定”做完第 0 步")
        return b

    def step0_done(self) -> bool:
        b = self._block()
        snaps = b.get("snapshot") or {}
        return all(bool((snaps.get(n) or {}).get("eeprom_limits_readback_turns"))
                   for n in JOINTS)

    def _require_direction_ok(self) -> None:
        b = self._block()
        if not b.get("signs_confirmed"):
            raise Calib59Error("第 4 步“方向都对了”还没点过")
        dt = b.get("direction_tests") or {}
        zeroed = b.get("zeroed") or {}
        bad = [n for n in JOINTS
               if not zeroed.get(n)
               or not ((dt.get(n) or {}).get("plus")
                       and (dt.get(n) or {}).get("minus"))]
        if bad:
            raise Calib59Error("记零/方向点动不齐：" + "、".join(bad))

    def _invalidate_after_zero_sign(self, m: dict, n: str) -> None:
        """61.1 第 3 条：记零/改 sign 以后，第 6–8 步的结果一起作废。"""
        m["write_limits_ok"] = False
        m["park_result"] = None
        m["park_connect_id"] = None
        m["park_saved_connect_seq"] = None
        m["park_saved_at"] = None
        m["eeprom_readback"] = {}
        m["write_limits_invalid_note"] = (
            f"{n} 改过，从第 5 步重测这一颗，第 6–8 步重做")

    def _require_directions(self) -> dict:
        b = self._block()
        zeroed = b.get("zeroed") or {}
        dt = b.get("direction_tests") or {}
        z_bad = [n for n in JOINTS if not zeroed.get(n)]
        d_bad = [n for n in JOINTS
                 if not ((dt.get(n) or {}).get("plus")
                         and (dt.get(n) or {}).get("minus"))]
        if z_bad:
            raise Calib59Error("还没六颗都记零：" + "、".join(z_bad))
        if d_bad:
            raise Calib59Error(
                "还没六颗都点过 +10° 和 −10°：" + "、".join(d_bad))
        return b

    def _power_on_joints(self) -> list[str]:
        on = []
        for n in JOINTS:
            try:
                pw = self._motors()[n].power(timeout=0.1, retries=1)
            except Exception:  # noqa: BLE001
                pw = None
            if pw == 1:
                on.append(n)
        return on

    def _all_powered_off(self, why_prefix: str = "") -> bool:
        on = self._power_on_joints()
        if on:
            self._stamp_msg((why_prefix + "：" if why_prefix else "")
                            + "还在保持：" + "、".join(on) + "，先扶住臂点“全部失能”")
            return False
        return True

    def _require_powered_off(self, what: str) -> None:
        on = self._power_on_joints()
        if on:
            raise Calib59Error(
                "还有 " + "、".join(on) + " 在保持：" + what
                + "前先扶住臂点“全部失能”")

    def _validate_limits_rows(self, limits: dict, measurements: dict,
                              require_contacts: bool = False) -> dict:
        """60.1 第 13 条：三层包着、在碰到角以内；第 7 步前六行都要齐且核完。"""
        if not isinstance(limits, dict):
            raise Calib59Error("限位表格式不对")
        clean: dict[str, dict] = {}
        for n in JOINTS:
            row = limits.get(n)
            if not isinstance(row, dict):
                raise Calib59Error(f"{n} 缺三层限位，不能存/写")
            cr: dict[str, list[float]] = {}
            for k in ("eeprom", "soft", "safe"):
                v = row.get(k)
                if not (isinstance(v, (list, tuple)) and len(v) == 2):
                    raise Calib59Error(f"{n} 的 {k} 限位不是两个数")
                lo, hi = float(v[0]), float(v[1])
                if lo > hi:
                    raise Calib59Error(f"{n} 的 {k} 限位从小到大的顺序不对：{lo}..{hi}")
                cr[k] = [round(lo, 3), round(hi, 3)]
            e, s, sf = cr["eeprom"], cr["soft"], cr["safe"]
            if not (e[0] <= s[0] <= sf[0] and sf[1] <= s[1] <= e[1] + 1e-6):
                raise Calib59Error(
                    f"{n} 三层限位要 EEPROM 包着软件、软件包着运动中："
                    f"{e} / {s} / {sf}")
            clean[n] = cr
        for n in ("J2", "J3", "J4", "J5"):
            e = (measurements.get(n) or {})
            p = (e.get("plus") or {}).get("angle")
            q = (e.get("minus") or {}).get("angle")
            if require_contacts and (p is None or q is None):
                raise Calib59Error(f"{n} 两头还没都有结果，不能写 EEPROM")
            if p is not None and float(clean[n]["eeprom"][1]) > float(p) + 1e-6:
                raise Calib59Error(
                    f"{n} 的 EEPROM 上限 {clean[n]['eeprom'][1]}° 超过碰到的角度 {p}°")
            if q is not None and float(clean[n]["eeprom"][0]) < float(q) - 1e-6:
                raise Calib59Error(
                    f"{n} 的 EEPROM 下限 {clean[n]['eeprom'][0]}° 低于碰到的角度 {q}°")
        return clean

    def _warnings_for(self, measurements: dict, limits: dict) -> list[dict]:
        warnings: list[dict] = []
        for n in ("J2", "J3", "J4", "J5"):
            e = measurements.get(n) or {}
            p = (e.get("plus") or {}).get("angle")
            q = (e.get("minus") or {}).get("angle")
            if p is None or q is None:
                warnings.append({"joint": n, "level": "red",
                                 "text": f"{n} 两头没有都碰到挡块，限位要手改/重测"})
                continue
            travel = float(p) - float(q)
            design = float(DESIGN_TRAVEL[n])
            if abs(travel - design) > 10.0:
                warnings.append({"joint": n, "level": "yellow",
                                 "text": f"{n} 行程 {travel:.1f}° 和设计 {design:.1f}° 差 >10°（可能碰到了别的东西）"})
            if n == "J2":
                try:
                    if float((limits.get("J2") or {}).get("safe", [0, 0])[1]) < J2_SAFE_MIN_DEG:
                        warnings.append({"joint": "J2", "level": "red",
                                         "text": f"J2 运动中限位小于 {J2_SAFE_MIN_DEG:g}°：停机分步下降的下限要 PC 重算，47.4 先别做"})
                except Exception:  # noqa: BLE001
                    pass
        return warnings

    @staticmethod
    def _limits_equal(a: dict, b: dict) -> bool:
        try:
            if not a or not b or set(a) != set(b):
                return False
            for n in a:
                for k in ("eeprom", "soft", "safe"):
                    x = a[n].get(k)
                    y = b[n].get(k)
                    if x is None or y is None:
                        return False
                    if [round(float(v), 3) for v in x] != [round(float(v), 3) for v in y]:
                        return False
            return True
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
            "direction_tests": {
                n: {"plus": bool(((b.get("direction_tests") or {}).get(n) or {}).get("plus")),
                    "minus": bool(((b.get("direction_tests") or {}).get(n) or {}).get("minus"))}
                for n in JOINTS},
            "step0_done": all(
                bool((b.get("snapshot") or {}).get(n, {}).get("eeprom_limits_readback_turns"))
                for n in JOINTS),
            "write_limits_ok": bool(b.get("write_limits_ok")),
            "park_saved_connect_seq": b.get("park_saved_connect_seq"),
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

    def _read_states(self) -> dict:
        """60.1 第 4 条：位置读数统一走 bus.read_all（内部过 _plausible）。"""
        if self.ex.bus is None:
            return {}
        return self.ex.bus.read_all(full=False)

    @staticmethod
    def _state_q(states: dict, name: str) -> float | None:
        st = states.get(name) if states else None
        if st is None or getattr(st, "pos_invalid", False) or st.out_deg is None:
            return None
        return float(st.out_deg)

    @staticmethod
    def _state_raw(states: dict, name: str) -> float | None:
        st = states.get(name) if states else None
        if st is None or getattr(st, "pos_invalid", False) or st.pos_turns is None:
            return None
        return float(st.pos_turns)

    def _require_readable(self, name: str) -> tuple[dict, float]:
        states = self._read_states()
        q = self._state_q(states, name)
        if q is None:
            self._stamp_msg(f"{name} 读数异常，已原地保持")
            raise Calib59Error(f"{name} 读数异常（合理性检查没过）")
        return states, q

    def _read_q_all(self) -> dict[str, float | None]:
        # 旧调用点保留；新代码用 _read_states，能区分“读数异常”。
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
            # 61.1 第 7 条：电源 1 不是“成功”，是这颗还在保持：拒绝。
            return False, f"{name} 还在保持（电源回读 1）：先扶住臂点“全部失能”"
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
        if self._stop.is_set():
            raise Calib59Error("已按停：不再往下读")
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
        """60.1 第 7 条：写梯形速度并回读，不是期望值就不走。"""
        if self.ex.bus is None:
            raise Calib59Error("还没连接")
        try:
            m = self._motors()[name]
            ok = m.set_profile_out(
                float(speed_deg_s), float(speed_deg_s) / 0.2,
                -float(speed_deg_s) / 0.2)
            if not ok:
                raise Calib59Error(f"{name} 写梯形速度没有应答")
            prof = m.profile()
            if prof is None:
                raise Calib59Error(f"{name} 读不到梯形速度")
            got = float(prof[0]) * DEG_PER_MOTOR_TURN / 60.0
            if abs(got - float(speed_deg_s)) > 0.5:
                raise Calib59Error(
                    f"{name} 梯形速度回读 {got:.2f}°/s，不是 {float(speed_deg_s):g}°/s")
        except Calib59Error:
            raise
        except Exception as exc:  # noqa: BLE001
            raise Calib59Error(f"{name} 写梯形速度失败：{exc}") from None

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
        """保护触发/按停：全部目标改成当前位置，不失能。

        60.1 第 4 条：不直接拿原始读数当目标，走 bus.hold_all（内部先过 _plausible）。
        """
        if self.ex.bus is None:
            return
        try:
            self.ex.bus.hold_all()
        except Exception:  # noqa: BLE001
            pass
        self._last_hold_at = time.monotonic()

    def _stamp_msg(self, text: str) -> None:
        self.msg = text
        try:
            self.ex.msg = text
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------ 第 0 步
    def start(self, j2_6a: bool = False, restart: bool = False) -> dict:
        self._validate_calib_on()
        bus = self.ex.bus
        b0 = self._block()
        # 61.1 第 1 条：第 0 步没做完（快照不到六颗）时，start() 允许直接重来。
        step0_failed = not self.step0_done()
        if restart and b0.get("active") and step0_failed:
            # 重做第 0 步不用再确认，直接清掉半截的快照重新做。
            restart = True
        if b0.get("active") and not restart and not step0_failed:
            raise Calib59Error("正在标定中：先按第 0–9 步做完")
        if b0.get("done_at") and not restart:
            raise Calib59Error("已经标定过：要重标先点“重新标定”（会清掉标定结果）")
        # 已经有六颗快照、正在标定中：要重来必须显式 restart（页面“重新标定”）。
        if b0.get("active") and self.step0_done() and not restart:
            raise Calib59Error("正在标定中：先按第 0–9 步做完（要重来点“重新标定”）")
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
            self._thread = threading.current_thread()
        try:
            self._disable_req = False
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
                        "direction_tests": {n: {"plus": False, "minus": False}
                                             for n in JOINTS},
                        "signs_confirmed": False, "results_warnings": [],
                        "park_result": None, "park_warnings": [],
                        "snapshot": {}, "write_limits_ok": False,
                        "zero_check_ok": False})
            for k in ("done_at", "zero_check", "eeprom_readback",
                      "park_saved_connect_seq", "park_saved_at",
                      "eeprom_written_at", "signs_checked", "sign_checked", "zero"):
                m59.pop(k, None)
            m59["sign_checked"] = {n: False for n in JOINTS}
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
                # 61.1 第 7 条：第 0 步每颗之间看一下停；按停/全部失能以后不再往下写。
                if self._stop.is_set():
                    raise Calib59Error("已按停：第 0 步不再往下写")
                if self._disable_req:
                    raise Calib59Error("已经点过全部失能：第 0 步不再往下写")
                if not self._all_powered_off(why_prefix="第 0 步"):
                    raise Calib59Error("有电机还在保持：第 0 步不再往下写")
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
                if self._thread is threading.current_thread():
                    self._thread = None

    # ------------------------------------------------------------ 第 1 步之后
    def note_enabled(self) -> None:
        """使能启动序列成功以后：记下每颗的原始位置，供 ±30° 范围使用。"""
        try:
            if getattr(self.ex.bus, "is_mock", False):
                self.ex.bus.calibration_mode = True
                # 60.3 第 1 条：mock 在标定模式里按写入的梯形速度走、带 0.6 s 滞后，
                # 并且位置读数也过合理性检查。重力下掉由 gravity_drop 开关控制。
                self.ex.bus.profile_applies = True
                self.ex.bus.drive_lag_s = 0.6
                self.ex.bus.realistic = True
        except Exception:  # noqa: BLE001
            pass
        states = self._read_states()
        raws = {n: self._state_raw(states, n) for n in JOINTS}
        self._enable_raw = {n: v for n, v in raws.items() if v is not None}
        self._zeroed = set(self._block().get("zeroed") or [])
        dt = self._block().get("direction_tests") or {}
        self._tested = {n for n in JOINTS
                        if (dt.get(n) or {}).get("plus") and (dt.get(n) or {}).get("minus")}
        self._stop.clear()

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
        states = self._read_states()
        q0 = self._state_q(states, n)
        if q0 is None:
            self._hold_all_now()
            self._stamp_msg(f"{n} 读数异常，已原地保持")
            raise Calib59Error(f"{n} 读数异常（合理性检查没过）")
        starts = {j: self._state_q(states, j) for j in JOINTS}
        if any(v is None for v in starts.values()):
            bad = [j for j, v in starts.items() if v is None]
            self._hold_all_now()
            self._stamp_msg("、".join(bad) + " 读数异常，已原地保持")
            raise Calib59Error("读数异常（合理性检查没过）：" + "、".join(bad))
        zeroed = bool((self._block().get("zeroed") or {}).get(n) or n in self._zeroed)
        base = self._base_q(n) if zeroed else None
        if base is None:
            base = q0
        is_return = False
        mark_dir = 0
        if target is not None:
            if abs(float(target)) > 1e-9:
                # 61.1 第 7 条：target 只接受 0（“回 0”），别的值一律拒绝。
                raise Calib59Error("标定点动的 target 只接受 0（“回 0”）；要转角度请用 delta")
            if not zeroed:
                raise Calib59Error(f"{n} 还没记零：“回 0”在记零以前是灰的")
            qt = 0.0
            speed = JOG_RETURN_SPEED
            is_return = True
        else:
            if delta is None:
                raise Calib59Error("点动要给 delta 或 target")
            d = float(delta)
            if not zeroed:
                # 60.1 第 3 条：记零以前没有 ±30° 窗口，每次最多 5°。
                if abs(d) > JOG_MAX_BEFORE_ZERO_DEG + 1e-9:
                    raise Calib59Error(
                        f"{n} 记零以前每次点动最多 ±{JOG_MAX_BEFORE_ZERO_DEG:g}°")
                qt = q0 + d
                speed = JOG_SPEED
            else:
                lo, hi = base - JOG_MAX_DEG, base + JOG_MAX_DEG
                if q0 > hi + 1e-6:
                    # 已经在 ±30° 外面：只许往回走，每次就是点的那一下。
                    if d > 0:
                        raise Calib59Error(
                            f"{n} 现在在 {q0:.2f}°，已在 {base + JOG_MAX_DEG:g}° 外面："
                            "只许往 0 的方向点，不能继续往外")
                    qt = q0 + d
                elif q0 < lo - 1e-6:
                    if d < 0:
                        raise Calib59Error(
                            f"{n} 现在在 {q0:.2f}°，已在 {base - JOG_MAX_DEG:g}° 外面："
                            "只许往 0 的方向点，不能继续往外")
                    qt = q0 + d
                else:
                    qt = q0 + d
                    if qt > hi or qt < lo:
                        qt = max(lo, min(hi, qt))
                        self._stamp_msg(
                            f"{n} 标定点动最多离开基准 ±{JOG_MAX_DEG:g}°，已限制到 {qt:.2f}°")
                speed = JOG_SPEED
            if zeroed and abs(abs(d) - 10.0) <= 1e-6:
                mark_dir = 1 if d > 0 else -1
        if abs(qt - q0) < 1e-6:
            return {"ok": True, "msg": "目标没变", "calib59": self.snapshot()}
        # 只给这一颗写目标；另外五颗一个写命令都不发
        self._set_profile(n, speed)
        raw_t = self._cfg()[n].turns(qt)
        self._stop.clear()
        with self.lock:
            self.moving = True
            self.moving_joint = n
            self.action = "jog"
        self._write_target_raw(n, raw_t)
        th = threading.Thread(target=self._watch_jog,
                              args=(n, qt, float(q0), starts, speed, mark_dir),
                              daemon=True)
        self._thread = th
        th.start()
        return {"ok": True, "moving": True, "joint": n, "target": qt,
                "speed": speed, "calib59": self.snapshot()}

    def _record_direction(self, n: str, direction: int) -> None:
        try:
            raw = self._raw()
            blk = raw.setdefault("calibration", {})
            m = dict(blk.get("m59") or {})
            dt = dict(m.get("direction_tests") or {})
            row = dict(dt.get(n) or {})
            if direction > 0:
                row["plus"] = True
            else:
                row["minus"] = True
            dt[n] = {"plus": bool(row.get("plus")), "minus": bool(row.get("minus"))}
            m["direction_tests"] = dt
            both = bool(row.get("plus") and row.get("minus"))
            m.setdefault("direction_tested", {})[n] = both
            blk["m59"] = m
            self._save(raw, f"59 方向点动记录 {n}")
            if both:
                self._tested.add(n)
            else:
                self._tested.discard(n)
        except Exception:  # noqa: BLE001
            pass

    def _save_tested(self) -> None:
        """兼容旧调用：只把内存里的 _tested 写回。"""
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m["direction_tested"] = {n: (n in self._tested) for n in JOINTS}
        blk["m59"] = m
        self._save(raw, "59 方向点动记录")

    def _watch_jog(self, n: str, qt: float, q0: float, starts: dict,
                   speed: float = JOG_SPEED, mark_dir: int = 0) -> None:
        t0 = time.monotonic()
        timeout = abs(qt - q0) / max(abs(float(speed)), 1.0) + 2.5
        try:
            while True:
                if self._stop.is_set():
                    return
                if getattr(self.ex, "hold_failure", None):
                    self._hold_all_now()
                    self._stamp_msg(
                        "保持失效，已全部原地保持："
                        + str(self.ex.hold_failure.get("msg") or ""))
                    return
                states = self._read_states()
                qn = self._state_q(states, n)
                if qn is None:
                    self._hold_all_now()
                    self._stamp_msg(f"{n} 读数异常，已全部原地保持")
                    return
                # 60.1 第 6 条（点动也照）：六颗报警都看。
                bad_err = [(j, states[j].error) for j in JOINTS
                           if states.get(j) is not None and states[j].error]
                if bad_err:
                    self._hold_all_now()
                    j, err = bad_err[0]
                    self._stamp_msg(
                        f"{j} 报警 0x{int(err):04X} {describe_error(int(err))}，已全部原地保持")
                    return
                if abs(qn - qt) <= 0.3:
                    if mark_dir:
                        self._record_direction(n, mark_dir)
                    return
                for other, start in starts.items():
                    if other == n or start is None:
                        continue
                    qo = self._state_q(states, other)
                    if qo is None:
                        self._hold_all_now()
                        self._stamp_msg(f"{other} 读数异常，已全部原地保持")
                        return
                    if abs(qo - float(start)) > 2.0:
                        self._hold_all_now()
                        self._stamp_msg(
                            f"点动中 {other} 动了 {abs(qo - float(start)):.1f}°，"
                            "已全部原地保持")
                        return
                if time.monotonic() - t0 >= timeout:
                    if abs(qn - qt) > 2.0:
                        self._stamp_msg(f"{n} 没走到，差 {abs(qn - qt):.2f}°")
                    return
                time.sleep(POLL_S)
        finally:
            with self.lock:
                self.moving = False
                self.moving_joint = None
                self.action = ""

    # ------------------------------------------------------------ 记零 / 改 sign
    def _capture_q_raw(self) -> tuple[dict, dict]:
        """只读：当前位置/目标的原始单位。用来保证改配置不改电机目标。"""
        oldcfg = self._cfg()
        pos = {}
        tgt = {}
        try:
            states = self._read_states()
        except Exception:  # noqa: BLE001
            states = {}
        for n in JOINTS:
            pos[n] = self._state_raw(states, n)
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
        self._apply_live_atomic(pos, tgt)
        self._stop.clear()

    def _monitor_after_config(self, n: str, raw0: float | None, q0: float | None) -> None:
        """改完 1 s 内这颗动了 >1°：全部原地保持，提示（只读，不写，除非触发）。"""
        def run():
            time.sleep(1.0)
            try:
                if self._stop.is_set():
                    return
                states = self._read_states()
                raw1 = self._state_raw(states, n)
                q1 = self._state_q(states, n)
                if q1 is not None and q0 is not None and raw0 is not None:
                    # 物理位置用原始单位比较（sign 改了也不会把方向算反）
                    moved = abs(float(raw1) - float(raw0)) * DEG_PER_MOTOR_TURN
                    if moved > 1.0:
                        self._hold_all_now()
                        self._stamp_msg(
                            f"{n} 改完 1 s 内动了 {moved:.2f}°（>1°），已全部原地保持")
                elif raw1 is None:
                    self._hold_all_now()
                    self._stamp_msg(f"{n} 改完 1 s 内读数异常，已全部原地保持")
            except Exception:  # noqa: BLE001
                pass
        threading.Thread(target=run, daemon=True).start()

    def _has_measurement(self, m: dict, n: str) -> bool:
        e = (m.get("measurements") or {}).get(n) or {}
        return bool(e.get("plus") or e.get("minus") or e.get("no_contact"))

    def _clear_joint_measurement(self, m: dict, n: str) -> None:
        meas = dict(m.get("measurements") or {})
        meas.pop(n, None)
        m["measurements"] = meas
        lims = dict(m.get("limits") or {})
        lims.pop(n, None)
        m["limits"] = lims
        m["write_limits_ok"] = False

    def record_zero(self, joint: str, clear_measured: bool = False) -> dict:
        self._validate_calib_on()
        self._require_active()
        if self._busy or self.moving:
            raise Calib59Error("正在忙（点动/测限位），先等或按停")
        if not getattr(self.ex.bus, "startup_done", False):
            raise Calib59Error("臂还没使能保持：先做第 1 步")
        n = str(joint or "").upper()
        if n not in JOINTS:
            raise Calib59Error(f"未知关节 {n}")
        b = self._block()
        if self._has_measurement(b, n) and not clear_measured:
            raise Calib59Error(
                f"{n} 已经测过两头：记零会清掉这一颗测过的两头，先确认会清掉再改")
        states = self._read_states()
        raw0 = self._state_raw(states, n)
        if raw0 is None:
            self._hold_all_now()
            self._stamp_msg(f"{n} 读数异常，已原地保持")
            raise Calib59Error(f"{n} 读数异常，不能记零")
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
        m.setdefault("direction_tested", {})[n] = False
        dt = dict(m.get("direction_tests") or {})
        dt[n] = {"plus": False, "minus": False}
        m["direction_tests"] = dt
        self._clear_joint_measurement(m, n)
        self._invalidate_after_zero_sign(m, n)
        z = dict(m.get("zero") or {})
        z[n] = {"raw_deg": round(float(raw0) * DEG_PER_MOTOR_TURN, 4),
                "sign": sign, "offset_deg": round(off, 6), "at": _now()}
        m["zero"] = z
        m["step"] = max(int(m.get("step") or 0), 3)
        blk["m59"] = m
        self._zeroed.add(n)
        self._tested.discard(n)
        self._save(raw, f"59 记零 {n}", apply=False)
        self._apply_raw_after_cfg(pos, tgt)
        q0 = 0.0
        self._monitor_after_config(n, raw0, q0)
        self.msg = f"{n} 已记零：offset={off:+.3f}°（电机 Homing 没动、没写任何电机命令）"
        return {"ok": True, "msg": self.msg, "calib59": self.snapshot()}

    def set_sign(self, joint: str, sign: int, note: str = "",
                 clear_measured: bool = False) -> dict:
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
        b = self._block()
        if self._has_measurement(b, n) and not clear_measured:
            raise Calib59Error(
                f"{n} 已经测过两头：改 sign 会清掉这一颗测过的两头，先确认会清掉再改")
        self._backup("59_sign")
        pos, tgt = self._capture_q_raw()
        if pos.get(n) is None:
            self._hold_all_now()
            self._stamp_msg(f"{n} 读数异常，已原地保持")
            raise Calib59Error(f"{n} 读数异常，不能改 sign")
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
        dt = dict(m.get("direction_tests") or {})
        dt[n] = {"plus": False, "minus": False}
        m["direction_tests"] = dt
        self._clear_joint_measurement(m, n)
        self._invalidate_after_zero_sign(m, n)
        hist = list(m.get("sign_changes") or [])
        hist.append({"joint": n, "from": old, "to": int(sign), "at": _now()})
        m["sign_changes"] = hist[-30:]
        blk["m59"] = m
        self._save(raw, f"59 改 sign {n}", apply=False)
        self._apply_raw_after_cfg(pos, tgt)
        self._tested.discard(n)
        raw0 = pos.get(n)
        q0 = self._q_of(n, raw0)
        self._monitor_after_config(n, raw0, q0)
        self.msg = f"{n} sign 改为 {int(sign):+d}（offset/三层限位一起翻，没给电机写命令）"
        return {"ok": True, "msg": self.msg, "calib59": self.snapshot()}

    def confirm_signs(self) -> dict:
        self._require_active()
        self._require_directions()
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
        if not (b.get("zeroed") or {}).get(n):
            raise Calib59Error(f"{n} 还没记零：先做第 3 步记零")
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
                    pre = self._move_measure("J3", j3q, self._stop)
                    if pre.get("stopped") or pre.get("contact") or not pre.get("reached"):
                        raise Calib59Error(
                            "J3 预定位没到位：" + str(pre.get("reason") or pre))
                target = direction * float(MEASURE_TARGET[n])
                self._measure_job_phase(n, f"往{'正' if direction > 0 else '负'}方向测 {target:+.0f}°")
                got = self._move_measure(n, target, self._stop, detect_stall=True)
                if got.get("stopped"):
                    raise Calib59Error(got.get("reason") or "已按停")
                no_contact = False
                if got.get("contact"):
                    ang = got.get("angle")
                    cur = got.get("current")
                    res[label] = {"angle": _r(ang, 3), "current": _r(cur, 3)}
                    self._hold_all_now()
                    # 退回 5°；60.1 第 1 条：退回也要判到位（±1°）。
                    back = float(ang) - direction * 5.0
                    self._measure_job_phase(n, f"碰到 {ang:.2f}°，退回 5°")
                    rb = self._move_measure(n, back, self._stop)
                    if rb.get("stopped") or rb.get("contact") or not rb.get("reached"):
                        raise Calib59Error(
                            f"{n} 退回 5° 没到位：" + str(rb.get("reason") or rb))
                else:
                    self._hold_all_now()
                    res["no_contact"].append(label)
                    label_cn = "正" if direction > 0 else "负"
                    self._stamp_msg(
                        f"{n} 没碰到挡块（往{label_cn}方向），看一下挡块；这一头不记")
                    no_contact = True
                # 61.1 第 2 条（PC 改正 60.1 第 1 条）：J2 先回 0（J3 还在 ∓90°），
                # 再 J3 回 0，前臂一直朝上/朝后，J2 省劲。每一步照旧判结果。
                r0 = self._move_measure(n, 0.0, self._stop)
                if r0.get("stopped") or r0.get("contact") or not r0.get("reached"):
                    raise Calib59Error(
                        f"{n} 回 0 没到位：" + str(r0.get("reason") or r0))
                if n == "J2":
                    rz = self._move_measure("J3", 0.0, self._stop)
                    if rz.get("stopped") or rz.get("contact") or not rz.get("reached"):
                        raise Calib59Error(
                            "J3 回 0 没到位：" + str(rz.get("reason") or rz))
                if no_contact:
                    break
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
            # 60.1 第 2 条：测限位没回 0 就结束，页面上要提示点“回 0”。
            try:
                q = self._state_q(self._read_states(), n)
                if q is not None and abs(q) > 2.0 and "停在" not in (self.msg or ""):
                    self._stamp_msg((self.msg or "") + f"；{n} 停在 {q:.1f}°，点“回 0”")
            except Exception:  # noqa: BLE001
                pass

    def _measure_job_phase(self, n: str, text: str) -> None:
        with self.lock:
            job = dict(self.measure_job or {})
            job.update({"phase": text, "msg": f"{n}: {text}"})
            self.measure_job = job
        self.msg = f"测 {n} 限位：{text}"

    def _move_measure(self, n: str, target_q: float,
                      stop: threading.Event, detect_stall: bool = False) -> dict:
        """以 5°/s 走一颗到目标；detect_stall 时 1 s 后连续 0.3 s 几乎不动算碰到。

        60.1 第 4/5/6/7 条：读数过合理性检查；读不到也计时，到时间停在最后一次
        可信读数；另外五颗动 >2°、hold_failure、任意一颗报警都停；梯形速度回读。
        """
        states = self._read_states()
        q0 = self._state_q(states, n)
        if q0 is None:
            return {"stopped": True, "reason": f"{n} 读数异常（合理性检查没过）"}
        starts = {j: self._state_q(states, j) for j in JOINTS}
        if any(v is None for v in starts.values()):
            return {"stopped": True, "reason": f"{n} 测限位前有读数异常"}
        self._set_profile(n, MEASURE_SPEED)
        raw_t = self._cfg()[n].turns(target_q)
        self._write_target_raw(n, raw_t)
        t0 = time.monotonic()
        hist: list[tuple[float, float]] = []
        timeout = abs(target_q - q0) / max(MEASURE_SPEED, 1.0) + 3.0
        last_good = q0
        last_q_t = time.monotonic()
        while True:
            if stop.is_set() or self._stop.is_set():
                return {"stopped": True, "reason": "已按停"}
            now = time.monotonic()
            if getattr(self.ex, "hold_failure", None):
                self._stamp_msg("保持失效：" + str(self.ex.hold_failure.get("msg") or ""))
                self._hold_all_now()
                return {"stopped": True, "reason": "保持失效"}
            states = self._read_states()
            # 全部报警都看（60.1 第 6 条）。0x0004 按 60.2 第 5 条给专门提示。
            for j in JOINTS:
                st = states.get(j)
                err = None if st is None else st.error
                if err:
                    self._hold_all_now()
                    if int(err) == STALL_ERROR:
                        msg = (f"{j} 堵转（0x0004），这一颗会松在挡块上：扶住臂、"
                               "全部失能、断电重上电，从第 1 步接着做")
                    else:
                        msg = f"{j} 报警 0x{int(err):04X} {describe_error(int(err))}"
                    self._stamp_msg(msg)
                    return {"stopped": True, "reason": msg}
            q = self._state_q(states, n)
            if q is None:
                # 61.1 第 7 条：正在测的这一颗连续 0.5 s 读不到就停；最后可信读数
                # 不能是几十秒以前的——停时把目标退回最后一次可信读数。
                if now - last_q_t >= MEASURE_LOST_ABORT_S:
                    self._hold_measure_last(n, last_good)
                    msg = (f"{n} 测限位时读不到位置超过 {MEASURE_LOST_ABORT_S:g} s，"
                           "已原地保持")
                    self._stamp_msg(msg)
                    return {"stopped": True, "reason": msg}
            else:
                last_good = q
                last_q_t = now
                if abs(q - target_q) <= MEASURE_TOL_DEG:
                    return {"reached": True, "contact": False, "angle": q,
                            "current": None, "last_q": q}
                for other, start in starts.items():
                    if other == n or start is None:
                        continue
                    qo = self._state_q(states, other)
                    if qo is None:
                        self._hold_all_now()
                        msg = f"{other} 读数异常，已全部原地保持"
                        self._stamp_msg(msg)
                        return {"stopped": True, "reason": msg}
                    if abs(qo - float(start)) > 2.0:
                        self._hold_all_now()
                        msg = (f"测限位时 {other} 动了 "
                               f"{abs(qo - float(start)):.1f}°，已全部原地保持")
                        self._stamp_msg(msg)
                        return {"stopped": True, "reason": msg}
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
                            return {"reached": False, "contact": True,
                                    "angle": q, "current": cur, "last_q": q}
            # 60.1 第 5 条：读不到也算时间；到时间就停在最后一次可信读数上。
            if now - t0 >= timeout:
                if q is None:
                    self._hold_measure_last(n, last_good)
                    return {"stopped": True,
                            "reason": f"{n} 读不到位置超时（最后可信 {last_good:.2f}°）"}
                return {"stopped": True, "reason": f"{n} 走到 {q:.2f}° 超时"}
            time.sleep(POLL_S)

    def _hold_measure_last(self, n: str, last_good: float | None) -> None:
        """读不到位置时：其他关节用 bus.hold_all，正在测的这一颗停在最后可信读数。"""
        self._hold_all_now()
        if last_good is None:
            return
        try:
            self._write_target_raw(n, self._cfg()[n].turns(float(last_good)))
        except Exception:  # noqa: BLE001
            pass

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
        m["write_limits_ok"] = False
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
            if n == "J2" and safe_hi < J2_SAFE_MIN_DEG:
                warnings.append({"joint": "J2", "level": "red",
                                 "text": f"J2 运动中限位小于 {J2_SAFE_MIN_DEG:g}°：停机分步下降的下限要 PC 重算，47.4 先别做"})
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
        # 61.1 第 3 条：第 6 步“存结果”也要六颗都记过零、方向都对了点过。
        self._require_directions()
        self._require_direction_ok()
        if measurements is None:
            measurements = b.get("measurements") or {}
        if limits is not None:
            # 60.1 第 13 条：页面上三层限位还是原来那一份（没手改限位）而接触角
            # 改过时，存之前自动按碰到的角度重算一次；手改过限位（和旧值不同）就
            # 保留手改的数。
            if self._limits_equal(limits, b.get("limits") or {}):
                try:
                    recalc = self.compute_limits(measurements, overlay_saved=False)
                    limits = recalc["limits"]
                    measurements = recalc["measurements"]
                except Exception:  # noqa: BLE001
                    pass
            # 60.1 第 13 条：六行三层都齐，先核再存；不对的不许存。
            clean = self._validate_limits_rows(limits, measurements,
                                               require_contacts=False)
            warnings = self._warnings_for(measurements, clean)
            raw = self._raw()
            blk = raw.setdefault("calibration", {})
            m = dict(blk.get("m59") or {})
            m["measurements"] = measurements
            m["limits"] = clean
            m["results_warnings"] = warnings
            m["write_limits_ok"] = False
            m["step"] = max(int(m.get("step") or 0), 6)
            blk["m59"] = m
            self._save(raw, "59 结果表手改")
            self.msg = "结果已存" + (f"（有 {len(warnings)} 条提示）" if warnings else "")
            return {"ok": True, "msg": self.msg, "warnings": warnings,
                    "calib59": self.snapshot()}
        # 按接触角计算，并按 §7 规则重算；这一步不覆盖手填的限位（手填走上面那一支）。
        res = self.compute_limits(measurements, overlay_saved=False)
        warnings = self._warnings_for(res["measurements"], res["limits"])
        raw = self._raw()
        blk = raw.setdefault("calibration", {})
        m = dict(blk.get("m59") or {})
        m["measurements"] = res["measurements"]
        m["limits"] = res["limits"]
        m["results_warnings"] = warnings
        m["write_limits_ok"] = False
        m["step"] = max(int(m.get("step") or 0), 6)
        blk["m59"] = m
        self._save(raw, "59 结果表存")
        self.msg = "结果已存" + (f"（有 {len(warnings)} 条提示）" if warnings else "")
        return {"ok": True, "msg": self.msg, "warnings": warnings,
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
        self._stop.clear()
        b = self._block()
        if int(b.get("step") or 0) < 6:
            raise Calib59Error("第 6 步结果还没存：先在第 6 步点“存结果”")
        meas = b.get("measurements") or {}
        lims = b.get("limits") or {}
        # 60.1 第 10/13 条：J2–J5 两头都要有（测的或手填的）；六行三层先全部核完。
        lims = self._validate_limits_rows(lims, meas, require_contacts=True)
        self._require_powered_off("写限位")
        use_j2 = b.get("j2_6a") if j2_6a is None else bool(j2_6a)
        with self.lock:
            self._busy = True
            self.action = "write_limits"
        rows = []
        self._disable_req = False
        try:
            for n in JOINTS:
                # 61.1 第 7 条：第 7 步每颗之间看一下停；按停/全部失能以后不再往下写。
                if self._stop.is_set():
                    raise Calib59Error("已按停：第 7 步不再往下写")
                if self._disable_req:
                    raise Calib59Error("已经点过全部失能：第 7 步不再往下写")
                if not self._all_powered_off("第 7 步"):
                    raise Calib59Error("有电机还在保持：第 7 步不再往下写")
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
                # 这一次写的结果才算；上一次成功留下的旧回读不能继续算数。
                readback = {}
                for r in ok_rows:
                    n = r["name"]
                    raw["joints"][n]["eeprom_limits_deg"] = r["eeprom_deg"]
                    raw["joints"][n]["soft_limits_deg"] = lims[n]["soft"]
                    raw["joints"][n]["safe_limits_deg"] = lims[n]["safe"]
                    readback[n] = r["raw_turns"]
                m59["eeprom_written_at"] = _now()
                m59["eeprom_readback"] = readback
                m59["write_limits_ok"] = not bad and len(ok_rows) == len(JOINTS)
                m59["step"] = max(int(m59.get("step") or 0), 7)
                blk["m59"] = m59
                self._save(raw, "59 写 EEPROM 限位")
            elif not bad:
                pass
            else:
                raw = self._raw()
                blk = raw.setdefault("calibration", {})
                m59 = dict(blk.get("m59") or {})
                m59["write_limits_ok"] = False
                m59["eeprom_readback"] = {}
                blk["m59"] = m59
                self._save(raw, "59 写 EEPROM 限位（失败）")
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
        b0 = self._block()
        if not b0.get("write_limits_ok"):
            raise Calib59Error(
                "第 7 步还没六颗都写成功并回读对上：不能读搁架位置")
        if self._busy or self.moving:
            raise Calib59Error("正在忙，先等或按停")
        self._stop.clear()
        if int(b0.get("step") or 0) < 7:
            raise Calib59Error("第 7 步还没写完：不能读搁架位置")
        self._require_powered_off("读搁架位置")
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
        # 64.1 第 3 条：下限从 park.json 读（PC 12-19 定 146.0），不写死 151.9
        z_min = _descent_min_z()
        if h - z_min < H_ABOVE_LIMIT_MIN:
            warnings.append(f"h−{z_min:g}={h - z_min:.2f} < {H_ABOVE_LIMIT_MIN:g}：47.4 先别做，告诉 PC")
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
        m59["park_saved_connect_seq"] = int(getattr(self.ex, "connect_seq", 0))
        m59["park_connect_id"] = getattr(self.ex, "boot_id", "")
        m59["park_saved_at"] = _now()
        blk["m59"] = m59
        self._save(raw, "59 存搁架位置")
        self.msg = (f"搁架位置已存：q1p={q1:+.2f}°，h={h:.2f} mm"
                    + (f"；提示：{'；'.join(warnings)}" if warnings else ""))
        return {"ok": True, "saved": True, "warnings": warnings,
                "q": qs, "h": h, "calib59": self.snapshot()}

    # ------------------------------------------------------------ 第 9 步：核零点
    def check_zero(self, power_cycle_confirmed: bool = False) -> dict:
        self._require_active()
        b = self._block()
        if not b.get("write_limits_ok"):
            raise Calib59Error("第 7 步六颗限位还没写成功并回读对上：先重做第 7 步")
        self._require_directions()
        self._require_direction_ok()
        pr = b.get("park_result") or {}
        if not pr.get("saved"):
            raise Calib59Error("搁架位置还没存（第 8 步）：先存了再核零点")
        parked = pr.get("q")
        if not parked or len(parked) != 6:
            raise Calib59Error("还没读/存搁架位置（第 8 步）")
        if not power_cycle_confirmed:
            raise Calib59Error("先勾“已经拉空开断电 ≥10 s 再上电”，再核零点")
        if self._busy or self.moving:
            raise Calib59Error("正在忙，先等或按停")
        self._stop.clear()
        saved_seq = b.get("park_saved_connect_seq")
        if saved_seq is None:
            raise Calib59Error("第 8 步以后没有看到总线断开重连：先断电重上电、重新连接")
        same_boot = (str(getattr(self.ex, "boot_id", "") or "")
                     == str(b.get("park_connect_id") or ""))
        if same_boot and int(getattr(self.ex, "connect_seq", 0)) <= int(saved_seq):
            raise Calib59Error(
                "第 8 步以后没有看到总线断开重连：先拉空开断电 ≥10 s、"
                "上电并重新连接，再核零点")
        self._require_powered_off("核零点")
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
            m59["active"] = False
            blk["state"] = "calibrated"
            blk["calibrated_at"] = _now()
            self._reset_mock_calibration_flags()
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
        self._last_stop_at = time.monotonic()
        try:
            # 62.2 第 2 条：startup_done 是假（第 0、7 步搁架上的零扭矩那一步）
            # 不调 hold_all，和基础 stop_all 一致；调用方（motion）自己停住。
            if (self.moving or self._busy) and (
                    self.ex.bus is not None
                    and getattr(self.ex.bus, "startup_done", False)):
                self._hold_all_now()
        except Exception:  # noqa: BLE001
            pass
        self.msg = reason or "已按停：原地保持"

    def stop_guard_active(self) -> bool:
        return (self._last_stop_at > 0.0
                and time.monotonic() - self._last_stop_at < ENABLE_STOP_GUARD_S)

    def stop_for_disable(self, timeout: float = 2.0) -> None:
        """60.1 第 14 条：全部失能前先让标定线程停下来。"""
        self._disable_req = True
        self._stop.set()
        th = self._thread
        if th is not None and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=timeout)

    def _reset_mock_calibration_flags(self) -> None:
        try:
            bus = self.ex.bus
            if bus is not None and getattr(bus, "is_mock", False):
                bus.calibration_mode = False
                bus.profile_applies = False
                bus.drive_lag_s = 0.0
                bus.realistic = False
                bus.gravity_drop = False
        except Exception:  # noqa: BLE001
            pass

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
