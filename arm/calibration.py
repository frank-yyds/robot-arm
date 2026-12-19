#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""52.1：一个地方判“现在允许干什么”（47.1 第 2 条 e 的门槛，P39 加强）。

以前“金属臂标定完没有”只看 ``eeprom_limits_deg`` 有没有值，而金属臂配置里六颗
都预填了 §7 的设计值，所以这一项永远算过。现在按 47.3 写下的**记录**判：

* 金属臂 ``joints.json`` 里 ``eeprom_limits_deg`` 清成 null；§7 的设计值只放在
  ``eeprom_limits_design_deg``，只给 47.3 第 4 条“和 §7 取较窄”用，门槛不看它；
* 每颗有一份 47.3 的记录（``calibration.<关节>``），六颗六项都齐才算标定完：
  ``sign``（两次手拨一致）、``sign_votes``、``zero_method`` + ``zero_date``、
  ``offset_deg``、``offsets``（检查清单要求的文件、函数名）、
  ``eeprom_limits_deg`` + ``eeprom_written_at`` + ``eeprom_readback``（回读比对
  成功的日期）、``soft_limits_deg``、``safe_limits_deg``。
* sign、零点、限位只要有一项是从别处来的（配置里手填的、灯自检写的），记录里就
  没有对应字段 → 不算。``_calibrated``/``_calibrated_at`` 这种总开关不再作数。

``ARM_CONFIG`` 不是 metal 时门槛恒过（旧臂配置不动，52 节开头）。

另外放这里的东西（都只给执行器内部用）：
* ``force_continue_allowed()``：强制继续令牌（52.1 第 5 条）；
* ``hb_pause_window()``：52.1 第 6 条“暂停期间看门狗照常 sleep”的上限。
"""
from __future__ import annotations

import copy
import datetime as _dt
import json
import re
import threading
import time
from pathlib import Path

from . import config as cfgmod

# 47.3 第 3 条 c：设零后回读 |q| < 0.05°
ZERO_REQ_DEG = 0.05
# 52.2 第 4 条：设零存 EEPROM 以后回读比对
EEPROM_ZERO_TOL_DEG = 0.05

# 52.1 第 4 条 / 52.2 不是“47.3 校准工具”的 API：金属臂没标定完时一律拒绝
FORBIDDEN_WHEN_UNCALIBRATED = {
    "enable": "/api/enable（进保持）",
    "move": "运动 / 点动 / 回零 / 恢复 / 停机 / 离开搁架 / 扶持停机 / 空闲自动动作 / 零扭矩拖动",
    "limits_write": "/api/limits/write",
    "calib_legacy": "16.3 旧校准流程（set_zero / jog / confirm_sign）",
}

# 金属臂没标定完时，网页 47.3 面板里只放行这些（和 52.1 第 2 条逐条对上）
M47_ALLOWED = (
    "零扭矩使能一颗（电流模式 0 A）、读数、失能",
    "清 Homing、设当前位置为零、存 EEPROM",
    "写这一颗的 EEPROM 限位和限速",
    "J2 限流（用户先说“换”）",
)

RECORD_FIELDS = (
    "sign", "sign_votes", "zero_method", "zero_date", "offset_deg",
    "eeprom_limits_deg", "eeprom_written_at", "eeprom_readback",
    "soft_limits_deg", "safe_limits_deg", "offsets",
)

# 52.1 第 5 条：强制继续令牌 30 s 过期
FORCE_TTL_S = 30.0
# 52.1 第 6 条：hb_pause 最长 5 s
HB_PAUSE_MAX_S = 5.0

_DATE_RE = re.compile(r"^\d{4}-\d{2}-\d{2}")


class GateRefused(RuntimeError):
    """门槛拒绝：调用方把原文给网页/脚本（不要改写成别的说法）。"""


# ---------------------------------------------------------------- 读配置
def metal() -> bool:
    return cfgmod.machine() == "metal"


def _joints_raw() -> dict:
    return json.loads((cfgmod.CONFIG_DIR / "joints.json").read_text(encoding="utf-8"))


def calibration_block(raw: dict | None = None) -> dict:
    raw = raw if raw is not None else _joints_raw()
    blk = raw.get("calibration") or {}
    return dict(blk) if isinstance(blk, dict) else {}


def record_missing(raw: dict | None = None) -> dict[str, list[str]]:
    """每颗缺哪几项（六颗全没缺 = 标定完）。旧臂配置不查，返回空。"""
    if not metal():
        return {}
    raw = raw if raw is not None else _joints_raw()
    blk = calibration_block(raw)
    # 第五十九节的新标定模式：第 9 步核零点过了、配置标了 done_at 才算标定完。
    m59 = blk.get("m59")
    if isinstance(m59, dict) and _DATE_RE.match(str(m59.get("done_at") or "")) \
            and m59.get("zero_check_ok"):
        # 54.1 第 10 条同样管 59 这条路（64 补：原来只有旧的逐颗记录拦“自检生成的值”）
        if (m59.get("_selfcheck_generated") or m59.get("selfcheck_written")
                or "自检" in str(m59.get("source") or "")):
            return {n: ["手填 / 自检写的值（m59）"] for n in (raw.get("joint_order")
                                                  or ["J1", "J2", "J3", "J4", "J5", "J6"])}
        return {}
    order = raw.get("joint_order") or ["J1", "J2", "J3", "J4", "J5", "J6"]
    out: dict[str, list[str]] = {}
    for n in order:
        rec = blk.get(n)
        miss: list[str] = []
        if not isinstance(rec, dict) or not rec.get("calibrated_by_47_3"):
            miss = ["记录"]
            out[n] = miss
            continue
        sign = rec.get("sign")
        if sign not in (-1, 1):
            miss.append("sign")
        votes = rec.get("sign_votes") or []
        steps = [int(v[1]) for v in votes
                 if isinstance(v, (list, tuple)) and len(v) > 1]
        if len(steps) < 2 or len(set(steps)) != 1:
            # 47.3 第 3 条 a：手拨两次、两次方向一样 [读数, 方向]
            miss.append("sign 两次手拨一致")
        if not str(rec.get("zero_method") or ""):
            miss.append("零点怎么定的")
        if not _DATE_RE.match(str(rec.get("zero_date") or "")):
            miss.append("零点日期")
        if rec.get("offset_deg") is None:
            miss.append("offset")
        if not rec.get("eeprom_limits_deg") or len(rec["eeprom_limits_deg"]) != 2:
            miss.append("EEPROM 限位")
        if not _DATE_RE.match(str(rec.get("eeprom_written_at") or "")):
            miss.append("EEPROM 写入日期")
        if not rec.get("eeprom_readback") or len(rec["eeprom_readback"]) != 2:
            miss.append("EEPROM 回读比对")
        for key in ("soft_limits_deg", "safe_limits_deg"):
            if not rec.get(key) or len(rec[key]) != 2:
                miss.append(key.split("_")[0] + " 限位")
        if not str(rec.get("offsets") or ""):
            miss.append("offset 来源")
        if rec.get("zero_from_other_arm") or rec.get("limits_from_other_arm"):
            miss += ["从别处抄来的值"]
        elif (rec.get("hand_filled") or rec.get("selfcheck_written")
              or rec.get("_selfcheck_generated")
              or "自检" in str(rec.get("offsets") or "")):
            # 54.1 第 10 条：自检生成的记录一道都不能过门槛——
            # `calibrate_all_mock` 写的是 `_selfcheck_generated`，有的自检在 `offsets`
            # 里写“自检”；这两种都算“不是真标出来的”。
            miss = miss + ["手填 / 自检写的值"]
        # 54.1 第 10 条：记录里的 sign / offset / 限位必须和 joints.<J> 里真正给运动用的
        # 是同一组数（不一样就算没标定）
        try:
            raw = cfgmod.load_joints() or {}
            cur = (raw.get("joints") or {}).get(n) or {}
            if cur.get("sign") is not None and int(cur["sign"]) != int(rec["sign"]):
                miss.append("记录里的 sign 和配置不一致")
            if (cur.get("offset_deg") is not None
                    and abs(float(cur["offset_deg"]) - float(rec["offset_deg"])) > 1e-6):
                miss.append("记录里的 offset 和配置不一致")
            # 55.4 第 4 条：配置里那一项是空的也算不一致（原来跳过）；软限位、运动中限位也比
            for label, ck, rk in (("EEPROM 限位", "eeprom_limits_deg", "eeprom_limits_deg"),
                                  ("软限位", "soft_limits_deg", "soft_limits_deg"),
                                  ("运动中限位", "safe_limits_deg", "safe_limits_deg")):
                cv, rv = cur.get(ck), rec.get(rk)
                if not (isinstance(cv, (list, tuple)) and len(cv) == 2):
                    miss.append(f"配置里没有 {label}（{ck}）")
                elif isinstance(rv, (list, tuple)) and len(rv) == 2:
                    if (abs(float(cv[0]) - float(rv[0])) > 0.01
                            or abs(float(cv[1]) - float(rv[1])) > 0.01):
                        miss.append(f"记录里的{label}和配置不一致")
        except Exception as exc:  # noqa: BLE001
            miss.append(f"比对配置失败：{exc}")
        out[n] = miss
    return out


def status() -> dict:
    """网页、/api/state、启动日志共用的一份门槛状态。"""
    is_metal = metal()
    missing: dict[str, list[str]] = {}
    text = ""
    if is_metal:
        try:
            missing = {k: v for k, v in record_missing().items() if v}
        except Exception as exc:  # noqa: BLE001
            missing = {"配置": [f"读 joints.json 失败：{exc}"]}
        if missing:
            try:
                active_m59 = bool((calibration_block().get("m59") or {}).get("active"))
            except Exception:  # noqa: BLE001
                active_m59 = False
            if active_m59:
                text = ("金属臂正在 59 标定：按标定页第 0–9 步做完；"
                        "没做完以前不进入正常使能/运动")
            else:
                text = ("金属臂还没校准完：差 " + "、".join(missing)
                        + "。只开放 59 标定页（先点“开始标定”，按第 0–9 步做）")
    return {"metal": is_metal, "done": not missing, "missing": missing,
            "text": text, "by_record": True,
            "allowed": list(M47_ALLOWED),
            "record_fields": list(RECORD_FIELDS)}


def gate() -> dict:
    st = status()
    if not st["done"]:
        raise GateRefused(st["text"])
    return st


def require_calibrated(what: str = "") -> None:
    """所有会写电机的入口都先调它（52.1 第 1 条）。旧臂恒过。"""
    if not metal():
        return
    st = status()
    if not st["done"]:
        raise GateRefused(st["text"] + (f"（这一条是 {what}）" if what else ""))


# ---------------------------------------------------------------- 写记录（47.3 工具用）
def _save_joints(raw: dict) -> None:
    path = cfgmod.CONFIG_DIR / "joints.json"
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(raw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)


def ensure_m47_record(joint: str) -> dict:
    blk = calibration_block()
    rec = blk.get(joint)
    return dict(rec) if isinstance(rec, dict) and rec.get("calibrated_by_47_3") else {}


def update_m47_record(joint: str, **fields) -> dict:
    """47.3 工具**全部成功以后**才调它（52.2 第 4 条：任何一步失败都不写配置）。"""
    if not metal():
        raise GateRefused("47.3 只许在金属臂配置下写记录")
    raw = _joints_raw()
    raw.setdefault("calibration", {})
    rec = raw["calibration"].get(joint)
    if not isinstance(rec, dict):
        rec = {}
    rec.update(fields)
    rec["calibrated_by_47_3"] = True
    rec["record_version"] = 1
    raw["calibration"][joint] = rec
    _save_joints(raw)
    return dict(rec)


def reset_m47_records(joints) -> None:
    raw = _joints_raw()
    raw.setdefault("calibration", {})
    for n in joints:
        raw["calibration"].pop(n, None)
    _save_joints(raw)


# ---------------------------------------------------------------- 52.1 第 5 条：强制继续
class ForceTokens:
    """强制继续令牌：30 s 内、只对下一条运动命令有效。

    断开、重连、出现任何新的中止，都清掉全部令牌；不接受 "all"（网页让用户逐项勾选）。
    """

    def __init__(self, ttl_s: float = FORCE_TTL_S):
        self.ttl_s = float(ttl_s)
        self._tokens: dict[str, dict] = {}
        self._lock = threading.RLock()

    def clear(self, why: str = "") -> list[str]:
        with self._lock:
            keys = sorted(self._tokens)
            self._tokens = {}
        return keys

    def grant(self, keys, note: str) -> dict:
        if isinstance(keys, str):
            keys = [keys]
        keys = [str(k) for k in (keys or [])]
        if "all" in keys:
            raise GateRefused('强制继续不接受 "all"：网页上逐项勾选要放掉哪一条')
        if not keys:
            raise GateRefused("强制继续要指定放掉哪几条拦")
        if not str(note or "").strip():
            raise GateRefused("强制继续要写一句“为什么可以继续”（会记进事件）")
        now = time.monotonic()
        with self._lock:
            for k in keys:
                self._tokens[k] = {"at": now, "note": str(note)[:200]}
        return {"keys": keys, "ttl_s": self.ttl_s}

    def _prune(self, now: float) -> None:
        for k in [k for k, v in self._tokens.items() if now - float(v["at"]) > self.ttl_s]:
            self._tokens.pop(k, None)

    def peek(self, key: str) -> bool:
        with self._lock:
            self._prune(time.monotonic())
            return key in self._tokens

    def take(self, key: str) -> bool:
        """取用一次（取走就没了；过期的先清）。"""
        with self._lock:
            self._prune(time.monotonic())
            return self._tokens.pop(key, None) is not None

    def snapshot(self) -> dict:
        with self._lock:
            self._prune(time.monotonic())
            return copy.deepcopy(self._tokens)


def force_continue_allowed() -> None:
    """金属臂没标定完时拒绝强制继续（52.1 第 5 条）。"""
    if metal():
        require_calibrated("强制继续")


def today() -> str:
    return _dt.date.today().isoformat()


def now_stamp() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")
