#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第六十四节（P50）自检：64.1 第 1、3、4 条，每条带条号。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s64_selfcheck.py

用**真机那份配置**（59.3 标定后的 config/metal/joints.json、park.json 的临时副本）：
h = 149.592、下限 146.0、J2 ±92。做法照 52.6 / 54.6：临时配置副本、mock 执行器、真的函数。
"""
from __future__ import annotations


import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import shutil as _shutil
import tempfile as _tempfile
from arm import config as cfgmod    # noqa: E402

# 64.1 第 4 条要的是**真机那份配置**（已标定）：只把 config/metal 拷到临时目录、CONFIG_DIR 指过去，
# **不调 calibrate_all_mock**（它会把 J2 的三层写回设计值 ±95/±90/±88，s64 就测不到 ±92）。
_TMP = Path(_tempfile.mkdtemp(prefix="s64_cfg_"))
for _f in cfgmod.CONFIG_DIR.glob("*.json"):
    _shutil.copy2(_f, _TMP / _f.name)
cfgmod.CONFIG_DIR = _TMP
cfgmod.BACKUP_DIR = Path(_tempfile.mkdtemp(prefix="s64_bak_"))

import time as _time                    # noqa: E402
import copy as _copy                    # noqa: E402
from arm import calibration as CAL  # noqa: E402
from arm.executor import Executor       # noqa: E402

PREREQ = {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True}


def new_exec() -> Executor:
    ex = Executor()
    ex.connect("mock")
    base = _copy.deepcopy(ex.park_cfg)
    base["park_taught"] = True
    base["auto_park_disabled"] = False      # 自检里让停机跑得起来
    base["contact_j4_z"] = None
    ex.park_cfg = _copy.deepcopy(base)
    ex.bus.clear_faults()
    return ex


def run_park(ex: Executor, wait_s: float = 120.0) -> dict:
    ex.park(False, dict(PREREQ))
    t0 = _time.monotonic()
    while _time.monotonic() - t0 < wait_s:
        if (ex.park_step or {}).get("phase") in ("parked", "aborted", "catch_failed",
                                                 "contact_mismatch", "disable_aborted", "error",
                                                 "disable_failed"):
            break
        _time.sleep(0.1)
    _time.sleep(0.2)
    return dict(ex.park_step or {})


class _P:                     # s64 里用到的 park_272_check 的那两个函数（不 import 它，见上）
    new_exec = staticmethod(new_exec)
    run_park = staticmethod(run_park)


FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""))
    if not ok:
        FAILS.append(name)
    return ok


def _park(e, seat_z: float, z_min: float) -> dict:
    e.park_cfg = dict(e.park_cfg, descent_min_j4_z=z_min)
    e.mock_seat_z = float(seat_z)
    return run_park(e)


def main() -> int:
    print("\n== 64.1 第 1、3 条：配置里的数 ==")
    raw = cfgmod.load_joints()
    j2 = raw["joints"]["J2"]
    check("s64_1_j2_limits J2 三层 = EEPROM ±99 / 软件 ±94 / 运动中 ±92",
          j2["eeprom_limits_deg"] == [-99.0, 99.0] and j2["soft_limits_deg"] == [-94.0, 94.0]
          and j2["safe_limits_deg"] == [-92.0, 92.0]
          and (raw["calibration"]["m59"]["limits"]["J2"] == {"eeprom": [-99.0, 99.0], "soft": [-94.0, 94.0], "safe": [-92.0, 92.0]}),
          f"{j2['eeprom_limits_deg']} {j2['soft_limits_deg']} {j2['safe_limits_deg']}")
    from arm import calib59 as C59
    check("s64_1_design_cap calib59.DESIGN_CAP['J2'] = 99、J2 判据 90°",
          C59.DESIGN_CAP["J2"] == 99.0 and C59.J2_SAFE_MIN_DEG == 90.0,
          f"DESIGN_CAP J2={C59.DESIGN_CAP['J2']} J2_SAFE_MIN_DEG={C59.J2_SAFE_MIN_DEG}")
    pk = cfgmod.load_park()
    check("s64_3_park_json park.json：descent_min_j4_z = 146.0、名义接住高度 149.592",
          float(pk["descent_min_j4_z"]) == 146.0 and abs(float(pk["nominal_contact_j4_z"]) - 149.592) < 1e-6,
          f"下限 {pk.get('descent_min_j4_z')} h {pk.get('nominal_contact_j4_z')}")
    st = CAL.status()
    check("s64_1_gate 门槛照旧开着（calibration.state = calibrated、status.done 是真、门槛不重新关）",
          st["done"] and raw["calibration"].get("state") == "calibrated", f"done={st['done']} missing={st['missing']}")

    print("\n== 64.1 第 4 条：真机配置停两次 ==")
    h = float(pk["nominal_contact_j4_z"])
    e = new_exec()
    step = _park(e, h, 146.0)
    ok_a = step.get("phase") == "parked" and step.get("park_result") == "parked"
    check("s64_4_parked_146 下限 146.0：要接住、park_result = parked", ok_a,
          f"phase={step.get('phase')} park_result={step.get('park_result')} z={step.get('z')} contact_z={step.get('contact_z')}")
    e.disconnect()

    e = new_exec()
    step = _park(e, h, 151.9)
    ok_b = step.get("phase") == "catch_failed"
    check("s64_4_catch_failed_151_9 对照：下限改回 151.9 → 走到 catch_failed（证明改对了地方）", ok_b,
          f"phase={step.get('phase')} park_result={step.get('park_result')} z={step.get('z')}")
    e.disconnect()

    print("\n== 64.3 第 4 条：围栏 --check ==")
    import subprocess
    r = subprocess.run([sys.executable, str(ROOT / "tools" / "fence_bodies_from_urdf.py"), "--check"],
                       capture_output=True, text=True, env={**__import__("os").environ, "ARM_CONFIG": "metal"})
    out = r.stdout or ""
    check("s64_3_4_fence_check --check 退出 0：漏拦没有、乐观没有；假拦只报个数",
          r.returncode == 0 and "漏拦：没有" in out and "乐观（围栏体比 URDF 高" not in out
          and "假拦 " in out and "不算不过" in out,
          " | ".join(x.strip()[:60] for x in out.strip().splitlines()[-5:]))

    print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
    for f in FAILS:
        print("  没过：" + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
