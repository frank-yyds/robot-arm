
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A9 自检（mock）：18.3 停机侧的三条。

1. 教的点在 +y 侧时，收拢点、预备点也都在 +y 侧（q1 同一个值）；
2. 故意把 park_side 和教的 q1 设成相反，要拒绝停机；
3. 接触高度和记录值差 6 mm 要原地保持（判定 mismatch），4 mm 通过。

用法：
    cd arm-control && python3 tools/park_side_check.py
"""
from __future__ import annotations

import copy
import json
import shutil
import tempfile
import time
from pathlib import Path
import sys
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


def _pretend_calibrated_if_metal():
    """52.6 第 1 条：把配置整份复制到临时目录，在副本里按 47.3 的格式写六颗的记录。"""
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from arm import config as cfgmod
    if cfgmod.machine() != "metal":
        return None
    tmp = Path(tempfile.mkdtemp(prefix="park_side_cfg_"))
    for f in cfgmod.CONFIG_DIR.glob("*.json"):
        shutil.copy2(f, tmp / f.name)
    cfgmod.CONFIG_DIR = tmp
    from arm.calib import calibrate_all_mock
    calibrate_all_mock()
    return tmp



def main():
    ex = Executor()
    # 52.6 第 1 条：金属臂配置没标定完，门槛会先拒绝停机——这里用一份“已标定”的
    # 临时副本跑（照 47.3 工具自己的写盘函数生成；用完还原）
    _tmp = _pretend_calibrated_if_metal()
    ex.connect("mock")
    base = copy.deepcopy(ex.park_cfg)
    # 确保是“教过、+y 侧”
    base["park_taught"] = True
    base["poses"]["park"] = [92.181, 82.5527, 1.554, 45.4724, 0.0024, 0.0012]
    for key in ("tuck", "pre"):
        base["poses"][key][0] = 92.181
    base["park_side"] = 1
    base["contact_j4_z"] = None
    ex.park_cfg = copy.deepcopy(base)
    pk = ex.park_config()
    q1s = {k: pk["poses"][k][0] for k in ("tuck", "pre", "park")}
    ok1 = (pk["park_side"] == 1 and len(set(round(v, 2) for v in q1s.values())) == 1
           and all(v > 0 for v in q1s.values()) and pk["park_consistency"]["ok"])
    # 2) park_side 和教的 q1 相反 → 拒绝
    bad = copy.deepcopy(base)
    bad["park_side"] = -1
    ex.park_cfg = bad
    refused = False
    try:
        ex.park(False, {"gripper_empty": True, "workspace_clear": True, "shelf_ready": True})
    except Exception as exc:  # noqa: BLE001
        refused = "停机点配置对不上" in str(exc)
    # 3) 接触高度
    ex.park_cfg = copy.deepcopy(base)
    ex.park_cfg["contact_j4_z"] = 146.0
    v6, d6 = ex._contact_height_decision(140.0)
    v4, _ = ex._contact_height_decision(142.0)
    v0, _ = ex._contact_height_decision(146.0)
    ex.park_cfg["contact_j4_z"] = None
    vf, _ = ex._contact_height_decision(140.0)
    ok3 = (v6 == "mismatch" and v4 == "ok" and v0 == "ok" and vf == "first")
    checks = [
        ("教的点在 +y 侧，收拢/预备/停机 q1 一致且在 +y 侧", ok1,
         f"side={pk['park_side']} q1={q1s}"),
        ("park_side 和教的 q1 相反 → 拒绝停机", refused,
         "拒绝" if refused else "没拦"),
        ("接触高度差 6 mm 原地保持、4 mm 通过、第一次要记录", ok3,
         f"6mm={v6}, 4mm={v4}, 0mm={v0}, 未记录={vf}；6mm 说明={d6}"),
    ]
    # 4) parked_q 无效标记：扶持停机后必须硬拦
    ex.park_state = {"parked_q": [0.0] * 6, "valid": False, "ts": "test"}
    chk = ex._park_check([0.0] * 6)
    ok4 = (chk.get("has_parked") and chk.get("ok") is False
           and "正常停机" in str(chk.get("reason")))
    checks.append(("parked_q 无效（扶持停机后）→ 硬拦并说明", ok4, str(chk.get("reason"))[:60]))
    ex.park_state = {"parked_q": [0.0] * 6, "valid": True, "ts": "test"}
    chk2 = ex._park_check([0.0] * 6)
    checks.append(("parked_q 有效 → 正常比对", bool(chk2.get("ok")), str(chk2.get("ok"))))
    ok = all(c[1] for c in checks)
    for name, passed, detail in checks:
        print(f"  {'过' if passed else '没过'}：{name}（{detail}）")
    print("结果：", "过" if ok else "没过")
    ex.disconnect()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
