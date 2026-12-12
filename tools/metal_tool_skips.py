# 41.3 第 4 条：16.4a 在金属臂配置下跑时，这些自检项要跳过，并写明原因。
#
# 不是“通过”，是“不适用”。回报里原样列出。
#
# 52.5 第 8 条（P39）改的：
#   * `park_v5_selfcheck.py`、`calib47_selfcheck.py`、`calib47_session_check.py` 在金属臂
#     配置下是**要跑的**（前面 47、52 节做完的），下面不再登记“不适用”；
#   * `task22_offline`、`trend_guard_check`、`task39_selfcheck` 的“不适用”理由是 mock
#     限流回读固定 3.0 A——52.5 第 2 条把 mock 改成按配置回读（金属臂 J2 6 A、J3 8 A）
#     以后这个理由不成立了，所以只登记真正还没过的项；
#   * 每项多一个 `match`：只有这一项的失败输出里出现这些关键字，runner 才写“不适用”；
#     对不上就按真失败显示。
SKIPS = {
    "kinematics_selfcheck.py":
        "这张表是旧臂 §5 的数（J5∩J6 116.5、法兰 144.0 等）；金属臂的 FK 在 "
        "tools/metal_selfcheck.py 第 1 项（A–D 全过，最大 0.0056 mm）。这里报 43 mm 左右"
        "的差是旧表对新几何，属于预期（41.3 第 6 条：旧臂那份表不能改）。",
    "task20_selfcheck.py": "停机回搁架项（20.3、20.9.x）：金属臂按 41.2 第 7 条关掉了它，不适用。",
    "task21_selfcheck.py": "21.6 用到 park()：金属臂按 41.2 第 7 条拒绝停机回搁架，不适用。",
    "tomorrow_walkthrough.py": "走停机流程：金属臂按 41.2 第 7 条拒绝停机回搁架，不适用。",
    "park_side_check.py": "停机/搁架项；金属臂的搁架 v5 已按实测版建好（47.1 c：y −323…−283），但 "
                       "auto_park_disabled 还开着（47.1 第 2 条 f：要等 47.3 第 5 条标定完搁架位置），不适用。"
                       "第四十五节的 mock 自检见 tools/park_v5_selfcheck.py（已换实测版重跑）。",
    "park_272_check.py": "停机/搁架项；金属臂 auto_park_disabled 还开着（47.1 f：等 47.3 第 5 条标定搁架），不适用。"
                       "第四十五节的 mock 自检见 tools/park_v5_selfcheck.py（已换实测版重跑）。",
    "cvp_check.py": "要连真 ECB 读电机；金属臂这一轮不碰真臂（41.1），不适用。",
}
# 52.1 第 3 条：金属臂还没做完 47.3 时，一切“使能/运动”的自检都会被门槛拒（这是对的）。
# 这些项要等 47.3 做完、六颗都有记录以后再跑；现在算“不适用”（理由按门槛原文给）。
GATE_SKIP = {
    "task20_selfcheck.py", "task21_selfcheck.py",
    "task22_offline.py", "tomorrow_walkthrough.py",
    "park_272_check.py", "trend_guard_check.py", "task39_selfcheck.py",
    "hold_fail_check.py", "write_confirm_check.py", "readback_tick_check.py",
    "rec29_check.py", "lock_takeover_check.py", "gravity_drag_selfcheck.py",
}
GATE_REASON = ("金属臂还没做完 47.3（52.1 第 3 条：按记录的门槛），这一项先被门槛拦下——"
               "这是对的，不算失败；47.3 做完以后要重跑这一项。")
GATE_KEY = ("金属臂还没校准完", "门槛", "只开放 47.3")
# 失败输出里要出现的关键字（一个都对不上 = 不是这个登记的理由，按真失败看）
MATCH = {
    "task20_selfcheck.py": ("停机", "park", "回搁架"),
    "task21_selfcheck.py": ("park", "停机"),
    "tomorrow_walkthrough.py": ("停机", "park"),
    "park_side_check.py": ("停机", "park", "搁架"),
    "park_272_check.py": ("停机", "park", "搁架"),
    "kinematics_selfcheck.py": ("mm", "差"),
    "cvp_check.py": ("ECB", "锁", "真机", "应答"),
}


def _gate_first(name: str, output: str) -> bool:
    return bool(name in GATE_SKIP and any(k in (output or "") for k in GATE_KEY))


def note(name: str, output: str = "") -> str:
    # 52.1 第 3 条：失败原因是门槛拦下的，理由就说门槛（比“42.2 第 7 条关掉了停机”更准）
    if _gate_first(name, output):
        return GATE_REASON
    return SKIPS.get(name, "")


def matches(name: str, output: str) -> bool:
    """52.5 第 8 条：登记的“不适用”理由和这次失败对得上吗？"""
    out = output or ""
    if _gate_first(name, out):
        return True          # 门槛拦下 = 这一项现在跑不了，理由对得上
    if name not in SKIPS:
        return False
    keys = MATCH.get(name) or ("",)
    return any(k and k in out for k in keys)
