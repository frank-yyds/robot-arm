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
    "cvp_check.py": "要连真 ECB 读电机；金属臂这一轮不碰真臂（41.1），不适用。",
}
# 52.1 第 3 条：金属臂还没做完 47.3 时，一切“使能/运动”的自检都会被门槛拒（这是对的）。
# 这些项要等 47.3 做完、六颗都有记录以后再跑；现在算“不适用”（理由按门槛原文给）。
# 54.2 第 12 条：这 9 项现在都能在"临时目录里的已标定副本"上真跑（tools 里都加了
# `_use_temp_calibrated_if_metal()`），所以不再登记成"门槛拦下"。
# 只剩下面几项是**真的现在跑不了**，理由逐项写、按用例原文匹配：
GATE_SKIP = {
    # 22.2 的扫描采集要真的动臂、按已知 Kt 反算；PC 54.2 第 12 条说这一项可以等 G3
    "task22_offline.py",
    # 用例 3–5 是趋势保护在 mock 里的取数节奏问题（stash 掉本轮改动也一样 0/20），
    # 要等 G1 真机数据；54.2 第 12 条要求"查清原因再报"，这里如实登记
    "trend_guard_check.py",
}
GATE_REASON = ("54.2 第 12 条：这一项在金属臂的临时已标定副本上仍然跑不了，逐项原因见下；"
               "不写成“通过”，等 PC 定的时机再跑。")
# 按**用例原文**匹配（54.2 第 12 条：不许只按整个脚本判、不许拿“门槛/mm”这种什么都对得上
# 的词判）
GATE_KEY = {
    "task22_offline.py": ("扫描采集+拟合", "Kt", "等 G3"),
    "trend_guard_check.py": ("落后", "背离", "卡住", "0/20"),
}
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
    keys = GATE_KEY.get(name) if isinstance(GATE_KEY, dict) else None
    if name not in GATE_SKIP or not keys:
        return False
    return any(k in (output or "") for k in keys)


NOTE_DETAIL = {
    "task22_offline.py": ("22.2 的扫描采集+拟合要在真臂上按已知 Kt 反算（mock 的电流是造出来的，"
                          "拟合本来就对不上）；PC 54.2 第 12 条说这一项可以等 G3。"),
    "trend_guard_check.py": ("用例 3–5（被推走、堵住、落后兜底）在 mock 里 0/20：把本轮的改动"
                             "stash 掉重跑也一样，不是这轮改坏的；要等 G1 真机数据再查"
                             "（54.2 第 12 条：查清原因再报）。"),
}


def note(name: str, output: str = "") -> str:
    if _gate_first(name, output):
        return NOTE_DETAIL.get(name) or GATE_REASON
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
