#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""工程路径与配置读取。

41.1（2026-12-04）：两套配置并存。
    * 旧臂（打印件，geometry 正式用）：`config/joints.json`、`config/tcp.json`、
      `urdf/gluon_2l6_4l3.urdf`、`config/park.json` —— 路径和内容都不变；
    * 金属臂（名义版，只进 mock）：`config/metal/` 下同名文件。
选哪一套由环境变量 `ARM_CONFIG`（= `old` / `metal`）定，启动时必须明确选，不设默认值；
不选、或者选了不认识的名字，执行器不启动（见 `select()`）。
金属臂这一轮只准备参数和 mock 自检，上真臂等 PC 的实测版（41.4）。
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# 旧臂配置：文件位置不动
CONFIG_DIR = ROOT / "config"
URDF = ROOT / "urdf" / "gluon_2l6_4l3.urdf"
PARK = CONFIG_DIR / "park.json"
WEB_DIR = ROOT / "web"
# 52.2 第 9 条：47.3“从零开始”清空配置之前，整份备份放这里（项目外，不占配置目录）。
# 自检把 ROBOT_ARM_BACKUP_DIR 指到临时目录。
BACKUP_DIR = Path(os.environ.get("ROBOT_ARM_BACKUP_DIR")
                  or "~/robot-arm-data/配置备份").expanduser()
RUNS_DIR = ROOT / "runs"
MODELS_DIR = ROOT / "models"

# ---------------- 41.1 两套配置 ----------------
ENV_ARM_CONFIG = "ARM_CONFIG"
MACHINES = {            # 名字 → (配置目录, URDF, 停机/搁架文件)
    "old": (CONFIG_DIR, ROOT / "urdf" / "gluon_2l6_4l3.urdf", CONFIG_DIR / "park.json"),
    "metal": (CONFIG_DIR / "metal", ROOT / "urdf" / "gluon_2l6_metal.urdf",
              CONFIG_DIR / "metal" / "park.json"),
}
MACHINE = "old"          # 由 select() 按环境变量填；没有 select() 过就按旧臂（老脚本用）
# 52.5 第 8 条：这些是执行器自己写的运行时状态，配置改动监控不看它们
RUNTIME_FILES = {"park_state.json", "disabled_latch.json"}
MACHINE_SELECTED = False



class MachineNotSelected(RuntimeError):
    """41.1：没选配置（或选了不认识的名字），不启动。"""


def select(name: str | None = None) -> str:
    """选定本次用的配置。name 为 None 时读环境变量 ARM_CONFIG。"""
    global MACHINE, MACHINE_SELECTED, CONFIG_DIR, URDF, PARK
    raw = name if name is not None else os.environ.get(ENV_ARM_CONFIG)
    if raw is None or str(raw).strip() == "":
        raise MachineNotSelected(
            f"没有选配置：请设环境变量 {ENV_ARM_CONFIG}=old（旧臂）或 =metal（金属臂）；"
            "不设默认值，不选就不启动")
    key = str(raw).strip().lower()
    if key not in MACHINES:
        raise MachineNotSelected(
            f"{ENV_ARM_CONFIG}={raw!r} 不认识：只能是 old 或 metal")
    MACHINE = key
    MACHINE_SELECTED = True
    CONFIG_DIR, URDF, PARK = MACHINES[key]
    return key


def select_from_env() -> str:
    """启动入口用：没选就抛 MachineNotSelected（执行器据此不启动）。"""
    return select()


def machine() -> str:
    return MACHINE


if os.environ.get(ENV_ARM_CONFIG, "").strip():
    # 41.1：进程一启动就把环境变量里的选择生效（执行器、run 脚本、自检都一样）
    select(os.environ[ENV_ARM_CONFIG])


def load_json(path: Path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {} if default is None else default


def load_joints() -> dict:
    return load_json(CONFIG_DIR / "joints.json", {})


def load_tcp() -> dict:
    return load_json(CONFIG_DIR / "tcp.json", {})


def load_executor() -> dict:
    """执行器配置（52.5 第 1 条：两套都从 config/executor.json 读，和哪套臂无关）。"""
    return load_json(executor_path(), {})


def executor_path() -> Path:
    """52.5 第 1 条：executor.json 里是 ECB 地址、端口、目录这些，**和哪套臂无关**，
    两套都从 config/executor.json 读。以前金属臂去 config/metal/ 找，找不到就全用
    代码默认值（control_stale_s 变成 3.0，47.3 每个确认框都可能把校准会话踢掉）。"""
    return CONFIG_DIR.parent / "executor.json"



def load_park() -> dict:
    return load_json(CONFIG_DIR / "park.json", {})


def load_park_state() -> dict:
    return load_json(CONFIG_DIR / "park_state.json", {})


# ---------------------------------------------------------------------------
# 54.1 第 10 条：自检不许写真配置
# ---------------------------------------------------------------------------
# 自检一律把配置整份复制到临时目录、把 CONFIG_DIR 指过去（52.6 第 1 条）。这里再加一道：
# 设了 ARM_SELFCHECK=1 的时候，只要写文件的路径还在**项目里的 config/** 下，就抛错。
SELFCHECK_ENV = "ARM_SELFCHECK"
_REAL_CONFIG_DIR = ROOT / "config"


def selfcheck_mode() -> bool:
    return str(os.environ.get(SELFCHECK_ENV) or "").strip() not in ("", "0", "false")


def _in_real_config(path) -> bool:
    try:
        p = Path(path).resolve()
    except Exception:  # noqa: BLE001
        return False
    try:
        real = _REAL_CONFIG_DIR.resolve()
    except Exception:  # noqa: BLE001
        return False
    return p == real or real in p.parents


def guard_write(path) -> None:
    """写配置文件前的守卫：自检模式下写项目里的 config/ 就抛错。"""
    if selfcheck_mode() and _in_real_config(path):
        raise RuntimeError(
            f"自检（{SELFCHECK_ENV}=1）不许写项目里的配置：{path}。"
            "照 52.6 第 1 条把 config/ 整份复制到临时目录、把 CONFIG_DIR 指过去。")


def save_park_state(data: dict) -> None:
    guard_write(CONFIG_DIR / "park_state.json")
    (CONFIG_DIR / "park_state.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def load_disabled_latch() -> dict:
    """27.2 第 3 条：这一次上电里已经失能过的锁存（断电重上电才清）。"""
    return load_json(CONFIG_DIR / "disabled_latch.json", {})


def save_disabled_latch(data: dict) -> None:
    guard_write(CONFIG_DIR / "disabled_latch.json")
    if not data:
        try:
            (CONFIG_DIR / "disabled_latch.json").unlink()
        except FileNotFoundError:
            pass
        return
    (CONFIG_DIR / "disabled_latch.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")


def save_park(data: dict) -> None:
    """原子写本套配置的 park.json（记录教的停机位置）。"""
    path = PARK
    guard_write(path)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n",
                   encoding="utf-8")
    os.replace(tmp, path)


def config_dir_shas() -> dict:
    """39.2 第 3 条：config/ 下每个文件的 sha256（前 12 位），文件名做键。

    每次会话开始写进 meta.json；会话中途变了、又不是执行器自己写的，就记一条事件。
    41.1：金属臂配置在 config/metal/ 下，键加 `metal/` 前缀，两套不混。
    """
    out: dict[str, str] = {}
    try:
        for f in sorted(Path(CONFIG_DIR).glob("*")):
            if f.is_file() and not f.name.endswith((".tmp",)):
                # 52.5 第 8 条：执行器自己的运行时文件不算配置
                if f.name in RUNTIME_FILES:
                    continue
                key = f.name if MACHINE == "old" else f"{MACHINE}/{f.name}"
                try:
                    out[key] = _sha(f)
                except Exception:  # noqa: BLE001
                    out[key] = "?"
    except Exception:  # noqa: BLE001
        pass
    return out


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:12]


def config_version() -> str:
    """关节配置 + TCP 配置 + URDF 的联合版本。任何一个字节变了都会变。"""
    return f"{_sha(CONFIG_DIR / 'joints.json')}-{_sha(CONFIG_DIR / 'tcp.json')}-{_sha(URDF)}"


def config_versions() -> dict:
    # 41.1：选了哪一套写进日志和 /api/state；不选就不启动，所以这里不再静默按旧臂算。
    if not MACHINE_SELECTED:
        raise MachineNotSelected(
            f"没有选配置：请设环境变量 {ENV_ARM_CONFIG}=old 或 =metal")
    return {
        "config_version": config_version(),
        "machine": MACHINE,
        "config_dir": str(CONFIG_DIR),
        "urdf": str(URDF),
        "joints_sha": _sha(CONFIG_DIR / "joints.json"),
        "tcp_sha": _sha(CONFIG_DIR / "tcp.json"),
        "urdf_sha": _sha(URDF),
        "park_sha": _sha(PARK),
        "joints_version": load_joints().get("version", ""),
        "tcp_version": load_tcp().get("version", ""),
        # 52.5 第 1 条：执行器读的是哪个 executor.json（两套都读 config/executor.json）
        "executor_json": str(executor_path()),
    }


def tcp_presets() -> dict:
    return load_tcp().get("presets", {})


def soft_limits() -> tuple[list[float], list[float]]:
    """按 joint_order 返回软件限位（deg）。"""
    cfg = load_joints()
    order = cfg.get("joint_order", ["J1", "J2", "J3", "J4", "J5", "J6"])
    lo, hi = [], []
    for name in order:
        lim = cfg["joints"][name]["soft_limits_deg"]
        lo.append(float(lim[0]))
        hi.append(float(lim[1]))
    return lo, hi


def safe_limits() -> tuple[list[float], list[float]]:
    """安全限位（比软件限位再收 2°），运动/启动实际用这一层。"""
    cfg = load_joints()
    order = cfg.get("joint_order", ["J1", "J2", "J3", "J4", "J5", "J6"])
    lo, hi = [], []
    for name in order:
        j = cfg["joints"][name]
        lim = j.get("safe_limits_deg", j["soft_limits_deg"])
        lo.append(float(lim[0]))
        hi.append(float(lim[1]))
    return lo, hi
