#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""阶段一 A 执行器（独立后台程序）。

职责：传输层 + 关节层 + 运动层 + 限位/围栏检查；通过网络接口收命令、推状态。
网页只是它的一个客户端，不直接碰 ECB。

运行：
    python3 -m arm.executor --mock          # 模拟臂
    python3 -m arm.executor                 # 真机，网页里再点连接/使能
    python3 -m arm.executor --host 0.0.0.0 --port 8770   # 给局域网客户端

接口（HTTP/JSON）：
    GET  /api/config                 配置版本、接口信息
    GET  /api/state                  当前状态（轮询兜底）
    GET  /api/events?client_id=...   状态推送（SSE，默认 20 Hz）
    POST /api/acquire                拿控制权 {client_id, config_version}
    POST /api/heartbeat              心跳 {token}
    POST /api/release                释放控制权 {token}
    POST /api/connect                连接 ECB / 模拟
    POST /api/enable                 启动序列（J6→J1 逐个使能）
    POST /api/click                  虚拟点击（按模式预演或直接执行）
    POST /api/plan_click             只规划
    POST /api/execute                执行待执行计划
    POST /api/stop                   中止（原地保持）
    POST /api/jog                    点动
    POST /api/home                   回零位
    POST /api/disable_all            全部失能（二次确认）
    POST /api/move_joints            关节角数组
    POST /api/move_tcp               TCP 位姿
    POST /api/move_through           路径（每段可带下探标记）
    POST /api/tcp /api/yaw /api/exec_mode
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import mimetypes
import secrets
import struct
import sys
import threading
import time
import traceback
import webbrowser
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import calibration
from . import config as cfgmod
from . import gravity
from . import programs as progmod
from . import sweep as sweepmod
# 54.2 第 11 条：逆变器温度最多 1 Hz 读一次（和运动循环抢总线会引出读丢中止）
INV_TEMP_EVERY_S = 1.0

from .calib import (CalibError, CalibSession, _disable_checked,
                    check_zero_after_power as check_zero_47_3,
                    limits_turns, reset_all as reset_47_3_all)
from .calib59 import Calib59, Calib59Error
from .collision import CollisionMonitor
from .fence import Fence
from .joints import JointBus, StartupRefused, load_joint_configs
from .kinematics import RobotModel
from .mock import MockJointBus, VirtualJointBus
from .motion import (Motion, MotionError, PRE_PARK_Z_MM, UNPARK_J2_DEG,
                     park_q2_of_z, park_z_of_q2)
from .sca import MODE_CURRENT, MODE_PROFILE_POSITION, describe_error
from .recorder import Recorder
from .session import Session
from .trace import TraceSampler

MIME = {".js": "text/javascript", ".mjs": "text/javascript",
        ".css": "text/css", ".html": "text/html; charset=utf-8",
        ".json": "application/json", ".svg": "image/svg+xml",
        ".png": "image/png", ".ico": "image/x-icon"}


class AuthError(RuntimeError):
    pass


SHELF_OVERHEAD_CLEAR_MM = 30.0   # 55.2 第 1 条：空闲动作要求离搁架上沿 ≥ 30 mm


class Executor:
    def __init__(self, cfg: dict | None = None):
        self.cfg = dict(cfg or cfgmod.load_executor())
        self.bind_host = self.cfg.get("bind_host", "127.0.0.1")
        self.bind_port = int(self.cfg.get("bind_port", 8770))
        self.ecb_ip = self.cfg.get("ecb_ip", "192.168.1.30")
        self.ecb_port = int(self.cfg.get("ecb_udp_port", 2000))
        self.web_dir = self._path(self.cfg.get("web_dir", "web"))
        self.runs_dir = self._path(self.cfg.get("runs_dir", "runs"))
        self.models_dir = self._path(self.cfg.get("models_dir", "models"))
        self.serve_web = bool(self.cfg.get("serve_web", True))
        self.push_hz = max(10.0, float(self.cfg.get("state_push_hz", 20)))
        # 37.1 第 6 条：空闲自动停机秒数（真 ECB 不许 >600、不许关；mock 可更短）
        self.idle_park_s = float(self.cfg.get("idle_park_s", 600.0))
        # 39.3 第 4 条：idle_hold_max_s 去掉了。10 分钟是用户定的（37.1 第 6 条），
        # 要改先问用户；回零位等降温也照 38.2：等过 10 分钟就让空闲自动停机送回搁架。
        self.trace_hz = max(5.0, min(200.0, float(self.cfg.get("trace_hz", 100))))
        self.trace_seconds = max(1.0, min(60.0, float(self.cfg.get("trace_seconds", 10))))
        self.hb_timeout = float(self.cfg.get("heartbeat_timeout_s", 0.5))
        self.control_stale = float(self.cfg.get("control_stale_s", 3.0))
        self.exec_mode = self.cfg.get("default_exec_mode", "preview")
        # 21.4.4：全局速度倍率；第一次上真机默认 50%，网页可调
        self.speed_scale = max(0.05, min(1.0, float(
            self.cfg.get("motion_speed_scale", 0.5))))
        self.config_version = cfgmod.config_version()
        self.config_info = cfgmod.config_versions()
        self.web_version = self._read_web_version()

        self.robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
        self.joint_cfg = load_joint_configs()
        self.limits = (
            [self.joint_cfg[n].safe_limits_deg[0] for n in self.robot.joint_names],
            [self.joint_cfg[n].safe_limits_deg[1] for n in self.robot.joint_names],
        )
        self.fence = Fence(self.robot,
                           workspace=(cfgmod.load_joints().get("fence_workspace")
                                      or {"x": [-200.0, 600.0], "y": [-400.0, 400.0],
                                          "enabled": False}),
                           bodies=cfgmod.load_joints().get("fence_bodies"))
        self._check_tcp_presets()

        self.bus = None
        self.motion: Motion | None = None
        # 离线/未使能时的零位虚拟模型（只读预演）
        self.preview_bus = VirtualJointBus(self.joint_cfg)
        self.preview_motion = Motion(self.preview_bus, self.robot, self.fence,
                                     self.limits, recorder=None)
        self.recorder: Recorder | None = None
        self.session: Session | None = None
        self.takeover_report: dict | None = None
        self.ecb_allow_force = False
        self._prev_errors: dict[str, int] = {}
        self._capture = None
        self.trace: TraceSampler | None = None
        self.mode = None
        self.ip = ""
        self.msg = "未连接"
        self.connected = False
        self.tcp_preset = cfgmod.load_tcp().get("default", "probe")
        self.yaw_deg = 0.0
        self.preview = None
        self.pending = None
        self._home_preview = None
        self.cache = {}
        self._lock = threading.RLock()
        self._poll_stop = threading.Event()
        self._poll_thread = None
        self._exec_thread = None
        self._exec_lock = threading.Lock()
        self._last_full = 0.0
        # PC 12-22（G1 温度）：每颗保留最近一次全量读到的 temp_c / voltage_v / mode 和读到它的时刻；
        # 快读（full=False）每拍新建状态、这些项是 None，不能把上次全量读到的值冲掉；
        # state 里加 full_age_s（最近一次全量读“读到了数”距今多少秒）。
        self._full_keep: dict[str, dict] = {}
        self._full_ok_at: float | None = None
        self._last_states = {}

        # 20.3：停机线程自己的停止标志；park_active 覆盖整个停机流程
        self._park_stop = threading.Event()
        self.park_active = False

        # 20.6：配置热重载（方案 B：连接期间配置变了就拒绝运动/使能，直到重连）
        self.config_stale = False
        self.config_stale_msg = ""

        # 控制权 / 心跳
        self.owner: str | None = None
        self.token: str | None = None
        self.owner_since = 0.0
        self.last_hb = 0.0
        self.clients: dict[str, float] = {}
        self._watch_stop = threading.Event()
        self._watch_thread = None
        self._calib_active = False
        self.calib = CalibSession(self)
        # 第五十九节：金属臂新标定模式（标定页）
        self.calib59 = Calib59(self)
        # 60.1 第 10 条：第 8 步以后要看到总线断开重连过，才允许核零点。
        self.connect_seq = 0
        # 61.1 第 4 条：执行器每次启动一个编号；第 8 步把它记进配置，执行器重启
        # 以后看到编号不同，即使还没点“重新连接”也算断过电重上电。
        self.boot_id = uuid.uuid4().hex[:16]
        self.drag_active = False
        self.measurements: list[dict] = []
        self._measure_path = self.runs_dir / "measure.csv"

        # 22.2 往返扫描标定 / 22.4 关键点录放 / 22.3 碰撞残差记录
        self.sweep_runner = None
        self.program_store = progmod.ProgramStore(
            self._path(self.cfg.get("programs_dir", "programs")))
        # state 是 20 Hz 推送，不能每拍扫 programs/*.json
        try:
            self._program_names_cache = self.program_store.list()
        except Exception:  # noqa: BLE001
            self._program_names_cache = []
        self.program_points: list[dict] = []
        self.program_loaded: dict | None = None
        self.program_status = {"active": False, "phase": "idle", "name": "",
                               "loops": 0, "loop": 0, "point": 0,
                               "reason": "", "started": None, "finished": None}
        self.collision: CollisionMonitor | None = None
        self._measure_header = False
        self._web_state_lock = threading.Lock()

        # 18.1/18.2/18.3：搁架、末端配置、力矩预检、停机状态
        self.park_cfg = cfgmod.load_park()
        # 39.2 第 3 条：配置改动留痕
        self.cfg_audit: list[dict] = []
        self.cfg_external_notice: dict | None = None
        self._cfg_sha_last: dict = {}
        self._cfg_watch_at = 0.0
        # 39.3 第 1 条：外部命令（G1 脚本）一次 POST 的往返期间，控制方心跳暂停计时。
        # 原来 G1 那几处等 5 s 的 POST（写目标/按停/恢复/预演）会被当成“网页心跳断了”，
        # 执行器当场原地保持。网页（app.js 的 fetch 包装）也会打这两个端点。
        # 52.1 第 6 条：hb_pause 改成按 id 的开始/结束（不再计数）：
        # 每次“开始”带一个 id，最多 5 s，到时自动结束；丢了、“结束”比“开始”先到都没关系。
        self._hb_pauses: dict[str, float] = {}
        self._hb_pause_lost: list[dict] = []
        # 52.1 第 5 条：强制继续改成令牌（30 s 内、只对下一条运动命令有效；不断言过期）
        self.force_tokens = calibration.ForceTokens(calibration.FORCE_TTL_S)
        # 52.1 第 3 条：门槛状态（每拍在 state() 里现算）
        self.calib_gate_cache: dict = {"metal": calibration.metal(), "done": True,
                                       "missing": {}, "text": ""}
        # 52.4 第 4 条：最近一次运动的跟踪落后（执行器自己的口径）给 G1 脚本取
        self.motion_metrics: dict | None = None
        self._track_last: dict = {}
        # 52.4 第 7 条：HTTP 模式下读逆变器温度用的（真机总线才有）
        self.inv_temps: dict = {}
        # 52.5 第 8 条：执行器路径上写盘的运行时文件（配置改动监控别当成外部改动）
        self.runtime_cfg_files = set(getattr(cfgmod, "RUNTIME_FILES",
                                             {"park_state.json", "disabled_latch.json"}))
        self._stop_ctx: dict = {}
        self._abort_key_seen: tuple | None = None   # 55.2 第 3 条：上一次看到的中止状态
        self.write_count = 0                         # 55.3 第 5 条：真机写命令总数
        self._backlash_pending: dict | None = None
        self._backlash_last: dict = {}
        self.scripted_stop_log: list[dict] = []
        self.park_state = cfgmod.load_park_state()
        self.end_effector = "flange"
        self.payload_kg = 0.0
        self.kt = gravity.load_kt()
        self.kt_rows: list[dict] = []
        self.hold = {"since": None, "ratio": 0.0, "warn": ""}
        self._park_thread = None
        # 45.3 第 4 条：mock 的搁架接触高度（真机不看这两个，只看电流）。
        # mock_seat_z = J4 轴降到这个高度时 J2 电流降到 catch_ratio·I₀（=接住）。
        # 47.1 d：取配置里的名义接住高度（实测版 156.0；标定后是 47.3 第 5 条实测的）。
        _nom = self.park_cfg.get("nominal_contact_j4_z")
        self.mock_seat_z = float(_nom) if _nom is not None else 156.0
        self._mock_i0_a: float | None = None
        self.park_step = {"phase": "idle", "reason": "", "z": None, "step": 0,
                          "I0": None, "I2": None, "I1": None, "contact_z": None}
        self.park_block: dict | None = None
        # 37.1 第 6 条：空闲自动停机（用户 2026-11-26 定）
        # 空闲计时从最近一次“会改变臂状态的操作”起算；心跳/state/SSE/trace/只读不算
        self._last_op_at = time.monotonic()
        self._idle_triggered = False
        self._idle_running = False
        self._idle_last_trigger_at = 0.0
        self._idle_blocked_reason = ""
        self._on_shelf = False
        self.j2_bracket = str(getattr(self.joint_cfg.get("J2"), "j2_bracket", "PLA"))
        # 41.1：质点表按配置选（old / metal），和 j2_bracket 一起给运动层
        self.mass_model = gravity.model_of(cfgmod.machine())
        # 24 节 A3b：保持失效检测 / A5：状态/命令记录
        self.hold_guard = {"active": False, "hist": {}, "resent": {},
                           "resend_dist": {}, "since": None}
        self.hold_failure: dict | None = None
        self._poll_tick_hz = 0.0
        self._last_status_at = 0.0
        self._status_period_s = 0.2          # 5 Hz
        self._last_write_event = 0.0
        self._sync_motion_params()

    # ---------------- 路径/配置 ----------------
    def _read_web_version(self) -> str:
        try:
            return str(json.loads((self.web_dir / "version.json").read_text(encoding="utf-8"))
                       .get("version", ""))
        except Exception:  # noqa: BLE001
            return ""

    def _path(self, p: str) -> Path:
        q = Path(p)
        return q if q.is_absolute() else (cfgmod.ROOT / q)

    def refresh_config_version(self, force: bool = False):
        new_version = cfgmod.config_version()
        self.web_version = self._read_web_version()
        if new_version == self.config_version and not force:
            return
        self.config_version = new_version
        self.config_info = cfgmod.config_versions()
        # 20.6 方案 B：连接期间配置变了，不偷偷换一半派生量；
        # 拒绝使能/运动，直到重新 connect。断开时 refresh 才全量重载。
        if self.bus is not None and not force:
            self.config_stale = True
            self.config_stale_msg = (
                "配置已变（joints/tcp/URDF），请重新连接后再使能/运动")
            return
        self.config_stale = False
        self.config_stale_msg = ""
        self.joint_cfg = load_joint_configs()
        self.limits = (
            [self.joint_cfg[n].safe_limits_deg[0] for n in self.robot.joint_names],
            [self.joint_cfg[n].safe_limits_deg[1] for n in self.robot.joint_names],
        )
        # URDF 也可能变了：重连时整条链重建，Fence/预演一起换
        ws = getattr(self.fence, "workspace", None)
        self.robot = RobotModel(cfgmod.URDF, cfgmod.tcp_presets())
        # 41.1：金属臂的围栏体也在 joints.json 的 fence_bodies 里，换了要一起换
        self.fence = Fence(self.robot, workspace=ws,
                           bodies=cfgmod.load_joints().get("fence_bodies"))
        self.park_cfg = cfgmod.load_park()
        self.preview_bus = VirtualJointBus(self.joint_cfg)
        self.preview_motion.bus = self.preview_bus
        self.preview_motion.robot = self.robot
        self.preview_motion.fence = self.fence
        self.preview_motion.limits = (list(self.limits[0]), list(self.limits[1]))
        self.j2_bracket = str(getattr(self.joint_cfg.get("J2"), "j2_bracket", "PLA"))
        self.mass_model = gravity.model_of(cfgmod.machine())
        self.cache = {}
        self.preview = None
        self.pending = None
        self._home_preview = None
        self._sync_motion_params()

    def _check_tcp_presets(self) -> None:
        """41.1 / 41.3：配置里的 TCP 预设 L 和 PC 给的数（§4/§5）对不上就启动时记一条。"""
        want = cfgmod.load_joints().get("tcp_presets_expected") or {}
        self.tcp_preset_problems: list[str] = []
        for name, exp in want.items():
            got = (self.robot.tcp_presets or {}).get(name)
            if not got:
                self.tcp_preset_problems.append(f"少了 TCP 预设 {name}")
                continue
            if abs(float(got.get("L_mm", 0.0)) - float(exp)) > 0.01:
                self.tcp_preset_problems.append(
                    f"TCP {name} 的 L={got.get('L_mm')}，应为 {exp}")
        if self.tcp_preset_problems:
            print("[config] 注意：" + "；".join(self.tcp_preset_problems), flush=True)

    def use_actual(self) -> bool:
        return bool(self.connected and self.motion is not None
                    and getattr(self.bus, "startup_done", False))

    def planning_motion(self):
        return self.motion if self.use_actual() else self.preview_motion

    def start_poll(self):
        if self._poll_thread and self._poll_thread.is_alive():
            return
        self._poll_stop.clear()
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def config_payload(self) -> dict:
        return {
            "config_version": self.config_version,
            "web_version": self._read_web_version(),
            # 41.1：选的是哪一套配置（old / metal），网页据此决定能开哪些按钮
            "machine": cfgmod.machine(),
            **self.config_info,
            "exec_mode": self.exec_mode,
            "default_exec_mode": self.cfg.get("default_exec_mode", "preview"),
            "speed_scale": round(float(self.speed_scale), 3),
            "state_push_hz": self.push_hz,
            "trace_hz": self.trace_hz,
            "trace_seconds": self.trace_seconds,
            "heartbeat_hz": float(self.cfg.get("heartbeat_hz", 5)),
            "heartbeat_timeout_s": self.hb_timeout,
            "control_stale_s": self.control_stale,
            "joint_names": self.robot.joint_names,
            "expected_count": int(cfgmod.load_joints().get("expected_count", 6)),
            "gripper_installed": bool(cfgmod.load_joints().get("gripper_installed", False)),
            "limits": {"lo": self.limits[0], "hi": self.limits[1]},
            "tcp_presets": self.robot.tcp_presets,
            "end_effector": self.end_effector,
            "end_effectors": list(gravity.END_EFFECTORS),
            "payload_kg": self.payload_kg,
            "park": self.park_config(),
            "ecb": {"ip": self.ecb_ip, "port": self.ecb_port},
            "bind": {"host": self.bind_host, "port": self.bind_port},
        }

    # ---------------- 控制权 ----------------
    def touch(self, client_id: str | None):
        if not client_id:
            return
        # 20.4：touch 只说明“这个客户端还连着”，不刷新控制权心跳
        self.clients[client_id] = time.monotonic()

    def acquire(self, client_id: str, version: str, token: str | None = None) -> dict:
        if not client_id:
            raise AuthError("缺 client_id")
        if version != self.config_version:
            raise AuthError(f"配置版本不一致：客户端 {version}，执行器 {self.config_version}；"
                            "拒绝一切运动命令，请刷新/重新拉配置")
        now = time.monotonic()
        if self.owner and self.owner != client_id:
            age = now - self.last_hb
            # 0 = 不自动释放：只要 owner 还在，别的 client 不能抢
            if self.control_stale <= 0 or age < self.control_stale:
                raise AuthError(f"控制权在 {self.owner} 手里（{age:.1f}s 前还有心跳）")
        if self.owner == client_id and self.token:
            # 20.9.5：同一个 client_id 重复 acquire 必须带原 token；
            # 光知道 client_id（/api/state 里公开）不能拿走控制权。
            if token != self.token:
                raise AuthError("client_id 已被占用；重复 acquire 必须带原 token")
            self.last_hb = now
            self.clients[client_id] = now
            return {"token": self.token, "client_id": client_id,
                    "config_version": self.config_version, "exec_mode": self.exec_mode}
        self.owner = client_id
        self.token = secrets.token_hex(12)
        self.owner_since = now
        self.last_hb = now
        self.clients[client_id] = now
        self.msg = f"{client_id} 取得控制权"
        return {"token": self.token, "client_id": client_id,
                "config_version": self.config_version, "exec_mode": self.exec_mode}

    def takeover(self, client_id: str, version: str,
                 confirmed: bool = False) -> dict:
        """用户点“强制夺取控制权”：无条件把控制权拿到点击的这个页面。

        - 不做 token 校验（就是要抢）；但**不打断正在动的臂**：正在运动/停机/
          拖动/校准时拒绝（先按停或等这一段走完）；
        - 抢之前给旧持有者留一条记录（网页提示/会话事件），旧页面下一次心跳
          会失败、自动退回只读；
        - 只在前端带二次确认（confirmed=true）时执行，防止误点。
        """
        if not client_id:
            raise AuthError("缺 client_id")
        if version != self.config_version:
            raise AuthError(f"配置版本不一致：客户端 {version}，执行器 {self.config_version}；"
                            "拒绝一切运动命令，请刷新/重新拉配置")
        if not confirmed:
            raise MotionError("夺取控制权需要二次确认（confirmed=true）")
        if self.is_busy() or self.drag_active or self.calib.active:
            raise MotionError("臂正在运动/停机/拖动/校准：先按停或等这一段走完，再夺取控制权")
        old_owner, old_age = self.owner, (
            None if not self.owner else round(time.monotonic() - self.last_hb, 1))
        now = time.monotonic()
        self.owner = client_id
        self.token = secrets.token_hex(12)
        self.owner_since = now
        self.last_hb = now
        self.clients[client_id] = now
        text = (f"{client_id} 强制夺取控制权"
                + ("" if not old_owner else
                   f"（原控制方 {old_owner}，心跳 {old_age}s 前）"))
        self.msg = text
        try:
            if self.session:
                self.session.event("takeover_control", text,
                                   old_owner=old_owner, old_hb_age_s=old_age)
        except Exception:  # noqa: BLE001
            pass
        return {"token": self.token, "client_id": client_id,
                "old_owner": old_owner, "old_hb_age_s": old_age,
                "config_version": self.config_version,
                "exec_mode": self.exec_mode, "msg": text}

    def require_token(self, body: dict) -> str:
        token = str(body.get("token") or "")
        if not self.owner or not self.token or token != self.token:
            raise AuthError("没有控制权（另一个客户端在控制，或控制权已超时）")
        self.last_hb = time.monotonic()
        self.clients[self.owner] = self.last_hb
        return token

    def require_control(self, body: dict) -> str:
        token = str(body.get("token") or "")
        if not self.owner or not self.token or token != self.token:
            raise AuthError("没有控制权（另一个客户端在控制，或控制权已超时）")
        version = body.get("config_version")
        if version is not None and version != self.config_version:
            raise AuthError("配置版本不一致，拒绝运动命令")
        self.last_hb = time.monotonic()
        self.clients[self.owner] = self.last_hb
        return token

    def hb_pause_begin(self, pause_id: str = "") -> dict:
        """52.1 第 6 条：每次“开始”带一个 id，到时（≤5 s）自动结束。

        原来是计数（depth）：网页“开始”“结束”是两个各发各的请求，会乱序、会丢；
        “结束”丢一次计数就永远 ≥1，之后每条命令都被暂停到它开始后 5 s。
        现在按 id 记，丢了、“结束”比“开始”先到都没关系。
        """
        pause_id = str(pause_id or "").strip() or f"auto-{uuid.uuid4().hex[:8]}"
        now = time.monotonic()
        self._hb_pauses = {k: v for k, v in (self._hb_pauses or {}).items()
                           if now - float(v) <= calibration.HB_PAUSE_MAX_S}
        if pause_id in self._hb_pauses:
            self._hb_pause_lost.append({"id": pause_id, "kind": "repeat",
                                        "at": time.strftime("%H:%M:%S")})
        self._hb_pause_lost = self._hb_pause_lost[-20:]
        self._hb_pauses[pause_id] = now
        return {"ok": True, "id": pause_id, "max_s": calibration.HB_PAUSE_MAX_S,
                "active": len(self._hb_pauses)}

    def hb_pause_end(self, pause_id: str = "") -> dict:
        """按 id 结束；id 还没见过就先记下来，开始到时它一样生效（丢包也安全）。"""
        pause_id = str(pause_id or "").strip()
        now = time.monotonic()
        if pause_id and pause_id not in (self._hb_pauses or {}):
            self._hb_pause_lost.append({"id": pause_id, "kind": "end_first",
                                        "at": time.strftime("%H:%M:%S")})
            self._hb_pause_lost = self._hb_pause_lost[-20:]
            self._hb_pauses[pause_id] = now - calibration.HB_PAUSE_MAX_S - 1.0
        else:
            (self._hb_pauses or {}).pop(pause_id, None)
        # 命令返回时把“心跳年龄”清零：调用方下一拍就续心跳
        if self.owner:
            self.last_hb = time.monotonic()
            self.clients[self.owner] = self.last_hb
        return {"ok": True, "id": pause_id, "active": len(self._hb_pauses or {}),
                "paused": self._hb_paused()}

    def _hb_paused(self) -> bool:
        """正在执行一条外部命令（命令返回前不算心跳断）。

        每个暂停最多 5 s（52.1 第 6 条）：命令的调用方（G1 脚本 / 网页）都是同步
        等到返回的，超过 5 s 说明客户端卡死，照常按心跳断处理，不会让“暂停”变成刹车。
        """
        now = time.monotonic()
        ps = getattr(self, "_hb_pauses", None) or {}
        for k in [k for k, v in ps.items()
                  if now - float(v) > calibration.HB_PAUSE_MAX_S]:
            ps.pop(k, None)
        return bool(ps)

    def heartbeat(self, token: str) -> dict:
        if not self.token or token != self.token:
            raise AuthError("token 无效或控制权已释放")
        self.last_hb = time.monotonic()
        self.clients[self.owner] = self.last_hb
        return {"ok": True, "owner": self.owner}

    def is_busy(self) -> bool:
        """20.3：停机线程活着的整段时间都算忙，普通执行线程也算。"""
        if self.park_active:
            return True
        if self._park_thread and self._park_thread.is_alive():
            return True
        if self._exec_thread and self._exec_thread.is_alive():
            return True
        if self.sweep_runner and self.sweep_runner.status.get("active"):
            return True
        if self.program_status.get("active"):
            return True
        if getattr(self, "calib59", None) is not None and (
                self.calib59.moving or getattr(self.calib59, "_busy", False)):
            return True
        return bool(self.motion and self.motion.status.get("busy"))

    def stop_all(self, reason: str = "用户按停", quiet: bool = False,
                 source: str | None = None) -> dict:
        """20.3：统一的停；停机线程、校准、拖动、普通运动都收到。

        37.1 第 3 条：按停记来源。source=web/agent/None → "按停（网页）/
        "按停（agent）/按停（来源没写）"，只替换默认的"用户按停"；心跳超时、
        关网页那些有自己的原因文字，不变。
        """
        src = str(source or "").lower()
        if src == "web":
            label = "按停（网页）"
        elif src == "agent":
            label = "按停（agent）"
        else:
            label = "按停（来源没写）"
        if reason == "用户按停":
            reason = label
        # 52.1 第 5 条：出现任何新的中止（按停、心跳断、规则触发）都清掉强制继续令牌
        self.clear_force_tokens(f"新中止：{reason}")
        # 39.3 第 2 条：记下按停这一刻和当时的运动方向（回拉要用）
        try:
            seg = None
            if self.motion:
                segs = (self.motion.status or {}).get("segments") or []
                idx = int((self.motion.status or {}).get("index") or 0)
                if 0 <= idx < len(segs):
                    seg = segs[idx]
        except Exception:  # noqa: BLE001
            seg = None
        direction = None
        if seg is not None:
            try:
                direction = {n: (float(b) - float(a)) for n, a, b in
                             zip(self.robot.joint_names, seg["q_from"], seg["q_target"])}
            except Exception:  # noqa: BLE001
                direction = None
        # 按停那一刻的真实位置：motion.status["current_q"] 是运动循环每拍写的，
        # state() 的缓存有 50 Hz 推送的延迟（G1 里读到 -0.00x° 就是这么来的）。
        q_now = None
        try:
            qm = (self.motion.status or {}).get("current_q") if self.motion else None
            if qm is not None and all(v is not None for v in qm):
                q_now = [round(float(v), 3) for v in qm]
        except Exception:  # noqa: BLE001
            q_now = None
        self._stop_ctx = {"since": time.monotonic(), "direction": direction,
                          "q_at_stop": q_now}
        self._mark_operation("stop")
        self._park_stop.set()
        if self.calib.active:
            try:
                self.calib.abort(reason=reason)
            except Exception:  # noqa: BLE001
                pass
        # 59.2：标定模式按停 = 原地保持（不失能）。61.1 第 7 条：startup_done 是假
        # （第 0、7 步搁架上的零扭矩那一步）不调 hold_all，和基础 stop_all 一致。
        if getattr(self, "calib59", None) is not None and self.calib59.active():
            try:
                self.calib59.on_stop(reason)
            except Exception:  # noqa: BLE001
                pass
        elif self.drag_active:
            try:
                self.drag_stop()
            except Exception:  # noqa: BLE001
                pass
        if self.motion:
            self.motion.stop(reason)
        if not quiet:
            text = reason
            # 37.1 第 4 条：空闲（没在运动）按停时，当场 hold_all 并把 kept 记进事件
            try:
                busy = bool(self.motion and self.motion.status.get("busy"))
            except Exception:  # noqa: BLE001
                busy = False
            # 54.1 第 8 条：`startup_done` 不是真的（比如 47.3 的单颗零扭矩会话）时
            # **不调 hold_all**——它会给每颗写目标、切位置模式；失能没成功的话，
            # 用户按一下空格，正扶着的那颗就进位置保持了。
            startup_ok = bool(getattr(self.bus, "startup_done", False)) if self.bus else False
            if self.bus is not None and not busy and startup_ok:
                try:
                    res = self.bus.hold_all()
                    kept = dict((res or {}).get("kept") or {})
                    if kept:
                        text += "；kept=" + "，".join(
                            f"{n}={float(v):.3f}°" for n, v in kept.items())
                except Exception:  # noqa: BLE001
                    pass
            self.msg = f"已按停：{text}"
            # 39.3 第 2 条：回拉（38.2 定义）要等 trace 停住再算，放到后台补记一条事件
            try:
                ctx = dict(self._stop_ctx or {})
                if ctx.get("since"):
                    self._backlash_pending = {"since": ctx["since"],
                                              "direction": ctx.get("direction"),
                                              "where": reason}
                    threading.Thread(target=self._backlash_log, daemon=True).start()
            except Exception:  # noqa: BLE001
                pass
            # 29.2：按停要自动存快照；37.1 第 3 条记来源
            if self.session:
                try:
                    self.session.event("user_stop", text)
                    self.session.incident(reason, detail={"原因": text})
                except Exception:  # noqa: BLE001
                    pass
        return {"ok": True}

    def _backlash_log(self):
        """按停以后等 1.5 s，用 trace 算 38.2 定义的回拉，记一条事件 + 存起来。"""
        pend = getattr(self, "_backlash_pending", None)
        if not pend:
            return
        time.sleep(1.5)
        try:
            q = self.bus.read_all(full=False) if self.bus else {}
            hold_q = {n: (None if q.get(n) is None else q[n].out_deg)
                      for n in self.robot.joint_names} if q else None
            res = self.stop_backlash(pend["since"], hold_q, pend.get("direction"))
            self._backlash_last = res
            txt = "；".join(f"{n}={v['backlash_deg']}" for n, v in res.items())
            if self.recorder:
                self.recorder.command(
                    "stop_backlash", "按停回拉（38.2：沿原方向最远点 − 保持位置）：" + txt)
        except Exception:  # noqa: BLE001
            pass
        finally:
            self._backlash_pending = None

    def release(self, token: str) -> dict:
        if self.token and token == self.token:
            if self.is_busy():
                self.stop_all("控制权释放", quiet=True)
            self.owner = None
            self.token = None
            self.msg = "控制权已释放"
        return {"ok": True}

    def yield_control(self, token: str) -> dict:
        """58.2 第 1 条：网页"只查看"——交出控制权，**不停任何东西**。

        release() 在忙的时候会 stop_all（关网页/刷新照旧走它）；这里正在运动、停机、
        拖动、校准时拒绝（网页上那个按钮那时是灰的，这里再拦一道）。
        """
        if not (self.token and token == self.token):
            raise AuthError("token 无效或控制权已释放")
        if self.is_busy():
            raise MotionError("正在运动 / 停机 / 校准：现在不能交出控制权（先等它停）")
        self.owner = None
        self.token = None
        self.msg = "控制权已交出（只查看）：没有停任何东西"
        if self.session:
            try:
                self.session.event("control_yield", "控制权已交出（只查看），没有停任何东西")
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True}

    def park_read_q_now(self) -> dict:
        """现读一次六颗位置（只读，不走 state 的缓存）。G2 的失能前后漂移用：停机以后
        `startup_done` 是假，/api/state 里的 q 是预演的 0，不能拿它比。"""
        if self.bus is None:
            return {"ok": False, "q": None, "reason": "没连执行器"}
        try:
            st = self.bus.read_all(full=False)
            q = [None if st.get(n) is None else st[n].out_deg for n in self.robot.joint_names]
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "q": None, "reason": f"读位置出错：{exc}"}
        return {"ok": all(v is not None for v in q), "q": q,
                "reason": "" if all(v is not None for v in q) else "有读不到的"}

    def park_verify_off(self) -> dict:
        """58.2 第 2 条：提示"可以断电"以前**现读一次**臂现在的样子。

        68.1 第 2 条（P55）：失能的电机只回电源、不回位置，所以**不再比位置**（不比 parked_q）。
        只看四样：六颗 `power()` 都是 0（读不到算不过）、`startup_done` 是假、
        park_id 还是这一次、park_result 还是 parked。只读，不写电机。
        """
        names = list(self.robot.joint_names)
        out = {"power": {}, "q": None, "startup_done": None, "parked_q": None,
               "park_id": None, "park_result": None, "ok": False, "reasons": []}
        why = out["reasons"]
        if self.bus is None:
            why.append("没连执行器")
            return out
        for n in names:
            try:
                m = self.bus.motors.get(n)
                out["power"][n] = None if m is None else m.power(timeout=0.25)
            except Exception:  # noqa: BLE001
                out["power"][n] = None
        bad = [f"{n}={out['power'][n]}" for n in names if out["power"].get(n) != 0]
        if bad:
            why.append("电源不是 0（读不到写 None）：" + "、".join(bad))
        out["startup_done"] = bool(getattr(self.bus, "startup_done", False))
        if out["startup_done"]:
            why.append("startup_done 还是真")
        # 68.1 第 2 条：不再读位置、不再和 parked_q 比（失能的电机不回位置）
        ps = dict(self.park_step or {})
        out["park_id"] = ps.get("park_id")
        out["park_result"] = ps.get("park_result") or ps.get("phase")
        if not ps.get("park_id"):
            why.append("state 里没有这一次的 park_id")
        if out["park_result"] != "parked":
            why.append(f"park_result 是 {ps.get('park_result') or ps.get('phase')}（不是 parked）")
        out["ok"] = not why
        # 68.1：park_id 要由调用方（G2 的 _park_ok）和“这一次的 park_id”比，所以这里只给 state 里的值
        return out

    def _watchdog(self):
        while not self._watch_stop.is_set():
            try:
                now = time.monotonic()
                hb = self.last_hb if self.owner else 0.0
                if self.calib.active:
                    # 校准会话：没有控制方、或（自动释放模式）心跳断了 >0.5 s，
                    # 就结束并失能。control_stale=0 时不因心跳断结束会话，
                    # 否则浏览器后台/长确认框会把正在校准的会话踢掉。
                    # 正在执行长命令（设零/点动等）时不打断，操作自己会检查。
                    if (not self.calib.busy) and (
                            (not self.owner) or
                            (self.control_stale > 0 and now - hb > self.hb_timeout)):
                        age = (now - hb) if self.owner else 999.0
                        reason = (f"控制方心跳断了 {age:.2f}s"
                                  f"（>{self.hb_timeout}s），校准会话已结束并失能")
                        self.calib.abort(reason=reason)
                        self.msg = reason
                elif self.drag_active and (
                        (not self.owner) or now - hb > self.hb_timeout):
                    self.drag_stop()
                    self.msg = "拖动时控制方心跳断了，已切回位置保持"
                elif self.owner:
                    busy = self.is_busy()
                    if self._hb_paused():
                        # 52.1 第 6 条：暂停期间照常 sleep，不空转
                        time.sleep(0.05)
                        continue
                    if busy and now - hb > self.hb_timeout:
                        reason = (f"控制方心跳断了 {now-hb:.2f}s"
                                  f"（>{self.hb_timeout}s），已按中止处理：原地保持")
                        self.msg = reason
                        self.stop_all(reason, quiet=True)
                    elif (not busy and self.control_stale > 0
                          and now - hb > self.control_stale):
                        self.owner = None
                        self.token = None
                        self.msg = "控制方心跳超时，控制权已释放"
            except Exception:  # noqa: BLE001
                traceback.print_exc()
            time.sleep(0.05)

    # ---------------- 连接 ----------------
    def connect(self, mode: str, ip: str = "", port: int = 0,
                debug: bool = False) -> dict:
        if self.calib.active:
            raise MotionError("校准会话进行中，先结束校准")
        # 52.1 第 5 条：断开/重连都清掉强制继续令牌
        self.clear_force_tokens("重新连接")
        self.disconnect()
        self.refresh_config_version(force=True)
        self.config_stale = False
        self.config_stale_msg = ""
        ip = ip or self.ecb_ip
        port = int(port or self.ecb_port)
        if mode == "mock":
            self.bus = MockJointBus()
            self.mode = "mock"
            self.ip = "mock"
            rep = self.bus.preflight()
            self.msg = "模拟模式（6 轴）"
            self.connected = True
        else:
            # 37.1 第 6 条自检 ⑦：真 ECB 配置里 idle_park_s 必须 0 < s ≤ 600
            if not (0 < float(self.idle_park_s) <= 600.0):
                raise MotionError(
                    "config/executor.json 的 idle_park_s 必须是 0 < 秒数 ≤ 600"
                    f"（现在是 {self.idle_park_s:g}）：连真 ECB 时不允许关掉或调大，"
                    "要改这个数先问用户（37.1 第 6 条）")
            # 52.1 第 6 条：“强制接管 ECB”只对这一次加锁生效，用完就清
            allow_force = bool(getattr(self, "ecb_allow_force", False))
            self.ecb_allow_force = False
            # 54.2 第 15 条：两套配置的 ID/SN 一样，预检会过；`--arm old` 连到金属臂上会被
            # 当成"已经标定好的旧臂"。旧臂装回去以前，真机下 `--arm old` 一律拒绝连接。
            # 55.2 第 7 条：在建总线**之前**就拒（原来 JointBus 建好、self.bus 还留着才抛，
            # /api/enable 只看 EXEC.bus 和门槛，直接发 API 就能在金属臂上跑旧臂的启动序列）。
            if cfgmod.machine() == "old":
                self.msg = ("这一套是旧臂配置（--arm old），但旧臂已经换成金属臂了："
                            "真机下不许用 --arm old 连接。金属臂请用 --arm metal。"
                            "（旧臂装回去以后删掉 executor.py 里的这条检查）")
                raise MotionError(self.msg)
            self.bus = None
            try:
                self.bus = JointBus(ip, port, self.joint_cfg, debug=debug,
                                    allow_force=allow_force)
            except Exception:
                self.bus = None
                raise
            self.mode = "hw"
            self.ip = f"{ip}:{port}"
            rep = self.bus.preflight()
            self.connected = bool(rep.get("ok"))
            if self.connected:
                # 30.6 第 4 条：重连时六颗还使能着 → 接管，不跑启动序列
                # 54.2 第 13 条：接管会给六颗写"目标 = 当前位置"，是写电机入口，先过门槛
                self.takeover_report = None
                gate_err = ""
                try:
                    self._require_gate("接管（写目标=当前位置）")
                except calibration.GateRefused as exc:
                    gate_err = str(exc)
                if gate_err:
                    # 54.2 第 13 条：没标定完就不做接管（它会写目标），但仍然把连接做完
                    # （会话、记录、只读轮询照开，用户还能用 47.3 校准工具）
                    self.takeover_report = {"took_over": False, "enabled_count": 0,
                                            "msg": gate_err}
                    self.msg = gate_err
                else:
                    try:
                        tk = self.bus.try_takeover()
                    except Exception as exc:  # noqa: BLE001
                        tk = {"took_over": False, "enabled_count": 0,
                              "msg": f"接管检查失败：{exc}"}
                    self.takeover_report = tk
                    if tk.get("took_over"):
                        self.msg = str(tk.get("msg") or "已接管，原地保持")
                    elif tk.get("enabled_count"):
                        self.msg = str(tk.get("msg") or "臂还使能着，但不能接管")
                    else:
                        self.msg = "ECB 已连接，ID↔SN 一致；六颗失能，等待使能"
            else:
                self.msg = "预检未通过：" + "；".join(rep.get("mismatch", []))
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        # 第二十九节 29.1：每次连上开一个会话目录 runs/<日期时间>/
        try:
            self.session = Session(self.runs_dir, tag=self.mode)
        except Exception as exc:  # noqa: BLE001
            self.session = None
            self.msg += f"（会话目录创建失败：{exc}）"
        self.recorder = Recorder(self.runs_dir / f"{stamp}_run.csv",
                                 note=f"connect {self.mode} {self.ip}",
                                 session=self.session)
        self.motion = Motion(self.bus, self.robot, self.fence, self.limits,
                             recorder=self.recorder)
        # A2/A3/A5：读异常回调、写命令记录钩子（真机总线才有）
        if isinstance(self.bus, JointBus):
            # 54.2 第 14 条：`_safe` 的钩子在这里接上（原来执行器从来没设，所以
            # "安全路径吞异常改成记事件"只有自检自己设了钩子才生效）
            self.bus.safety_hook = self._log_safety
            self.bus.safety_strict = False
            self.bus.anomaly_hook = self._on_read_anomaly
            self.bus.write_resend_hook = self._on_write_resend
            self.bus.link.event_hook = self._on_bus_event
            # 29.1 修订（2026-11-26）：本机抓包不依赖 sudo。执行器把发出去的每一帧
            # 转写一份经典 pcap（第二次"独立见证"：走的是发送前的字节，不是 recorder
            # 的行），和 tools/pcap_check.py 读的格式一样。
            try:
                from .pcapio import PacketTee
                tee_dir = self.runs_dir / "_pcap_ring"
                self._packet_tee = PacketTee(tee_dir, tag=self.mode)
                self._packet_tee.start()
                self.bus.link.tee_hook = self._packet_tee.feed
                self.msg += f"；抓包转写：{self._packet_tee.path}"
            except Exception as exc:  # noqa: BLE001
                self._packet_tee = None
                self.msg += f"（抓包转写起不来：{exc}）"
        else:
            self._packet_tee = None
        if self.session and self.mode == "mock" and hasattr(self.bus, "write_log_path"):
            self.bus.write_log_path = str(self.session.dir / "mock_writes.jsonl")

            def _mock_write_event(joint, cmd, value):
                try:
                    self.session.event("cmd", f"0x{int(cmd):02X} 值 {value}",
                                       joint=joint, cmd=int(cmd), value=str(value))
                except Exception:  # noqa: BLE001
                    pass

            self.bus.event_hook = _mock_write_event
        if self.session:
            try:
                self.session.header(
                    connector=f"{self.mode} {self.ip}",
                    config_version=self.config_version,
                    web_version=self._read_web_version(),
                    joints_cfg=self.joint_cfg,
                    bus_stats=self._param_stats(),
                    iface=str(self.cfg.get("ecb_iface") or ""))
                if self.mode == "hw":
                    # 29.1：抓包由 tools/session_start.sh 拉起（要 sudo）；
                    # 这里只接管已经在跑的那个 pid，并写进会话头。
                    from .capture import Capture
                    cap = Capture(self.runs_dir / "_pcap_ring",
                                  iface=str(self.cfg.get("ecb_iface") or ""),
                                  ecb_ip=self.ecb_ip)
                    st_cap = cap.status()
                    if st_cap.get("active"):
                        self._capture = cap
                        self.session.attach_capture(st_cap.get("pid"))
                        self.session.event("capture", "抓包已接管：pid "
                                           f"{st_cap.get('pid')}，"
                                           f"{st_cap.get('files_count')} 个文件")
                    elif bool(self.cfg.get("auto_start_capture", False)):
                        self.session.attach_capture(cap.start().get("pid"))
            except Exception as exc:  # noqa: BLE001
                self.msg += f"（会话头/抓包启动失败：{exc}）"
        if self.session and self.takeover_report is not None:
            try:
                tk = self.takeover_report
                self.session.event(
                    "takeover",
                    ("接管成功：" + str(tk.get("positions") or "")) if tk.get("took_over")
                    else ("未接管：" + str(tk.get("msg") or "")),
                    took_over=bool(tk.get("took_over")))
            except Exception:  # noqa: BLE001
                pass
        if self.session:
            try:
                threading.Thread(target=self.session.enforce_quota,
                                 daemon=True).start()
            except Exception:  # noqa: BLE001
                pass
        # 39.2 第 3 条：会话开始时的 config/ sha 基线（外部改动靠它比出来）
        try:
            self._cfg_sha_last = self._cfg_sha_snapshot()
        except Exception:  # noqa: BLE001
            self._cfg_sha_last = {}
        self.cfg_external_notice = None
        self.hold_failure = None
        self.hold_guard = {"active": False, "hist": {}, "resent": {},
                           "resend_dist": {}, "since": None}
        # 22.3 第一阶段：只记录，不参与中止；钩子只入队，计算在后台线程
        self.collision = CollisionMonitor(self)
        self.collision.start()
        self.motion.add_hook(self.collision.feed)
        self.motion.preset = self.tcp_preset
        self.motion.yaw_deg = self.yaw_deg
        self.preview_motion.preset = self.tcp_preset
        self.preview_motion.yaw_deg = self.yaw_deg
        self._sync_motion_params()
        self.start_poll()
        self.connect_seq += 1
        return {"ok": self.connected, "mode": self.mode, "report": rep,
                "msg": self.msg, "config_version": self.config_version}

    def start_trace(self, hz: float = 100.0, seconds: float = 10.0,
                    joints=None, status_hz: float = 5.0, light: bool = False,
                    mode: str = "") -> dict:
        if self.trace and self.trace.status().get("active"):
            raise MotionError("高频采样已经在跑")
        if not self.connected:
            raise MotionError("高频采样要连上（真机或 mock）")
        if not isinstance(self.bus, JointBus) and not getattr(self.bus, "is_mock", False):
            raise MotionError("高频采样需要 JointBus（真机或 mock）")
        self.trace = TraceSampler(self, hz=hz, seconds=seconds, joints=joints,
                                  mode=mode,
                                  status_hz=status_hz, light=light)
        self.trace.start()
        self.msg = f"高频采样开始：{hz:g} Hz / {seconds:g} s"
        return self.trace.status()

    def stop_trace(self) -> dict:
        if not self.trace:
            self._poll_hold = False
            return {"ok": True, "active": False}
        tr = self.trace
        r = tr.stop()
        self._poll_hold = False
        self.msg = "高频采样已停止"
        return {**r, **tr.status()}

    def disconnect(self):
        # PC 12-22：断开/重连以后上一次全量读到的值不算了（新连接从头读）
        self._full_keep = {}
        self._full_ok_at = None
        # 52.1 第 5 条：断开就清掉全部强制继续令牌
        self.clear_force_tokens("断开连接")
        # 54.4 第 7 条：ecb_allow_force 断开以后还挂着会让下一次连接又强制一次——断开就清
        self.ecb_allow_force = False
        self._park_stop.set()
        # 37.3 第 2 条查到：_poll_loop 在 disconnect 后一直跑（20 Hz 预演算 FK/围栏），
        # 自检一次进程里反复 connect/disconnect 会越积越多、拖垮慢机器。这里停掉并 join。
        try:
            self._poll_stop.set()
            t = getattr(self, "_poll_thread", None)
            if t is not None and t.is_alive() and t is not threading.current_thread():
                t.join(timeout=1.0)
        except Exception:  # noqa: BLE001
            pass
        if self.sweep_runner and self.sweep_runner.status.get("active"):
            try:
                self.sweep_runner.stop()
            except Exception:  # noqa: BLE001
                pass
        if self.collision:
            try:
                self.collision.close()
            except Exception:  # noqa: BLE001
                pass
            self.collision = None
        if self.trace:
            try:
                self.trace.stop()
            except Exception:  # noqa: BLE001
                pass
        if self.motion:
            self.motion.stop("断开连接")
        if self._park_thread and self._park_thread.is_alive():
            self._park_thread.join(timeout=2.0)
        if self._exec_thread and self._exec_thread.is_alive() and self.motion:
            self.motion.stop("断开连接")
            self._exec_thread.join(timeout=1.0)
        if self.bus:
            try:
                if getattr(self.bus, "startup_done", False):
                    self.bus.hold_all()
            except Exception:  # noqa: BLE001
                pass
            try:
                self.bus.close()
            except Exception:  # noqa: BLE001
                pass
        try:
            if self._capture is not None:
                self._capture.stop()
                self._capture = None
        except Exception:  # noqa: BLE001
            pass
        # 29.1 修订：断开时把抓包转写收尾，并把统计写进会话（Y14 要报这个）
        tee = getattr(self, "_packet_tee", None)
        if tee is not None:
            try:
                stat = tee.stat()
                tee.close()
                if self.session:
                    self.session.event("capture", "抓包转写收尾：" + str(stat))
            except Exception:  # noqa: BLE001
                pass
            self._packet_tee = None
        if self.recorder:
            # 39.4：先写一条 note 说明“正在断开、记录收尾”，再关；关的时候把收尾结果留痕
            try:
                self.recorder.command("disconnect", "断开连接：记录收尾")
            except Exception:  # noqa: BLE001
                pass
            r_sess = self.session
            r_rec = self.recorder
            self.recorder.close()
            try:
                hw = r_sess.health() if r_sess is not None else {}
                if hw and hw.get("write_error"):
                    print(f"[disconnect] 记录收尾时出错：{hw.get('write_error')}")
                if r_rec.write_error:
                    print(f"[disconnect] run.csv 收尾出错：{r_rec.write_error}")
            except Exception:  # noqa: BLE001
                pass
        self.session = None
        self.bus = None
        self.motion = None
        self.connected = False
        self.mode = None
        self.config_stale = False
        self.config_stale_msg = ""
        self.cache = {}
        self.preview = None
        self.pending = None
        self._home_preview = None
        self.msg = "未连接"

    # ---------------- 状态轮询 ----------------
    def _poll_loop(self):
        last_cfg_check = 0.0
        last_tick = 0.0
        period = 1.0 / self.push_hz
        while not self._poll_stop.is_set():
            t0 = time.monotonic()
            try:
                now = t0
                if last_tick > 0:
                    inst = 1.0 / max(1e-3, now - last_tick)
                    self._poll_tick_hz = (inst if self._poll_tick_hz <= 0
                                          else 0.8 * self._poll_tick_hz + 0.2 * inst)
                last_tick = now
                if now - last_cfg_check > 1.0:
                    last_cfg_check = now
                    if cfgmod.config_version() != self.config_version:
                        self.refresh_config_version()
                        self.msg = (self.config_stale_msg
                                    or "配置已更新（sign/零位/限位），已热重载")
                self._refresh()
            except Exception as exc:  # noqa: BLE001
                self.msg = f"轮询异常：{exc}"
            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    def _on_trace_latest(self, tr, states):
        """37.1 第 1 条：trace 每轮把读数交给执行器（poll_hold 期间用它跑保护）。

        39.3 第 5 条：空闲计时**只认“会改变臂状态的操作”**（37.1 第 6 条的定义）。
        trace 读数和位置变化都不算：保持中被慢慢带着走，位置也会变，
        不能因为这个推迟自动停机；执行器自己在执行动作的时候本来就不计时
        （_idle_tick 里 motion.busy / 停机 / 拖动 / 校准时直接返回）。
        """
        if self.trace is tr:
            self._trace_latest_at = time.time()

    def _on_trace_finished(self, tr):
        """37.1 第 1 条：trace 正常结束/出错/被停 → poll_hold 自动关。"""
        if self.trace is not tr:
            return
        was = bool(getattr(self, "_poll_hold", False))
        self._poll_hold = False
        if was:
            self.msg = (self.msg + "；poll_hold 已自动关闭").strip("；")

    def _refresh(self):
        """37.1 第 1 条改：poll_hold 只停总线读取，保护/网页照常跑。

        - poll_hold 且 trace 在跑、采六颗：用 trace 最近一轮读数，不读总线；
        - 否则正常读总线；poll_hold 没有可用的 trace 时自动关掉。
        """
        tr = self.trace
        hold = bool(getattr(self, "_poll_hold", False))
        use_trace = (hold and tr is not None
                     and tr.status().get("active")
                     and len(tr.latest_states) == len(self.robot.joint_names))
        if use_trace:
            states = {n: tr.latest_states.get(n) for n in self.robot.joint_names}
            q = [None if states[n] is None else states[n].out_deg
                 for n in self.robot.joint_names]
        else:
            if hold:
                self._poll_hold = False
            if self.use_actual():
                m = self.motion
                busy = m.status.get("busy")
                if busy:
                    q = m.status.get("current_q")
                    states = self._last_states
                else:
                    full = time.monotonic() - self._last_full > 5.0
                    states = self.bus.read_all(full=full)
                    if full:
                        self._last_full = time.monotonic()
                    self._last_states = states
                    q = [states[n].out_deg for n in self.robot.joint_names]
                    if any(v is None for v in q):
                        q = None if getattr(self.bus, "startup_done", False) else None
                if q is None:
                    if getattr(self.bus, "startup_done", False):
                        if self._last_states:
                            states = self._last_states
                        bad = [n for n in self.robot.joint_names
                               if states.get(n) is not None
                               and getattr(states[n], "pos_invalid", False)]
                        if bad:
                            self.msg = "读数异常（不合理跳变）：" + "、".join(bad) \
                                       + "；已停止把它当保持目标/规划起点"
                        q = None
                    else:
                        states = self.preview_bus.read_all()
                        q = [0.0] * 6
            else:
                states = self.preview_bus.read_all()
                q = [0.0] * 6
        now = time.monotonic()
        # PC 12-22：快读的状态里 temp_c / voltage_v / mode 是 None（read_all(full=False) 每拍新建）；
        # 保留最近一次全量读到的值，快读不覆盖（读到 NULL 时）。
        try:
            self._merge_full_keep(states, now)
        except Exception:  # noqa: BLE001
            pass
        pos_age = {}
        for n in self.robot.joint_names:
            st = states.get(n)
            ts = getattr(st, "pos_read_at", None) if st is not None else None
            age = None if ts is None else max(0.0, time.time() - ts)
            if st is not None:
                st.pos_age_s = age
            pos_age[n] = age
        with self._lock:
            self.cache = {"states": states, "q": q, "pos_age": pos_age}
        self._collect_motion_metrics()
        self.calib_gate_cache = calibration.status()
        self._sync_motion_params()
        self._hold_tick(q)
        self._hold_guard_tick(states, q)
        self._status_tick(states)
        try:
            self._cfg_watch_tick()
        except Exception:  # noqa: BLE001
            pass
        if q is not None:
            try:
                self.cache["scene"] = self.fence.scene(q, self.tcp_preset, self.yaw_deg)
                self.cache["tcp"] = self.robot.tcp(q, self.tcp_preset, self.yaw_deg)[:3, 3].tolist()
                self.cache["flange"] = self.robot.flange(q)[:3, 3].tolist()
                fr = self.fence.check(q, self.tcp_preset, self.yaw_deg, False, self.limits)
                self.cache["fence"] = fr.as_dict()
                self.cache["near_limit"] = fr.near_limit
            except Exception as exc:  # noqa: BLE001
                self.msg = f"场景计算异常：{exc}"
        try:
            self._clear_tokens_on_abort()
        except Exception:  # noqa: BLE001
            pass
        try:
            self._idle_tick()
        except Exception:  # noqa: BLE001
            pass

    # ---------------- 52.4 第 4、7 条：轨迹数据给 G1 脚本用 ----------------
    def _merge_full_keep(self, states: dict, now: float) -> None:
        """PC 12-22：全量读（full=True）拿到的 temp_c / voltage_v / mode 按颗记下来；
        其它拍（full=False，或者读不到）这些项是 None，就把最近一次读到的值填回去。
        只在真机/总线上有 JointState 的调用里用；mock 也一样（mock 的快读也给 temp，不受影响）。"""
        names = list(self.robot.joint_names)
        for n in names:
            st = states.get(n)
            if st is None:
                continue
            # 全量读的判据只用 temp_c / voltage_v（快读里这两个都是 None；**不能用 mode**：
            # _status_tick 每 0.2 s 把 0x55 的 mode 写进快读状态，会被误判成全量读、把 keep 里的
            # temp 冲成 None —— 12-22 23:28 第 1 批之后“温度读不到”就是这么来的）。
            got_full = (getattr(st, "temp_c", None) is not None
                        or getattr(st, "voltage_v", None) is not None)
            if got_full:
                self._full_keep[n] = {"temp_c": st.temp_c, "voltage_v": st.voltage_v,
                                      "mode": st.mode, "at": now}
                if st.temp_c is not None:
                    st.temp_read_at = time.time()
                    self._full_ok_at = now
                continue
            keep = self._full_keep.get(n)
            if not keep:
                continue
            if getattr(st, "temp_c", None) is None and keep.get("temp_c") is not None:
                st.temp_c = keep["temp_c"]
            if getattr(st, "voltage_v", None) is None and keep.get("voltage_v") is not None:
                st.voltage_v = keep["voltage_v"]
            if getattr(st, "mode", None) is None and keep.get("mode") is not None:
                st.mode = keep["mode"]

    def _collect_motion_metrics(self) -> None:
        """把本段“执行器自己算的跟踪落后”、按停回拉、逆变器温度放进 /api/state。

        G1 脚本原来用“离终点最近时还差多少”当最大落后（到了终点就是 0），按停回拉
        从中文事件文字里切（在“38.2：”那个冒号处把 J1 切丢）。现在都由执行器给出
        结构化数据：``track.max_lag_deg``、``track.joar_deg``、``track.stop_backlash``。
        """
        try:
            m = self.motion
            ms = (m.status if m is not None else {}) or {}
            tr = getattr(m, "_trend_ctx", None) if m is not None else None
            track = dict(getattr(self, "_track_last", {}) or {})
            if ms.get("label"):
                track["label"] = ms.get("label")
            if tr:
                track["max_lag_deg"] = {n: round(float(v), 3)
                                        for n, v in (tr.get("max_lag") or {}).items()}
                track["min_u_deg_s"] = dict(tr.get("min_u") or {})
                track["trig"] = dict(tr.get("trig") or {})
                track["running"] = True
                self._track_last = dict(track)
            else:
                track["running"] = False
            if self._backlash_last:
                track["stop_backlash"] = dict(self._backlash_last)
            if ms.get("stop_backlash"):
                track.setdefault("stop_backlash", ms.get("stop_backlash"))
            # 52.4 第 4 条：第 4 批 −5° 是相对当前位置的点动；把点动目标也给出来
            self.motion_metrics = track
        except Exception:  # noqa: BLE001
            pass
        # 54.2 第 11 条：逆变器温度**不要每拍读**（20 Hz × 六颗会和运动循环抢总线，
        # 引出新的 0.5 s 读丢中止）。改成 1 Hz，只在空闲/保持里读（运动中不读），
        # 读不到不算错；G1 用最近一次读到的值，脚本自己判"连续 10 s 读不到就停"。
        try:
            now_t = time.monotonic()
            last_t = getattr(self, "_inv_temp_at", 0.0)
            moving = bool((self.motion.status or {}).get("busy")) if self.motion else False
            # 67.1：mock 总线也走（它报固定 40 ℃）——G1 走 HTTP 连 mock 执行器时这项才有数
            if ((isinstance(self.bus, JointBus) or getattr(self.bus, "is_mock", False))
                    and not moving and now_t - last_t >= INV_TEMP_EVERY_S):
                self._inv_temp_at = now_t
                got = self.bus.read_inverter_temps()
                # 55.3 第 4 条：{J: None} 是真值，原来照样刷新“最后读到”的时刻，10 s 规则永远不触发。
                # 至少有一颗读到数才算读到了。
                if got and any(v is not None for v in got.values()):
                    self.inv_temps = got
                    self._inv_temp_ok_at = now_t
                elif got:
                    self.inv_temps = got
        except Exception:  # noqa: BLE001
            pass

    # ---------------- 24 节 A2/A3/A3b/A5 辅助 ----------------
    # 写命令（需要记录的那些）；读命令不记
    WRITE_CMDS = {
        0x07: "模式", 0x08: "电流", 0x09: "速度", 0x0A: "目标位置",
        0x0E: "电流环P", 0x0F: "电流环I", 0x10: "速度环P", 0x11: "速度环I",
        0x12: "位置环P", 0x13: "位置环I", 0x14: "位置环D",
        0x1F: "梯形最大速度", 0x20: "梯形加速度", 0x21: "梯形减速度",
        0x25: "速度梯形最大速度", 0x26: "速度梯形加速度", 0x27: "速度梯形减速度",
        0x2A: "使能/失能", 0x2E: "电流环输出下限", 0x2F: "电流环输出上限",
        0x30: "速度环输出下限", 0x31: "速度环输出上限",
        0x32: "位置环输出下限", 0x33: "位置环输出上限",
        0x0D: "存储参数", 0x70: "电流环滤波器开关", 0x74: "速度环滤波器开关",
        0x78: "位置环滤波器开关", 0x72: "电流环滤波带宽",
        0x76: "速度环滤波带宽", 0x7A: "位置环滤波带宽",
        0x58: "电流限流", 0x5A: "速度限制", 0x7E: "堵转能量",
        0x83: "位置上限", 0x84: "位置下限", 0x87: "Homing 值",
        0x88: "清 Homing", 0x89: "位置偏置", 0x8C: "位置限位开关",
        0x90: "归零电流下限", 0x91: "归零电流上限", 0xFE: "清报警",
    }

    def _decode_write(self, cmd: int, data: bytes, joint: str) -> str:
        """把写命令的 data 解成便于回报的值；解不出就报原始十六进制。"""
        hexs = data.hex() or "-"
        if not data:
            return "（无数据）"
        try:
            if cmd in (0x07, 0x2A, 0x70, 0x74, 0x78, 0x8C) and len(data) == 1:
                return f"{data[0]}"
            if cmd == 0x0A and len(data) == 4:
                turns = struct.unpack(">i", data)[0] / (2.0 ** 24)
                cfg = self.joint_cfg.get(joint)
                deg = None if cfg is None else cfg.out_deg(turns)
                return f"原始 {hexs} = {turns:.6f} 圈 = {deg:.3f}°" if deg is not None \
                    else f"原始 {hexs} = {turns:.6f} 圈"
            if cmd in (0x1F, 0x20, 0x21, 0x25, 0x26, 0x27) and len(data) == 4:
                from .sca import PROFILE_SCALE
                rpm = struct.unpack(">i", data)[0] / (2.0 ** 24) * PROFILE_SCALE
                return f"原始 {hexs} = {rpm:.3f} RPM = {rpm * 10.0 / 60.0:.3f}°/s"
            if cmd in (0x83, 0x84) and len(data) == 4:
                turns = struct.unpack(">i", data)[0] / (2.0 ** 24)
                return f"原始 {hexs} = {turns:.6f} 圈 = {turns * 10.0:.2f}°"
            if cmd == 0xFE:
                return f"0x{data.hex()}"
            if len(data) == 4:
                raw = struct.unpack(">i", data)[0]
                return f"原始 {hexs} = int32 {raw} = IQ24 {raw / (2.0 ** 24):.6f}"
        except Exception:  # noqa: BLE001
            pass
        return f"原始 {hexs}"

    def _packet_tee_stat(self) -> dict:
        """抓包转写的现状（网页/回报里看）；没开就返回空。"""
        tee = getattr(self, "_packet_tee", None)
        if tee is None:
            return {}
        try:
            return tee.stat()
        except Exception:  # noqa: BLE001
            return {}

    def write_count_total(self):
        """55.3 第 5 条：写命令总数。真机：总线事件钩子里数的；mock：MockJointBus.writes。"""
        try:
            if self.bus is not None and getattr(self.bus, "is_mock", False):
                return int(getattr(self.bus, "writes", 0))
        except Exception:  # noqa: BLE001
            pass
        return int(getattr(self, "write_count", 0))

    def _on_bus_event(self, addr: int, cmd: int, data: bytes, ok):
        """A5：EcbTransport 的写命令钩子。只记写命令，读不回灌记录。"""
        if cmd not in self.WRITE_CMDS:
            return
        # 55.3 第 5 条：每发一条写命令 +1，进 /api/state（G1“预演期间没有写命令”真机下才核得了）
        self.write_count = int(getattr(self, "write_count", 0)) + 1
        if self.recorder is None:
            return
        joint = "?"
        try:
            for n, m in self.bus.motors.items():
                if m.mid == addr:
                    joint = n
                    break
        except Exception:  # noqa: BLE001
            pass
        if joint == "?":
            joint = f"ID{addr}"
        try:
            self.recorder.write_cmd(joint, cmd, self._decode_write(cmd, data, joint),
                                    ok, self.WRITE_CMDS.get(cmd, ""))
        except Exception:  # noqa: BLE001
            pass

    def _on_read_anomaly(self, name, raw_hex, raw_deg, prev_deg, dt):
        """A3：把原始回包十六进制记进日志，并在网页提示。"""
        txt = (f"{name} 读数异常：原始 {raw_hex or '（单条读回，无原始帧）'} "
               f"换算 {raw_deg:.3f}°")
        if prev_deg is not None:
            txt += f"，上一次可信 {prev_deg:.3f}°"
        if dt is not None and math.isfinite(dt):
            txt += f"，间隔 {dt:.2f} s"
        self.msg = txt
        if self.recorder:
            try:
                self.recorder.command("read_anomaly", txt, joint=name,
                                      target_deg=raw_deg)
            except Exception:  # noqa: BLE001
                pass

    def _on_write_resend(self, names, targets):
        txt = ("写目标后 0.06 s 没见速度朝目标起来，已重发一次："
               + "、".join(f"{n}→{float(targets.get(n, 0.0)):.2f}°" for n in names))
        self.msg = txt
        if self.recorder:
            try:
                self.recorder.command("write_resend", txt)
            except Exception:  # noqa: BLE001
                pass

    def _status_tick(self, states):
        """A5：电源/模式/报警 5 Hz 落盘；回读节拍掉到 15 Hz 以下时降到 2 Hz。

        第二十九节：不运动时（包括 mock）也要把逐拍状态写进会话（29.1 第 2 条）。
        """
        if self.recorder is None:
            return
        if self.session is not None and not self._session_busy():
            now_s = time.monotonic()
            if now_s - getattr(self, "_last_session_state_at", 0.0) >= 0.1:
                self._last_session_state_at = now_s
                try:
                    snap = dict(self._last_states or {})
                    for n, st in list(snap.items()):
                        tgt = self._targets.get(n) if hasattr(self, "_targets") else None
                        if tgt is not None:
                            st.target_deg = tgt
                    self.session.state(snap)
                except Exception:  # noqa: BLE001
                    pass
        if not isinstance(self.bus, JointBus):
            return
        if not getattr(self.bus, "startup_done", False):
            return
        now = time.monotonic()
        period = self._status_period_s
        if getattr(self, "_poll_tick_hz", 0.0) and self._poll_tick_hz < 15.0:
            period = 0.5
        if now - self._last_status_at < period:
            return
        self._last_status_at = now
        try:
            rows = self.bus.read_status()
        except Exception as exc:  # noqa: BLE001
            self.msg = f"状态回读（0x2B/0x55/0xFF）失败：{exc}"
            return
        for n, row in rows.items():
            st = (states or {}).get(n) or self._last_states.get(n)
            if st is None:
                continue
            if row.get("mode") is not None:
                st.mode = row["mode"]
                st.mode_read_at = time.time()
            if row.get("error") is not None:
                prev_err = self._prev_errors.get(n)
                st.error = row["error"]
                self._prev_errors[n] = row["error"]
                # 29.2 第 1 条：报警码变化要记事件；非 0 时存快照
                if self.session is not None and row["error"] != prev_err:
                    try:
                        self.session.event(
                            "alarm_change",
                            f"报警 0x{int(row['error']):04X}（上一拍 "
                            f"{'—' if prev_err is None else f'0x{int(prev_err):04X}'}）",
                            joint=n)
                        if int(row["error"]):
                            # 64.3 第 1 条：原来传了 incident() 没有的 joint= 参数，每次 TypeError
                            # 被下面的 except 吞掉——报警事件一直在记、快照一次没存（12-19 两次报警都没有）
                            self.session.incident(
                                "报警码非 0",
                                detail={"报警": f"0x{int(row['error']):04X}",
                                        "原文": f"{n} 报警 0x{int(row['error']):04X}（上一拍 "
                                                f"{'—' if prev_err is None else f'0x{int(prev_err):04X}'}）"},
                                joints={n: f"0x{int(row['error']):04X}"})
                    except Exception:  # noqa: BLE001
                        pass
            if row.get("power") is not None:
                st.enabled = (row["power"] == 1)
        try:
            self.recorder.status(rows)
        except Exception:  # noqa: BLE001
            pass


    def _hold_guard_reset(self):
        self.hold_guard = {"active": False, "hist": {}, "resent": {},
                           "resend_dist": {}, "since": None}

    def _hold_guard_tick(self, states, q):
        """A3b：保持失效检测。

        保持状态（中止以后、到位以后、停机等待时）里，若可信读数离保持目标
        超过 3° 并且在 0.3 s 内继续远离：先重发一次“模式 6 + 保持目标”；
        0.5 s 后还在远离 → 判保持失效（红色横幅、停收新命令、不自动失能）。
        """
        if self.hold_failure:
            return
        if self.bus is None or self.motion is None:
            return
        busy = bool(self.motion.status.get("busy")) or self.park_active
        if busy or self.drag_active or self.calib.active or self.park_block:
            self._hold_guard_reset()
            return
        if not getattr(self.bus, "startup_done", False):
            self._hold_guard_reset()
            return
        targets = dict(getattr(self.bus, "_targets", {}) or {})
        if not targets:
            self._hold_guard_reset()
            return
        g = self.hold_guard
        now = time.monotonic()
        if not g["active"]:
            g["active"] = True
            g["since"] = now
        for name in self.robot.joint_names:
            tgt = targets.get(name)
            st = states.get(name) if states else None
            if tgt is None or st is None:
                continue
            val = st.out_deg
            if val is None or getattr(st, "pos_invalid", False):
                continue
            dist = abs(float(val) - float(tgt))
            hist = g["hist"].setdefault(name, [])
            hist.append((now, dist))
            while hist and now - hist[0][0] > 1.5:
                hist.pop(0)
            if dist <= 3.0:
                g["resent"].pop(name, None)
                g["resend_dist"].pop(name, None)
                continue
            old = None
            for t, d in hist:
                if now - t >= 0.3:
                    old = d
                else:
                    break
            away = old is not None and dist > old + 0.3
            if not away:
                continue
            resent = g["resent"].get(name)
            if resent is None:
                self._hold_resend(name, tgt)
                g["resent"][name] = now
                g["resend_dist"][name] = dist
                if self.recorder:
                    try:
                        self.recorder.command(
                            "hold_resend",
                            f"{name} 保持偏 {dist:.2f}° 且仍在远离，已重发模式 6 + 保持目标 "
                            f"{tgt:.3f}°", joint=name, target_deg=tgt)
                    except Exception:  # noqa: BLE001
                        pass
            elif now - resent >= 0.5 and dist > g["resend_dist"].get(name, dist) + 0.3:
                d = float(val) - float(tgt)
                direction = "正方向" if d > 0 else "负方向"
                self.hold_failure = {
                    "active": True, "joint": name, "direction": direction,
                    "offset_deg": round(d, 2), "dist_deg": round(dist, 2),
                    "target_deg": round(float(tgt), 3),
                    "actual_deg": round(float(val), 3),
                    "since": time.time(), "disabled": [],
                    "msg": (f"保持失效：{name} 往{direction}偏了 {dist:.1f}°（目标 "
                            f"{float(tgt):.1f}°，实际 {float(val):.1f}°）。"
                            "扶住这一段，再决定是否单颗失能或拉空开。"),
                }
                self.msg = self.hold_failure["msg"]
                # 54.2 第 6 条：新的 hold_failure 出现就清掉全部强制继续令牌
                # （没用的令牌不能留在 30 s 里放行别的新拦截）
                self.clear_force_tokens(f"新 hold_failure：{name}")
                if self.recorder:
                    try:
                        self.recorder.command("hold_failure",
                                              self.hold_failure["msg"], joint=name,
                                              target_deg=float(tgt),
                                              pos_deg=float(val))
                    except Exception:  # noqa: BLE001
                        pass
                return

    def _hold_resend(self, name: str, target_deg: float):
        """重发“模式 6 + 保持目标”（A3b 第 1 条）。"""
        try:
            m = self.bus.motors[name]
            cfg = self.bus.cfg[name]
            m.set_target_turns(cfg.turns(target_deg))
            m.set_mode(MODE_PROFILE_POSITION)
            m.set_target_turns(cfg.turns(target_deg))
            self.bus._targets[name] = target_deg
        except Exception as exc:  # noqa: BLE001
            self.msg = f"{name} 保持重发失败：{exc}"

    def hold_disable_joint(self, joint: str, confirmed: bool = False) -> dict:
        """A3b 第 3 条：只在保持失效状态下出现，单颗失能要二次确认。"""
        self._require_gate("单颗失能")
        if not self.hold_failure:
            raise MotionError("当前没有保持失效")
        if not confirmed:
            raise MotionError("单颗失能要二次确认：提示臂会掉，先扶住这一段")
        j = str(joint or "").upper()
        if j != self.hold_failure.get("joint"):
            raise MotionError(f"只有报保持失效的 {self.hold_failure.get('joint')} 可以单颗失能")
        if self.motion and self.motion.status.get("busy"):
            raise MotionError("还在运动，先按停")
        ok = self.bus.disable_one(j)
        self.hold_failure["disabled"].append(j)
        self.hold_failure["msg"] = (f"{j} 已单颗失能；其余关节保持。"
                                    "现在只能扶持停机或拉直流空开。")
        self.msg = self.hold_failure["msg"]
        if self.recorder:
            try:
                self.recorder.command("disable_joint", f"保持失效：单颗失能 {j}",
                                      joint=j, power=0)
            except Exception:  # noqa: BLE001
                pass
        self.hold_guard = {"active": False, "hist": {}, "resent": {},
                           "resend_dist": {}, "since": None}
        return {"ok": bool(ok), "msg": self.msg}

    def hold_failure_clear_by_read(self) -> dict:
        """60.2 第 3 条：读一次六颗，都可信才清掉保持失效。"""
        if not self.hold_failure:
            return {"ok": True, "msg": "当前没有保持失效"}
        if self.bus is None:
            raise MotionError("还没连接")
        if self.motion and self.motion.status.get("busy"):
            raise MotionError("还在运动，先按停")
        states = self.bus.read_all(full=False)
        bad = [n for n in self.robot.joint_names
               if states.get(n) is None or states[n].pos_invalid
               or states[n].out_deg is None]
        if bad:
            raise MotionError(
                "读数异常，不能清保持失效：" + "、".join(bad)
                + "（先扶住臂，按提示处理）")
        self.hold_failure = None
        self.hold_guard = {"active": False, "hist": {}, "resent": {},
                           "resend_dist": {}, "since": None}
        self.msg = "六颗读数都可信：已继续保持（保持失效标记清掉）"
        return {"ok": True, "msg": self.msg}

    # ---------------- 状态 ----------------
    def save_web_state(self, snap: dict) -> dict:
        """页面运行时快照：只保留最新一份，覆盖写 runs/web_state.json。"""
        if not isinstance(snap, dict):
            raise MotionError("page_state 必须是 JSON object")
        snap = dict(snap)
        snap["server_received_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        raw = json.dumps(snap, ensure_ascii=False, allow_nan=False)
        if len(raw.encode("utf-8")) > 2_000_000:
            raise MotionError("page_state 超过 2 MB，拒绝")
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        path = self.runs_dir / "web_state.json"
        tmp = path.with_suffix(".json.tmp")
        with self._web_state_lock:
            tmp.write_text(raw + "\n", encoding="utf-8")
            tmp.replace(path)
        return {"ok": True, "path": str(path), "bytes": len(raw.encode("utf-8"))}

    def load_web_state(self) -> dict:
        path = self.runs_dir / "web_state.json"
        if not path.is_file():
            return {"ok": False, "error": "还没有 web_state.json；先让网页刷新并保持打开"}
        try:
            return {"ok": True, **json.loads(path.read_text(encoding="utf-8"))}
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}

    # ---------------- 37.1 第 6 条：空闲自动停机 ----------------
    def _mark_operation(self, what: str = ""):
        """记一次“会改变臂状态的操作”：空闲计时从头算。"""
        self._last_op_at = time.monotonic()
        # 52.5 第 8 条：告诉记录“最近有活动”，健康检查才好区分“手放没动”和“记录停了”
        try:
            if self.session is not None and hasattr(self.session, "note_activity"):
                self.session.note_activity()
        except Exception:  # noqa: BLE001
            pass
        self._idle_triggered = False
        self._idle_blocked_reason = ""
        try:
            self.calib59.mark_operation()
        except Exception:  # noqa: BLE001
            pass

    def idle_continue(self) -> dict:
        """网页“继续保持”按钮：把空闲计时清零。"""
        self._require_gate("空闲继续保持")
        self._mark_operation("idle_continue")
        return {"ok": True, "msg": "空闲计时已从头算",
                **self._idle_state()}

    def _idle_state(self) -> dict:
        limit = float(getattr(self, "idle_park_s", 600.0))
        elapsed = time.monotonic() - getattr(self, "_last_op_at", time.monotonic())
        try:
            st = self.cache.get("states") or {}
            six_on = bool(getattr(self.bus, "startup_done", False)) and all(
                st.get(n) is not None and st[n].enabled is True
                for n in self.robot.joint_names)
        except Exception:  # noqa: BLE001
            six_on = False
        try:
            busy = bool(self.motion and self.motion.status.get("busy")) \
                or bool(self.park_active) or bool(getattr(self, "drag_active", False)) \
                or bool(getattr(self.calib, "active", False))
        except Exception:  # noqa: BLE001
            busy = False
        enabled = bool(self.connected and self.bus is not None and six_on and not busy)
        remain = max(0.0, limit - elapsed)
        return {"enabled": enabled, "remaining_s": round(remain, 1),
                "limit_s": round(limit, 1), "park_s": round(remain, 1),
                "blocked": self._idle_blocked_reason,
                "triggered": bool(self._idle_triggered),
                # 55.2 第 10 条：到点做什么（金属臂回零位保持 / 旧臂自动停机），网页横幅照实写
                "action": "home" if calibration.metal() else "park"}

    # ---------------- 39.3 第 2 条：按停回拉（38.2 的定义） ----------------
    def _trace_position(self, joint_name: str, t_since: float) -> list[tuple[float, float]]:
        """从本会话最近几段 trace 里取指定关节的 (t_rel 绝对值, pos_deg)。

        t_since 是 time.monotonic() 基准的起点（按停那一刻）；
        trace 里只有 t_rel（相对它自己那段 trace 的起点），这里用文件修改时间
        反推每段 trace 的起点时刻，再换算成 monotonic 相对时间。
        """
        out: list[tuple[float, float]] = []
        try:
            runs = Path(getattr(self, "runs_dir", "") or cfgmod.RUNS_DIR)
        except Exception:  # noqa: BLE001
            return out
        try:
            files = sorted(runs.glob("trace_*.csv"), key=lambda f: f.stat().st_mtime,
                           reverse=True)[:4]
        except Exception:  # noqa: BLE001
            return out
        now_wall, now_mono = time.time(), time.monotonic()
        for f in files:
            try:
                rows = []
                with f.open("r", encoding="utf-8", errors="replace") as fh:
                    for ln in fh:
                        parts = ln.rstrip("\n").split(",")
                        if len(parts) < 5 or parts[3] != joint_name:
                            continue
                        try:
                            rows.append((float(parts[1]), float(parts[4])))
                        except Exception:  # noqa: BLE001
                            continue
                if not rows:
                    continue
                span = float(rows[-1][0] or 0.0)
                start_mono = f.stat().st_mtime - now_wall + now_mono - span
                for tr, pos in rows:
                    out.append((start_mono + tr, pos))
            except Exception:  # noqa: BLE001
                continue
        return out

    def stop_backlash(self, since_mono: float, hold_q: dict | None,
                      direction: dict | None, names=None) -> dict:
        """38.2 的定义：按停以后沿原来运动方向走得最远的那一点，减去最后的保持位置。

        - 方向取按停前那一段每个关节的运动方向（sign）；
        - 用 trace 里这段时间的位置；取不到就退回“按停那一刻的位置”当最远点；
        - 和“按停那一刻 → 保持位置”（刹车距离）分开报。
        """
        out: dict = {}
        for n in (names or self.robot.joint_names):
            sgn = 1.0
            if direction and direction.get(n) is not None:
                sgn = 1.0 if float(direction[n]) >= 0 else -1.0
            pts = [(t, p) for t, p in self._trace_position(n, since_mono)
                   if t >= since_mono - 0.05]
            hold = None
            if hold_q and hold_q.get(n) is not None:
                hold = float(hold_q[n])
            elif pts:
                # 没有单独的保持读数时，用 trace 最后一个点当保持位置；
                # 这样“按停那一刻的读数”兜底也能算出回拉，而不是 None
                hold = float(pts[-1][1])
            far = None
            for _, p in pts:
                if far is None or (p - far[0]) * sgn > 0:
                    far = (p, _)
            back = None
            if far is not None and hold is not None:
                back = round(max(0.0, (far[0] - hold) * sgn), 3)
            out[n] = {"backlash_deg": back,
                      "farthest_deg": None if far is None else round(far[0], 3),
                      "hold_deg": hold,
                      "n_samples": len(pts),
                      "sign": sgn}
        return out

    def _idle_abnormal_reason(self) -> str | None:
        """空闲到点时如果状态异常，返回原因；正常返回 None（不停机）。"""
        if self.hold_failure:
            return "保持失效"
        if self.park_block:
            return "启动比对还没解除"
        # 55.2 第 2 条：只读、不清（原来 check_alarm_latch 会顺手 clear_error）
        try:
            lat = self.check_alarm_latch(clear=False)
            if not lat.get("ok"):
                return "报警码非 0（不清、不动）：" + "，".join(lat.get("bad") or [])
        except Exception as exc:  # noqa: BLE001
            return f"读报警失败：{exc}"
        try:
            st = self.cache.get("states") or {}
            if any(st.get(n) is None for n in self.robot.joint_names):
                return "读不到状态（有的关节没有状态），判不了"
            bad = [n for n in self.robot.joint_names
                   if getattr(st[n], "pos_invalid", False)]
            if bad:
                return "读数异常：" + "、".join(bad)
        except Exception as exc:  # noqa: BLE001
            return f"读状态失败：{exc}"
        if self.config_stale:
            # 55.2 第 10 条：空闲不看 config_stale → 看了，配置变了就不动
            return "配置已变（" + (self.config_stale_msg or "config_stale") + "）"
        if self.end_effector != "flange":
            return f"末端是 {self.end_effector}，停机只对空法兰开放"
        try:
            cons = self.park_config().get("park_consistency")
            if cons and not cons.get("ok"):
                return "停机点配置对不上：" + "；".join(cons.get("problems") or [])
        except Exception as exc:  # noqa: BLE001
            return f"停机点检查失败：{exc}"
        return None

    def _idle_tick(self):
        """在 _refresh 里每拍检查一次；到点自动停机/失能（用户 2026-11-26 定）。"""
        if self._idle_triggered or self._idle_running or self._idle_blocked_reason:
            return
        if not self.connected or self.bus is None:
            return
        # 59.2：标定模式不做任何自动动作；10 分钟只提醒，不自动动、不失能。
        if getattr(self, "calib59", None) is not None and self.calib59.active():
            self.calib59.tick_idle()
            return
        if (self.motion and self.motion.status.get("busy")) or self.park_active \
                or getattr(self, "drag_active", False) or getattr(self.calib, "active", False):
            return
        # 52.3 第 4 条（金属臂）：臂在搁架上（失能着）时，空闲不动作；没标定完也不动作
        if calibration.metal():
            try:
                if not calibration.status().get("done"):
                    return
            except Exception:  # noqa: BLE001
                return
            # 54.2 第 1 条：`_on_shelf` 靠不住（离开搁架预演就清、停机失败以后不置），
            # 改成按位置判；六颗失能着的也不动（读不到可靠位置，不能自己动）。
            disabled = not getattr(self.bus, "startup_done", False)
            on_shelf = False
            if not disabled:
                # 55.2 第 1 条：读不到、判不了就当在搁架上（不动），不是放行
                try:
                    on_shelf = self._on_shelf_by_position(self.motion.read_q())
                except Exception:  # noqa: BLE001
                    on_shelf = True
            if disabled or on_shelf:
                limit = float(getattr(self, "idle_park_s", 600.0) or 600.0)
                if time.monotonic() - getattr(self, "_last_op_at",
                                              time.monotonic()) >= limit:
                    self._idle_triggered = True
                    # 64.2 第 2 条：臂在搁架上但六颗还使能保持着时，原文也写“失能着”
                    # （12-19 14:40 就是这样，用户照着这句话以为可以直接拉空开）——照实说
                    if disabled:
                        self.msg = "空闲 10 分钟：六颗失能着，不做动作"
                    else:
                        self.msg = ("空闲 10 分钟：臂在搁架上，六颗**还使能保持着**（电源=1），不做动作；"
                                    "不用了先点“紧急全部失能”再拉空开")
                    self._idle_log("idle_on_shelf", self.msg)
                    self._idle_report(self.msg)
                return
        if not getattr(self.bus, "startup_done", False):
            return
        try:
            st = self.cache.get("states") or {}
            if not all(st.get(n) is not None and st[n].enabled is True
                       for n in self.robot.joint_names):
                return
        except Exception:  # noqa: BLE001
            return
        limit = float(getattr(self, "idle_park_s", 600.0) or 600.0)
        elapsed = time.monotonic() - getattr(self, "_last_op_at", time.monotonic())
        if elapsed < limit:
            return
        why = self._idle_abnormal_reason()
        if why:
            self._idle_blocked_reason = why
            text = f"空闲超时，状态异常（{why}），没有自动停机"
            self.msg = text
            # 55.2 第 10 条：不只写 CSV，也记一条事件、上网页横幅
            self._idle_log("idle_blocked", text)
            self._idle_report(text)
            return
        self._idle_triggered = True
        self._idle_last_trigger_at = time.monotonic()
        # 52.3 第 4 条：金属臂空闲 10 分钟一步规划回零位（25%），到了保持、不失能；
        # 不看 auto_park_disabled。G2 过了、PC 说了，才改回停机回搁架（47.6 第 3 条）。
        if calibration.metal():
            self._idle_go_home()
            return
        # ---------------- 旧臂：照 37.1 第 6 条 ----------------
        if self.park_config().get("auto_park_disabled"):
            text = ("空闲 10 分钟：这一套配置关掉了停机回搁架，自动停机没有执行"
                    "（保持原位置；等 PC 定改回零位还是别的动作）")
            self._idle_blocked_reason = text
            self.msg = text
            self._idle_log("idle_blocked", text)
            return
        on_shelf = bool(self._on_shelf)
        if on_shelf:
            # 52.3 第 4 条：臂在搁架上（失能着）时，空闲不动作。以前这里会再发一次
            # 全部失能（等于在锁存上再加一笔），现在只记一条。
            if getattr(self.bus, "startup_done", False):
                text = ("空闲 10 分钟：臂在搁架上，六颗**还使能保持着**（电源=1），不做动作；"
                        "不用了先点“紧急全部失能”再拉空开")
            else:
                text = "空闲 10 分钟：臂在搁架上（六颗失能着），不做动作"
            self.msg = text
            self._idle_log("idle_on_shelf", text)
            return
        # 臂在空中：走正常停机流程，速度 25%
        text = "空闲 10 分钟，自动停机"
        self.msg = text
        self._idle_log("idle_auto_park", text)

        def worker():
            self._idle_running = True
            try:
                if self.motion and self.motion.status.get("phase") in (
                        "aborted", "error", "stopping"):
                    self.recover()   # 规则同网页：按钮要先恢复就先恢复
                prev = self.speed_scale
                self.speed_scale = min(0.25, prev)
                try:
                    if self.motion:
                        self.motion.speed_scale = self.speed_scale
                    self.park(False, prereq={"gripper_empty": True,
                                             "workspace_clear": True,
                                             "shelf_ready": True})
                finally:
                    self.speed_scale = prev
                    if self.motion:
                        self.motion.speed_scale = prev
            except Exception as exc:  # noqa: BLE001
                self.clear_force_tokens(f"新中止：空闲自动停机失败（{exc}）")   # 55.2 第 3 条
                self.msg = f"空闲自动停机失败：{exc}"
                self._idle_log("idle_blocked",
                               f"空闲自动停机失败：{exc}；按停机流程规则原地保持")
            finally:
                self._idle_running = False

        threading.Thread(target=worker, daemon=True).start()

    def _idle_log(self, kind: str, text: str) -> None:
        if self.recorder:
            try:
                self.recorder.command(kind, text)
            except Exception:  # noqa: BLE001
                pass

    def _idle_go_home(self) -> None:
        """52.3 第 4 条 + 54.2 第 1 条：金属臂空闲到点 → 回零位保持（25% 速度）。

        54.2 第 1 条改的四件事：
        * **不自己恢复**：中止/报警/保持失效/停机异常时只报警、原地保持（出口只有
          16.4 第 7 条那三个）；原来会自己 recover()、还会悄悄清报警码；
        * **先降速再规划**（原来先规划、后降速，比例没生效）；
        * 走 `_apply_shelf_guard`（臂在搁架上方时先抬 J2）+ 围栏 + 力矩预检 + 路径碰撞；
        * 只在这几样都满足时才动：已标定、park_result 不是失败类、TCP 和管子都在搁架
          判定区外且离搁架上沿 ≥ 30 mm、路线过得了上面那几道检查。
        "报警"要真报：网页横幅 + 事件；到了零位也报一次。
        """
        why = self._idle_home_blocked_reason()
        if why:
            text = f"空闲 10 分钟：不动（{why}），原地保持、没有失能"
            self.msg = text
            self._idle_log("idle_blocked", text)
            self._idle_report(text)
            return
        text = "空闲 10 分钟：回零位保持（25% 速度；金属臂，G2 之前不回搁架）"
        self.msg = text
        self._idle_log("idle_auto_home", text)

        def worker():
            self._idle_running = True
            prev = self.speed_scale
            try:
                m = self.motion
                # 54.2 第 1 条：先降速，再规划（规划时用的是这个比例）
                self.speed_scale = min(0.25, prev)
                m.speed_scale = self.speed_scale
                q0 = m.read_q()
                segs = self._guarded_segments([0.0] * 6, "空闲回零位")
                m.begin_command()
                m.execute(segs, preview=False, clear_stop=True)
                self.msg = ("空闲 10 分钟：已回零位并保持（没有失能）；"
                            "请看一眼臂是不是竖在零位附近")
                self._idle_log("idle_home_done", self.msg)
                self._idle_report(self.msg)
            except Exception as exc:  # noqa: BLE001
                self.clear_force_tokens(f"新中止：空闲回零位没做成（{exc}）")   # 55.2 第 3 条
                self.msg = (f"空闲 10 分钟：回零位没做成（{exc}），原地保持、没有失能、"
                            "报警；请看一眼")
                self._idle_log("idle_blocked", self.msg)
                self._idle_report(self.msg)
            finally:
                self.speed_scale = prev
                if self.motion:
                    self.motion.speed_scale = prev
                self._idle_running = False

        threading.Thread(target=worker, daemon=True).start()

    def _idle_report(self, text: str) -> None:
        """54.2 第 1 条：空闲动作要真"报警"——网页横幅（self.msg 已经写了）+ 一条事件。"""
        try:
            if self.recorder:
                self.recorder.command("idle_alarm", text)
        except Exception:  # noqa: BLE001
            pass
        try:
            if self.session:
                self.session.event("idle_alarm", text)
        except Exception:  # noqa: BLE001
            pass

    def _idle_home_blocked_reason(self) -> str | None:
        """54.2 第 1 条：空闲回零位前面那几道前提，任一条不满足就只报警、不动。"""
        if not self.calibrated()[0]:
            return "还没标定完"
        # 中止 / 报警 / 保持失效：只报警，不自己恢复
        try:
            ph = (self.motion.status or {}).get("phase") if self.motion else "idle"
        except Exception:  # noqa: BLE001
            ph = "idle"
        if ph in ("aborted", "error", "stopping"):
            return f"现在是 {ph}（中止/异常以后不自动恢复）"
        if self.hold_failure:
            return "保持失效"
        if self.park_active or (self._park_thread and self._park_thread.is_alive()):
            return "停机还在走"
        # 停机结果是失败类：臂可能在导入斜面上，不能自己动
        res = str((self.park_step or {}).get("park_result")
                  or (self.park_step or {}).get("phase") or "")
        if res in ("catch_failed", "contact_mismatch", "disable_failed",
                   "disable_aborted", "aborted", "error"):
            return f"上一次停机结果是 {res}"
        # 55.2 第 1 条：正常停机走完（parked）以后臂在搁架上保持，离开搁架以前不算拦的对象以外的
        # 情况——它也不动。park_result 在离开搁架时改成 "unparked"。
        if res == "parked":
            return "上一次停机结果是 parked（正常停在搁架上，离开搁架以前不动）"
        # 55.2 第 10 条：配置变了（config_stale）不动
        if self.config_stale:
            return "配置已变（" + (self.config_stale_msg or "config_stale") + "）"
        # 55.2 第 1 条：在搁架上 / 离搁架上沿不到 30 mm —— 按位置判，不靠 _on_shelf 标记。
        # 任何一个采样点在判定区里而且 z < 搁架上沿 + 30 就算；读不到、判不了就拦。
        if self.motion is None:
            return "没有运动层，判不了臂在不在搁架上"
        try:
            hit = self._shelf_zone_hit(self.motion.read_q())
        except Exception as exc:  # noqa: BLE001
            return f"判不了臂在不在搁架上：{exc}"
        if hit["on"]:
            return ("臂在搁架上或离搁架上沿不到 30 mm（按位置判："
                    + "、".join(hit["names"]) + f"在判定区里，z 低于 {hit['z_lim']:.1f}）")
        # 搁架保护那一条也要过（带停机配置，不然搁架外形是默认值，金属臂永远不算“在上方”）
        try:
            if self.motion.shelf_overhead(self.motion.read_q(), self.park_config())["over"]:
                return "臂在搁架判定区上方，路线过不了搁架保护"
        except Exception as exc:  # noqa: BLE001
            return f"判不了臂在不在搁架上方：{exc}"
        return None

    def _shelf_zone_hit(self, q: list) -> dict:
        """55.2 第 1 条：臂在不在搁架上 / 搁架上方（按位置判）。

        采样点 = TCP、前臂铝管的点、搁架保护点（J4/J5/J6 电机、腕）。**任何一个**点在搁架
        判定区（外形 + 10 mm）里、而且 z < 搁架上沿 + 30 mm，就算在搁架上。
        原来（54.2 第 1 条）要求所有点都在判定区里，可判定区沿管只有 ±30、前臂管比它长，
        真停在搁架上也不成立；而且两处都包在 `except: pass` 里，出错就当没事。
        读不到、判不了：**抛异常**，调用方按“不动”处理。
        """
        if self.motion is None:
            raise RuntimeError("没有运动层")
        pk = self.park_config()
        sh = pk.get("shelf") or {}
        top = sh.get("height")
        if top is None:
            raise RuntimeError("停机配置里没有搁架高度 shelf.height")
        fp = self.motion.shelf_footprint(pk)
        z_lim = float(top) + SHELF_OVERHEAD_CLEAR_MM
        tcp = self.robot.tcp(q, self.end_effector, self.yaw_deg)
        pts = [("TCP", [float(v) for v in tcp[:3, 3]])]
        for key, label in (("tube_points", "前臂铝管"), ("shelf_guard_points", "")):
            fn = getattr(self.motion, key, None)
            if fn is None:
                continue
            for row in fn(q):
                # shelf_guard_points 给的是 {"name", "xyz"}，tube_points 给的是点
                if isinstance(row, dict):
                    pts.append((str(row.get("name") or label), [float(v) for v in row["xyz"]]))
                else:
                    pts.append((label or key, [float(v) for v in row]))
        names = sorted({name for name, p in pts
                        if p[2] < z_lim and self.motion._inside_footprint(p, fp)})
        return {"on": bool(names), "names": names, "z_lim": z_lim, "top": float(top),
                "n_points": len(pts), "footprint": dict(fp)}

    def _on_shelf_by_position(self, q: list) -> bool:
        """54.2 第 1 条 + 55.2 第 1 条：按位置判在不在搁架上（见 _shelf_zone_hit；
        判不了就抛，不返回猜测值）。"""
        return bool(self._shelf_zone_hit(q)["on"])

    def _guarded_segments(self, q_target: list, label: str) -> list[dict]:
        """54.2 第 1 条：规划 + 搁架保护 + 围栏 + 力矩预检 + 路径碰撞，过不了就抛。"""
        m = self.motion
        q0 = [float(v) for v in m.read_q()]
        segs = m.plan_joint_move(list(q_target), q_from=q0, descend=False, label=label)
        segs, _guard = self._apply_shelf_guard(m, segs, q0, list(q_target), label)
        return segs

    def state(self) -> dict:
        with self._lock:
            cache = dict(self.cache)
            states = cache.get("states") or {}
            q = cache.get("q")
            m_state = self.motion if self.use_actual() else self.preview_motion
            ms = dict(m_state.status) if m_state else {}
            preview = self.preview
            pending = bool(self.pending)
        ms.pop("segments", None)
        joints = []
        now_wall = time.time()
        for n in self.robot.joint_names:
            st = states.get(n)
            if st is not None:
                st.mode_age_s = (None if getattr(st, "mode_read_at", None) is None
                                 else max(0.0, now_wall - st.mode_read_at))
            joints.append(st.as_dict() if st is not None else
                          {"name": n, "id": self.joint_cfg[n].id,
                           "enabled": None, "out_deg": None})
        # 六关节安全限位检查：实际位置只有在 startup_done 后才是真机角；
        # 未使能时固件不回位置，页面只显示“待启动检查”，不拿预演 q=0 冒充。
        startup = bool(getattr(self.bus, "startup_done", False))
        q_actual = cache.get("q")
        if not self.connected:
            safe_check = {"ok": None, "state": "offline",
                          "text": "未连接：连接后实际角度要等零扭矩启动读取"}
        elif not startup or q_actual is None:
            safe_check = {"ok": None, "state": "unknown",
                          "text": "未使能：实际角度由启动序列逐颗零扭矩读取；"
                                  "超安全限位会拒绝使能"}
        else:
            lo, hi = self.limits
            rows = []
            bad = []
            for i, n in enumerate(self.robot.joint_names):
                qv = float(q_actual[i])
                a, b = float(lo[i]), float(hi[i])
                ok = a - 1e-6 <= qv <= b + 1e-6
                rows.append({"joint": n, "q": round(qv, 2),
                             "lo": round(a, 1), "hi": round(b, 1), "ok": ok})
                if not ok:
                    bad.append(f"{n} {qv:+.1f}°（{a:.0f}..{b:.0f}）")
            safe_check = {
                "ok": not bad, "state": "ok" if not bad else "bad",
                "rows": rows,
                "text": ("六关节安全限位正常" if not bad else
                         "超安全限位：" + "，".join(bad)
                         + "；禁止使能/运动，先断电手动移回"),
            }
        now = time.monotonic()
        # 29.1 第 3 条：把当前流程/步号同步给会话（事故快照里要写）
        if self.session is not None:
            try:
                self.session.set_ctx(
                    phase=str((self.motion.status or {}).get("phase") or ""),
                    label=str((self.motion.status or {}).get("label") or ""),
                    park_step=str((self.park_step or {}).get("phase") or ""))
            except Exception:  # noqa: BLE001
                pass
        return {
            "ok": True, "ts": time.time(),
            "connected": self.connected, "mode": self.mode,
            "mock": self.mode == "mock", "ip": self.ip, "msg": self.msg,
            "startup_done": bool(getattr(self.bus, "startup_done", False)),
            "q": q, "tcp": cache.get("tcp"), "flange": cache.get("flange"),
            "scene": cache.get("scene"), "fence": cache.get("fence"),
            "near_limit": cache.get("near_limit", []), "joints": joints,
            "safe_check": safe_check,
            "motion": ms, "tcp_preset": self.tcp_preset, "yaw": self.yaw_deg,
            "limits": {"lo": self.limits[0], "hi": self.limits[1]},
            "preview": preview, "has_plan": pending,
            "recorder": str(self.recorder.path) if self.recorder else None,
            "stats": (self.bus.stats() if self.bus else None),
            "trace": (self.trace.status() if self.trace else
                      {"active": False, "hz": 0, "seconds": 0, "samples": 0,
                       "actual_hz": 0, "started": None, "finished": None,
                       "path": None, "error": ""}),
            "exec_mode": self.exec_mode,
            "config_version": self.config_version,
            "calib": self.calib.snapshot(),
            "calib59": self.calib59.snapshot(),
            # 47.1 e：金属臂没标定完时的提示（网页直接显示这句话）
            "calibration_gate": self.calibration_gate(),
            "drag": {"active": bool(self.drag_active)},
            "measurements": self.measurements[-20:],
            "startup_report": (getattr(self.bus, "startup_report", None)
                               if self.bus else None),
            "end_effector": self.end_effector,
            "payload_kg": self.payload_kg,
            "capacities": self.capacities(),
            "hold_failure": (dict(self.hold_failure) if self.hold_failure else None),
            "ecb_lock": (self._ecb_lock_status()),
            "takeover": (dict(self.takeover_report) if self.takeover_report else None),
            "disabled_latch": (self.bus.latch_status()
                               if self.bus and hasattr(self.bus, "latch_status")
                               else {"disabled_latch": False, "msg": ""}),
            "hold_guard": {"active": bool(self.hold_guard.get("active")),
                           "since_s": (None if self.hold_guard.get("since") is None
                                       else round(time.monotonic() - self.hold_guard["since"], 1)),
                           "resent": sorted(self.hold_guard.get("resent", {}).keys())},
            "read_tick_hz": round(float(getattr(self, "_poll_tick_hz", 0.0) or 0.0), 1),
            "hold": {"ratio": self.hold.get("ratio", 0.0),
                     "since_s": (None if self.hold.get("since") is None else
                                 round(time.monotonic() - self.hold["since"], 1)),
                     "warn": self.hold.get("warn", ""),
                     "threshold": gravity.HOLD_WARN_RATIO},
            "idle": self._idle_state(),
            "shelf_guard": self._shelf_guard_state(),
            "force_continue": self.force_state(),
            "force_continue_options": dict(self.FORCE_KEYS),
            "cfg_external_notice": self.cfg_external_notice,
            "recorder_health": self.recorder_health(),
            "flow": {"phase": (self.motion.status.get("phase")
                               if self.motion else ""),
                     "label": (self.motion.status.get("label")
                               if self.motion else ""),
                     "park_phase": str((self.park_step or {}).get("phase") or "")},
            # 54.2 第 16 条：读的是哪个 executor.json（原来只在 /api/config 里，state 没有）
            "executor_json": str(cfgmod.executor_path()),
            # 58.2 第 1 条：整机的“忙”（运动/停机线程/校准/扫描/示教程序）——网页“只查看”按它变灰
            "busy": bool(self.is_busy()),
            "park": {**self.park_config(),
                     "step": dict(self.park_step),
                     "check": self._park_check(q),
                     # 52.3 第 6 条 / 52.4 第 1 条：G2 直接读这里——停机最后到了哪一步
                     # （parked / catch_failed / contact_mismatch / aborted / error…）和
                     # 18.3 第 7 步写下的 parked_q
                     "park_result": (self.park_step or {}).get("park_result")
                     or (self.park_step or {}).get("phase"),
                     "parked_q": (self.park_state or {}).get("parked_q"),
                     "parked_q_ts": (self.park_state or {}).get("ts"),
                     "block": self.park_block},
            "kt": {"rows": self.kt_rows, "kt": self.kt},
            "sweep": (dict(getattr(self.sweep_runner, "status", {}))
                      if self.sweep_runner else
                      {"active": False, "phase": "idle", "joint": None,
                       "samples": 0, "fit": None}),
            "programs": {"names": list(self._program_names_cache),
                         "recorded": self.program_points,
                         "loaded": (None if not self.program_loaded else
                                    {"name": self.program_loaded.get("name"),
                                     "points": len(self.program_loaded.get("points") or []),
                                     "end_effector": self.program_loaded.get("end_effector"),
                                     "payload_kg": self.program_loaded.get("payload_kg")}),
                         "replay": dict(self.program_status)},
            "collision": (dict(self.collision.status) if self.collision else
                          {"enabled": False, "phase": "idle", "flags": 0}),
            "control": {
                "owner": self.owner,
                "age_s": None if not self.owner else round(now - self.last_hb, 2),
                "stale_s": self.control_stale,
                "timeout_s": self.hb_timeout,
                "hb_paused": self._hb_paused(),
            },
            "track": dict(self.motion_metrics or {}),
            "inverter_temp": dict(getattr(self, "inv_temps", {}) or {}),
            # 55.3 第 5 条：执行器发出去的写命令总数（真机每条 +1；mock 用 MockJointBus.writes）
            "write_count": self.write_count_total(),
            # 54.2 第 11 条：G1 用最近一次读到的值；"连续 10 s 读不到"才停（脚本判）
            # PC 12-22：最近一次全量读“读到了数”距今多少秒（G1 判 60 s 读不到）
            "full_age_s": (None if getattr(self, "_full_ok_at", None) is None
                           else round(time.monotonic() - self._full_ok_at, 2)),
            "inverter_temp_age_s": (None if not getattr(self, "_inv_temp_ok_at", None)
                                    else round(time.monotonic() - self._inv_temp_ok_at, 2)),
            "stop_backlash": self._backlash_last,
            "scripted_stop_log": list(self.scripted_stop_log),
            "last_stop": dict(getattr(self, "_stop_ctx", {}) or {}),
            # 39.x：最近 60 条事件（G1 脚本按停后要取 stop_backlash 那条）
            "recent_events": self._recent_events(60),
            "calibration_gate": dict(self.calib_gate_cache or {}),
            "config_stale": bool(self.config_stale),
            "config_stale_msg": self.config_stale_msg,
            "limits_used": self.limit_used(),
        }

    def calibrated(self) -> tuple[bool, list[str]]:
        """52.1 第 3 条：按 47.3 写下的记录判，不按字段有没有值判，mock 也走同一个门槛。

        返回 (是否标定完, 缺的关节)。旧臂配置恒过（52 节开头：旧臂配置不动）。
        """
        st = calibration.status()
        done = bool(st.get("done"))
        missing = list((st.get("missing") or {}).keys())
        return done, missing

    def prepare_calib_m47(self, joint: str, confirmed_supported: bool,
                          j4_has_stop: bool | None = None) -> dict:
        """47.3 面板的“开始（零扭矩使能）”：52.2 第 9 条 + 52.6 第 2 条。

        - 52.2 第 9 条：prepare 读不到位置时，**不要先清报警**（老流程会清一次再重试），
          先记下错误原文、停下；
        - 52.6 第 2 条：mock 也能走这条（自检里用；读数带一点漂移和噪声 ±0.1°）。
        52.1 第 2 条：47.3 只放行这几件事——零扭矩使能**一颗**、读数、失能、
        清 Homing / 设当前位置为零 / 存 EEPROM、写这一颗的 EEPROM 限位和限速、J2 限流；
        **不切位置模式、不给目标、不给非零电流**。
        """
        if not calibration.metal():
            raise MotionError("47.3 面板只给金属臂用")
        joint = str(joint or "").upper()
        if j4_has_stop is not None:
            try:
                self.calib.m47.set_j4_has_stop(bool(j4_has_stop))
            except Exception:  # noqa: BLE001
                pass
        if self.mode == "mock":
            # mock：直流接头、只“零扭矩使能”这一颗，不碰真 ECB
            if self.calib.active:
                self.calib.abort(quiet=True)
            bus = self.bus
            if bus is None:
                raise MotionError("还没连接（mock 也行）")
            for n in self.robot.joint_names:
                if n != joint:
                    try:
                        bus.motors[n].disable()
                    except Exception:  # noqa: BLE001
                        pass
            mm = bus.motors.get(joint)
            if mm is None:
                raise MotionError(f"未知关节 {joint}")
            mm.set_mode(MODE_CURRENT)
            mm.set_current_a(0.0)
            if not mm.enable():
                raise MotionError(f"{joint} 使能无应答")
            bus.off = set(n for n in self.robot.joint_names if n != joint)
            self.calib.transport = object()
            self.calib.motor = mm
            self.calib.joint = joint
            self.calib.m47.reset_joint(j4_has_stop=self.calib.m47.j4_has_stop)
            self.calib.stage = "ready"
            self.calib.power = 1
            self.calib.error = 0
            self.calib.mode = MODE_CURRENT
            self.calib.current_a = 0.0
            self.calib.battery_v = 3.7
            self.calib.out_deg = None
            self.calib.msg = (f"{joint} 已零扭矩使能（mock，电流模式 0 A）。"
                              "先点“记起点读数”核方向")
            self._calib_active = True
            return {"ok": True, "calib": self.calib.snapshot()}
        return {"ok": True, "calib": self.calib.prepare(joint, bool(confirmed_supported))}

    def calibration_gate(self) -> dict:
        """52.1：金属臂没标定完时只开放 47.3 校准工具。

        返回 {"metal", "done", "missing": {关节: [缺哪几项]}, "text", "allowed"}。
        门槛只看 47.3 的记录（见 arm/calibration.py），mock 也一样。
        """
        return calibration.status()

    def enable_calib59(self, confirmed_supported: bool = False,
                       power_cycle_confirmed: bool = False) -> dict:
        """59.2 第 6 条：标定模式的使能，照现有启动序列，只放宽两处。

        - “使能后 0.3 s 内动了 >0.5°”放到 2°；
        - “当前位置超出安全限位”不判。
        正常 /api/enable 在没标定完时仍然拒绝；只有标定页能走这里。
        """
        if not calibration.metal():
            raise MotionError("标定模式只给金属臂用")
        if not self.calib59.active():
            raise MotionError("还没开始标定：先点“开始标定”（第 0 步）")
        self.calib59._require_step0()
        if self.calib59.stop_guard_active():
            raise MotionError("6 秒内按过停：先确认臂稳住，等过 6 秒再使能")
        if not self.bus:
            raise MotionError("还没连接")
        if self.config_stale:
            raise MotionError(self.config_stale_msg or "配置已变，请重新连接")
        if self.is_busy():
            raise MotionError("正在运动/停机流程/预演，先按停")
        if self.drag_active:
            raise MotionError("零扭矩拖动中，先锁定保持")
        if self.calib.active:
            raise MotionError("16.3 校准会话还在：先结束它")
        rep = self._enable_all_logged(bool(confirmed_supported), bool(power_cycle_confirmed),
                                      calibration_mode=True)
        self.calib59.note_enabled()
        self.pending = None
        self.preview = None
        self._mark_operation("enable_calib59")
        self._on_shelf = False
        self.msg = "标定模式已使能（J6→J1），S 曲线保持；现在点动/记零/对方向"
        return {"ok": True, "report": rep, "msg": self.msg,
                "startup_done": bool(getattr(self.bus, "startup_done", False))}

    def _enable_all_logged(self, confirmed_supported: bool, power_cycle_confirmed: bool,
                           allow_restart: bool = False, calibration_mode: bool = False) -> dict:
        """64.3 第 1 条：每次使能（成功或被拒）都把启动序列的报告写进 events。"""
        self.bus._startup_report_partial = {}
        try:
            rep = self.bus.enable_all(confirmed_supported, power_cycle_confirmed,
                                      allow_restart=allow_restart,
                                      calibration_mode=calibration_mode)
        except Exception as exc:  # noqa: BLE001
            self._log_enable_report(None, f"被拒（{exc}）")
            raise
        self._log_enable_report(rep, "成功")
        return rep

    def _log_enable_report(self, rep: dict | None, outcome: str) -> None:
        """64.3 第 1 条：每次使能把启动序列的报告写进 events（每颗切保持前后的位置、目标、模式、报警）。

        outcome = "成功" 或拒绝/失败的原文。被拒在中途时 rep 是 enable_all 留下的那份部分报告。
        """
        if not self.recorder:
            return
        rep = rep or getattr(self.bus, "_startup_report_partial", None) or {}

        def fa(v):       # 报警码：None 写“读不到”
            return "读不到" if v is None else f"0x{int(v):04X}"
        try:
            zt = {r.get("name"): r for r in (rep.get("zero_torque") or [])}
            self.recorder.command(
                "enable_report",
                f"使能{outcome}；用时 {rep.get('elapsed_s')} s；零扭矩使能到 {len(zt)} 颗；"
                f"切保持 {len(rep.get('hold_switch') or [])} 颗"
                + ("；警告：" + "；".join(rep.get("warnings") or []) if rep.get("warnings") else ""))
            for n in self.bus.order:
                z = zt.get(n) or {}
                sw = next((x for x in (rep.get("hold_switch") or []) if x.get("name") == n), None)
                parts = [f"零扭矩使能后 模式 {z.get('mode')} 报警 {fa(z.get('alarm'))} "
                         f"位置 {z.get('pos_deg')}°（使能前 {z.get('pos_before_deg')}°）"]
                if sw:
                    b, a = sw.get("before") or {}, sw.get("after") or {}
                    parts.append(f"切保持前 位置 {b.get('pos_deg')}° 模式 {b.get('mode')} "
                                 f"报警 {fa(b.get('alarm'))}")
                    parts.append(f"切保持后 位置 {a.get('pos_deg')}° 目标 {a.get('target_deg')}° "
                                 f"模式 {a.get('mode')} 报警 {fa(a.get('alarm'))}")
                else:
                    parts.append("切保持 没走到这一颗")
                self.recorder.command("enable_report", "；".join(parts), joint=n)
        except Exception:  # noqa: BLE001
            pass

    def _require_gate(self, what: str) -> None:
        """52.1 第 1 条：所有会写电机的入口都先调它。"""
        calibration.require_calibrated(what)

    def _require_gate_ok(self, what: str) -> None:
        """47.3 校准工具本身（没标定也要能用）：只要求是金属臂。"""
        if not calibration.metal():
            raise MotionError(f"{what} 只给金属臂的 47.3 校准用")

    def read_park_q_raw(self, joint: str) -> dict:
        """52.2 第 7 条 + 54.1 第 9 条：读一颗的位置（零扭矩使能一次、读、失能）。

        这颗固件失能时不回答位置（README 16.4 节），所以“失能状态直接读”读不到；
        改成和网页“读六个位置”一样：一颗一颗零扭矩使能 → 读 → 失能。
        任何一颗在使能保持、或者 `startup_done` 是真的时候**拒绝**（那说明臂在空中
        保持，不该为了读一个位置去动它）。
        """
        self._require_gate_ok("搁架标定读位置")
        if self.bus is None:
            raise MotionError("还没连接")
        n = str(joint or "").upper()
        mm = self.bus.motors.get(n)
        if mm is None:
            raise MotionError(f"未知关节 {n}")
        if getattr(self.bus, "startup_done", False):
            raise MotionError(
                "六颗还在使能保持里（startup_done=True）：读搁架位置要先全部失能（"
                "臂已放到搁架上、扶住）再读")
        others = [x for x in self.robot.joint_names if x != n]
        still = []
        for x in others:
            # 55.1 第 4 条：“其余关节还使能着”这一项，没应答（None）/ 抛异常都不算失能
            try:
                pw_o = self.bus.motors[x].power(timeout=0.08, retries=1)
            except Exception:  # noqa: BLE001
                pw_o = None
            if pw_o != 0:
                still.append(x)
        if still:
            raise MotionError("这些关节还使能着（或者没应答）：" + "、".join(still)
                              + "：先把它们失能，再读位置")
        was_on = False
        try:
            was_on = mm.power(timeout=0.08, retries=1) == 1
        except Exception:  # noqa: BLE001
            was_on = False
        # 55.1 第 4 条：照 prepare 做——这是断电重上电以后第一次使能，电机在什么模式没人知道。
        # 使能以后回读模式、报警码、电流，读不到就算不过；任何出口都先失能（看返回值 + 回读电源）。
        def _off_fail(text: str):
            ok_off, why_off = _disable_checked(mm, n)
            raise MotionError(text if ok_off
                              else f"{text}；{n} 可能还使能着，请拉空开（{why_off}）")

        if not was_on:
            # 零扭矩使能这一颗（电流模式、0 A），只为读一次位置
            try:
                mm.set_mode(MODE_CURRENT)
                mm.set_current_a(0.0)
            except Exception as exc:  # noqa: BLE001
                self._log_safety(f"读 {n} 前切电流模式失败：{exc}")
            # 56.2 第 7 条：使能以后这一段抛了异常（套接字出错等）也要先失能、回读，再报原文
            try:
                if not mm.enable():
                    _off_fail(f"{n} 零扭矩使能无应答，读不到位置")
                mm.set_mode(MODE_CURRENT)
                mm.set_current_a(0.0)
                time.sleep(0.15)
                try:
                    mode_r = mm.mode()
                    err_r = mm.error()
                    cur_r = mm.current_a()
                    bad = (mode_r != MODE_CURRENT or err_r != 0 or cur_r is None
                           or abs(float(cur_r)) > 0.3)
                    why = ("模式回读 %r" % (mode_r,) if mode_r != MODE_CURRENT else
                           ("报警码回读 %r" % (err_r,) if err_r != 0 else
                            ("电流回读 %r" % (cur_r,))))
                except Exception as exc:  # noqa: BLE001
                    bad, why = True, f"回读抛异常：{exc}"
                if bad:
                    _off_fail(f"{n} 零扭矩使能后回读不对（{why}），读不到位置；已失能")
            except MotionError:
                raise                      # _off_fail 已经失能、回读过了，不要再接一次
            except Exception as exc:  # noqa: BLE001
                _off_fail(f"{n} 零扭矩使能以后出错：{exc!r}")
        try:
            p = mm.pos_turns(timeout=0.25, retries=3)
        except Exception:  # noqa: BLE001
            p = None
        if p is None:
            _off_fail(f"{n} 读不到位置（零扭矩读一次）")
        # 读完失能：看返回值 + 回读电源
        if not was_on:
            ok_off, why_off = _disable_checked(mm, n)
            if not ok_off:
                self._log_safety(f"搁架标定读 {n} 后：{why_off}")
                raise MotionError(f"{n} 可能还使能着，请拉空开（{why_off}）")
        raw = float(p) * 10.0
        cfg = load_joint_configs().get(n)
        sign = None if cfg is None else cfg.sign
        off = 0.0 if cfg is None else float(cfg.offset_deg or 0.0)
        q = None if sign is None else int(sign) * raw - off
        return {"joint": n, "raw_deg": round(raw, 4), "q_deg": None if q is None else round(q, 4),
                "sign": sign, "offset_deg": off}

    def _log_safety(self, text: str) -> None:
        """52.5 第 7 条：安全路径上的异常记一条（带原文），不静默吞掉。"""
        try:
            self.session and self.session.event("safety_error", text)
        except Exception:  # noqa: BLE001
            pass
        try:
            if self.recorder:
                self.recorder.command("safety_error", text)
        except Exception:  # noqa: BLE001
            pass

    # ---------------- 规划 ----------------
    # ---------------- 强制继续（用户确认过环境安全） ----------------
    FORCE_KEYS = {
        "park_check": "启停比对（和 parked_q 差 >2°）",
        "park_block": "启停比对拦截",
        "aborted_hold": "中止保持状态",
        "hold_failure": "保持失效",
    }

    def force_continue_ok(self, keys, note: str = "") -> dict:
        """52.1 第 5 条：强制继续的令牌 30 s 内、只对下一条运动命令有效。

        - 不接受 "all"（网页上逐项勾选）；说明文字必填；
        - 金属臂没标定完时拒绝；
        - 断开、重连、出现任何新的中止，都清掉全部令牌（见 clear_force_tokens 的调用处）；
        - 不碰物理状态（失能、报警、没使能、没设零这些照样拦，那是电和标定的事）。
        """
        calibration.force_continue_allowed()
        if isinstance(keys, str):
            keys = [keys]
        bad = [k for k in keys if k not in self.FORCE_KEYS]
        if bad:
            raise MotionError("不认识的强制继续项：" + "、".join(bad))
        g = self.force_tokens.grant(keys, note)
        text = ("强制继续：放过 " + "、".join(self.FORCE_KEYS[k] for k in g["keys"])
                + f"（{g['ttl_s']:g} s 内有效，只对下一条动作）；用户说明：" + str(note))
        self.msg = text
        try:
            if self.recorder:
                self.recorder.command("force_continue", text)
        except Exception:  # noqa: BLE001
            pass
        return {"ok": True, "keys": g["keys"], "ttl_s": g["ttl_s"],
                "until": f"{g['ttl_s']:g} s 内、只对下一条运动命令有效；断开/重连/新中止就清掉",
                "msg": text}

    def _force(self, key: str) -> bool:
        """取用一次强制令牌（取走就没了；过期的先清）。"""
        return self.force_tokens.take(key)

    def _clear_tokens_on_abort(self) -> None:
        """55.2 第 3 条 / 54.2 第 6 条：**任何**中止都清强制继续令牌。

        原来只有通信中止（读位置丢包）那一处清；限位、趋势、目标丢失的中止，停机、空闲的
        中止都不清。这里在每一拍看运动层的状态：进到 aborted / error / stopping
        （或者中止原因换了一条）就清一次。
        """
        m = self.motion
        if m is None:
            return
        key = (str(m.status.get("phase") or ""), str(m.status.get("reason") or ""))
        if key[0] in ("aborted", "error", "stopping") and key != getattr(
                self, "_abort_key_seen", None):
            self._abort_key_seen = key
            self.clear_force_tokens(f"新中止：{key[1] or key[0]}")
        elif key[0] not in ("aborted", "error", "stopping"):
            self._abort_key_seen = None

    def clear_force_tokens(self, why: str) -> list[str]:
        keys = self.force_tokens.clear(why)
        if keys:
            try:
                if self.recorder:
                    self.recorder.command("force_continue_cleared",
                                          f"{why}：清掉强制继续令牌 {'、'.join(keys)}")
            except Exception:  # noqa: BLE001
                pass
        return keys

    def force_state(self) -> dict:
        """52.1 第 5 条：当前还有效的强制继续令牌（过期的先清）。"""
        return self.force_tokens.snapshot()

    def _ready_for_motion(self, allow_hold: bool = False):
        # 54.2 第 6 条：**先过门槛，再用令牌、清 hold_failure**。原来顺序反了：没标定完时
        # 一个强制继续的令牌会先把 hold_failure 清掉，然后才被门槛拒——用户以为"放掉的那条
        # 已经没了"，其实还在。
        self._require_gate("运动命令")
        if self.hold_failure:
            if self._force("hold_failure"):
                self.hold_failure = None
                self.hold_guard.update({"active": False, "hist": {}, "resent": {}})
            else:
                raise MotionError(
                    "保持失效中，已停止接受新的运动命令：" + self.hold_failure.get("msg", "")
                    + "（其余关节照常保持；先决定单颗失能或拉空开/扶持停机；"
                    "确认过环境安全可以点“强制继续”）")
        if self.park_active or (self._park_thread and self._park_thread.is_alive()):
            raise MotionError("停机流程正在跑：先按停，等它停在保持状态")
        if self.config_stale:
            raise MotionError(self.config_stale_msg or "配置已变，请重新连接")
        if self.drag_active:
            raise MotionError("零扭矩拖动中，先“锁定保持”再执行")
        if self.sweep_runner and self.sweep_runner.status.get("active"):
            raise MotionError("22.2 扫描标定进行中，先按停")
        if self.program_status.get("active"):
            raise MotionError("22.4 程序回放进行中，先按停")
        if self.calib.active:
            raise MotionError("校准会话进行中，先结束校准")
        if not self.motion or not self.connected:
            raise MotionError("还没连接")
        if not getattr(self.bus, "startup_done", False):
            lat = self.bus.latch_status() if hasattr(self.bus, "latch_status") else {}
            if lat.get("disabled_latch"):
                raise MotionError(
                    "已经失能过：按 27.2 第 3 条这一次上电里不再使能。"
                    "请拉空开断电后重上电")
            if lat.get("park_stop"):
                # 58.1 第 7 条 / 55.2 第 4 条：park_stop 只说明失能走过停机流程那一条路；
                # 只有 park_result == "parked"（六颗回读都是失能）才是正常停机走完。
                res = str((self.park_step or {}).get("park_result") or "")
                if res == "parked":
                    raise MotionError("上一步是正常停机（臂在搁架上）：先点“离开搁架”，"
                                      "或者点“使能”重新走一遍启动序列")
                raise MotionError(
                    f"上一次停机没有正常走完（{res or '结果不明'}）：先看一眼实物，"
                    "再拉空开断电 ≥10 s、重新上电后启动")
            raise MotionError("还没完成启动/使能，不能执行")
        if self.park_block:
            if self._force("park_block"):
                self.park_block = None
            else:
                raise MotionError(
                    (str(self.park_block.get("reason")) + "：")
                    if self.park_block.get("reason") else
                    f"启停比对不过（和 parked_q 差 {self.park_block.get('max_diff_deg')}°）："
                    "看过实物、确认没问题后点“已确认”才解除，或者点“强制继续”")
        phase = (self.motion.status or {}).get("phase")
        if phase in ("aborted", "error") and not allow_hold:
            if self._force("aborted_hold"):
                with self.motion._lock:
                    self.motion.status.update({"phase": "idle", "reason": ""})
            else:
                raise MotionError("臂在中止保持状态：先点“恢复”，或走“停机 / 扶持停机”；"
                                  "确认过环境安全可以点“强制继续”")
        # 门槛已经在本函数开头过过了（54.2 第 6 条）；这里只保留"最后一道"的意思不重复。

    def _reject_if_parking(self):
        if self.park_active or (self._park_thread and self._park_thread.is_alive()):
            raise MotionError("停机流程正在跑：先按停，等它停在保持状态")

    # ---------------- 18.1 / 18.2 搁架、末端配置、力矩 ----------------
    def _save_park_state_safe(self, state: dict) -> None:
        """保存停车状态；mock 不写真实 config（防止自检污染真机配置）。"""
        if getattr(self.bus, "is_mock", False):
            return
        try:
            cfgmod.save_park_state(state)
        except Exception:  # noqa: BLE001
            pass

    def park_config(self) -> dict:
        """A9/18.3：收拢点、预停机点的 q1 都取教的停机位置；park_side 由它推出来。

        三者对不上（含配置里另存的 park_side 和 q1 符号相反）就写进
        ``park_consistency``，由 park() 拒绝停机。
        """
        pk = json.loads(json.dumps(self.park_cfg))   # deep copy
        problems: list[str] = []
        # 52.3 第 2 条：预停机点的高度按配置取（金属臂 z = 189.6，旧臂 168.0），
        # 不用 motion.py 里那个旧臂常数；配置里没有这一项就拒绝停机。
        z_pre = pk.get("pre_park_z_mm")
        try:
            z_pre = float(z_pre) if z_pre is not None else None
        except (TypeError, ValueError):
            z_pre = None
        if z_pre is None:
            problems.append(
                f"配置里没有预停机点高度 pre_park_z_mm（{cfgmod.PARK.name}）：拒绝停机")
        pk["pre_park_z_mm"] = z_pre
        taught = bool(pk.get("park_taught"))
        raw_poses = pk.get("poses") or {}
        problems: list[str] = []
        if taught:
            qp = list(raw_poses.get("park") or [0] * 6)
            side = -1 if float(qp[0]) < 0 else 1
            q1 = float(qp[0])
            # 52.4 第 10 条：mock 里的搁架位按当前配置的 poses.park 取（不写死旧臂的 +92.181）
            if not pk.get("parked_q"):
                pk["parked_q"] = {
                    "q": [round(float(v), 4) for v in qp],
                    "source": "poses.park（47.3 第 5 条 e 存的“手放”读数）",
                    "ts": str(pk.get("park_taught_at") or "")}
            stored = pk.get("park_side")
            if stored is not None and int(stored) != side:
                problems.append(
                    f"配置里另存的 park_side={int(stored)} 和教的停机位置 q1={q1:.2f}°"
                    f"（{'+y' if side > 0 else '−y'} 侧）相反")
            # 收拢点的 q1 必须和教的 q1 对得上（容差 2°）；预停机点由执行器现算
            # （39.2 第 1 条：q1 和腕都取教的停机位置），不再读 poses.pre
            for key in ("tuck",):
                q = list(raw_poses.get(key) or [0] * 6)
                if abs(float(q[0]) - q1) > 2.0:
                    problems.append(
                        f"{key} 的 q1={float(q[0]):.2f}° 和教的停机位置 q1={q1:.2f}° 差"
                        f"{abs(float(q[0]) - q1):.1f}°")
        else:
            side = int(pk.get("park_side", -1))
            q1 = 90.0 * side
        pk["park_side"] = side
        sh = pk.get("shelf") or {}
        if side > 0 and sh.get("center"):
            sh["center"] = [-float(sh["center"][0]), -float(sh["center"][1])]
            sh["rotate_deg"] = 90.0
        pk["shelf"] = sh
        poses = {}
        for key in ("tuck", "pre", "park"):
            q = list(raw_poses.get(key) or [0] * 6)
            q[0] = q1
            poses[key] = q
        # 39.2 第 1 条：预停机点的腕（q4p–q6p）由执行器现算（plan_park 里做），
        # poses.pre 里原来另存的那份腕不再起作用：这里把它的腕同步成 park 的腕
        # （q2/q3 仍按 z=168 现算），网页和记录里看到的就是实际会用的值；
        # 原文件值不同时标 pre_wrist_ignored，网页提示一次。
        park_q = list(poses["park"])
        pre_q = list(poses["pre"])
        pre_q[1] = (park_q2_of_z(self.robot, z_pre) if z_pre is not None
                    else park_q2_of_z(self.robot, PRE_PARK_Z_MM))
        pre_q[2] = 90.0 - pre_q[1]
        old_pre = raw_poses.get("pre")
        changed = bool(old_pre) and any(
            abs(float(old_pre[k]) - park_q[k]) > 1e-6 for k in (3, 4, 5))
        pre_q[3], pre_q[4], pre_q[5] = park_q[3], park_q[4], park_q[5]
        poses["pre"] = pre_q
        pk["poses"] = poses
        pk["pre_wrist_ignored"] = changed
        # 41.1 / 47.1 第 2 条 f：auto_park_disabled 只挡“自动停机回搁架”（空闲 10 分钟），
        # 不挡用户手动按“停机”（47.4 第一次自动停机 / G1 收尾停机都要手动停机能跑）。
        pk["manual_park_blocked"] = bool(pk.get("auto_park_disabled"))
        pk["park_consistency"] = {"ok": not problems, "problems": problems}
        pk["contact_j4_z"] = pk.get("contact_j4_z")
        pk["contact_j4_z_at"] = pk.get("contact_j4_z_at")
        z_min = float(pk.get("descent_min_j4_z") or 130.5)
        step = float(pk.get("descent_step_mm") or 1.0)
        z_start = z_pre if z_pre is not None else PRE_PARK_Z_MM
        pk["descent"] = {
            "start_z": z_start, "min_z": z_min, "step_mm": step,
            "n_steps": (None if z_pre is None else
                        int(round((z_start - z_min) / step))),
            "note": ("教的点：J1 决定左右侧、J4–J6 决定腕姿；下降高度按固定公式从 "
                     f"z={z_start:.1f} 到 {z_min:.1f}，每 {step:g} mm 一步"),
        }
        return pk

    # ---------------- 39.2 第 3 条：配置改动留痕 ----------------
    # ---------------- 39.4 第 4 条：记录停了要报警 ----------------
    def recorder_health(self) -> dict:
        """事件/状态记录是不是还在写（写失败、线程退出、事件 120 s 没新的都算停）。"""
        out = {"ok": True, "stalled": False, "problems": []}
        try:
            if self.session is not None and hasattr(self.session, "health"):
                h = self.session.health()
                out.update(h)
        except Exception as exc:  # noqa: BLE001
            out = {"ok": False, "stalled": True, "problems": [f"查记录状态失败：{exc}"]}
        try:
            if self.recorder is not None and getattr(self.recorder, "write_error", ""):
                out["stalled"] = True
                out["ok"] = False
                out["problems"] = list(out.get("problems") or []) + [
                    str(self.recorder.write_error)]
                out["write_error"] = self.recorder.write_error
                out["write_error_at"] = self.recorder.write_error_at
        except Exception:  # noqa: BLE001
            pass
        return out

    def _recent_events(self, n: int = 60) -> list[dict]:
        try:
            ring = getattr(self.session, "_ring_event", None) or []
            out = []
            for line in list(ring)[-n:]:
                try:
                    out.append(json.loads(line))
                except Exception:  # noqa: BLE001
                    continue
            return out
        except Exception:  # noqa: BLE001
            return []

    def _recorder_notice(self) -> str:
        h = self.recorder_health()
        if not h.get("stalled"):
            return ""
        return "记录已停：" + "；".join(h.get("problems") or [])

    def _cfg_sha_snapshot(self) -> dict:
        return cfgmod.config_dir_shas()

    def _log_cfg_write(self, file: str, key: str, old, new, by: str,
                       extra: str = "") -> None:
        """执行器自己写配置：记一条事件（哪个文件、哪个键、旧值 → 新值、哪个功能写的）。"""
        text = f"配置写入：{file} 的 {key}：{old} → {new}（由“{by}”写）"
        if extra:
            text += "；" + extra
        try:
            if self.recorder:
                self.recorder.command("config_write", text)
        except Exception:  # noqa: BLE001
            pass
        try:
            self.cfg_audit.append({"wall": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                   "file": file, "key": key,
                                   "old": old, "new": new, "by": by, "note": extra})
        except Exception:  # noqa: BLE001
            pass
        self._cfg_sha_last = self._cfg_sha_snapshot()

    def _cfg_diff(self, a: dict, b: dict) -> list[str]:
        out = []
        for k in sorted(set(a) | set(b)):
            if a.get(k) != b.get(k):
                out.append(k)
        return out

    def _cfg_watch_tick(self) -> None:
        """会话中途 config/ 下有文件 sha 变了、又不是执行器自己写的：记一条、网页提示一次。"""
        if self.session is None:
            return
        now = time.monotonic()
        if now - getattr(self, "_cfg_watch_at", 0.0) < 2.0:
            return
        self._cfg_watch_at = now
        try:
            cur = self._cfg_sha_snapshot()
        except Exception:  # noqa: BLE001
            return
        last = getattr(self, "_cfg_sha_last", None) or {}
        # 52.5 第 8 条：执行器自己写的运行时文件（park_state.json、disabled_latch.json）
        # 不算“配置被外部改动”
        skip = getattr(self, "runtime_cfg_files", set()) or set()
        cur = {k: v for k, v in cur.items() if Path(k).name not in skip and k not in skip}
        last = {k: v for k, v in last.items() if Path(k).name not in skip and k not in skip}
        changed = self._cfg_diff(last, cur)
        self._cfg_sha_last = dict(cur)
        if not changed:
            return
        # 执行器自己刚写过的文件会被 _log_cfg_write 提前更新 _cfg_sha_last，
        # 这里剩下的就是外部改的
        text = "配置被外部改动：" + "、".join(changed)
        if "park.json" in changed:
            try:
                text += "；park.json.poses=" + json.dumps(
                    (cfgmod.load_park() or {}).get("poses"), ensure_ascii=False)
            except Exception:  # noqa: BLE001
                pass
        self.cfg_external_notice = {"text": text,
                                    "files": changed,
                                    "wall": time.strftime("%Y-%m-%dT%H:%M:%S")}
        try:
            if self.recorder:
                self.recorder.command("config_change", text)
        except Exception:  # noqa: BLE001
            pass
        self.msg = text + "（已记一条事件；请确认是谁改的）"

    def _session_busy(self) -> bool:
        """运动中由运动层写逐拍行；空闲态才由状态线程补写，避免混进缓存旧值。"""
        try:
            if self.motion and self.motion.status.get("busy"):
                return True
            if self.park_active or self.drag_active or self.calib.active:
                return True
        except Exception:  # noqa: BLE001
            pass
        return False

    # ---------------- 27.3/30.3 测试专用（不影响正常流程） ----------------
    def test_write_profile(self, q, negative_decel: bool | None = None) -> dict:
        """只写梯形参数（0x1F/0x20/0x21），不写目标、不切模式、不使能。

        36.1 第 1 条：正常流程一律写负减速度。不传 negative_decel 时写负数；
        35.3 第 5 条留着的对照选项：显式传 False 才写正数（测试用，正常流程不用）。
        只写内存（不发 0x0D 存 EEPROM）。
        35.2 第 2 条：本段不动的关节（|位移| ≤0.8°）加速度/减速度给下限。
        """
        self._reject_if_parking()
        self._mark_operation("test_write_profile")
        if self.motion is None or not self._bus_startup_done():
            raise MotionError("还没完成启动/使能，不能做这个测试")
        if self.motion.status.get("busy"):
            raise MotionError("正在运动")
        segs = self.motion.plan_joint_move(q, label="test_write_profile")
        seg = segs[-1]
        q_now = self.motion.read_q()
        wrote = {}
        for n in self.bus.order:
            c = self.bus.cfg[n]
            disp = float((seg.get("q_target") or [0] * 6)[self.robot.joint_names.index(n)]
                         - q_now[self.robot.joint_names.index(n)])
            vel = float((seg.get("vel_deg_s") or {}).get(n, c.motion_speed_deg_s))
            acc = float((seg.get("acc_deg_s2") or {}).get(n,
                        vel / max(c.motion_accel_time_s, 0.05)))
            if abs(disp) <= 0.8:
                floor = c.motion_speed_deg_s / max(c.motion_accel_time_s, 0.05)
                acc = max(acc, floor)
            dec = acc if negative_decel is False else -acc
            try:
                self.bus.motors[n].set_profile_out(vel, acc, dec)
                wrote[n] = {"vel_deg_s": round(vel, 3), "acc_deg_s2": round(acc, 3),
                            "dec_deg_s2": round(dec, 3), "disp_deg": round(disp, 3)}
            except Exception as exc:  # noqa: BLE001
                wrote[n] = {"error": str(exc)}
        time.sleep(0.05)
        if self.recorder:
            try:
                self.recorder.command(
                    "test_write_profile",
                    f"negative_decel={negative_decel is not False} " + str(wrote))
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True, "wrote": wrote,
                "negative_decel": negative_decel is not False,
                "msg": "只写了梯形参数，没有写目标"}

    def test_read_params(self, joints=None, cmds=None) -> dict:
        """35.3：只读若干原始参数（0x1B/0x7B/0x77/0x1C/0x1D/0x1E/0x53/0x0D/0x06/0x04/0x05）。

        返回每颗每条的原始 hex；0x1C/1D/1E 另给 °/s 换算，0x53 给 A。
        """
        if self.bus is None:
            raise MotionError("还没连接")
        js = [str(x).upper() for x in (joints or self.bus.order)]
        cs = [int(x, 0) if isinstance(x, str) else int(x)
              for x in (cmds or (0x1B, 0x7B, 0x77, 0x1C, 0x1D, 0x1E, 0x53))]
        # 只读白名单：0x0D 是“存储参数”写命令，绝不能当只读发（2026-11-24 误发过）
        read_only = {0x04, 0x05, 0x06, 0x1B, 0x1C, 0x1D, 0x1E, 0x2B, 0x53,
                     0x55, 0x77, 0x7B, 0xFF}
        bad = [hex(c) for c in cs if c not in read_only]
        if bad:
            raise MotionError(f"这些不是只读命令，拒绝发送：{', '.join(bad)}")
        out = {}
        for n in js:
            m = self.bus.motors[n]
            c = self.bus.cfg[n]
            out[n] = {}
            for cmd in cs:
                # 逐条读（一次读太多条在真总线上会整批超时）；读不到就 null
                nbytes = {0x53: 2, 0x2B: 1, 0x55: 1, 0xFF: 2}.get(cmd, 4)
                d = None
                for _ in range(3):
                    try:
                        d = self.bus.link.read(m.mid, cmd, nbytes, timeout=0.12, retries=1)
                    except Exception:  # noqa: BLE001
                        d = None
                    if d and len(d) >= nbytes:
                        break
                row = {"raw_hex": None if d is None else d.hex()}
                if d and len(d) >= 2:
                    if cmd in (0x1C, 0x1D, 0x1E) and len(d) >= 4:
                        raw = struct.unpack(">i", d)[0]
                        rpm = raw / float(1 << 24) * 960.0
                        row.update({"raw_iq24": raw, "rpm": round(rpm, 3),
                                    "deg_s": round(rpm * 10.0 / 60.0, 3)})
                    elif cmd == 0x53 and len(d) >= 2:
                        raw = struct.unpack(">h", d)[0]
                        row.update({"raw_iq8": raw, "a": round(raw / 256.0, 3)})
                    elif cmd == 0x06 and len(d) >= 4:
                        raw = struct.unpack(">i", d)[0]
                        row["pos_deg"] = round(c.out_deg(raw / float(1 << 24)), 3)
                out[n][hex(cmd)] = row
        return {"ok": True, "rows": out}

    def test_write_targets(self, q) -> dict:
        """30.3 e3 第二步 / e4：只写目标位置（0x0A），不重发、不切模式。"""
        self._reject_if_parking()
        if self.motion is None or not self._bus_startup_done():
            raise MotionError("还没完成启动/使能，不能做这个测试")
        if self.motion.status.get("busy"):
            raise MotionError("正在运动")
        q = [float(v) for v in q]
        if len(q) != 6:
            raise MotionError("需要 6 个关节角")
        self.pending = None
        self.preview = None
        self.bus.set_targets_q({n: q[i] for i, n in enumerate(self.robot.joint_names)},
                               confirm=False)
        if self.recorder:
            try:
                self.recorder.command("test_write_targets",
                                      " ".join(f"{n}{v:+.2f}" for n, v in
                                               zip(self.robot.joint_names, q)))
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True, "q": [round(v, 3) for v in q],
                "msg": "只写了目标，没有重发"}

    def test_skip_resend(self, on: bool = True) -> dict:
        """30.3 e4：关掉“写目标后 0.06 s 重发”（只对本次会话有效）。"""
        self.bus.skip_resend = bool(on)
        return {"ok": True, "skip_resend": bool(on),
                "msg": f"skip_resend = {bool(on)}"}

    def test_cvp_crosscheck(self, n: int = 50, joints=("J2", "J3")) -> dict:
        """30.1 第 3 条：0x94 电流和单独读 0x04 电流对照（只读，不发写命令）。

        报：每颗对照的差（占 0x53 满量程的 %）、比值中位数、六颗 0x53 满量程（原始 IQ8 和 A）。
        """
        if self.bus is None:
            raise MotionError("还没连接")
        bus = self.bus
        fs = {}
        for nm in bus.order:
            m = bus.motors[nm]
            raw = None
            val = None
            try:
                d = bus.link.read_many([(m.mid, 0x53, 2)], timeout=0.1, retries=2)
                dd = d.get((m.mid, 0x53))
                raw = None if dd is None else int.from_bytes(dd, "big", signed=True)
            except Exception:  # noqa: BLE001
                raw = None
            try:
                val = m.current_max_a()
            except Exception:  # noqa: BLE001
                val = None
            fs[nm] = {"raw_iq8": raw, "full_scale_a": val}
        out = {"full_scales": fs, "compare": {}, "pos_vel": {}}
        extra: dict[str, list] = {}
        for nm in joints:
            pairs = []
            t0 = time.monotonic()
            while len(pairs) < int(n) and time.monotonic() - t0 < 30.0:
                try:
                    cvp = bus.read_cvp_all(timeout=0.03, retries=1).get(nm) or {}
                    st = bus.read_all(full=True).get(nm)
                except Exception:  # noqa: BLE001
                    continue
                a94 = cvp.get("current_a")
                a04 = None if st is None else st.current_a
                if a94 is not None and a04 is not None:
                    pairs.append((a04, a94))
                    # 37.4 / Y6：同一时刻 0x94 与分开读的位置、速度也一起记
                    try:
                        extra.setdefault(nm, []).append({
                            "pos94": cvp.get("pos_deg"),
                            "pos_split": None if st is None else st.out_deg,
                            "vel94": cvp.get("vel_deg_s"),
                            "vel_split": None if st is None else st.velocity_deg_s,
                        })
                    except Exception:  # noqa: BLE001
                        pass
            if not pairs:
                out["compare"][nm] = None
                continue
            scale = fs.get(nm, {}).get("full_scale_a") or 1.0
            diffs = [abs(b - a) for a, b in pairs]
            ratios = [b / a for a, b in pairs if abs(a) > 0.2]
            diffs.sort()
            ep = extra.get(nm) or []
            pos_d = [abs(float(x["pos94"]) - float(x["pos_split"]))
                     for x in ep if x["pos94"] is not None and x["pos_split"] is not None]
            vel_d = [abs(float(x["vel94"]) - float(x["vel_split"]))
                     for x in ep if x["vel94"] is not None and x["vel_split"] is not None]
            out["compare"][nm] = {
                "n": len(pairs),
                "max_diff_pct_fs": round(max(diffs) / scale * 100.0, 3),
                "median_ratio": (None if not ratios else
                                 round(sorted(ratios)[len(ratios) // 2], 4)),
                "pos_max_diff_deg": None if not pos_d else round(max(pos_d), 4),
                "vel_max_diff_deg_s": None if not vel_d else round(max(vel_d), 4),
            }
        # 判据：差 ≤ 满量程 2%，比值中位 0.9–1.1
        ok = True
        for nm, r in out["compare"].items():
            if r is None:
                ok = False
                continue
            if r["max_diff_pct_fs"] > 2.0:
                ok = False
            if r["median_ratio"] is not None and not (0.9 <= r["median_ratio"] <= 1.1):
                ok = False
        out["ok"] = ok
        if self.recorder:
            try:
                self.recorder.command("test_cvp_crosscheck", json.dumps(out, ensure_ascii=False)[:300])
            except Exception:  # noqa: BLE001
                pass
        return out

    def test_poll_hold(self, on: bool = True) -> dict:
        """37.1 第 1 条：只暂停空闲轮询的总线读取，保护/网页状态照常用 trace 读数跑。

        只有 trace 正在跑、且采六颗全部时才允许打开；trace 结束会自动关。
        """
        on = bool(on)
        if on:
            tr = self.trace
            if tr is None or not tr.status().get("active"):
                raise MotionError("poll_hold 只能在 trace 正在跑时打开（37.1 第 1 条）")
            js = tr.joints
            if js is not None and len(js) != len(self.robot.joint_names):
                raise MotionError("poll_hold 只能在 trace 采六颗全部时打开；"
                                  f"现在只采 {len(js)} 颗")
            if getattr(tr, "mode", "") not in ("cvp",):
                raise MotionError("poll_hold 要配 trace 的 cvp 模式（0x94 一轮六颗）")
        self._poll_hold = on
        return {"ok": True, "poll_hold": on}

    def test_read_profiles(self) -> dict:
        """27.3：回读六颗的梯形参数（0x1C/0x1D/0x1E）。"""
        out = {}
        for n in self.bus.order:
            try:
                pr = self.bus.motors[n].profile()
            except Exception:  # noqa: BLE001
                pr = None
            out[n] = None if pr is None else {
                "vel_rpm": round(float(pr[0]), 3),
                "acc_rpm_s": round(float(pr[1]), 3),
                "dec_rpm_s": round(float(pr[2]), 3),
                "vel_deg_s": round(float(pr[0]) * 10.0 / 60.0, 3),
                "acc_deg_s2": round(float(pr[1]) * 10.0 / 60.0, 3),
                "dec_deg_s2": round(float(pr[2]) * 10.0 / 60.0, 3),
            }
        return {"ok": True, "profiles": out}

    def _bus_startup_done(self) -> bool:
        return bool(getattr(self.bus, "startup_done", False))

    def _ecb_lock_status(self) -> dict:
        """30.6：ECB 独占锁现在被谁占着（给网页/回报看）。"""
        try:
            from . import ecblock
            return ecblock.status()
        except Exception as exc:  # noqa: BLE001
            return {"held": None, "error": str(exc)}

    def ecb_takeover(self, confirmed: bool = False, force: bool = False) -> dict:
        """33/39：用户点“强制接管 ECB”：锁的持有者进程已经死了（残留锁）就自动接管。

        force=True（网页二次确认“有别的执行器连着 ECB”才给）时会跳过锁校验直接连，
        用之前必须确保另一个执行器已经停掉（同一时刻两个进程连 ECB 会打架）。

        52.1 第 6 条：force 只传给它**下面那一次**连 ECB 的加锁（self.ecb_allow_force），
        不再置 EcbLockBusy 的类变量（原来会被这个进程里下一次不管是谁的 acquire 用掉）。
        """
        from . import ecblock
        if not confirmed:
            raise MotionError("接管 ECB 需要二次确认")
        st = ecblock.status()
        holder = (st or {}).get("holder") or {}
        alive = ecblock._pid_alive(holder.get("pid")) if holder else "unknown"
        if st.get("held") and alive != "dead" and not force:
            raise MotionError(
                f"ECB 锁还在一个活着的进程手里（PID {holder.get('pid')}，"
                f"{holder.get('started')}，{holder.get('script')}）。"
                "先把那个进程停掉；确实要抢占就勾确认再点一次")
        if alive == "dead":
            try:
                ecblock.LOCK_PATH.unlink()   # 残留锁文件（进程已经没了）
            except FileNotFoundError:
                pass
        self.ecb_allow_force = bool(force)
        return {"ok": True, "holder": holder, "alive": alive,
                "removed_stale": alive == "dead", "force": bool(force),
                "msg": ("已清掉残留锁（进程不在了）" if alive == "dead"
                        else ("已按“强制接管”准备连接 ECB" if force else "锁没被占"))}

    def _param_stats(self) -> dict:
        """29.4：会话头里要的六颗可读参数（读不到就留空，不猜）。"""
        stats: dict = {"limits": {}, "speed_limits": {}, "pid": {}}
        bus = self.bus
        if bus is None or not hasattr(bus, "motors"):
            return stats
        for name, m in getattr(bus, "motors", {}).items():
            try:
                stats["limits"][name] = bus.current_limit_readback.get(name)
            except Exception:  # noqa: BLE001
                pass
            try:
                sp = m.speed_limit_rpm()
                stats["speed_limits"][name] = (None if sp is None
                                               else round(float(sp) * 10.0 / 60.0, 2))
            except Exception:  # noqa: BLE001
                pass
        return stats

    def mark(self, text: str = "", kind: str = "其他") -> dict:
        """29.3 用户标记：记一条事件（带当前流程/步号）并触发事故快照。"""
        phase = ""
        step = ""
        try:
            phase = str((self.motion.status or {}).get("phase") or "")
        except Exception:  # noqa: BLE001
            pass
        try:
            step = str((self.park_step or {}).get("phase") or "")
        except Exception:  # noqa: BLE001
            pass
        flow = "park" if step and step != "idle" else (
            "motion" if phase and phase not in ("idle",) else "")
        text = (f"{kind}" + (f"：{text}" if text else ""))
        if self.session:
            self.session.event("user_mark", text, phase=phase, step=step,
                               flow=flow)
            self.session.incident("用户标记", phase=phase, step=step,
                                  detail={"标记": text})
        if self.recorder:
            try:
                self.recorder.command("user_mark", text)
            except Exception:  # noqa: BLE001
                pass
        self.msg = f"已记标记：{text}（{phase or '—'}.{step or '—'}）"
        return {"ok": True, "mark": text, "phase": phase, "step": step,
                "flow": flow, "session": (self.session.id if self.session else None),
                "msg": self.msg}

    def current_limits(self) -> dict:
        """20.5：优先用总线真正回读的限流；J2 读不到时按最保守 3.0 A。

        不再从状态缓存里拿（read_all 的 0x59 未读时会拿配置值冒充）。
        """
        readbacks = getattr(self.bus, "current_limit_readback", {}) if self.bus else {}
        out = {}
        for n in self.robot.joint_names:
            v = readbacks.get(n)
            if v is None:
                if n == "J2":
                    v = 3.0          # 最保守；网页会标“未回读”
                else:
                    v = getattr(self.joint_cfg.get(n),
                                "required_current_limit_a", None)
            out[n] = None if v is None else float(v)
        return out

    def limit_used(self) -> dict:
        """给网页看：每个关节用的是回读值、配置值还是固定容量。"""
        readbacks = getattr(self.bus, "current_limit_readback", {}) if self.bus else {}
        out = {}
        for n in self.robot.joint_names:
            v = readbacks.get(n)
            if v is not None:
                out[n] = {"a": round(float(v), 3), "source": "回读"}
            elif n == "J2":
                out[n] = {"a": 3.0, "source": "保守(未回读)"}
            elif n in ("J4", "J5"):
                out[n] = {"a": None, "source": "固定容量2.30"}
            else:
                out[n] = {"a": None, "source": "固定"}
        return out

    def _sync_motion_params(self):
        limits = self.current_limits()
        for m in (self.motion, self.preview_motion):
            if m is None:
                continue
            m.end_effector = self.end_effector
            m.payload_kg = float(self.payload_kg)
            m.limit_a = {k: v for k, v in limits.items() if v is not None}
            m.kt = self.kt
            m.j2_bracket = self.j2_bracket
            m.mass_model = self.mass_model
            m.speed_scale = float(self.speed_scale)

    def capacities(self) -> dict:
        cap = gravity.capacities(
            {k: v for k, v in self.current_limits().items() if v is not None},
            self.kt, self.j2_bracket,
            bool((self.mass_model or {}).get("j2_metal")))
        return {k: (None if not math.isfinite(v) else round(float(v), 3))
                for k, v in cap.items()}

    def set_end_effector(self, end_effector: str, payload_kg=None) -> dict:
        self._reject_if_parking()
        ee = str(end_effector or "")
        if ee not in gravity.END_EFFECTORS:
            raise MotionError("末端只能是 " + " / ".join(gravity.END_EFFECTORS))
        if payload_kg is not None:
            self.payload_kg = max(0.0, float(payload_kg))
        self.end_effector = ee
        # 20.9.4：旧计划的中间点按旧末端查过，换末端后必须清掉
        self.pending = None
        self.preview = None
        self._home_preview = None
        self._sync_motion_params()
        warn = ""
        if ee == "gripper":
            j2a = self.current_limits().get("J2")
            if j2a is None or j2a <= 4.5:
                warn = (f"带爪但 J2 回读限流 {j2a if j2a is not None else '未知'} A ≤ 4.5 A；"
                        "按 16.3 第 2 条改 6 A（用户在场）。容量仍按回读值算，"
                        "带爪、前臂水平的姿态会被 18.2 预检拒绝。")
                self.msg = warn
        return {"ok": True, "end_effector": ee, "payload_kg": self.payload_kg,
                "capacities": self.capacities(), "warn": warn}

    def _hold_tick(self, q):
        """18.2 第 4 条：保持/停留时 τ/容量 >70% 持续 30 s → 提醒。"""
        if not q or not self.use_actual() or not getattr(self.bus, "startup_done", False):
            self.hold = {"since": None, "ratio": 0.0, "warn": ""}
            return
        if (self.motion and self.motion.status.get("busy")) or self.drag_active \
                or self.calib.active:
            self.hold["since"] = None
            return
        try:
            ratios = gravity.hold_ratios(self.robot, q, self.end_effector, self.payload_kg,
                                         {k: v for k, v in self.current_limits().items() if v},
                                         self.kt, self.j2_bracket, self.mass_model)
        except Exception:  # noqa: BLE001
            return
        mx = max([v for v in ratios.values() if v is not None] or [0.0])
        now = time.monotonic()
        self.hold["ratio"] = round(float(mx), 3)
        if mx > gravity.HOLD_WARN_RATIO:
            if self.hold.get("since") is None:
                self.hold["since"] = now
            if now - self.hold["since"] > gravity.HOLD_WARN_S and not self.hold.get("warn"):
                self.hold["warn"] = (f"保持力矩高（{mx * 100:.0f}% 容量，超过 70% 已 "
                                     f"{now - self.hold['since']:.0f} s），请恢复或停机")
                self.msg = self.hold["warn"]
        else:
            self.hold["since"] = None
            self.hold["warn"] = ""

    def _park_check(self, q) -> dict:
        # 54.2 第 2 条：`park_state.json` 里没有时，用 47.3 第 5 条存在 park.json 里的
        # `parked_q`（“手放”）。原来只读 park_state.json，47.4 第 1 条的启动比对
        # 一直被跳过。
        parked = (self.park_state or {}).get("parked_q")
        source = "park_state.json"
        if not parked:
            try:
                parked = _parked_q_list(self.park_cfg)
                source = "park.json（47.3 第 5 条 手放）" if parked else source
            except Exception:  # noqa: BLE001
                parked = None
        if not parked:
            return {"has_parked": False, "ok": None}
        if (self.park_state or {}).get("valid") is False:
            return {"has_parked": True, "ok": False,
                    "reason": "上次不是正常停机（扶持停机，或 18.3 没走完），"
                              "不比对数值；请看实物后点“已确认”解除",
                    "parked_q": parked,
                    "ts": (self.park_state or {}).get("ts", "")}
        if not q or len(q) != len(self.robot.joint_names) or any(v is None for v in q):
            # 55.2 第 10 条：读不到当前姿态就不说“比对通过”，按不过处理（要用户看过实物确认）
            return {"has_parked": True, "ok": False,
                    "reason": "读不到完整六关节姿态，启动比对做不了；"
                              "请看实物后点“已确认”解除",
                    "parked_q": parked,
                    "ts": (self.park_state or {}).get("ts", "")}
        diffs = {n: round(abs(float(a) - float(b)), 2)
                 for n, a, b in zip(self.robot.joint_names, q, parked)}
        d = max(diffs.values())
        return {"has_parked": True, "ok": d <= float(
                    (self.park_cfg.get("restart_check_deg") or 2.0)),
                "max_diff_deg": round(d, 2), "diffs": diffs, "parked_q": parked,
                "source": source,
                "ts": (self.park_state or {}).get("ts", "")}

    def ik_all(self, target, axis=(0.0, 0.0, -1.0), yaw=None,
               preset=None, free_yaw: bool = False) -> dict:
        """22.1：列出解析逆解（法兰位姿精修后），并过滤围栏/力矩。

        返回项带 branch（肩 A/B、肘 ±、腕 ±）、q、残差、相对当前角变化。
        """
        m = self.planning_motion()
        q0 = m.read_q()
        preset = preset or self.tcp_preset
        use_yaw = None if free_yaw else (self.yaw_deg if yaw is None else yaw)
        sols = self.robot.ik_all(
            target, axis, use_yaw, seed_deg=q0, preset=preset,
            limits=self.limits, time_budget_s=4.0)
        out = []
        for sol in sols:
            q = sol["q_deg"]
            reason = ""
            try:
                fr = self.fence.check(q, preset, 0.0 if free_yaw else float(use_yaw or 0.0),
                                      False, self.limits)
                if not fr.ok:
                    reason = "围栏：" + "；".join(fr.reasons)
            except Exception as exc:  # noqa: BLE001
                reason = f"围栏检查失败：{exc}"
            try:
                bad = gravity.check_q(
                    self.robot, q, self.end_effector, self.payload_kg,
                    {k: v for k, v in self.current_limits().items() if v},
                    self.kt, j2_bracket=self.j2_bracket, model=self.mass_model)
                if bad and not reason:
                    b0 = bad[0]
                    reason = (f"力矩：{b0['joint']} {b0['tau']:+.2f} N·m "
                              f"> 0.8×{b0['capacity']:.2f}")
            except Exception as exc:  # noqa: BLE001
                reason = reason or f"力矩检查失败：{exc}"
            if reason:
                continue
            out.append({**sol, "ok": True})
        return {"ok": True, "solutions": out, "selected": (out[0] if out else None)}

    def plan_click(self, x: float, y: float, z: float = 20.0,
                   yaw: float | None = None) -> dict:
        self._reject_if_parking()
        m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动，点击已忽略")
        if yaw is not None:
            self.yaw_deg = float(yaw)
            if self.motion:
                self.motion.yaw_deg = self.yaw_deg
            self.preview_motion.yaw_deg = self.yaw_deg
        segs = m.plan_click(float(x), float(y), float(z), self.yaw_deg, fast=True)
        self.pending = segs
        last = segs[-1]
        self.preview = {
            "segments": brief_segments(segs),
            "scene": self.fence.scene(last["q_target"], self.tcp_preset, self.yaw_deg),
            "q": last["q_target"],
            "tcp": self.robot.tcp(last["q_target"], self.tcp_preset, self.yaw_deg)[:3, 3].tolist(),
            "fence": last["fence"],
            "ik": last.get("ik"),
            "target": [float(x), float(y), float(z)],
            "yaw": self.yaw_deg,
            "near_limit": last.get("near_limit", []),
            "offline": not self.use_actual(),
        }
        return {"ok": True, "preview": self.preview,
                "segments": brief_segments(segs), "started": False}

    def click(self, x: float, y: float, z: float = 20.0,
              yaw: float | None = None) -> dict:
        self._reject_if_parking()
        r = self.plan_click(x, y, z, yaw)
        if self.exec_mode == "direct":
            self._ready_for_motion()
            r["started"] = True
            self._start_exec(self.pending, preview=False, what="虚拟点击",
                             motion=self.motion)
            r["msg"] = "直接执行"
        else:
            r["msg"] = ("预演（离线，零位模型）：确认后点执行" if not self.use_actual()
                        else "预演：确认后点执行")
        return r

    def execute(self, preview: bool | None = None, use_pending: bool = True) -> dict:
        self._reject_if_parking()
        # 默认按预演处理，避免漏传 preview 时直接动电机
        preview = True if preview is None else bool(preview)
        segs = self.pending if use_pending and self.pending else None
        if not segs:
            raise MotionError("没有待执行的计划")
        m = self.planning_motion()
        if not preview:
            self._ready_for_motion()
            m = self.motion
        for seg in segs:
            m._check_q(seg["q_target"], seg.get("descend", False))
        return self._start_exec(segs, preview, "执行", motion=m)

    def _start_exec(self, segments, preview: bool, what: str,
                    motion: Motion | None = None, already_begun: bool = False):
        m = motion or self.motion
        if m is None:
            raise MotionError("还没连接，不能执行")
        if not preview:
            pr = (self.robot.tcp_presets or {}).get(self.tcp_preset) or {}
            if pr.get("measured") is False:
                raise MotionError(
                    f"TCP 预设 {self.tcp_preset} 还没实测（measured=false）："
                    "只允许预演；先用卡尺量 L、写入 config/tcp.json 并置 measured=true")

        def worker():
            try:
                if not preview:
                    qnow = m.read_q()
                    q0 = segments[0].get("q_from") if segments else None
                    if q0 is not None and max(abs(a - b) for a, b in zip(qnow, q0)) > 3.0:
                        raise MotionError("当前姿态和预演时不一致，请重新预演后再执行")
                # 20.3：停止标志已在接受命令时 begin_command() 清过，
                # 这里不能再清，否则 10 ms 内按的停会丢。
                m.execute(segments, preview=preview, clear_stop=False)
            except MotionError as exc:
                with m._lock:
                    if m.status.get("busy"):
                        m.status.update({"busy": False, "phase": "aborted",
                                         "reason": str(exc)})
                self.msg = f"{what}中止：{exc}"
                # 52.5 第 4 条：读位置丢失的中止以后**不再自动从 aborted 回到 idle**
                # （出口只有 16.4 第 7 条那三个：恢复 / 停机 / 扶持停机）。
                try:
                    if getattr(m, "last_abort_comms", False):
                        self.clear_force_tokens("新中止：读位置丢包")
                        self.msg = (f"{what}中止（读位置丢包）：{exc}；原地保持，"
                                    "请点“恢复”或走停机")
                except Exception:  # noqa: BLE001
                    pass
            except Exception as exc:  # noqa: BLE001
                with m._lock:
                    if m.status.get("busy"):
                        m.status.update({"busy": False, "phase": "error",
                                         "reason": str(exc)})
                self.msg = f"{what}失败：{exc}"
                traceback.print_exc()

        with self._exec_lock:
            if self.park_active or (self._park_thread and self._park_thread.is_alive()):
                raise MotionError("停机流程正在跑：先按停，等它结束")
            if self._exec_thread and self._exec_thread.is_alive():
                raise MotionError("已经在执行")
            if not already_begun:
                if m.status.get("busy"):
                    raise MotionError("正在运动")
                m.begin_command()      # 接受命令即 busy，按停立刻有效
            self._exec_thread = threading.Thread(target=worker, daemon=True)
            self._exec_thread.start()
        return {"ok": True, "started": True, "preview": preview}

    def jog(self, joint: str, delta: float, preview: bool = False,
            speed_deg_s: float | None = None,
            single_target: bool = False) -> dict:
        self._reject_if_parking()
        if not preview:
            self._ready_for_motion()
            m = self.motion
        else:
            m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动")
        if not preview:
            self._mark_operation("jog")
            self._on_shelf = False
        joint = joint.upper()
        if joint not in self.robot.joint_names:
            raise MotionError(f"未知关节 {joint}")
        q = m.read_q()
        i = self.robot.joint_names.index(joint)
        q2 = list(q)
        q2[i] += float(delta)
        # 20.3：命令一接受就置 busy，规划本身可能 0.5–3 s；这期间心跳断
        # 也必须能被 watchdog 按停，不能等规划完才开始判忙。
        if not preview:
            m.begin_command()
        try:
            segs = m._plan_move(
                q, q2, f"点动 {joint}{delta:+.0f}°", False,
                max_step_deg=(180.0 if single_target else None))
            if speed_deg_s is not None:
                m.cap_speeds(segs, speed_deg_s)
            # 52.5 第 5 条：插段重规划时也要照原来的限速
            self._guard_speed_cap = speed_deg_s
        except Exception as exc:
            with m._lock:
                m.status.update({"busy": False, "phase": "error",
                                 "reason": str(exc)})
            raise
        if True:
            segs, guard = self._apply_shelf_guard(
                m, segs, [float(v) for v in q], [float(v) for v in q2], f"点动 {joint}")
            if guard:
                self.preview_shelf_guard = guard
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        if preview:
            return {"ok": True, "preview": self.preview, "started": False}
        return self._start_exec(segs, False, f"点动 {joint}", motion=self.motion,
                                already_begun=True)

    # ---------------- 39.1 第 2 条：搁架上方先抬 J2 ----------------
    def _apply_shelf_guard(self, m, segs: list[dict], q0, target,
                           label: str) -> tuple[list[dict], dict | None]:
        """臂在搁架上方、这条命令又要动 J1：前面插一段“J2 单独抬到 30°”。

        52.5 第 5 条：插了这一段以后，整条路线**从新起点重新规划**（围栏、力矩预检、
        路径碰撞全部重新过）；过不了就拒绝。原来只改了第一段的起点，后面几段的
        时间、速度和检查都还是按原起点算的。

        - 只有 J1 要动（|Δq1| > 0.05°）才插；
        - 停机流程（park）和“离开搁架”（unpark）不经过这里：它们本来就先动 J2/J3。
        """
        try:
            g = m.guard_j1_move(q0, target, park=self.park_config(), label=label)
        except MotionError:
            raise
        except Exception as exc:  # noqa: BLE001
            raise MotionError(f"搁架上方检查失败：{exc}") from None
        if not g.get("inserted"):
            return segs, None
        guard = g["seg"]
        new_q0 = [float(v) for v in guard[-1]["q_target"]]
        try:
            resegs = m.plan_joint_move(target, q_from=new_q0,
                                       label=f"{label}（抬 J2 以后重规划）")
        except MotionError as exc:
            raise MotionError(
                "臂在搁架上方，先抬 J2 到 30° 以后，剩下的路线重新规划没过："
                + str(exc)) from None
        # 原来那条命令显式限过速（网页点动的 speed_deg_s）就照原来限：重规划也执行
        cap = getattr(self, "_guard_speed_cap", None)
        if cap:
            try:
                m.cap_speeds(resegs, float(cap))
            except Exception:  # noqa: BLE001
                pass
        info = {"inserted": True, "reason": g.get("reason"),
                "q2": UNPARK_J2_DEG, "hit": g.get("hit"),
                "q2_before": g.get("q2_before"), "j1_delta_deg": g.get("j1_delta_deg"),
                "label": guard[-1]["label"], "T": guard[-1]["T"],
                "points_after": g.get("over_after"), "replanned": True}
        return list(guard) + list(resegs), info

    def _shelf_guard_state(self) -> dict:
        """给网页用：当前姿态在不在搁架上方（每次 state() 都算一遍）。"""
        try:
            m = self.motion if self.use_actual() else self.preview_motion
            q = self.cache.get("q") if self.use_actual() else None
            if q is None:
                return {"over": False, "known": False}
            info = m.shelf_overhead(q, self.park_config())
            return {"over": bool(info["over"]), "known": True,
                    "q2": info["q2"], "hit": info["hit"]}
        except Exception:  # noqa: BLE001
            return {"over": False, "known": False}

    def home(self, preview: bool = False) -> dict:
        self._reject_if_parking()
        self._require_gate("回零位")
        if not preview:
            self._ready_for_motion()
            m = self.motion
        else:
            m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动")
        q_home = None
        if not preview:
            hp = self._home_preview
            qnow = m.read_q()
            if (not hp or time.time() - hp["t"] > 60.0
                    or max(abs(a - b) for a, b in zip(hp["q"], qnow)) > 0.02):
                raise MotionError("回零位必须先对当前姿态预演；请先点一次“回零位（预演）”，检查轨迹/围栏后再执行")
            self._home_preview = None
        else:
            q_home = list(m.read_q())
        segs = m.plan_home()
        # 39.1 第 2 条：臂在搁架上方时，回零（要动 J1）前面先插“J2 单独抬到 30°”
        guard = None
        if segs:
            q_start = [float(v) for v in segs[0]["q_from"]]
            segs, guard = self._apply_shelf_guard(m, segs, q_start, [0.0] * 6, "回零")
        if preview and q_home is not None:
            self._home_preview = {"q": q_home, "t": time.time()}
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        if preview:
            # 回零可能是“抬高 → 回零位”两段；把完整分段一并给网页显示
            out = {"ok": True, "preview": self.preview,
                   "segments": brief_segments(segs), "started": False}
            if guard:
                out["shelf_guard"] = guard
                self.preview["shelf_guard"] = guard
            return out
        return self._start_exec(segs, False, "回零", motion=self.motion)

    def move_joints(self, q, preview: bool = False, descend: bool = False,
                    stop_after_s: float | None = None) -> dict:
        """关节空间移动。

        stop_after_s（38.2 按停用，可选）：执行时从**真正开始发目标**起计时，
        到点由执行器自己发一次按停（source="agent_script"）。由执行器掌握时机，
        不受脚本读状态的延迟影响；不传就和以前完全一样。
        """
        self._reject_if_parking()
        if not preview:
            self._ready_for_motion()
            m = self.motion
        else:
            m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动")
        if len(q) != 6:
            raise MotionError("需要 6 个关节角")
        if not preview:
            self._mark_operation("move_joints")
            self._on_shelf = False
        self._guard_speed_cap = None
        segs = m.plan_joint_move(q, descend=descend, label="move_joints")
        guard = None
        if segs:
            q_start = [float(v) for v in segs[0]["q_from"]]
            segs, guard = self._apply_shelf_guard(m, segs, q_start,
                                                 [float(v) for v in q], "move_joints")
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        if guard:
            self.preview["shelf_guard"] = guard
        if preview:
            out = {"ok": True, "preview": self.preview, "started": False}
            if guard:
                out["shelf_guard"] = guard
            return out
        res = self._start_exec(segs, False, "move_joints", motion=self.motion)
        if stop_after_s is not None and float(stop_after_s) > 0:
            self._schedule_scripted_stop(float(stop_after_s))
            res["stop_after_s"] = float(stop_after_s)
        return res

    def _schedule_scripted_stop(self, delay_s: float) -> None:
        """38.2：到点由执行器自己按停（agent_script）。

        专门给 G1 脚本的“走到一半按停”用：脚本读状态有延迟，时机在脚本侧判断不准。
        """
        def worker():
            t0 = time.monotonic()
            # 等这一段真的开始发目标（motion busy）；最多等 5 s
            while time.monotonic() - t0 < 5.0:
                try:
                    if self.motion and self.motion.status.get("busy"):
                        break
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.005)
            # 关掉“心跳暂停”不算数：到点就按，不管脚本这会儿在干嘛
            t_send = time.monotonic()
            rest = delay_s - (t_send - t0)
            if rest > 0:
                time.sleep(rest)
            try:
                self.stop_all("脚本按停（G1 38.2）", source="agent_script")
                self.scripted_stop_log.append({
                    "at": time.strftime("%H:%M:%S"), "delay_s": round(delay_s, 3),
                    "actual_s": round(time.monotonic() - t0, 3)})
                self.scripted_stop_log = self.scripted_stop_log[-20:]
            except Exception:  # noqa: BLE001
                pass
        threading.Thread(target=worker, daemon=True).start()

    def jog_joint(self, joint: str, delta: float, preview: bool = False) -> dict:
        """39.3 第 3 条：网页点动和 G1 脚本走同一个接口、同样的参数。

        实现就是 `jog(joint, delta, preview)`（单关节、默认预演/直接执行按网页的
        exec_mode 走同一套），只是名字明确一点，脚本可以照着调；
        网页上的点动按钮本来就打到 /api/jog → 同一个函数。
        """
        return self.jog(joint, delta, preview=preview)

    def move_tcp(self, target, axis=(0, 0, -1), yaw=None, preview: bool = False,
                 descend: bool = False, preset: str | None = None,
                 free_yaw: bool = False, confirmed: bool = False) -> dict:
        self._reject_if_parking()
        if not preview:
            self._mark_operation("move_tcp")
            self._on_shelf = False
        if not preview:
            self._ready_for_motion()
            m = self.motion
        else:
            m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动")
        if yaw is not None:
            self.yaw_deg = float(yaw)
            if self.motion:
                self.motion.yaw_deg = self.yaw_deg
            self.preview_motion.yaw_deg = self.yaw_deg
        segs = m.plan_tcp_move(target, axis, self.yaw_deg,
                               preset=preset, descend=descend,
                               label="move_tcp", free_yaw=free_yaw,
                               fast=preview)
        guard = None
        if segs:
            q_start = [float(v) for v in segs[0]["q_from"]]
            segs, guard = self._apply_shelf_guard(
                m, segs, q_start, [float(v) for v in segs[-1]["q_target"]],
                "move_tcp")
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["target"] = [round(float(v), 2) for v in target]
        self.preview["source"] = "tcp"
        self.preview["free_yaw"] = bool(free_yaw)
        self.preview["offline"] = not self.use_actual()
        if guard:
            self.preview["shelf_guard"] = guard
        if preview:
            out = {"ok": True, "preview": self.preview, "started": False}
            if guard:
                out["shelf_guard"] = guard
            return out
        return self._start_exec(segs, False, "move_tcp", motion=self.motion)

    def move_through(self, waypoints, descend_flags=None, labels=None,
                     preview: bool = False) -> dict:
        self._reject_if_parking()
        if not preview:
            self._mark_operation("move_through")
            self._on_shelf = False
        if not preview:
            self._ready_for_motion()
            m = self.motion
        else:
            m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动")
        segs = m.plan_through(waypoints, descend_flags, labels)
        guard = None
        if segs:
            q_start = [float(v) for v in segs[0]["q_from"]]
            segs, guard = self._apply_shelf_guard(
                m, segs, q_start, [float(v) for v in segs[-1]["q_target"]],
                "move_through")
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        if guard:
            self.preview["shelf_guard"] = guard
        if preview:
            out = {"ok": True, "preview": self.preview, "started": False}
            if guard:
                out["shelf_guard"] = guard
            return out
        return self._start_exec(segs, False, "move_through", motion=self.motion)

    # ---------------- 18.3 停机 / 从停机启动 ----------------
    def _sample_currents(self, names, n=None, stop_event=None) -> dict:
        """PC 12-22：只读要的那几颗（J2、J3）的电流——原来每次采样 read_all(full=True)
        读六颗全部数据，20 次约 2.4 s（停机分步下降每格 3 s 的大头）。判法、步长、20 次平均不变。
        真机：0x94（read_cvp_all，只读 names 这几颗；电流 = cur_raw/16384×满量程，和 full 读同一换算式）。
        mock：MockJointBus.read_cvp_all 走 read_all(full=True)。"""
        n = int(n or self.park_cfg.get("sample_n") or 20)
        names = [str(x).upper() for x in names]
        acc = {k: [] for k in names}
        use_cvp = hasattr(self.bus, "read_cvp_all")
        for _ in range(n):
            if stop_event is not None and stop_event.is_set():
                break
            shelf_I, shelf_t = self._mock_shelf_current(names)
            if use_cvp:
                cvp = self.bus.read_cvp_all(timeout=0.05, retries=1, names=names)
                for k in names:
                    row = cvp.get(k) or {}
                    v = row.get("current_a") if row.get("ok") else None
                    if v is not None:
                        acc[k].append(float(v) + shelf_I.get(k, 0.0))
            else:
                st = self.bus.read_all(full=True)
                for k in names:
                    v = getattr(st.get(k), "current_a", None) if k in st else None
                    if v is not None:
                        acc[k].append(float(v) + shelf_I.get(k, 0.0))
            self._mock_shelf_advance(shelf_t)
            time.sleep(0.02)
        return {k: (round(sum(v) / len(v), 4) if v else None) for k, v in acc.items()}

    # ---------------- mock 的搁架接触（45.3 第 4 条自检用） ----------------
    def _mock_shelf_current(self, names) -> tuple[dict, float]:
        """mock 里假装搁架接住（45.3 第 4 条自检用）。

        真机看的是 J2 电流：撑着前臂时是 I₀，搁架接住以后会掉到
        ``catch_ratio``·I₀ 以下（18.3 第 4 步）。mock 里没有物理，这里按 J4 轴高度
        给个等效量：
        - J4 轴高于 ``mock_seat_z``（默认 156.2，PC 的 MuJoCo 检查里先接住的高度）：
          J2 电流 = I₀（还没碰到搁架）；
        - 到了 ``mock_seat_z`` 以下：J2 电流 = catch_ratio·I₀ × 0.5（接住了）。
        I₀ 取“到预停机点以后读到的那个 J2 电流”（``_mock_i0_a``，在停机的第 3 步
        设上）；没有的话按 mock 的默认电流。只对 mock 生效。
        返回 (各关节要加的电流, 采样期间要推进的时间)。
        """
        if not getattr(self.bus, "is_mock", False):
            return {}, 0.0
        q = None
        try:
            q = self.motion.read_q() if self.motion is not None else None
        except Exception:  # noqa: BLE001
            q = None
        if not q or len(q) < 3:
            return {}, 0.0
        # _park_q_at_z：J4 轴高 z = d1 + a2·cos(q2)（前臂水平时 q2+q3=90；
        # d1/a2 从 URDF 取，旧臂 120.5/203.5、金属臂 140.0/206.8）
        z = park_z_of_q2(self.robot, float(q[1]))
        # 还没碰到 = J4 轴还在接住高度之上（z > seat）
        over = z - float(self.mock_seat_z)          # >0 还没碰到
        base = self._mock_base_current()
        if over <= 0.0:
            # 接住了：J2 电流掉到 catch_ratio·I₀ 的 60%（再多走一步以后就是这个）
            i0 = self._mock_i0_a if self._mock_i0_a is not None else base
            ratio = float(self.park_cfg.get("catch_ratio") or 0.5)
            return {"J2": i0 * ratio * 0.6}, 0.0
        # 还没碰到：J2 撑着前臂，电流 = I₀
        i0 = self._mock_i0_a if self._mock_i0_a is not None else base
        return {"J2": i0}, (0.05 if over <= 1.0 else 0.0)

    def _mock_base_current(self) -> float:
        """mock 在停机姿态下给 J2 的默认电流（A）。没设 _mock_i0_a 时用它当 I₀。"""
        return 3.0

    def _mock_shelf_advance(self, dt: float) -> None:
        """mock：离接触还差 ≤1 mm 时，采样期间让 q2 按 5°/s 往下走一点。

        分步下降每步 1 mm，步后才采 J2 电流；如果没有这个推进，接住那一步
        永远在第 6 步的下限才被判到。真机上下降本身是几十毫秒级的连续运动，
        这里用“采样期间多走一点”等效。只对 mock 生效。
        """
        if dt <= 0.0 or not getattr(self.bus, "is_mock", False):
            return
        try:
            with self.bus._lock:
                self.bus.q["J2"] = float(self.bus.q.get("J2", 0.0)) + 5.0 * dt
        except Exception:  # noqa: BLE001
            pass

    def _park_z_at_q2(self, q2_deg: float) -> float:
        """前臂水平时给 q2，返回 J4 轴高（mm）。和 _park_q_at_z 互逆。"""
        return park_z_of_q2(self.robot, float(q2_deg))

    def _park_q_at_z(self, z: float, q1: float,
                     q4: float | None = None,
                     q5: float | None = None,
                     q6: float | None = None) -> list[float]:
        """实际分步下降用的公式（20.8：预演和实际共用）。

        q2/q3 保证 J4 轴按 z 下降；腕部 q4/q5/q6 默认用教的
        ``poses.park[3:6]``，复现教停机姿态时的斜腕/线缆方向；
        也可用 ``descent_q4_deg`` / ``descent_j5_deg`` / ``descent_j6_deg``
        单独覆盖。
        """
        q2 = park_q2_of_z(self.robot, z)
        pk = self.park_cfg
        park_pose = (pk.get("poses") or {}).get("park", [0.0] * 6)
        if q4 is None:
            q4 = pk.get("descent_q4_deg")
            if q4 is None:
                q4 = float(park_pose[3])
        if q5 is None:
            q5 = pk.get("descent_j5_deg")
            if q5 is None:
                q5 = float(park_pose[4])
        if q6 is None:
            q6 = pk.get("descent_j6_deg")
            if q6 is None:
                q6 = float(park_pose[5])
        return [q1, q2, 90.0 - q2, float(q4), float(q5), float(q6)]

    def j2_descent_blocked(self) -> str:
        """54.2 第 7 条：47.3 写下的“J2 下限要重算”标记（停机要读它）。"""
        try:
            cal = (cfgmod.load_joints() or {}).get("calibration") or {}
            if cal.get("j2_descent_limit_blocked"):
                return str(cal.get("j2_descent_note") or "j2_descent_limit_blocked")
        except Exception as exc:  # noqa: BLE001
            # 55.2 第 10 条：读不到标记不等于没有标记（原来返回空 = 放行）
            return f"读不到 J2 下限标记（{exc}），判不了，先当要重算"
        return ""

    def park_z_start(self) -> float:
        """52.3 第 2 条：预停机点 J4 轴高度（金属臂 189.6、旧臂 168.0 都从 park.json 取）。"""
        pk = self.park_config()
        z = pk.get("pre_park_z_mm")
        if z is None:
            raise MotionError("配置里没有预停机点高度 pre_park_z_mm：拒绝停机")
        return float(z)

    def park(self, preview: bool = False, prereq: dict | None = None) -> dict:
        self._reject_if_parking()
        if not preview:
            self._require_gate("停机")
            self._mark_operation("park")
        else:
            self._require_gate("停机（预演）")
        cons = self.park_config().get("park_consistency") or {"ok": True, "problems": []}
        if not cons.get("ok"):
            raise MotionError("停机点配置对不上，拒绝停机：" + "；".join(cons["problems"]))
        # 54.2 第 7 条：J2 的运动中限位 < 90° 时（64.1 改，原 88°），停机分步下降的下限（146.0 / J2 88.8°）
        # 超了安全限位；47.3 第 4 条要"停机一直拒绝、告诉 PC 重算下限"。这个标记以前只写
        # 不读，现在真读——真机、mock 都拒。
        j2block = self.j2_descent_blocked()
        if j2block:
            raise MotionError(
                "J2 的运动中限位 < 90°，停机分步下降的下限 146.0（J2 88.8°）超了："
                "等 PC 重算下降下限再停机（47.3 第 4 条）。" + (f"（记录：{j2block}）" if j2block else ""))
        m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动，先按停")
        if self.end_effector != "flange":
            raise MotionError(
                "停机只对空法兰开放（18.1a：带爪失能后静力余量只有 1.1 倍；"
                "腕托做好之前，带爪请用“扶持停机”）")
        if not preview:
            self._ready_for_motion(allow_hold=True)   # 接住失败后允许重做停机
            m = self.motion
            st = self.bus.read_all(full=True)
            alarms = [f"{n}(0x{s.error:04X})" for n, s in st.items() if s.error]
            if alarms:
                raise MotionError("有报警位非零：" + "，".join(alarms)
                                  + "；先走清报警流程再停机")
        missing = [label for key, label in (
            ("gripper_empty", "夹爪里没有东西"),
            ("workspace_clear", "工作区已清空"),
            ("shelf_ready", "搁架已放好")) if not (prereq or {}).get(key)]
        if missing:
            raise MotionError("停机前提没勾选：" + "、".join(missing))
        pk = self.park_config()
        z_start = self.park_z_start()
        q0 = m.read_q()
        # 20.8：名义 P 只用于旧画面；实际下降走固定公式，先不规划名义 P
        # （旧教的 P 可能离地 19.8 mm，围栏会拒绝，不能因此挡住预演）
        plan = m.plan_park(q0, pk, include_down=False)
        segs = plan["lift"] + plan["tuck"] + plan["pre"]
        self.pending = segs
        # 20.8：预演画“实际会走”的下降终点，而不是名义 P。
        # 实际下降用 _park_q_at_z() 从预停机点高度（金属臂 189.6、旧臂 168.0）起
        # 每 1 mm 一步，最低到配置的下限（金属臂 151.9）。
        z_min = float(self.park_cfg.get("descent_min_j4_z") or 130.5)
        q1 = float((pk.get("poses") or {}).get("pre", [90.0])[0])
        q_end = self._park_q_at_z(z_min, q1)
        fr = self.fence.check(q_end, self.tcp_preset, self.yaw_deg, False, self.limits)
        pseudo = {"label": "分步下降到最低点（实际）", "q_target": q_end,
                  "T": 30.0, "fence": fr.as_dict(), "near_limit": fr.near_limit}
        self.preview = preview_payload(pseudo, self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        note = ("教的点：J1 决定左右侧、J4–J6 决定腕姿；下降高度按固定公式从 "
                f"z={z_start:.1f} 到 {z_min:.1f}，每 "
                f"{float(self.park_cfg.get('descent_step_mm') or 1.0):g} mm 一步")
        # 20.8：给网页画一条实际会走的下降路径（TCP 点，z 每 4 mm 一个）
        path = []
        zz = z_start
        while zz > z_min + 1e-6:
            qq = self._park_q_at_z(zz, q1)
            path.append([round(float(v), 2) for v in
                         self.robot.tcp(qq, self.tcp_preset, self.yaw_deg)[:3, 3]])
            zz -= 4.0
        path.append([round(float(v), 2) for v in
                     self.robot.tcp(q_end, self.tcp_preset, self.yaw_deg)[:3, 3]])
        self.preview["park"] = {"poses": pk["poses"], "shelf": pk["shelf"],
                                "note": note, "descent_path": path}
        if preview:
            return {"ok": True, "preview": self.preview,
                    "segments": brief_segments(segs + plan["park"]), "started": False,
                    "descent": {"start_z": z_start, "min_z": z_min,
                                "q_min": [round(float(v), 3) for v in q_end],
                                "note": note},
                    "phases": {"lift": len(plan["lift"]), "tuck": len(plan["tuck"]),
                               "pre": len(plan["pre"]), "descent": note}}
        # 54.2 第 14 条：停机流程里 `_safe` 出错就中止这一步（不静默往下走）。
        # 55.2 第 9 条：到这一步（检查都过了、真的要开始）才开 strict——原来在 park() 开头
        # 就开，预演或者被拒的停机以后它一直开着。
        if self.bus is not None and hasattr(self.bus, "safety_strict"):
            self.bus.safety_strict = True
        self._start_park(plan)
        return {"ok": True, "started": True, "msg": "停机流程已启动（到预停机点后分步下降）"}

    def teach_park(self) -> dict:
        """把当前实际六关节位置记录为搁架停机位置（只记录，不运动）。"""
        self._reject_if_parking()
        self._require_gate("教停机位置")
        if self.end_effector != "flange":
            raise MotionError("当前不是空法兰：停机只对 flange 开放，先切回 flange 再教")
        if not self.connected or not getattr(self.bus, "startup_done", False):
            raise MotionError("还没使能：实际角度要先完成零扭矩启动才能读，不能记录")
        if self.motion is None:
            raise MotionError("还没连接")
        if self.motion.status.get("busy") or self.drag_active:
            raise MotionError("正在运动/零扭矩拖动：先停住/退出拖动，等保持稳定再记录")
        if self._park_thread and self._park_thread.is_alive():
            raise MotionError("停机流程正在跑，不能改停机位置")
        q = list(self.motion.read_q())
        if len(q) != 6 or any(v is None for v in q):
            raise MotionError("读不到完整六关节位置，不能记录")
        lo, hi = self.limits
        bad = [f"{n} {q[i]:+.1f}°（{lo[i]:.0f}..{hi[i]:.0f}）"
               for i, n in enumerate(self.robot.joint_names)
               if not (lo[i] - 1e-6 <= q[i] <= hi[i] + 1e-6)]
        if bad:
            raise MotionError("当前位置超安全限位，不能记录：" + "，".join(bad))
        pk = json.loads(json.dumps(self.park_cfg))
        poses = pk.get("poses") or {}
        poses["park"] = [round(float(v), 4) for v in q]
        pk["poses"] = poses
        pk["park_taught"] = True
        pk["park_taught_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        pk["park_taught_source"] = "web: current actual q"
        pk["park_side"] = -1 if float(q[0]) < 0 else 1
        # PC 12-22：教停机位置时，名义接住高度按教的 J2 重算（141.6 + 206.6·cos q2），
        # 写进 park.json 并留痕——以后用户只教位置，不用管接住高度。
        try:
            import math as _math
            _nom_new = round(141.6 + 206.6 * _math.cos(_math.radians(float(q[1]))), 3)
            old_nom = pk.get("nominal_contact_j4_z")
            pk["nominal_contact_j4_z"] = _nom_new
            pk["nominal_contact_j4_z_source"] = (
                f"教停机位置时按教的 J2={float(q[1]):.4f}° 重算：141.6 + 206.6·cos(q2)"
                f" = {_nom_new}（PC 12-22；原 {old_nom}）")
        except Exception:  # noqa: BLE001
            pass
        if not pk.get("version"):
            pk["version"] = "2026-11-12.1"
        if not getattr(self.bus, "is_mock", False):
            old_park = cfgmod.load_park()
            cfgmod.save_park(pk)
            for key in ("poses.park", "park_taught", "park_taught_at", "park_side",
                        "nominal_contact_j4_z", "nominal_contact_j4_z_source"):
                old_v = old_park.get("poses", {}).get("park") if key == "poses.park" \
                    else old_park.get(key)
                new_v = pk.get("poses", {}).get("park") if key == "poses.park" \
                    else pk.get(key)
                self._log_cfg_write("park.json", key, old_v, new_v, "教停机位置")
        self.park_cfg = pk
        self.msg = ("停机位置已记录（教的点：J1 决定左右侧、J4–J6 决定腕姿；下降高度按公式）："
                    + " ".join(f"{n}{v:+.1f}" for n, v in zip(self.robot.joint_names, q)))
        return {"ok": True, "q": [round(float(v), 4) for v in q],
                "park_side": int(pk["park_side"]),
                "taught_at": pk["park_taught_at"], "msg": self.msg}

    def park_drop_z_max(self) -> float:
        """55.2 第 5 条：就地失能的 J4 轴高上限（mm）。

        金属臂：名义接住高度 ``nominal_contact_j4_z`` + 允差 ``nominal_contact_tol_mm``
        （现在是 156.0 + 5.0 = 161.0），两项都从 park.json 读，缺一项就拒绝（判不了就拦）。
        旧臂：照旧用 ``park_drop_max_j4_z_mm``（175）。
        """
        if calibration.metal():
            nom = self.park_cfg.get("nominal_contact_j4_z")
            tol = self.park_cfg.get("nominal_contact_tol_mm")
            try:
                return float(nom) + float(tol)
            except (TypeError, ValueError):
                raise MotionError(
                    "停机配置里没有 nominal_contact_j4_z / nominal_contact_tol_mm，"
                    "算不出就地失能的上限：拒绝") from None
        z_max = self.park_cfg.get("park_drop_max_j4_z_mm")
        try:
            return float(z_max) if z_max is not None else 175.0
        except (TypeError, ValueError):
            return 175.0

    def park_drop_z_max_text(self) -> str:
        if calibration.metal():
            return (f"名义接住高度 {self.park_cfg.get('nominal_contact_j4_z')} + 允差 "
                    f"{self.park_cfg.get('nominal_contact_tol_mm')}")
        return "旧臂 park_drop_max_j4_z_mm"

    def park_ack(self) -> dict:
        """18.3 从停机启动比对不过：用户看过实物后点“已确认”，解除硬拦。"""
        if not self.park_block:
            return {"ok": True, "msg": "当前没有启停比对拦截"}
        self.park_block = None
        self.msg = "已确认启停比对差异，解除运动拦截"
        return {"ok": True, "msg": self.msg}

    def park_drop(self, confirmed: bool = False) -> dict:
        """27.2 第 4 条：停机中途停在搁架上方时，就地失能、让臂落到搁架上。

        只在这种情况下开放：停机序列在第 3–6 步里停住/中止、q1 和教的 q1 差 ≤2°、
        按实测关节角 FK 算出的 J4 轴高 ≤上限（58.1 第 4 条：不按 q2 近似）。
        按 J6→J1 每颗隔 0.5 s 失能；
        这时不做 18.3 第 7 条“其余关节变化 >1° 就重新使能”（本来就要让它滑进 V 槽）。
        """
        if not confirmed:
            raise MotionError(
                "要让臂就地失能落到搁架上，要二次确认（确认以后臂会自己滑下来）")
        self._reject_if_parking()
        if self.motion is None:
            raise MotionError("还没连接")
        if not getattr(self.bus, "startup_done", False):
            raise MotionError(
                "六颗现在不在使能保持里：不能做“就地失能”（这一条只给停机中途、还使能着的时候用）")
        phase = str((self.park_step or {}).get("phase") or "")
        allowed = ("moving_pre", "pre_3a_done", "at_pre", "descending",
                   "contact_mismatch", "catch_failed", "at_park", "aborted")
        if phase not in allowed:
            raise MotionError(
                f"现在不在停机流程第 3–6 步里（phase={phase or '空'}），不开放就地失能")
        pk = self.park_config()
        q1p = float((pk.get("poses") or {}).get("pre", [90.0])[0])
        q = list(self.motion.read_q())
        if len(q) != 6 or any(v is None for v in q):
            raise MotionError("读不到完整六关节位置，不能做就地失能")
        dq1 = abs(float(q[0]) - q1p)
        if dq1 > 1.5:
            # 55.2 第 5 条：≤2° 会落到导入斜面上（斜面大约从 1.75° 开始）
            raise MotionError(
                f"q1={q[0]:.2f}° 和教的 q1={q1p:.2f}° 差 {dq1:.1f}° > 1.5°："
                "不在搁架正上方（再偏就落到导入斜面上），就地失能会摔倒，拒绝")
        # 54.2 第 8 条：175 mm 是旧臂的数，按配置取（`park_drop_max_j4_z_mm`，
        # 没有就退回 175 并说明）；`contact_mismatch` 时不许用（臂可能正压在导入斜面上）。
        if phase == "contact_mismatch":
            raise MotionError(
                "现在是 contact_mismatch（接住高度和记录差太多，臂可能压在导入斜面上）："
                "不许用“就地失能”，请扶持停机或者人工处理")
        # 55.2 第 5 条：每一颗回读、置 27.2 的真锁存（只有正常停机走完才许不断电再使能）、
        # 过门槛；金属臂的上限 = 名义接住高度 + 允差（按配置算，不写死 175）；dq1 ≤ 1.5°。
        # 47.4 第一次停机量出实测以后 PC 再定。
        self._require_gate("就地失能")
        z_max = self.park_drop_z_max()
        # 58.1 第 4 条：J4 轴高按**实测六关节**用 FK 算（原来只按 q2、默认前臂水平；
        # q3 偏的时候 J4 实际更高、掉得更远）。moving_pre / aborted 这些 phase 也走同一条。
        try:
            z = float(self.robot.fk_frames(q)["link4"][2, 3])
        except Exception as exc:  # noqa: BLE001
            raise MotionError(f"按实测角 FK 算不出 J4 轴高：{exc}") from exc
        if z > z_max:
            raise MotionError(
                f"按实测角算出的 J4 轴高 {z:.1f} mm > {z_max:.1f} mm：太高，落到搁架上会撞，拒绝"
                + f"（上限 = {self.park_drop_z_max_text()}）")
        gap = float(self.park_cfg.get("disable_gap_s") or 0.5)
        disabled: list[str] = []
        order = list(self.park_cfg.get("disable_order") or
                     ["J6", "J5", "J4", "J3", "J2", "J1"])
        not_off = ""
        # 58.1 第 3 条：第一条失能命令发出去以前就把 startup_done 置假
        # （disable_one 抛异常的出口也不再留在“六颗使能保持”的启动态）
        self.bus.startup_done = False
        for name in order:
            ok = False
            try:
                # 55.2 第 5 条：park_stop=False → 置真锁存（就地失能不是正常停机走完）
                ok = bool(self.bus.disable_one(name, park_stop=False))
            except Exception as exc:  # noqa: BLE001
                raise MotionError(f"失能 {name} 失败：{exc}；请拉空开断电，别用手掰") from exc
            try:
                pw = self.bus.motors[name].power(timeout=0.1, retries=1)
            except Exception:  # noqa: BLE001
                pw = None
            disabled.append(name)
            if not ok or pw != 0:
                not_off = (f"{name} 没失能（电源状态 "
                           f"{'读不到' if pw is None else pw}）：请拉空开断电，别用手掰")
                break
            time.sleep(gap)
        self.bus.startup_done = False
        try:
            self.park_state = dict(self.park_state or {})
            self.park_state["valid"] = False
            self._save_park_state_safe(self.park_state)
        except Exception:  # noqa: BLE001
            pass
        # 58.1 第 3 条：没失能完的就地失能记 disable_failed，不是 dropped_onto_shelf
        drop_result = "dropped_onto_shelf" if not not_off else "disable_failed"
        self.park_step.update({"phase": drop_result,
                              "park_result": drop_result,
                              "disabled": list(disabled), "z": round(z, 1),
                              "q": [round(float(v), 2) for v in q]})
        if not_off:
            self.msg = ("就地失能没做完：" + not_off + f"（已发失能 {','.join(disabled)}）。"
                        "这次上电不再使能：请拉空开断电。")
            if self.recorder:
                try:
                    self.recorder.command(
                        "park_drop", "就地失能没做完：" + not_off
                        + f"（已发失能 {','.join(disabled)}）")
                except Exception:  # noqa: BLE001
                    pass
            return {"ok": False, "disabled": disabled, "q1_diff_deg": round(dq1, 2),
                    "z": round(z, 1), "z_max": round(z_max, 1),
                    "msg": self.msg}
        self.msg = ("已按 J6→J1 就地失能（q1 差 "
                    f"{dq1:.1f}°、J4 轴高 {z:.1f} mm，上限 {z_max:.1f}），臂自己落到搁架上。"
                    "这次上电不再使能：请拉空开断电。")
        if self.recorder:
            try:
                self.recorder.command(
                    "park_drop",
                    f"就地失能落到搁架上：q1 差 {dq1:.2f}°、J4 轴高 {z:.1f} mm"
                    f"（上限 {z_max:.1f}）、失能顺序 {','.join(disabled)}")
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True, "disabled": disabled, "q1_diff_deg": round(dq1, 2),
                "j4_axis_z": round(z, 1), "msg": self.msg}

    def _contact_height_decision(self, z: float) -> tuple[str, str]:
        """A9 第 5 条 + 45.3 第 3 条：接住高度和第一次成功停机记录比。

        返回 ("first", "") 第一次（要记录）/ ("ok", "") 在 5 mm 内 /
        ("mismatch", 说明) 超 5 mm（要原地保持）。

        45.3 第 3 条（金属臂）：还没有第一次的记录时，和配置里的“名义接住高度”
        ``nominal_contact_j4_z``（现在 156.2）比，**高出** > 5 mm 就原地保持、
        不失能——管子落在导入斜面上时（J1 偏 ≥1.75°），失能 J2、J3 以后斜面的
        侧向力会推还使能着的 J1，触发 18.3 第 7 步“其余关节变化 > 1°”。
        低的方向不加判据（18.3 第 6 步的下限照旧）。有了记录以后这一项不再用。
        """
        rec = self.park_cfg.get("contact_j4_z")
        if rec is None:
            nom = self.park_cfg.get("nominal_contact_j4_z")
            if nom is not None:
                tol = float(self.park_cfg.get("nominal_contact_tol_mm") or 5.0)
                high = float(z) - float(nom)
                if high > tol:
                    return "mismatch", (
                        f"接住高度比名义值高 {high:.1f} mm"
                        f"（现在 z={float(z):.1f}，名义 {float(nom):.1f}），"
                        "可能落在导入斜面或顶边上，请看一下管子在不在 U 里")
            return "first", ""
        diff = abs(float(z) - float(rec))
        if diff > 5.0:
            return "mismatch", (f"接触高度和记录差 {diff:.1f} mm"
                                f"（现在 z={float(z):.1f}，记录 {float(rec):.1f}）")
        return "ok", ""

    # 52.3 第 6 条：停机结束时“最后到了哪一步”，G2 脚本按它判能不能进断电那一步
    PARK_RESULTS = ("parked", "catch_failed", "contact_mismatch", "aborted",
                    "disable_aborted", "error", "support_parked", "dropped_onto_shelf")

    def _finish_park_step(self, phase: str) -> None:
        """把停机结果写进 park_step.park_result（/api/state 里直接读）。"""
        self.park_step.update({"park_result": phase,
                               "park_result_at": time.strftime("%Y-%m-%dT%H:%M:%S")})
        # 27.2 / 52.3 第 3 条：park_stop 标记在下一次启动成功以后清掉（JointBus 里做）；
        # 停机没走完（中途中止）时标记还在，/api/enable 不再能绕过启动序列。
        try:
            if self.bus is not None and hasattr(self.bus, "_persist_latch"):
                self.bus._persist_latch()
        except Exception:  # noqa: BLE001
            pass

    def _start_park(self, plan: dict):
        if self.park_active or (self._park_thread and self._park_thread.is_alive()):
            raise MotionError("停机流程已经在跑")
        m = self.motion
        if m is None:
            raise MotionError("还没连接")
        with self._exec_lock:
            if self._exec_thread and self._exec_thread.is_alive():
                raise MotionError("已经在执行别的运动")
            if m.status.get("busy"):
                raise MotionError("正在运动")
            self._park_stop.clear()
            self.park_active = True
            # 26.5 第 1 条：停机没走完就断电，parked_q 无效
            try:
                self.park_state = dict(self.park_state or {})
                self.park_state["valid"] = False
                self._save_park_state_safe(self.park_state)
            except Exception:  # noqa: BLE001
                pass
            # 55.3 第 1 条：每一次停机带一个 id 和开始时刻；脚本只认提示以后才开始的那一次
            self.park_step = {"phase": "moving_pre", "reason": "", "z": None, "step": 0,
                              "I0": None, "I2": None, "I1": None, "contact_z": None,
                              "disabled": [], "park_result": "",
                              "park_id": int((self.park_step or {}).get("park_id") or 0) + 1,
                              "park_started_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                              "park_started_mono": round(time.monotonic(), 3)}
            m.begin_command()      # 整个停机流程一开始就可以被“停”打断

        def worker():
            gap = float(self.park_cfg.get("disable_gap_s") or 0.5)
            settle = float(self.park_cfg.get("settle_s") or 1.0)
            tol = float(self.park_cfg.get("disable_check_deg") or 1.0)
            ratio = float(self.park_cfg.get("catch_ratio") or 0.5)
            step_mm = float(self.park_cfg.get("descent_step_mm") or 1.0)
            z_min = float(self.park_cfg.get("descent_min_j4_z") or 130.5)
            q1 = list(plan["poses"]["pre"])[0]
            pre_q = list(plan["poses"]["pre"])
            disabled: list[str] = []

            class _ParkStop(Exception):
                pass

            def stopped() -> bool:
                return self._park_stop.is_set()

            def best_hold():
                try:
                    return self.bus.hold_all()
                except Exception:  # noqa: BLE001
                    return None

            def check_stop():
                if stopped():
                    raise _ParkStop()

            def hold_after_stop(why: str):
                res = None
                try:
                    res = self.bus.hold_all()
                except Exception:  # noqa: BLE001
                    pass
                un = (res or {}).get("unconfirmed") or []
                self.park_step.update({
                    "phase": "aborted", "reason": why,
                    "disabled": list(disabled),
                })
                tail = ""
                if disabled:
                    tail = "；已失能：" + "、".join(disabled)
                if un:
                    tail += "；保持未确认：" + "，".join(
                        f"{x.get('name')}({x.get('reason')})" for x in un)
                # 58.1 第 2 条：按停也是停机线程的非 parked 出口，一样清令牌
                self.clear_force_tokens(f"新中止：停机按停（{why}）")
                with m._lock:
                    m.status.update({"busy": False, "phase": "aborted",
                                     "reason": why})
                self.msg = f"停机已停在原地（{why}）{tail}"
                # 已经失能过任何一颗，启动态就不再成立
                if disabled:
                    try:
                        self.bus.startup_done = False
                    except Exception:  # noqa: BLE001
                        pass

            try:
                # 1–3：抬高、收拢、到预停机点，读 I₀
                check_stop()
                pre3a = plan.get("pre3a")
                pre3b = plan.get("pre3b")
                if pre3a is None or pre3b is None:      # 兼容旧 plan 结构
                    m.execute(plan["lift"] + plan["tuck"] + plan["pre"],
                              preview=False, clear_stop=False)
                else:
                    # 27.2 第 1 条：3a（只动 J3+腕）走完、J3 到位，才走 3b（只动 J2）
                    m.execute(plan["lift"] + plan["tuck"] + pre3a,
                              preview=False, clear_stop=False)
                    check_stop()
                    self.park_step.update({"phase": "pre_3a_done"})
                    m.execute(pre3b, preview=False, clear_stop=False)
                check_stop()
                # A9/18.3 第 3 步：到预停机点以后静置 1 s 再采 I₀
                time.sleep(settle)
                check_stop()
                i0 = self._sample_currents(["J2", "J3"], stop_event=self._park_stop)
                check_stop()
                self.park_step.update({"phase": "at_pre", "I0": i0})
                # 45.3 第 4 条：mock 拿到的 I₀ 当“撑着前臂的电流”，下降时据此给电流
                if i0.get("J2") is not None:
                    self._mock_i0_a = abs(float(i0["J2"]))
                sgn = 1.0 if (i0.get("J2") or 0.0) >= 0 else -1.0
                # 4：1 mm/步分步下降找接触（q2+q3=90，前臂保持水平）
                z = self.park_z_start()
                cur_q = m.read_q()
                lowest = None
                contact = False
                pending_contact = None      # 54.2 第 8 条：第一次接住的 z，失能成功以后再写
                while z > z_min + 1e-6:
                    check_stop()
                    nz = max(z_min, round(z - step_mm, 3))
                    segs = m._plan_move(cur_q, self._park_q_at_z(nz, q1),
                                        f"分步下降 z={nz:.1f}")
                    for seg in segs:
                        seg["pitch_check"] = True
                    m.execute(segs, preview=False, clear_stop=False)
                    check_stop()
                    time.sleep(0.15)
                    cur_q = m.read_q()
                    z = nz
                    i2 = self._sample_currents(["J2"], stop_event=self._park_stop).get("J2")
                    check_stop()
                    lowest = i2
                    self.park_step.update({"phase": "descending", "z": round(z, 2),
                                           "step": int(round((self.park_z_start() - z) / step_mm)),
                                           "I2": i2})
                    if i2 is not None and sgn * i2 <= ratio * abs(i0.get("J2") or 0.0):
                        contact = True
                        self.park_step["contact_z"] = round(z, 2)
                        break
                # A9 第 5 条：接触高度和第一次成功停机记下的值比，差 >5 mm 原地保持
                if contact:
                    verdict, detail = self._contact_height_decision(z)
                    if verdict == "mismatch":
                        res = best_hold()
                        un = (res or {}).get("unconfirmed") or []
                        self.park_step.update({"phase": "contact_mismatch",
                                               "z": round(z, 2),
                                               "contact_z": round(z, 2)})
                        self.msg = (detail + "。已原地保持，没有往下失能。"
                                    "确认接触正常以后可以直接再按“停机”重做，或点“恢复”。")
                        # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                        self.clear_force_tokens("新中止：停机接触高度比对不过")
                        if un:
                            self.msg += "；保持未确认：" + "，".join(
                                f"{x.get('name')}({x.get('reason')})" for x in un)
                        return
                    if verdict == "first":
                        # 54.2 第 8 条：第一次接住的 contact_j4_z **先不写**——要等六颗失能、
                        # 回读都是失能以后再写（原来在失能序列之前就写了，万一失能失败，
                        # 记录已经当"接住了"）。这里只记下值，下面失能成功以后再落盘。
                        pending_contact = {"z": round(float(z), 2)}
                        if self.recorder:
                            try:
                                self.recorder.command(
                                    "contact_record",
                                    f"第一次成功停机：接住 J4 轴高度 z={z:.2f} mm 已记进 park.json")
                            except Exception:  # noqa: BLE001
                                pass
                if not contact:
                    check_stop()
                    back = m._plan_move(cur_q, pre_q, "回预停机点")
                    m.execute(back, preview=False, clear_stop=False)
                    self.park_step.update({"phase": "catch_failed",
                                           "lowest_I2": lowest, "z": round(z, 2)})
                    self.msg = (f"搁架没接住：I₀ {i0.get('J2')} A，降到 z={z:.1f} 时 J2 电流 "
                                f"{lowest} A（要 ≤{ratio:g}·I₀）。已回预停机点保持，没有失能。"
                                "检查搁架位置/垫片后可以直接再按“停机”重做，或点“恢复”。")
                    # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                    self.clear_force_tokens("新中止：停机搁架没接住")
                    return
                # 再多走一步让搁架接实，然后读 I₁
                check_stop()
                if z > z_min + 1e-6:
                    nz = max(z_min, round(z - step_mm, 3))
                    segs = m._plan_move(cur_q, self._park_q_at_z(nz, q1),
                                        f"再走一步 z={nz:.1f}")
                    for seg in segs:
                        seg["pitch_check"] = True
                    m.execute(segs, preview=False, clear_stop=False)
                    z = nz
                    cur_q = m.read_q()
                check_stop()
                time.sleep(settle)
                i1 = self._sample_currents(["J2", "J3"], stop_event=self._park_stop)
                check_stop()
                self.park_step.update({"phase": "at_park", "I1": i1, "z": round(z, 2)})
                # 7：写 parked_q（取失能前最后一次读到的值）
                q_park = m.read_q()
                self.park_state = {"parked_q": [round(float(v), 4) for v in q_park],
                                   "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                                   "valid": True,
                                   "I0": i0, "I1": i1, "contact_z": round(z, 2),
                                   "end_effector": self.end_effector}
                self._save_park_state_safe(self.park_state)
                # 6：按序失能，每颗之后检查其余还使能的关节
                order = list(self.park_cfg.get("disable_order") or
                             ["J6", "J5", "J4", "J3", "J2", "J1"])
                # 58.1 第 3 条：失能命令一发出去，startup_done 一律置假（失能可能没成功，
                # 这次上电里不能再使能；后面每一颗回读确认）
                self.bus.startup_done = False
                for name in order:
                    check_stop()
                    raw_before = self.bus.read_positions_turns()
                    if name not in raw_before:
                        res = self.bus.hold_all()
                        self.park_step.update({"phase": "disable_aborted",
                                               "reason": f"{name} 失能前读不到位置",
                                               "disabled": list(disabled)})
                        self.msg = (f"停机在失能 {name} 前读不到它的位置，"
                                    "已停在保持、没有继续失能")
                        # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                        self.clear_force_tokens("新中止：停机失能前读不到位置")
                        if disabled:
                            self.bus.startup_done = False
                        return
                    # 54.2 第 8 条：disable_one 的返回值要**看**、还要回读——有一颗没失能
                    # 就不能报 parked（原来不看返回值，有一颗没失能也会报"停机完成"）。
                    ok_one = self.bus.disable_one(name, park_stop=True)
                    time.sleep(gap)
                    check_stop()
                    off_now = False
                    try:
                        mm = self.bus.motors.get(name)
                        off_now = (mm is not None and mm.power(timeout=0.1, retries=1) == 0)
                    except Exception:  # noqa: BLE001
                        off_now = False
                    if not ok_one or not off_now:
                        self.park_step.update({"phase": "disable_failed",
                                               "reason": f"{name} 没失能",
                                               "disabled": list(disabled)})
                        self.park_step["park_result"] = "disable_failed"
                        self.msg = (f"停机失能失败：{name} 没失能完（回读 "
                                    f"{'读不到' if not off_now else '电源仍为 1'}）。"
                                    "其余照现状保持，**不要断电**；请看一眼实物再处理。")
                        # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                        self.clear_force_tokens(f"新中止：停机失能失败（{name}）")
                        self.bus.startup_done = False
                        return
                    disabled.append(name)
                    raw_after = self.bus.read_positions_turns()
                    moved = {}
                    for k, v in raw_before.items():
                        if k == name or k not in raw_after:
                            continue
                        deg = abs(self.joint_cfg[k].out_deg(raw_after[k])
                                  - self.joint_cfg[k].out_deg(v))
                        if deg > tol:
                            moved[k] = round(deg, 2)
                    if moved:
                        self.bus.enable_one_hold(name, raw_before.get(name, 0.0))
                        self.park_step.update({"phase": "disable_aborted",
                                               "moved": moved,
                                               "disabled": [x for x in disabled if x != name]})
                        self.msg = (f"失能 {name} 时这些关节动了 {moved}°，"
                                    f"已把 {name} 重新使能到保持并停止停机流程；"
                                    "请检查支撑后再处理。")
                        # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                        self.clear_force_tokens(f"新中止：停机失能时关节动了（{name}）")
                        self.bus.startup_done = False
                        return
                    self.park_step["phase"] = f"disabled_{name}"
                    self.park_step["disabled"] = list(disabled)
                # 54.2 第 8 条：六颗回读都是失能，才算 parked；这时才写 contact_j4_z
                still = []
                for name in order:
                    try:
                        mm = self.bus.motors.get(name)
                        if mm is not None and mm.power(timeout=0.1, retries=1) != 0:
                            still.append(name)
                    except Exception:  # noqa: BLE001
                        still.append(name)
                if still:
                    self.park_step.update({"phase": "disable_failed",
                                           "reason": "这些回读还是使能：" + "、".join(still),
                                           "disabled": list(disabled)})
                    self.park_step["park_result"] = "disable_failed"
                    self.msg = ("停机失能失败：六颗里 " + "、".join(still)
                                + " 回读还是使能着的。臂还在保持，**不要断电**；请看一眼实物。")
                    # 58.1 第 2 条：停机线程的每个非 parked 结束出口都清令牌
                    self.clear_force_tokens("新中止：停机失能失败（回读仍使能）")
                    return
                if pending_contact:
                    try:
                        # 52.3 第 1 条 / 52.6 第 1 条：配置在临时目录里（自检）或 mock 连着
                        # 真实配置时就只在内存里记，不写真实 config/park.json
                        in_mem = (bool(getattr(self, "config_is_isolated", False))
                                  or bool(getattr(self.bus, "is_mock", False)))
                        pk2 = json.loads(json.dumps(self.park_cfg))
                        old_cz = (self.park_cfg or {}).get("contact_j4_z")
                        pk2["contact_j4_z"] = float(pending_contact["z"])
                        pk2["contact_j4_z_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
                        if not in_mem:
                            cfgmod.save_park(pk2)
                            self._log_cfg_write("park.json", "contact_j4_z",
                                                old_cz, pk2["contact_j4_z"],
                                                "接触高度记录（六颗失能回读通过以后）")
                        self.park_cfg = pk2
                        if self.recorder:
                            try:
                                self.recorder.command(
                                    "contact_record",
                                    f"第一次成功停机：接住 J4 轴高度 z={pending_contact['z']:.2f} mm "
                                    "已记进 park.json（六颗失能回读通过以后）")
                            except Exception:  # noqa: BLE001
                                pass
                    except Exception as exc:  # noqa: BLE001
                        self.msg = f"接触高度记录失败（不影响停机）：{exc}"
                self.park_step.update({"phase": "parked", "disabled": list(disabled)})
                self.park_step["park_result"] = "parked"
                self.bus.startup_done = False
                self.msg = "已停机（搁架接住，六颗按 J6→J1 失能、回读都是失能），可以关电源"
            except _ParkStop:
                hold_after_stop("用户按停")
            except MotionError as exc:
                if self._park_stop.is_set():
                    hold_after_stop("用户按停")
                    return
                with m._lock:
                    if m.status.get("busy"):
                        m.status.update({"busy": False, "phase": "aborted",
                                         "reason": str(exc)})
                res = best_hold()
                un = (res or {}).get("unconfirmed") or []
                self.park_step.update({"phase": "aborted", "reason": str(exc),
                                       "disabled": list(disabled)})
                self.clear_force_tokens(f"新中止：停机中止（{exc}）")   # 55.2 第 3 条
                if disabled:
                    self.bus.startup_done = False
                self.msg = f"停机中止：{exc}（臂保持使能，没有失能）"
                if un:
                    self.msg += "；保持未确认：" + "，".join(
                        f"{x.get('name')}({x.get('reason')})" for x in un)
            except Exception as exc:  # noqa: BLE001
                traceback.print_exc()
                res = best_hold()
                un = (res or {}).get("unconfirmed") or []
                with m._lock:
                    if m.status.get("busy"):
                        m.status.update({"busy": False, "phase": "error",
                                         "reason": str(exc)})
                self.park_step.update({"phase": "error", "reason": str(exc),
                                       "disabled": list(disabled)})
                self.clear_force_tokens(f"新中止：停机失败（{exc}）")   # 55.2 第 3 条
                if disabled:
                    self.bus.startup_done = False
                self.msg = f"停机失败：{exc}"
                if un:
                    self.msg += "；保持未确认：" + "，".join(
                        f"{x.get('name')}({x.get('reason')})" for x in un)
            finally:
                # 52.3 第 6 条：最后到了哪一步写进 park_step.park_result
                try:
                    self._finish_park_step(str((self.park_step or {}).get("phase") or ""))
                except Exception:  # noqa: BLE001
                    pass
                self.park_active = False
                # 54.2 第 14 条：停机流程走完（含中止）就把 strict 关回去
                if self.bus is not None and hasattr(self.bus, "safety_strict"):
                    self.bus.safety_strict = False

        thread = threading.Thread(target=worker, daemon=True)
        self._park_thread = thread
        thread.start()

    def unpark(self, preview: bool = False, confirmed: bool = False) -> dict:
        """39.1：离开搁架（J2 单独抬到 30° → J3 和腕到收拢点）。"""
        if not preview:
            self._require_gate("离开搁架")
            self._mark_operation("unpark")
        else:
            self._require_gate("离开搁架（预演）")
            self._on_shelf = False
        self._reject_if_parking()
        m = self.planning_motion()
        if m.status.get("busy"):
            raise MotionError("正在运动，先按停")
        if not preview:
            self._ready_for_motion()
            m = self.motion
        q0 = m.read_q()
        chk = self._park_check(q0)
        if chk.get("has_parked") and chk.get("ok") is False and not confirmed:
            if not self._force("park_check"):
                if chk.get("max_diff_deg") is None:
                    raise MotionError(
                        "上次不是正常停机，没法按角度比对；停机后臂可能被挪过——"
                        "看过实物确认是安全的，就在确认框里点确定（网页会带“已确认”发出来）")
                raise MotionError(
                    f"当前姿态和上次停机位置差 {chk.get('max_diff_deg')}°（>2°），"
                    "停机后可能有人动过臂；看过实物确认是安全的，就在确认框里点确定")
        # 39.1 第 1 条：J2 单独抬到 30° → J3 和腕到收拢点；停在收拢点
        segs = m.plan_unpark(q0, self.park_config())
        self.pending = segs
        self.preview = preview_payload(segs[-1], self.robot, self.fence,
                                       self.tcp_preset, self.yaw_deg)
        self.preview["offline"] = not self.use_actual()
        self.preview["segments"] = brief_segments(segs)
        if preview:
            return {"ok": True, "preview": self.preview,
                    "segments": brief_segments(segs), "started": False}
        # 55.2 第 1 条：离开搁架以后 park_result 不再是 parked（空闲动作不再拿它当拦的理由）
        self.park_step["park_result"] = "unparked"
        self._start_exec(segs, False, "离开搁架", motion=self.motion)
        return {"ok": True, "started": True,
                "msg": "已离开搁架：J2 先单独抬到 30°，再收到收拢点；搁架留在原处"}

    def set_speed_scale(self, scale: float) -> dict:
        """21.4.4：全局速度倍率（0.05…1.0）；只影响之后的规划。"""
        v = max(0.05, min(1.0, float(scale)))
        self.speed_scale = v
        self._sync_motion_params()
        self.pending = None
        self.preview = None
        self._home_preview = None
        self.msg = f"全局速度倍率 {v * 100:.0f}%（之后规划生效）"
        return {"ok": True, "speed_scale": v, "msg": self.msg}

    def check_alarm_latch(self, names=None, clear: bool = True) -> dict:
        """A6：逐颗读报警码；不是 0 先清、再读；还不是 0 就拒绝运动并点名。

        每次真机开始、每次“恢复”之前都要走一遍。
        55.2 第 2 条：clear=False 时只读、不清（空闲检查用）。
        """
        if not self.bus:
            raise MotionError("还没连接")
        names = list(names or self.bus.order)
        rows: list[dict] = []
        bad: list[str] = []
        for name in names:
            m = self.bus.motors.get(name)
            if m is None:
                bad.append(f"{name}(未知关节)")
                continue
            e = None
            try:
                e = m.error(timeout=0.1, retries=2)
            except Exception:  # noqa: BLE001
                e = None
            if e is None:
                rows.append({"name": name, "before": None, "after": None,
                             "cleared": False, "error": "读不到报警码"})
                bad.append(f"{name}(读不到报警码)")
                continue
            before = e
            cleared = False
            if e != 0 and clear:
                try:
                    cleared = bool(m.clear_error())
                except Exception:  # noqa: BLE001
                    cleared = False
                time.sleep(0.12)
                try:
                    e = m.error(timeout=0.1, retries=2)
                except Exception:  # noqa: BLE001
                    e = None
            rows.append({"name": name, "before": f"0x{before:04X}",
                         "after": None if e is None else f"0x{e:04X}",
                         "cleared": cleared, "error": ""})
            if e not in (0, None) or (not clear and before != 0):
                bad.append(f"{name}(0x{e:04X})")
            elif e is None:
                bad.append(f"{name}(清后读不到)")
        if self.recorder:
            try:
                self.recorder.command(
                    "alarm_latch", "报警锁存检查：" + "；".join(
                        f"{r['name']} {r['before']}→{r['after']}" for r in rows)
                    + ("；不合格 " + "、".join(bad) if bad else "；全部为 0"))
            except Exception:  # noqa: BLE001
                pass
        return {"ok": not bad, "bad": bad, "rows": rows}

    def _stop_requested(self) -> bool:
        try:
            return bool(self.motion and self.motion._stop.is_set())
        except Exception:  # noqa: BLE001
            return False

    def _auto_recover_comms(self, why: str) -> None:
        """39.x：通信丢包造成的中止，自动 hold_all 一次并退出中止态。

        只在中止原因是“读不到位置”时调用；这里再确认一次“六颗都读得到位置、
        都没报警”，否则什么都不做（留给用户决定恢复/停机）。
        """
        if not self.bus or not self.motion:
            return
        try:
            res = self.bus.hold_all()
        except Exception:  # noqa: BLE001
            return
        un = (res or {}).get("unconfirmed") or []
        if un:
            return
        st = self.bus.read_all(full=False)
        missing = [n for n, v in st.items() if v is None or v.out_deg is None]
        alarms = [n for n, v in st.items() if v is not None and v.error]
        if missing or alarms:
            return
        with self.motion._lock:
            if self.motion.status.get("phase") == "aborted":
                self.motion.status.update({"phase": "idle", "reason": ""})
        self.msg = f"{why}：已自动重发保持并恢复（位置和报警都正常），可以再点一次"
        try:
            if self.recorder:
                self.recorder.command("auto_recover",
                                      f"通信丢包中止 → 自动恢复：{why}")
        except Exception:  # noqa: BLE001
            pass

    def recover(self) -> dict:
        """16.4 第 7 条：中止后保持状态的出口“恢复”。"""
        self._reject_if_parking()
        self._require_gate("恢复")
        self._mark_operation("recover")
        if not self.bus or not self.motion:
            raise MotionError("还没连接")
        if self.motion.status.get("busy"):
            raise MotionError("还在运动/预演，不能恢复")
        if self.motion.status.get("phase") not in ("aborted", "error", "stopping"):
            raise MotionError("当前不在中止保持状态")
        # 27.2 第 3 条：已经失能过就不再使能/恢复
        if hasattr(self.bus, "latch_status") and self.bus.latch_status().get("disabled_latch"):
            raise MotionError(
                "已经失能过：按 27.2 第 3 条这一次上电里不再使能、也不恢复。"
                "请拉空开断电后重上电")
        lat = self.check_alarm_latch()
        if not lat["ok"]:
            raise MotionError("恢复前报警码不是 0，拒绝运动：" + "，".join(lat["bad"]))
        res = self.bus.hold_all()
        un = (res or {}).get("unconfirmed") or []
        if un:
            raise MotionError("恢复前保持未确认：" + "，".join(
                f"{x.get('name')}({x.get('reason')})" for x in un))
        with self.motion._lock:
            self.motion.status.update({"phase": "idle", "reason": "", "label": ""})
        self.hold["since"] = None
        self.hold["warn"] = ""
        self.hold_failure = None
        self._hold_guard_reset()
        self.pending = None
        self.preview = None
        self.msg = "已恢复：原地保持；可以重新预演或执行"
        return {"ok": True, "msg": self.msg}

    def support_park(self, confirmed: bool = False) -> dict:
        """扶持停机（备用）：回零位 + 用户扶住 + 二次确认 → 六颗一起失能。"""
        self._reject_if_parking()
        self._require_gate("扶持停机")
        if not confirmed:
            raise MotionError("扶持停机要二次确认（提示：臂在零位且已扶住）")
        if not self.bus or not self.motion:
            raise MotionError("还没连接")
        if self.motion.status.get("busy"):
            raise MotionError("正在运动；扶持停机要求臂已在零位并扶住")
        q = self.motion.read_q()
        if max(abs(float(v)) for v in q) > 2.0:
            raise MotionError("臂不在零位；先回零位并用手扶住前臂，再扶持停机")
        ok = self.bus.disable_all(True, "扶持停机（用户扶住）")
        self.park_state = dict(self.park_state or {})
        self.park_state["valid"] = False
        self.park_state["ts"] = time.strftime("%Y-%m-%d %H:%M:%S")
        self.park_state["reason"] = "扶持停机"
        self._save_park_state_safe(self.park_state)
        self.park_step = {"phase": "support_parked", "reason": "", "I0": None, "I1": None}
        self.pending = None
        self.preview = None
        self.msg = "扶持停机：已六颗一起失能"
        return {"ok": bool(ok)}

    # ---------------- 22.2 往返扫描标定 ----------------
    def sweep_plan(self, joint: str) -> dict:
        """只规划不运动：明天真机先用这个确认三条扫描路径都不会被拦。"""
        if not self.motion:
            raise MotionError("还没连接")
        return sweepmod.plan_sweep(self.motion, str(joint).upper())

    def sweep_status(self) -> dict:
        return {"ok": True, **(dict(self.sweep_runner.status)
                               if self.sweep_runner else
                               {"active": False, "phase": "idle"})}

    def start_sweep(self, joint: str, speed_deg_s: float = 3.0,
                    save: bool = True) -> dict:
        self._reject_if_parking()
        j = str(joint).upper()
        if j not in sweepmod.SWEEP_JOBS:
            raise MotionError("扫描只支持 J2 / J3 / J4（J5 等夹爪装回）")
        if sweepmod.SWEEP_JOBS[j].get("defer"):
            raise MotionError(f"{j}：{sweepmod.SWEEP_JOBS[j]['note']}")
        self._ready_for_motion()
        if self.sweep_runner and self.sweep_runner.status.get("active"):
            raise MotionError("22.2 扫描已经在跑")
        with self._exec_lock:
            if self._exec_thread and self._exec_thread.is_alive():
                raise MotionError("另一个执行线程还在跑，先按停")
            runner = sweepmod.SweepRunner(self, j, speed_deg_s, save)
            self.sweep_runner = runner
            self.motion.begin_command()
            th = runner.start()
            self._exec_thread = th
        self.msg = f"22.2 {j} 扫描开始：{speed_deg_s:g}°/s"
        return {"ok": True, "sweep": self.sweep_status()}

    def stop_sweep(self) -> dict:
        if not self.sweep_runner:
            return {"ok": True, "sweep": self.sweep_status()}
        self.sweep_runner.stop()
        self.msg = "22.2 扫描按停"
        return {"ok": True, "sweep": self.sweep_status()}

    def sweep_save_fit(self) -> dict:
        """把当前 runner 的拟合结果写进 config/kt.json（判据不过也允许存，标 ok=false）。"""
        if not self.sweep_runner or not self.sweep_runner.status.get("fit"):
            raise MotionError("还没有扫描拟合结果")
        fit = dict(self.sweep_runner.status["fit"])
        j = fit.get("joint") or self.sweep_runner.joint
        data = dict(self.kt or {})
        data[j] = {k: v for k, v in fit.items() if k != "checks"}
        data["date"] = time.strftime("%Y-%m-%d %H:%M:%S")
        gravity.save_kt(data)
        self.kt = gravity.load_kt()
        self._sync_motion_params()
        return {"ok": bool(fit.get("ok")), "kt": self.kt.get(j),
                "fit": fit, "capacities": self.capacities()}

    # ---------------- 22.4 关键点示教录放 ----------------
    def program_record(self, name: str = "", dwell_s: float = 0.0) -> dict:
        if not self.motion or not self.connected:
            raise MotionError("还没连接")
        if not getattr(self.bus, "startup_done", False):
            raise MotionError("还没使能，不能读关节角")
        if self.park_active or self.program_status.get("active"):
            raise MotionError("停机/回放进行中，不能记点")
        q = self.motion.read_q()
        i = len(self.program_points)
        pt = {"name": str(name or f"p{i + 1}"), "q_deg": [round(float(v), 5) for v in q],
              "speed_scale": 1.0, "dwell_s": max(0.0, float(dwell_s)),
              "gripper": None}
        self.program_points.append(pt)
        self.msg = f"22.4 已记第 {i + 1} 点 {pt['name']}"
        return {"ok": True, "point": pt, "recorded": self.program_points}

    def program_clear(self) -> dict:
        self.program_points = []
        return {"ok": True, "recorded": []}

    def _refresh_program_names(self):
        try:
            self._program_names_cache = self.program_store.list()
        except Exception:  # noqa: BLE001
            self._program_names_cache = []
        return self._program_names_cache

    def program_list(self) -> dict:
        return {"ok": True, "names": self._refresh_program_names(),
                "recorded": self.program_points}

    def program_save(self, name: str, overwrite: bool = True) -> dict:
        if not self.program_points:
            raise MotionError("还没有记点")
        r = self.program_store.save(name, self.program_points,
                                    self.end_effector, float(self.payload_kg or 0.0),
                                    overwrite=overwrite)
        self.msg = f"22.4 程序已存：{r['name']}（{r['points']} 点）"
        return {**r, "names": self._refresh_program_names()}

    def program_load(self, name: str) -> dict:
        d = self.program_store.load(name)
        fails = progmod.validate_program(self.motion, d) if self.motion else []
        if fails:
            self.program_loaded = None
            detail = "；".join(f"第 {f['index']} 点：{f['reason']}" for f in fails[:6])
            raise MotionError(f"载入被拒：{detail}")
        self.program_loaded = d
        self.msg = f"22.4 已载入 {d.get('name')}（{len(d.get('points') or [])} 点）"
        warn = ""
        if (d.get("end_effector") != self.end_effector
                or abs(float(d.get("payload_kg") or 0.0)
                       - float(self.payload_kg or 0.0)) > 1e-9):
            warn = (f"程序和当前末端/载荷不同：录制时 {d.get('end_effector')} "
                    f"+{d.get('payload_kg')} kg，现在 {self.end_effector} "
                    f"+{self.payload_kg} kg；回放要确认")
        return {"ok": True, "program": {
            "name": d.get("name"), "points": len(d.get("points") or []),
            "end_effector": d.get("end_effector"),
            "payload_kg": d.get("payload_kg")},
            "warn": warn, "names": self._refresh_program_names()}

    def program_replay(self, name: str = "", loops: int = 1,
                       preview: bool = False, confirmed: bool = False,
                       only_index: int | None = None) -> dict:
        self._reject_if_parking()
        self._ready_for_motion(allow_hold=True)
        if self.program_status.get("active"):
            raise MotionError("22.4 回放已经在跑")
        prog = self.program_loaded
        if not name and prog:
            name = prog.get("name")
        if not name:
            raise MotionError("缺程序名")
        if not prog or prog.get("name") != name:
            prog = self.program_store.load(name)
            fails = progmod.validate_program(self.motion, prog)
            if fails:
                detail = "；".join(f"第 {f['index']} 点：{f['reason']}" for f in fails[:6])
                raise MotionError(f"载入被拒：{detail}")
            self.program_loaded = prog
        mismatch = (prog.get("end_effector") != self.end_effector
                    or abs(float(prog.get("payload_kg") or 0.0)
                           - float(self.payload_kg or 0.0)) > 1e-9)
        if mismatch and not confirmed:
            raise MotionError("程序和当前末端/载荷不同；确认后加 confirmed=true 再回放")
        q_now = self.motion.read_q()
        steps = progmod.plan_replay(self.motion, prog, q_now,
                                    float(self.speed_scale),
                                    None if only_index is None else int(only_index) - 1)
        if not steps:
            raise MotionError("程序没有可回放的点")
        if preview:
            return {"ok": True, "preview": True, "name": name, "loops": loops,
                    "steps": [{"point": s["point_index"], "name": s["point_name"],
                               "segments": len(s["segments"])} for s in steps]}
        with self._exec_lock:
            if self._exec_thread and self._exec_thread.is_alive():
                raise MotionError("另一个执行线程还在跑，先按停")
            self.program_status.update({
                "active": True, "phase": "running", "name": name,
                "loops": max(1, int(loops)), "loop": 0, "point": 0,
                "reason": "", "started": time.time(), "finished": None})
            self.motion.begin_command()
            th = threading.Thread(target=self._run_program,
                                  args=(steps, max(1, int(loops)), name),
                                  daemon=True, name="program-replay")
            self._exec_thread = th
            th.start()
        self.msg = f"22.4 回放开始：{name}（{len(steps)} 点 × {max(1, int(loops))} 遍）"
        return {"ok": True, "replay": dict(self.program_status)}

    def _run_program(self, steps, loops, name):
        m = self.motion
        st = self.program_status
        try:
            for loop in range(loops):
                st["loop"] = loop + 1
                for step in steps:
                    st["point"] = step["point_index"]
                    for seg in step["segments"]:
                        if m._stop.is_set():
                            m._abort("22.4 回放按停")
                        m.execute([seg], preview=False, clear_stop=False)
                    dwell = float(step.get("dwell_s") or 0.0)
                    if dwell > 0:
                        end = time.monotonic() + dwell
                        while time.monotonic() < end:
                            if m._stop.is_set():
                                m._abort("22.4 回放按停")
                            time.sleep(0.05)
            st.update({"active": False, "phase": "done", "finished": time.time(),
                       "reason": ""})
            self.msg = f"22.4 回放完成：{name}"
        except Exception as exc:  # noqa: BLE001
            st.update({"active": False, "phase": "aborted",
                       "reason": str(exc), "finished": time.time()})
            self.msg = f"22.4 回放中止：{exc}"

    # ---------------- 18.4 Kt 标定 ----------------
    def kt_points(self) -> dict:
        return {"ok": True, "points": gravity.KT_POINTS,
                "j5_points": gravity.KT_J5_POINTS,
                "kt": self.kt, "rows": self.kt_rows,
                "note": "J5 一组要等夹爪装回；挂重只在保持状态下加减，人不要站在 +x"}

    def kt_goto(self, q, preview: bool = False) -> dict:
        self._reject_if_parking()
        return self.move_joints(q, preview=preview, descend=False)

    def kt_sample(self, joints, load_kg: float = 0.0, label: str = "") -> dict:
        self._reject_if_parking()
        if not self.use_actual():
            raise MotionError("Kt 标定要连真机并已使能")
        if not getattr(self.bus, "startup_done", False):
            raise MotionError("还没使能")
        names = [str(n).upper() for n in (joints or [])]
        if not names:
            raise MotionError("缺 joints")
        # 18.4：每个点到位后零速保持 2 s 再取样
        time.sleep(2.0)
        q = self.motion.read_q()
        tgt = (self.motion.status or {}).get("target_q")
        tau = gravity.torques(self.robot, q, "flange", float(load_kg))
        cur = self._sample_currents(names)
        fs, lim, raw = {}, {}, {}
        for n in names:
            fs[n] = self.bus.current_full_scale_a(n)      # 0x53 原始满量程
            lim[n] = self.bus.current_limit_a(n)          # 0x59 × 0x53，A
            raw[n] = self.bus.current_raw_counts(n)       # (0x04, 0x59) 原始计数
        rows = []
        for n in names:
            i = cur.get(n)
            if i is None:
                raise MotionError(f"{n} 读不到电流")
            idx = int(n[1]) - 1
            err = None
            if tgt and len(tgt) == 6:
                err = round(abs(float(tgt[idx]) - float(q[idx])), 3)
            row = {"joint": n, "current": round(float(i), 5),
                   "tau": round(float(tau[idx]), 5),
                   "load_kg": float(load_kg), "label": label,
                   "q": [round(float(v), 3) for v in q],
                   "err_deg": err,
                   "full_scale_a": fs.get(n),
                   "limit_a": lim.get(n),
                   "raw_current": (raw.get(n) or (None, None))[0],
                   "raw_limit": (raw.get(n) or (None, None))[1]}
            self.kt_rows.append(row)
            rows.append(row)
        return {"ok": True, "rows": rows, "all_rows": self.kt_rows}

    def kt_fit(self, save: bool = True) -> dict:
        fit = gravity.fit_kt(self.kt_rows) if self.kt_rows else {}
        for name, rec in fit.items():
            rec["kt_date"] = time.strftime("%Y-%m-%d")
        if save and fit:
            data = dict(self.kt or {})
            data.update(fit)
            data["date"] = time.strftime("%Y-%m-%d %H:%M:%S")
            gravity.save_kt(data)
            self.kt = gravity.load_kt()
            self._sync_motion_params()
            self.refresh_config_version()
        yes = [n for n, r in fit.items()
               if r.get("r2") is not None and r["r2"] >= 0.95]
        return {"ok": True, "fit": fit, "saved": bool(save and fit),
                "r2_ok": yes, "capacities": self.capacities()}

    def kt_reset(self) -> dict:
        self.kt_rows = []
        return {"ok": True, "rows": []}

    # ---------------- 维护：只写限位/限流/限速，不动零位 ----------------
    def write_limits_all(self, j2_6a: bool = False) -> dict:
        """按配置把六颗的 EEPROM 限位/限流/限速写进去。

        52.1 第 2 条：金属臂没标定完时拒绝（以前不查门槛，会按旧零点写限位、
        J2 直接写 6 A；eeprom_limits_deg 是 null 时会在使能以后抛 TypeError，
        电机留在使能状态）。标定完以后照配置写；J2 限流要改，要用户先说“换”。
        """
        self._reject_if_parking()
        self._require_gate("/api/limits/write")
        if not self.bus or not self.motion:
            raise MotionError("还没连接")
        # 58.1 第 1 条：臂在保持时不能写限位（写限位要逐颗零扭矩使能，保持着的臂
        # 有一颗被切 0 A 就会松掉，J2、J3 会掉）。入口要求 startup_done 是假、
        # 六颗都**确认**失能（power() 回读是 0；读不到就拒，不当成失能）。
        if getattr(self.bus, "startup_done", False):
            raise MotionError("臂在保持（startup_done 是真）：先停机回搁架、全部失能再写限位")
        _still_on = []
        for _n in self.bus.order:
            try:
                _pw = self.bus.motors[_n].power()
            except Exception as exc:  # noqa: BLE001
                raise MotionError(
                    f"{_n} 电源状态读不到（{exc}）：判不了是不是失能，拒绝写限位。"
                    "先停机回搁架、全部失能再写") from exc
            if _pw != 0:
                _still_on.append(
                    _n + ("（电源仍使能）" if _pw == 1 else "（电源读不到）"))
        if _still_on:
            raise MotionError(
                "、".join(_still_on) + "：没有六颗都确认失能，"
                "不写限位（臂在保持时写限位会让一颗松掉）。"
                "先停机回搁架、全部失能再写")
        if self.config_stale:
            raise MotionError(self.config_stale_msg or "配置已变，请重新连接")
        if self.calib.active or self.motion.status.get("busy"):
            raise MotionError("校准/运动进行中，先停")
        if self.drag_active:
            raise MotionError("零扭矩拖动中，先锁定保持")
        self.pending = None
        self.preview = None
        # 54.2 第 4 条：J2 限流的同意检查挪到**写限位之前**（现在在写了一半的位置上才抛，
        # 下面已经零扭矩使能了一颗，它就留在使能状态）。
        if not j2_6a and "J2" in self.bus.cfg:
            c2 = self.bus.cfg["J2"]
            want = c2.required_current_limit_a
            if want is not None:
                # 55.2 第 6 条：回读不到也拒（原来 None 放行）
                now2 = self.bus.current_limit_readback.get("J2")
                if now2 is None:
                    raise MotionError(
                        f"J2 限流回读不到，判不了是不是要改成 {float(want):g} A：拒绝。"
                        "重新连接一次再试")
                if abs(now2 - float(want)) > 0.05:
                    raise MotionError(
                        f"J2 限流要改成 {float(want):g} A：先问用户；用户说“换”再勾上那一项重做")
        rows = []
        flipped: list[str] = []      # 这次才使能的，出错时要失能回去（54.2 第 4 条）
        try:
            rows = self._write_limits_loop(j2_6a, flipped)
        except Exception:
            # 54.2 第 4 条：任何异常都先把这次零扭矩使能的几颗失能，再抛
            for nm in flipped:
                try:
                    self.bus.motors[nm].disable()
                except Exception:  # noqa: BLE001
                    self._log_safety(f"写限位出错后 {nm} 失能失败")
            raise
        bad = [r["name"] for r in rows if not r["ok"]]
        self.msg = ("限位/限速已按配置写入并回读" if not bad
                    else "写限位回读不符：" + ", ".join(bad))
        return {"ok": not bad, "rows": rows, "msg": self.msg}

    def _write_limits_loop(self, j2_6a: bool, flipped: list[str]) -> list[dict]:
        """54.2 第 4 条拆出来的循环体（`write_limits_all` 负责同意检查和出错失能）。"""
        rows: list[dict] = []
        for name in self.bus.order:
            m = self.bus.motors[name]
            c = self.bus.cfg[name]
            # 58.1 第 1 条：入口已经确认六颗都失能；循环里再读一次，读不到（None）
            # 或又使能着就停下，把这次使能过的失能、报原文，不接着切电流模式
            _pw = m.power()
            if _pw != 0:
                raise MotionError(
                    f"{name} 电源状态 {'读不到' if _pw is None else _pw}："
                    "和入口确认不一致，停下不写；臂可能有人在保持，请先看实物")
            was_on = False
            if not was_on:
                state_changed = True
                try:
                    m.set_mode(MODE_CURRENT)
                    m.set_current_a(0.0)
                except Exception:  # noqa: BLE001
                    pass
                if not m.enable():
                    # 55.2 第 6 条：enable() 返回 False，这一颗可能其实已经使能——先失能再抛
                    _disable_checked(m, name)
                    raise MotionError(f"{name} 使能无应答")
                m.set_mode(MODE_CURRENT)
                m.set_current_a(0.0)
                time.sleep(0.15)
                flipped.append(name)
            lim_cfg = c.eeprom_limits_deg
            if not lim_cfg:
                # 54.2 第 4 条：出任何异常先把这一颗失能（原来抛在这里，刚使能的电机
                # 就留在使能状态）
                if not was_on:
                    try:
                        m.disable()
                    except Exception:  # noqa: BLE001
                        pass
                raise MotionError(f"{name} 的 EEPROM 限位还没写（配置里是空的）：先做 47.3")
            lo, hi = lim_cfg
            # 54.2 第 4 条：一次算两头（原来少传了上限那个参数，必抛 TypeError）
            lo_t, hi_t = limits_turns(name, lo, hi, sign=c.sign, offset=c.offset_deg)
            m.set_pos_limits_turns(lo_t, hi_t)
            if name == "J2" and not j2_6a and c.required_current_limit_a is not None:
                # 兜底：万一上面那一步被绕过，这里再问一次（不再往下写）
                lim_now = m.current_limit_a()
                if lim_now is None or abs(lim_now - float(c.required_current_limit_a)) > 0.05:
                    if not was_on:
                        try:
                            m.disable()
                        except Exception:  # noqa: BLE001
                            pass
                    raise MotionError(
                        f"J2 限流要改成 {c.required_current_limit_a:g} A：先问用户；"
                        "用户说“换”再勾上那一项重做")
            if c.required_current_limit_a is not None:
                m.set_current_limit_a(c.required_current_limit_a)
            m.set_speed_limit_out_deg_s(c.eeprom_speed_limit_out_deg_s)
            m.save()
            time.sleep(0.3)
            lim = m.pos_limits_turns()
            spd = m.speed_limit_rpm()
            cur = m.current_limit_a()
            if cur is not None and hasattr(self.bus, "current_limit_readback"):
                self.bus.current_limit_readback[name] = float(cur)
            ok = (lim is not None and abs(lim[0] - lo_t) < 0.01
                  and abs(lim[1] - hi_t) < 0.01
                  and spd is not None and abs(spd - 360.0) < 1.0)
            if c.required_current_limit_a is not None:
                ok = ok and cur is not None and abs(cur - c.required_current_limit_a) < 0.05
            rows.append({"name": name, "ok": bool(ok),
                         "limits_deg": [lo, hi],
                         "limits_readback": None if lim is None else
                         [round(lim[0] * 10.0, 1), round(lim[1] * 10.0, 1)],
                         "current_limit_a": None if cur is None else round(cur, 2),
                         "speed_limit_rpm": None if spd is None else round(spd, 1)})
            if was_on:
                pos = m.pos_turns()
                if pos is not None:
                    m.set_target_turns(pos)
                    m.set_mode(MODE_PROFILE_POSITION)
                    self.bus._write_profile(name, c.motion_speed_deg_s)
                    m.set_target_turns(pos)
            else:
                m.disable()
        return rows

    # ---------------- 清除报警锁存（不发运动/使能） ----------------
    def clear_errors(self, joint: str | None = None) -> dict:
        """A4：已经使能的关节只清报警，不切模式、不失能。

        读不到电源状态就重试；还读不到就不动这颗并报出来。
        只有确认了“电源 ≠ 1”或“模式 ≠ 6”才把 startup_done 置假。
        """
        self._reject_if_parking()
        if not self.bus:
            raise MotionError("还没连接")
        if self.calib.active or self.drag_active or self.motion.status.get("busy"):
            raise MotionError("校准/拖动/运动进行中，先停")
        names = [joint.upper()] if joint else list(self.bus.order)
        state_changed = False
        mode_bad: list[str] = []
        rows = []
        for name in names:
            if name not in self.bus.motors:
                raise MotionError(f"未知关节 {name}")
            m = self.bus.motors[name]
            row = {"name": name, "cleared": False, "before": None,
                   "before_text": None, "after": None, "after_text": None,
                   "pos_deg": None, "out_of_limit": None, "error": "",
                   "was_enabled": None, "mode_after": None}
            # 读电源状态：最多三次；读不到就完全不动这颗
            pw = None
            for _ in range(3):
                try:
                    pw = m.power(timeout=0.08, retries=1)
                except Exception:  # noqa: BLE001
                    pw = None
                if pw is not None:
                    break
                time.sleep(0.05)
            if pw is None:
                row["error"] = "读不到电源状态（0x2B），未对这颗粒动任何东西"
                rows.append(row)
                continue
            row["was_enabled"] = (pw == 1)
            before = None
            try:
                before = m.error(timeout=0.08, retries=1)
            except Exception:  # noqa: BLE001
                before = None
            row["before"] = None if before is None else f"0x{before:04X}"
            row["before_text"] = None if before is None else describe_error(before)
            # 27.2 第 5 条：失能的关节只发清报警指令，不使能（旧 A4 会先零扭矩使能再失能）
            if pw != 1:
                state_changed = True
                row["note"] = "这颗是失能状态：只清报警，不使能"
                try:
                    before = m.error(timeout=0.08, retries=1)
                except Exception:  # noqa: BLE001
                    before = None
                row["before"] = None if before is None else f"0x{before:04X}"
                row["before_text"] = None if before is None else describe_error(before)
            try:
                pp = m.pos_turns(timeout=0.1, retries=2)
                if pp is not None:
                    row["pos_deg"] = round(float(self.bus.cfg[name].out_deg(pp)), 2)
            except Exception:  # noqa: BLE001
                pass
            cleared = False
            try:
                cleared = bool(m.clear_error())
            except Exception:  # noqa: BLE001
                cleared = False
            time.sleep(0.12)
            after = None
            try:
                after = m.error(timeout=0.08, retries=1)
            except Exception:  # noqa: BLE001
                after = None
            row["cleared"] = cleared
            row["after"] = None if after is None else f"0x{after:04X}"
            row["after_text"] = None if after is None else describe_error(after)
            # 使能着的关节：A4 要求只清报警，不切模式、不失能；只核对模式
            if pw == 1:
                try:
                    row["mode_after"] = m.mode(timeout=0.08, retries=1)
                except Exception:  # noqa: BLE001
                    row["mode_after"] = None
                if row["mode_after"] not in (MODE_PROFILE_POSITION, None):
                    mode_bad.append(f"{name}(mode={row['mode_after']})")
            lo_s, hi_s = self.bus.cfg[name].safe_limits_deg
            if row["pos_deg"] is not None:
                row["out_of_limit"] = bool(row["pos_deg"] < lo_s - 0.5
                                           or row["pos_deg"] > hi_s + 0.5)
            rows.append(row)
        bad = [r["name"] for r in rows if r.get("error")
               or r["after"] not in (None, "0x0000")]
        out_bad = [r["name"] for r in rows if r.get("out_of_limit")]
        self.msg = ("报警锁存已清除；请先手查机械，再重新使能" if not bad
                    else "清除后仍有报警：" + ", ".join(bad))
        if out_bad:
            self.msg += "；但这些关节当前位置超出安全限位，先断电手动移回：" + ", ".join(out_bad)
        if state_changed:
            # 27.2 第 3/5 条：失能的关节只清报警、不使能；这一次上电不许再使能
            self.bus.startup_done = False
            self.pending = None
            self.preview = None
            lat = ({}
                   if not hasattr(self.bus, "latch_status") else self.bus.latch_status())
            if lat.get("disabled_latch"):
                self.msg += "；有电机是失能状态，本次上电已经失能过，不再使能：请拉空开断电后重上电"
            else:
                self.msg += "；有电机确认是失能状态，清报警没有使能它们（要走启动序列请确认臂已支撑）"
        elif mode_bad:
            self.bus.startup_done = False
            self.pending = None
            self.preview = None
            self.msg += "；确认有电机的模式不是 S 曲线位置模式：" + "，".join(mode_bad) \
                        + "（已置为未使能）"
        return {"ok": not bad and not out_bad, "rows": rows, "msg": self.msg}

    # ---------------- 26.1 AP-1：只写内存的 PID 调试 ----------------
    def write_pid_param(self, joint: str, cmd: int, value: float,
                        confirmed: bool = False) -> dict:
        """AP-1 用：写 PID 类参数（只进内存，不发 0x0D）。"""
        if not confirmed:
            raise MotionError("写电机 PID 参数要二次确认（只进内存，不存储）")
        if not self.bus or not isinstance(self.bus, JointBus):
            raise MotionError("只对真机开放")
        j = str(joint or "").upper()
        if j not in self.bus.motors:
            raise MotionError(f"未知关节 {j}")
        m = self.bus.motors[j]
        ok = m.write_pid_iq24(int(cmd), float(value))
        time.sleep(0.2)
        back = m.read_pid_iq24(int(cmd))
        if self.recorder:
            try:
                self.recorder.command(
                    "pid_write", f"{j} 0x{int(cmd):02X} 写 {float(value):g} 回读 {back}",
                    joint=j)
            except Exception:  # noqa: BLE001
                pass
        return {"ok": bool(ok and back is not None and abs(back - float(value)) < 5e-4),
                "joint": j, "cmd": int(cmd), "value": float(value), "readback": back}

    def read_pid_param(self, joint: str, cmd: int) -> dict:
        if not self.bus or not isinstance(self.bus, JointBus):
            raise MotionError("只对真机开放")
        j = str(joint or "J3").upper()
        m = self.bus.motors.get(j)
        if m is None:
            raise MotionError(f"未知关节 {j}")
        v = m.read_pid_iq24(int(cmd))
        return {"ok": v is not None, "joint": j, "cmd": int(cmd), "value": v}

    # ---------------- A8 / 21.5 只读环路参数 ----------------
    READONLY_PARAMS = [
        (0x19, "位置环P", 4), (0x1A, "位置环I", 4), (0x1B, "位置环D", 4),
        (0x17, "速度环P", 4), (0x18, "速度环I", 4),
        (0x79, "位置环滤波器开关", 1), (0x7B, "位置环滤波带宽", 4),
        (0x75, "速度环滤波器开关", 1), (0x77, "速度环滤波带宽", 4),
        (0x38, "位置环输出下限", 4), (0x39, "位置环输出上限", 4),
        (0x1C, "梯形最大速度", 4), (0x1D, "梯形加速度", 4), (0x1E, "梯形减速度", 4),
        (0x7F, "堵转能量", 4), (0x53, "电流满量程", 2), (0x59, "电流限流", 4),
        (0x5B, "速度限流", 4),
    ]

    def readonly_params(self) -> dict:
        """A8：只读环路参数，一个参数都不写。工具走执行器接口。"""
        if not self.bus:
            raise MotionError("还没连接")
        if not isinstance(self.bus, JointBus):
            # mock：给一组可核对的假值，让自检能在 mock 里跑通
            rows = {}
            for name in self.bus.order:
                rows[name] = {label: {"raw_hex": "（mock）", "int32": None,
                                      "iq24": None, "float": None}
                              for _cmd, label, _n in self.READONLY_PARAMS}
            return {"ok": True, "mock": True, "rows": rows,
                    "msg": "mock：只读工具走通（没有真机参数）"}
        if self.motion and self.motion.status.get("busy"):
            raise MotionError("正在运动，先按停再读参数（只读，但会占总线）")
        rows: dict[str, dict] = {}
        for name in self.bus.order:
            mid = self.bus.motors[name].mid
            row = {}
            for cmd, label, n in self.READONLY_PARAMS:
                d = None
                for nn in (n, 4, 2, 1):
                    if nn < n:
                        break
                    try:
                        d = self.bus.link.read(mid, cmd, nn, timeout=0.08, retries=2)
                    except Exception:  # noqa: BLE001
                        d = None
                    if d is not None:
                        break
                if d is None:
                    row[label] = {"raw_hex": None, "note": "无应答"}
                    continue
                item = {"raw_hex": d.hex()}
                if len(d) == 1:
                    item["byte"] = d[0]
                elif len(d) == 2:
                    item["int16"] = struct.unpack(">h", d)[0]
                elif len(d) >= 4:
                    raw = struct.unpack(">i", d[:4])[0]
                    item["int32"] = raw
                    item["iq24"] = round(raw / (2.0 ** 24), 6)
                    try:
                        fv = round(struct.unpack(">f", d[:4])[0], 6)
                    except Exception:  # noqa: BLE001
                        fv = None
                    # 68.1 第 4 条：NaN / inf 写成 None（JSON 发不出去、接口会 500）；raw_hex 照原样记
                    item["float"] = fv if (fv is not None and math.isfinite(fv)) else None
                row[label] = item
            rows[name] = row
        if self.recorder:
            try:
                self.recorder.command("readonly_params", "A8 只读环路参数（未写任何参数）")
            except Exception:  # noqa: BLE001
                pass
        return {"ok": True, "mock": False, "rows": rows}

    def readonly_timing(self, n: int = 500, confirmed: bool = False) -> dict:
        """A8 第 3 条：量 read_all(full=False) 和 set_targets_q 的耗时。"""
        if not confirmed:
            raise MotionError("量通信耗时会在保持状态下重写当前目标，要二次确认")
        if not self.bus:
            raise MotionError("还没连接")
        if self.motion and self.motion.status.get("busy"):
            raise MotionError("正在运动，先按停")
        n = max(20, min(int(n or 500), 2000))
        if isinstance(self.bus, MockJointBus):
            return {"ok": True, "mock": True,
                    "read_all": {"n": n, "median_ms": 0.05, "p99_ms": 0.1,
                                 "max_ms": 0.2, "retries": 0},
                    "set_targets_q": {"n": n, "median_ms": 0.05, "p99_ms": 0.1,
                                      "max_ms": 0.2}}
        def stats(vals):
            vals = sorted(vals)
            def p(q):
                i = min(len(vals) - 1, max(0, int(round(q * (len(vals) - 1)))))
                return round(vals[i] * 1000.0, 3)
            return {"n": len(vals), "median_ms": p(0.5), "p99_ms": p(0.99),
                    "max_ms": p(1.0)}
        t_before = self.bus.link.timeouts
        ra = []
        for _ in range(n):
            t0 = time.monotonic()
            self.bus.read_all(full=False)
            ra.append(time.monotonic() - t0)
        ra_retry = self.bus.link.timeouts - t_before
        st = []
        q = self.motion.read_q() if self.motion else [0.0] * len(self.bus.order)
        tg = {name: float(q[i]) for i, name in enumerate(self.bus.order)}
        for _ in range(n):
            t0 = time.monotonic()
            self.bus.set_targets_q(tg)
            st.append(time.monotonic() - t0)
        return {"ok": True, "mock": False, "read_all": {**stats(ra), "retries": ra_retry},
                "set_targets_q": stats(st)}

    # ---------------- 零扭矩拖动 / 手动测量 ----------------
    def drag_start(self, confirmed: bool = False) -> dict:
        self._require_gate("零扭矩拖动")
        self._reject_if_parking()
        if not confirmed:
            raise MotionError("零扭矩拖动要确认臂已扶住/支撑")
        if not self.bus or not self.motion:
            raise MotionError("还没连接")
        if self.mode == "mock":
            raise MotionError("模拟模式不能零扭矩拖动")
        if self.calib.active:
            raise MotionError("校准会话进行中")
        if not getattr(self.bus, "startup_done", False):
            raise MotionError("还没完成启动/使能，不能拖动")
        if self.motion.status.get("busy"):
            raise MotionError("正在运动，先停")
        if self.drag_active:
            return {"ok": True, "drag_active": True}
        self.pending = None
        self.preview = None
        for name in self.bus.order:
            m = self.bus.motors[name]
            try:
                m.set_mode(MODE_CURRENT)
                m.set_current_a(0.0)
            except Exception:  # noqa: BLE001
                pass
        time.sleep(0.1)
        bad = []
        for name in self.bus.order:
            m = self.bus.motors[name]
            md = m.mode()
            cur = m.current_a()
            if md is not None and md != MODE_CURRENT:
                bad.append(f"{name} 模式 {md}")
            if cur is not None and abs(cur) > 0.3:
                bad.append(f"{name} 电流 {cur:.2f} A")
        if bad:
            self.drag_stop()
            raise MotionError("切零扭矩失败：" + "；".join(bad))
        self.drag_active = True
        self.msg = "零扭矩拖动中（所有关节 0 A，臂会掉，扶住）"
        return {"ok": True, "drag_active": True, "msg": self.msg}

    def drag_stop(self) -> dict:
        if not self.bus:
            return {"ok": True, "drag_active": False}
        for name in self.bus.order:
            m = self.bus.motors[name]
            c = self.bus.cfg[name]
            try:
                pos = m.pos_turns()
                if pos is None:
                    continue
                m.set_target_turns(pos)
                m.set_mode(MODE_PROFILE_POSITION)
                self.bus._write_profile(name, c.motion_speed_deg_s)
                m.set_target_turns(pos)
            except Exception:  # noqa: BLE001
                pass
        self.drag_active = False
        self.pending = None
        self.preview = None
        bad = self.bus.verify_ready()
        if bad:
            # 再补发一次目标/模式；仍未恢复就要求重新使能
            for n, _why in bad:
                try:
                    mm = self.bus.motors[n]
                    cc = self.bus.cfg[n]
                    pp = mm.pos_turns()
                    if pp is not None:
                        mm.set_target_turns(pp)
                        mm.set_mode(MODE_PROFILE_POSITION)
                        self.bus._write_profile(n, cc.motion_speed_deg_s)
                        mm.set_target_turns(pp)
                except Exception:  # noqa: BLE001
                    pass
            time.sleep(0.1)
            bad = self.bus.verify_ready()
        if bad:
            self.bus.startup_done = False
            self.msg = ("已退出拖动，但这些关节没有恢复 S 曲线位置模式："
                        + "，".join(f"{n}({m})" for n, m in bad)
                        + "；已置为未使能，请点“重新使能（恢复 S 曲线）”")
            return {"ok": True, "drag_active": False, "warning": self.msg,
                    "bad_modes": [{"joint": n, "reason": m} for n, m in bad]}
        self.msg = "已切回位置保持"
        return {"ok": True, "drag_active": False, "msg": self.msg}

    def _write_measure_csv(self, rec: dict):
        import csv
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        new = not self._measure_path.exists()
        with self._measure_path.open("a", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            if new:
                w.writerow(["time", "preset", "x", "y", "z", "actual_x", "actual_y",
                            "actual_z", "err_mm", "q1..q6", "note"])
            w.writerow([rec["time"], rec["preset"],
                        f"{rec['tcp'][0]:.3f}", f"{rec['tcp'][1]:.3f}", f"{rec['tcp'][2]:.3f}",
                        "" if rec["actual"] is None else f"{rec['actual'][0]:.3f}",
                        "" if rec["actual"] is None else f"{rec['actual'][1]:.3f}",
                        "" if rec["actual"] is None else f"{rec['actual'][2]:.3f}",
                        "" if rec["err_mm"] is None else f"{rec['err_mm']:.3f}",
                        " ".join(f"{v:.3f}" for v in rec["q"]), rec.get("note", "")])

    def record_measurement(self, actual=None, note: str = "") -> dict:
        if not self.motion or not self.connected:
            raise MotionError("还没连接")
        if self.motion.status.get("busy"):
            raise MotionError("正在运动，等停稳再记录")
        q = self.motion.read_q()
        tcp = self.robot.tcp(q, self.tcp_preset, self.yaw_deg)[:3, 3]
        actual_v = None
        if actual is not None:
            try:
                actual_v = [float(actual[0]), float(actual[1]), float(actual[2])]
            except Exception as exc:  # noqa: BLE001
                raise MotionError(f"实际坐标不合法：{exc}") from exc
        err = None
        if actual_v is not None:
            err = float(sum((float(tcp[i]) - actual_v[i]) ** 2 for i in range(3)) ** 0.5)
        rec = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "preset": self.tcp_preset,
            "q": [round(float(v), 4) for v in q],
            "tcp": [round(float(v), 3) for v in tcp],
            "actual": None if actual_v is None else [round(v, 3) for v in actual_v],
            "err_mm": None if err is None else round(err, 3),
            "note": note,
            "drag": bool(self.drag_active),
        }
        self.measurements.append(rec)
        if len(self.measurements) > 200:
            self.measurements = self.measurements[-200:]
        self._write_measure_csv(rec)
        self.msg = f"记录点 #{len(self.measurements)}：{rec['tcp']} mm"
        return {"ok": True, "record": rec, "measurements": self.measurements[-20:]}

    def clear_measurements(self) -> dict:
        self.measurements = []
        self.msg = "测量记录已清空（CSV 保留）"
        return {"ok": True, "measurements": []}

    def reach_tcp(self, target, axis=(0, 0, -1), free_yaw: bool = True) -> dict:
        """拖动时的快速可达性检查：0.25 s 预算，不做路径规划、不发命令。"""
        if not target or len(target) != 3:
            raise MotionError("target 需要 3 个数")
        t = [float(target[0]), float(target[1]), float(target[2])]
        rz = t[2]
        r = (t[0] ** 2 + t[1] ** 2) ** 0.5
        if rz < 20.0:
            return {"ok": True, "reachable": False, "target": t, "reason": "z < 20 mm（围栏/桌面）",
                    "pos_err_mm": None, "axis_err_deg": None}
        if rz < 200.0 and r < 90.0:
            return {"ok": True, "reachable": False, "target": t, "reason": "底座禁区 r<90 且 z<200",
                    "pos_err_mm": None, "axis_err_deg": None}
        if r > 480.0 or rz > 620.0:
            return {"ok": True, "reachable": False, "target": t, "reason": "超出粗略可达范围（r>480 或 z>620）",
                    "pos_err_mm": None, "axis_err_deg": None}
        q0 = self.planning_motion().read_q()
        try:
            res = self.robot.ik(t, axis, None if free_yaw else self.yaw_deg, q0,
                                self.tcp_preset, (self.limits[0], self.limits[1]),
                                max_iters=45, time_budget_s=0.25)
            return {"ok": True, "reachable": bool(res.ok), "target": t,
                    "pos_err_mm": round(float(res.pos_err_mm), 2),
                    "axis_err_deg": round(float(res.axis_err_deg), 2),
                    "q": [round(float(v), 2) for v in res.q_deg]}
        except Exception as exc:  # noqa: BLE001
            return {"ok": True, "reachable": False, "target": t, "reason": str(exc),
                    "pos_err_mm": None, "axis_err_deg": None}

    def reach(self, step: float = 20.0) -> dict:
        pts = []
        for x in range(-200, 601, max(5, int(step))):
            for y in range(-400, 401, max(5, int(step))):
                try:
                    res = self.robot.ik([x, y, 20.0], (0, 0, -1), 0.0,
                                        [0, 0, 0, 0, 0, 0], "probe", self.limits,
                                        structured_seeds=False, max_iters=60)
                    ok = res.ok and self.fence.check(res.q_deg, "probe", 0.0,
                                                     False, self.limits).ok
                except Exception:  # noqa: BLE001
                    ok = False
                pts.append([x, y, 1 if ok else 0])
        return {"ok": True, "step": step, "z": 20.0, "points": pts}

    # ---------------- 主循环 ----------------
    def start_watchdog(self):
        self._watch_stop.clear()
        self._watch_thread = threading.Thread(target=self._watchdog, daemon=True)
        self._watch_thread.start()


def _parked_q_list(park: dict | None) -> list[float] | None:
    """52.2 第 7 条：park.json 里“手放”的六个读数。

    正常是 ``{"q": [...], "source": "手放（47.3 第 5 条 a）"}``；第一版写头的时候存成了
    ``{"list": [...]}``（52.2 第 9 条），清空时也要认出来。
    """
    pq = (park or {}).get("parked_q")
    if isinstance(pq, dict):
        for k in ("q", "list"):
            if isinstance(pq.get(k), (list, tuple)) and len(pq[k]) == 6:
                return [float(v) for v in pq[k]]
        return None
    if isinstance(pq, (list, tuple)) and len(pq) == 6:
        return [float(v) for v in pq]
    return None


def brief_segments(segs):
    return [{k: s.get(k) for k in ("label", "q_from", "q_target", "descend", "T",
                                   "fence", "near_limit", "ik")}
            for s in segs]


def preview_payload(seg, robot, fence, preset, yaw):
    q = seg["q_target"]
    return {
        "segments": brief_segments([seg]),
        "scene": fence.scene(q, preset, yaw),
        "q": q,
        "tcp": robot.tcp(q, preset, yaw)[:3, 3].tolist(),
        "fence": seg["fence"],
        "ik": seg.get("ik"),
        "target": None,
        "yaw": yaw,
        "near_limit": seg.get("near_limit", []),
    }


EXEC: Executor | None = None


class Handler(BaseHTTPRequestHandler):
    server_version = "ArmExecutor/1.0"
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass

    # ---------------- 响应 ----------------
    def _cors(self):
        # 20.9.5：只回显执行器自己的地址，不再用 *。
        port = int(getattr(self.server, "server_port", 0) or 8770)
        origin = self.headers.get("Origin") or ""
        allowed = {f"http://127.0.0.1:{port}", f"http://localhost:{port}",
                   f"http://[::1]:{port}"}
        if origin and origin in allowed:
            self.send_header("Access-Control-Allow-Origin", origin)
            self.send_header("Vary", "Origin")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _json(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        raw = self.rfile.read(n)
        try:
            return json.loads(raw.decode("utf-8"))
        except Exception:  # noqa: BLE001
            return {}

    def _static(self, path: str):
        if not EXEC.serve_web:
            return self._json(404, {"ok": False, "error": "web server disabled"})
        rel = path.lstrip("/") or "index.html"
        base = EXEC.web_dir.resolve()
        fp = (base / rel).resolve()
        if not str(fp).startswith(str(base)) or not fp.is_file():
            return self._json(404, {"ok": False, "error": "not found"})
        data = fp.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", MIME.get(fp.suffix, "application/octet-stream"))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _events(self):
        qs = parse_qs(urlparse(self.path).query)
        client_id = (qs.get("client_id") or [""])[0]
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self._cors()
        self.end_headers()
        period = 1.0 / EXEC.push_hz
        try:
            while True:
                data = json.dumps(EXEC.state(), ensure_ascii=False, allow_nan=False)
                self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                self.wfile.flush()
                EXEC.touch(client_id)
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return
        except Exception:  # noqa: BLE001
            traceback.print_exc()
            return

    # ---------------- GET ----------------
    def do_GET(self):
        p = urlparse(self.path).path
        try:
            if p == "/api/state":
                qs = parse_qs(urlparse(self.path).query)
                cid = (qs.get("client_id") or [""])[0]
                EXEC.touch(cid)
                return self._json(200, EXEC.state())
            if p == "/api/events":
                return self._events()
            if p == "/api/config":
                return self._json(200, {"ok": True, **EXEC.config_payload()})
            if p == "/api/session":
                return self._json(200, {"ok": True,
                                        "session": (EXEC.session.id if EXEC.session else None),
                                        "dir": (str(EXEC.session.dir) if EXEC.session else None),
                                        "meta": (EXEC.session.meta if EXEC.session else None)})
            if p == "/api/debug/page_state":
                return self._json(200, EXEC.load_web_state())
            if p == "/api/kt/points":
                return self._json(200, EXEC.kt_points())
            if p == "/api/ping":
                return self._json(200, {"ok": True, "t": time.time()})
            if p == "/api/mock/faults":
                if not isinstance(EXEC.bus, MockJointBus):
                    raise MotionError("仅 mock 模式可用")
                return self._json(200, {"ok": True, **EXEC.bus.mock_faults()})
            if p == "/api/trace/status":
                return self._json(200, {"ok": True,
                                        "trace": (EXEC.trace.status() if EXEC.trace else None)})
            if p == "/api/sweep/status":
                return self._json(200, EXEC.sweep_status())
            if p == "/api/program/list":
                return self._json(200, EXEC.program_list())
            return self._static(p)
        except Exception as exc:  # noqa: BLE001
            return self._json(500, {"ok": False, "error": str(exc)})

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.send_header("Content-Length", "0")
        self.end_headers()

    # ---------------- POST ----------------
    def do_POST(self):
        p = urlparse(self.path).path
        body = self._body()
        try:
            # 控制权 / 心跳
            if p == "/api/acquire":
                r = EXEC.acquire(str(body.get("client_id") or ""),
                                 str(body.get("config_version") or ""),
                                 str(body.get("token") or ""))
                return self._json(200, {"ok": True, **r})
            if p == "/api/force_continue":
                EXEC.require_control(body)
                # 52.1 第 5 条：不接受 "all"（网页让用户逐项勾选哪一条）
                return self._json(200, EXEC.force_continue_ok(
                    body.get("keys"), str(body.get("note") or "")))
            if p == "/api/ecb/takeover":
                # 52.1 第 6 条：要控制方的 token
                EXEC.require_control(body)
                return self._json(200, EXEC.ecb_takeover(
                    bool(body.get("confirmed", False)),
                    bool(body.get("force", False))))
            if p == "/api/takeover":
                return self._json(200, {
                    "ok": True,
                    **EXEC.takeover(str(body.get("client_id") or ""),
                                    str(body.get("config_version") or ""),
                                    bool(body.get("confirmed", False)))})
            if p == "/api/heartbeat":
                r = EXEC.heartbeat(str(body.get("token") or ""))
                return self._json(200, r)
            if p == "/api/release":
                return self._json(200, EXEC.release(str(body.get("token") or "")))
            if p == "/api/yield":
                # 58.2 第 1 条：只查看——交出控制权，不停任何东西（忙的时候拒）
                return self._json(200, {"ok": True, **EXEC.yield_control(str(body.get("token") or ""))})
            if p == "/api/park/read_q":
                # 58.2 第 2 条同类：现读一次位置（只读，不要控制权）
                return self._json(200, EXEC.park_read_q_now())
            if p == "/api/park/verify_off":
                # 58.2 第 2 条：断电前现读六颗电源（只读，不写电机）
                # 68.1 第 2 条：去掉 require_control（只读；G1 收尾拿不回控制权时也要能现读）
                return self._json(200, EXEC.park_verify_off())
            if p == "/api/hb_pause":
                # 52.1 第 6 条：要控制方的 token；按 id 开始/结束，最多 5 s
                EXEC.require_token(body)
                on = bool(body.get("on", True))
                pid = str(body.get("id") or "")
                r = EXEC.hb_pause_begin(pid) if on else EXEC.hb_pause_end(pid)
                return self._json(200, {"ok": True, **r})
            if p == "/api/stop":
                # 停是安全动作：不要求控制权，任何客户端都能停
                return self._json(200, EXEC.stop_all(
                    "用户按停", source=body.get("source")))
            if p == "/api/test/write_profile":
                EXEC.require_control(body)
                EXEC._require_gate("/api/test/write_profile")   # 54.2 第 13 条
                nd = body.get("negative_decel")
                return self._json(200, EXEC.test_write_profile(
                    body.get("q"), None if nd is None else bool(nd)))
            if p == "/api/test/read_params":
                EXEC.require_control(body)
                return self._json(200, EXEC.test_read_params(
                    body.get("joints"), body.get("cmds")))
            if p == "/api/test/write_targets":
                EXEC.require_control(body)
                EXEC._require_gate("/api/test/write_targets")   # 54.2 第 13 条
                return self._json(200, EXEC.test_write_targets(body.get("q")))
            if p == "/api/test/skip_resend":
                EXEC.require_control(body)
                return self._json(200, EXEC.test_skip_resend(bool(body.get("on", True))))
            if p == "/api/test/poll_hold":
                EXEC.require_control(body)
                return self._json(200, EXEC.test_poll_hold(bool(body.get("on", True))))
            if p == "/api/test/cvp_crosscheck":
                EXEC.require_control(body)
                return self._json(200, EXEC.test_cvp_crosscheck(
                    int(body.get("n") or 50), body.get("joints") or ("J2", "J3")))
            if p == "/api/test/read_profiles":
                EXEC.require_control(body)
                return self._json(200, EXEC.test_read_profiles())
            if p == "/api/mark":
                # 29.3 用户标记：安全动作，不要求控制权（任何客户端都能标记）
                return self._json(200, EXEC.mark(
                    str(body.get("text") or ""), str(body.get("kind") or "其他")))
            if p == "/api/trace/start":
                EXEC.require_control(body)
                try:
                    hz = float(body.get("hz") or EXEC.trace_hz)
                    sec = float(body.get("seconds") or EXEC.trace_seconds)
                except (TypeError, ValueError) as exc:
                    raise MotionError(f"hz/seconds 不是数字：{exc}")
                return self._json(200, {"ok": True,
                                        "trace": EXEC.start_trace(
                                            hz, sec, body.get("joints"),
                                            float(body.get("status_hz") or 5.0),
                                            bool(body.get("light")),
                                            str(body.get("mode") or ""))})
            if p == "/api/trace/stop":
                EXEC.require_control(body)
                return self._json(200, {"ok": True, "trace": EXEC.stop_trace()})
            if p == "/api/mock/fault":
                # 20.0：仅 mock 的故障注入开关
                if not isinstance(EXEC.bus, MockJointBus):
                    raise MotionError("仅 mock 模式可用")
                EXEC.require_control(body)
                if body.get("clear"):
                    EXEC.bus.clear_faults()
                else:
                    EXEC.bus.set_faults(
                        silent=body.get("silent"),
                        drop=body.get("drop"),
                        delay=body.get("delay"),
                        error_bits=body.get("error_bits"),
                        limits=body.get("limits"),
                        mode=body.get("mode"),
                        currents=body.get("currents"))
                return self._json(200, {"ok": True, **EXEC.bus.mock_faults()})
            if p == "/api/debug/page_state":
                # 调试快照：不要求控制权，任何页面（包括只读）都可写；只写最新一份
                return self._json(200, EXEC.save_web_state(body))
            if p == "/api/reach_tcp":
                return self._json(200, EXEC.reach_tcp(
                    body.get("target"), body.get("axis", (0, 0, -1)),
                    bool(body.get("free_yaw", True))))
            if p == "/api/clear_errors":
                EXEC.require_control(body)
                EXEC._require_gate("/api/clear_errors")         # 54.2 第 13 条
                return self._json(200, EXEC.clear_errors(body.get("joint")))
            if p == "/api/ap1/pid_read":
                EXEC.require_control(body)
                return self._json(200, EXEC.read_pid_param(
                    str(body.get("joint") or "J3"), int(body.get("cmd") or 0x18)))
            if p == "/api/ap1/pid":
                EXEC.require_control(body)
                EXEC._require_gate("/api/ap1/pid")              # 54.2 第 13 条
                return self._json(200, EXEC.write_pid_param(
                    str(body.get("joint") or "J3"), int(body.get("cmd") or 0x11),
                    float(body.get("value", 0.0001)), bool(body.get("confirmed"))))
            if p == "/api/readonly/params":
                EXEC.require_control(body)
                return self._json(200, EXEC.readonly_params())
            if p == "/api/readonly/timing":
                EXEC.require_control(body)
                EXEC._require_gate("/api/readonly/timing")      # 54.2 第 13 条
                return self._json(200, EXEC.readonly_timing(
                    int(body.get("n") or 500), bool(body.get("confirmed"))))
            if p == "/api/hold_failure/disable_joint":
                EXEC.require_control(body)
                return self._json(200, EXEC.hold_disable_joint(
                    str(body.get("joint") or ""), bool(body.get("confirmed"))))
            if p == "/api/hold_failure/clear":
                EXEC.require_control(body)
                # 61.2 第 1 条：只在标定模式里能用；正常模式照旧走 recover/强制继续。
                if not calibration.metal() or not EXEC.calib59.active():
                    raise MotionError("“继续保持”只在标定模式里能用；正常模式请用恢复/强制继续")
                return self._json(200, EXEC.hold_failure_clear_by_read())
            if p == "/api/limits/write":
                EXEC.require_control(body)
                if not body.get("confirmed"):
                    raise MotionError("写限位要二次确认")
                # 59.3 第 7 步：老接口也照新前提——臂在搁架上、startup_done 是假。
                if calibration.metal():
                    if not body.get("on_shelf"):
                        raise MotionError("写限位要先点“臂在搁架上”（59.3 第 7 步）")
                    if EXEC.bus is None or getattr(EXEC.bus, "startup_done", False):
                        raise MotionError("写限位要在全部失能、臂放在搁架上以后（startup_done 要是假）")
                return self._json(200, EXEC.write_limits_all(
                    bool(body.get("j2_6a", False))))
            if p == "/api/drag/start":
                EXEC.require_control(body)
                return self._json(200, EXEC.drag_start(bool(body.get("confirmed"))))
            if p == "/api/drag/stop":
                EXEC.require_control(body)
                EXEC._require_gate("/api/drag/stop")            # 54.2 第 13 条
                return self._json(200, EXEC.drag_stop())
            if p == "/api/measure/record":
                EXEC.require_control(body)
                return self._json(200, EXEC.record_measurement(
                    body.get("actual"), str(body.get("note") or "")))
            if p == "/api/measure/clear":
                EXEC.require_control(body)
                return self._json(200, EXEC.clear_measurements())
            if p == "/api/measure":
                return self._json(200, {"ok": True, "measurements": EXEC.measurements[-50:],
                                        "preset": EXEC.tcp_preset})
            # ---- 16.3 校准会话（只认控制权，不比对配置版本：校准本身会改配置） ----
            if p in ("/api/calib/set_zero", "/api/calib/jog", "/api/calib/confirm_sign",
                     "/api/calib/return"):
                # 52.1 第 2 条：16.3 的旧校准流程（set_zero / jog / confirm_sign）
                # 在金属臂下整个关掉，API 拒绝（网页也不显示那几个按钮）
                if calibration.metal():
                    raise MotionError(
                        "金属臂不用 16.3 的旧校准流程（设零/点动/方向符合）："
                        "请走标定页第 0–9 步（59 标定）")
                EXEC.require_token(body)
            if p == "/api/calib/prepare":
                EXEC.require_token(body)
                # 54.2 第 13 条：16.3 的 prepare 在金属臂下也要拒（它会切模式、零扭矩使能
                # 一颗，但走的是旧流程；47.3 用自己的 /api/calib/m47/prepare）
                if calibration.metal():
                    raise MotionError(
                        "金属臂不用 16.3 的 /api/calib/prepare："
                        "请走标定页第 0–9 步（/api/calib/m59/*）")
                EXEC._calib_active = True      # 准备期间先停掉普通轮询，别跟它抢 ECB
                try:
                    r = EXEC.calib.prepare(str(body.get("joint") or ""),
                                           bool(body.get("confirmed_supported")))
                except Exception:
                    EXEC._calib_active = False
                    raise
                return self._json(200, {"ok": True, "calib": r})
            if p == "/api/calib/set_zero":
                EXEC.require_token(body)
                r = EXEC.calib.set_zero(str(body.get("joint") or ""))
                return self._json(200, {"ok": True, "calib": r})
            if p == "/api/calib/jog":
                EXEC.require_token(body)
                r = EXEC.calib.jog(float(body.get("delta", 5.0)))
                return self._json(200, {"ok": True, "calib": r})
            if p == "/api/calib/confirm_sign":
                EXEC.require_token(body)
                r = EXEC.calib.confirm_sign(int(body.get("sign", 1)))
                return self._json(200, {"ok": True, "calib": r})
            if p == "/api/calib/return":
                EXEC.require_token(body)
                r = EXEC.calib.return_zero()
                return self._json(200, {"ok": True, "calib": r})
            if p == "/api/calib/abort":
                EXEC.require_token(body)
                r = EXEC.calib.abort(reason=str(body.get("reason") or "用户中止校准"))
                return self._json(200, {"ok": True, "calib": r})
            # ---- 59 金属臂标定模式（新标定页） ----
            if p == "/api/calib/m59/start":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_start")
                return self._json(200, EXEC.calib59.start(
                    bool(body.get("j2_6a")), bool(body.get("restart"))))
            if p == "/api/calib/m59/enable":
                EXEC.require_token(body)
                return self._json(200, EXEC.enable_calib59(
                    bool(body.get("confirmed_supported")),
                    bool(body.get("power_cycle_confirmed"))))
            if p == "/api/calib/m59/jog":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_jog")
                return self._json(200, EXEC.calib59.jog(
                    str(body.get("joint") or ""),
                    None if body.get("delta") is None else float(body.get("delta")),
                    None if body.get("target") is None else float(body.get("target"))))
            if p == "/api/calib/m59/zero":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_zero")
                return self._json(200, EXEC.calib59.record_zero(
                    str(body.get("joint") or ""),
                    bool(body.get("clear_measured"))))
            if p == "/api/calib/m59/sign":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_sign")
                return self._json(200, EXEC.calib59.set_sign(
                    str(body.get("joint") or ""), int(body.get("sign", 0)),
                    str(body.get("note") or ""),
                    bool(body.get("clear_measured"))))
            if p == "/api/calib/m59/signs_ok":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_signs_ok")
                return self._json(200, EXEC.calib59.confirm_signs())
            if p == "/api/calib/m59/measure":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_measure")
                return self._json(200, EXEC.calib59.measure(
                    str(body.get("joint") or "")))
            if p == "/api/calib/m59/results":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_results")
                return self._json(200, EXEC.calib59.save_results(
                    body.get("measurements"), body.get("limits")))
            if p == "/api/calib/m59/write_limits":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_write_limits")
                return self._json(200, EXEC.calib59.write_limits(
                    bool(body.get("on_shelf")),
                    None if body.get("j2_6a") is None else bool(body.get("j2_6a"))))
            if p == "/api/calib/m59/park_read":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_park_read")
                return self._json(200, EXEC.calib59.park_read(
                    bool(body.get("force"))))
            if p == "/api/calib/m59/check_zero":
                EXEC.require_token(body)
                EXEC._mark_operation("calib59_check_zero")
                return self._json(200, EXEC.calib59.check_zero(
                    bool(body.get("power_cycle_confirmed"))))
            if p == "/api/disconnect":
                # G2 断电后让执行器松手（它会在 ECB 没应答时一直重试读）
                EXEC.require_control(body)
                if EXEC.is_busy():
                    raise MotionError("正在运动/停机流程/预演，先按停再断开")
                EXEC.disconnect()
                return self._json(200, {"ok": True, "msg": "已断开真机"})
            if p == "/api/connect":
                EXEC.require_control(body)
                if EXEC.is_busy():
                    raise MotionError("正在运动/停机流程/预演，先按停再重连")
                if EXEC.drag_active:
                    raise MotionError("零扭矩拖动中，先锁定保持")
                # 61.1 第 5 条：标定模式里臂还在使能保持时不能重连（总线关掉、电机
                # 还在保持，startup_done 变假，保持守护和点动都停了）。
                if (calibration.metal() and getattr(EXEC, "calib59", None) is not None
                        and EXEC.calib59.active()
                        and getattr(EXEC.bus, "startup_done", False)):
                    raise MotionError(
                        "臂还在使能保持里，先扶住臂点“全部失能”，再重新连接")
                r = EXEC.connect(body.get("mode", "mock"),
                                 body.get("ip") or EXEC.ecb_ip,
                                 int(body.get("port") or EXEC.ecb_port))
                return self._json(200, r)
            if p == "/api/enable":
                EXEC.require_control(body)
                if not EXEC.bus:
                    raise MotionError("还没连接")
                if EXEC.config_stale:
                    raise MotionError(EXEC.config_stale_msg or "配置已变，请重新连接")
                if EXEC.is_busy():
                    raise MotionError("正在运动/停机流程/预演，先按停")
                if EXEC.drag_active:
                    raise MotionError("零扭矩拖动中，先锁定保持")
                # 47.1 第 2 条 e：金属臂六颗没标定完（sign/零点/EEPROM 限位）不进保持、不做启动序列
                gate = EXEC.calibration_gate()
                if not gate["done"]:
                    raise MotionError(
                        gate["text"] + "；只开放标定页（第 0–9 步）。"
                        "先做完 59 标定再使能")
                # 52.3 第 3 条：不再按 park_stop 标记自动给 allow_restart——
                # 六颗都失能（含正常停机）就走完整启动序列；中途中止、还带着
                # park_stop 标记的，enable_all 自己会拒绝并提示“全部失能/断电”。
                rep = EXEC._enable_all_logged(
                    bool(body.get("confirmed_supported")),
                    bool(body.get("power_cycle_confirmed")),
                    # 55.2 第 4 条：只有正常停机走完（park_result == "parked"）才可以不断电再使能；
                    # 停机中途中止、disable_failed、失能那一段按了停、就地失能都要断电。
                    allow_restart=bool((EXEC.bus.latch_status() or {}).get("park_stop")
                                       and (EXEC.park_step or {}).get("park_result") == "parked"))
                # 35.2 第 4 条：启动前只读到的 0x1C/0x1D/0x1E 记进会话
                # 35.2 第 4 条：启动前只读到的 0x1C/0x1D/0x1E 记进会话
                try:
                    pb = (rep or {}).get("profile_before") or {}
                    if pb and EXEC.recorder:
                        for n, row in pb.items():
                            EXEC.recorder.command(
                                "profile_readback_before",
                                " ".join(f"{k}={None if v is None else v['raw_hex']}"
                                         for k, v in row.items()), joint=n)
                except Exception:  # noqa: BLE001
                    pass
                EXEC.pending = None
                EXEC.preview = None
                EXEC._mark_operation("enable")
                EXEC._on_shelf = True
                EXEC.msg = "已使能（J6→J1），S 曲线模式就绪"
                check = {"has_parked": False, "ok": None}
                try:
                    q_now = EXEC.motion.read_q()
                    check = EXEC._park_check(q_now)
                    if check.get("has_parked") and check.get("ok") is False:
                        EXEC.park_block = {"max_diff_deg": check.get("max_diff_deg"),
                                           "diffs": check.get("diffs"),
                                           "reason": check.get("reason", ""),
                                           "ts": check.get("ts")}
                        if check.get("reason"):
                            EXEC.msg = (str(check["reason"])
                                        + "。已拒绝一切运动；看过实物后点“已确认”解除。")
                        else:
                            EXEC.msg = (f"启停比对不过：和 parked_q 差 "
                                        f"{check.get('max_diff_deg')}°（{check.get('diffs')}）。"
                                        "已拒绝一切运动；看过实物后点“已确认”解除。")
                    elif check.get("has_parked") and check.get("ok"):
                        EXEC.park_block = None
                        EXEC.msg = ("臂在停机姿态（搁架上）。先点“抬回预停机点”离开搁架，"
                                    "再回零或做别的。")
                except Exception as exc:  # noqa: BLE001
                    # 55.2 第 10 条：读不到姿态 = 启动比对做不了 = 拦（原来只写一句话）
                    EXEC.park_block = {"max_diff_deg": None, "diffs": None,
                                       "reason": f"读不到当前姿态，启动比对做不了（{exc}）",
                                       "ts": time.strftime("%Y-%m-%dT%H:%M:%S")}
                    EXEC.msg = (str(EXEC.park_block["reason"])
                                + "。已拒绝一切运动；看过实物后点“已确认”解除。")
                return self._json(200, {"ok": True, "report": rep, "msg": EXEC.msg,
                                        "park_check": check})
            if p == "/api/ik_all":
                b = body
                return self._json(200, EXEC.ik_all(
                    b.get("target"), b.get("axis", (0, 0, -1)),
                    b.get("yaw"), b.get("preset"),
                    bool(b.get("free_yaw", False))))
            if p == "/api/plan_click":
                EXEC.require_control(body)
                return self._json(200, EXEC.plan_click(
                    float(body["x"]), float(body["y"]),
                    float(body.get("z", 20.0)), body.get("yaw")))
            if p == "/api/click":
                EXEC.require_control(body)
                return self._json(200, EXEC.click(
                    float(body["x"]), float(body["y"]),
                    float(body.get("z", 20.0)), body.get("yaw")))
            if p == "/api/execute":
                EXEC.require_control(body)
                return self._json(200, EXEC.execute(body.get("preview")))
            if p == "/api/jog":
                EXEC.require_control(body)
                sp = body.get("speed_deg_s")
                return self._json(200, EXEC.jog(
                    body["joint"], float(body.get("delta", 1.0)),
                    bool(body.get("preview", False)),
                    speed_deg_s=(None if sp is None else float(sp)),
                    single_target=bool(body.get("single_target", False))))
            if p == "/api/home":
                EXEC.require_control(body)
                return self._json(200, EXEC.home(bool(body.get("preview", False))))
            if p == "/api/move_joints":
                EXEC.require_control(body)
                _sas = body.get("stop_after_s")
                return self._json(200, EXEC.move_joints(
                    body["q"], bool(body.get("preview", False)),
                    bool(body.get("descend", False)),
                    None if _sas is None else float(_sas)))
            if p == "/api/move_tcp":
                EXEC.require_control(body)
                return self._json(200, EXEC.move_tcp(
                    body["target"], body.get("axis", (0, 0, -1)),
                    body.get("yaw"), bool(body.get("preview", False)),
                    bool(body.get("descend", False)), body.get("preset"),
                    bool(body.get("free_yaw", False))))
            if p == "/api/move_through":
                EXEC.require_control(body)
                return self._json(200, EXEC.move_through(
                    body["waypoints"], body.get("descend_flags"),
                    body.get("labels"), bool(body.get("preview", False))))
            if p == "/api/disable_all":
                EXEC.require_control(body)
                if not EXEC.bus:
                    raise MotionError("还没连接")
                if EXEC.park_active or (EXEC._park_thread and EXEC._park_thread.is_alive()):
                    raise MotionError("停机流程正在跑：先按停，它会停在保持")
                if EXEC.motion and EXEC.motion.status.get("busy"):
                    raise MotionError("运动/预演中不能全部失能；先按停")
                if EXEC.drag_active:
                    raise MotionError("零扭矩拖动中，先锁定保持")
                if not body.get("confirmed"):
                    raise MotionError("全部失能要二次确认")
                # 60.1 第 14 条：标定线程先停，别把松掉的关节当成“碰到了”。
                if getattr(EXEC, "calib59", None) is not None and EXEC.calib59.active():
                    EXEC.calib59.stop_for_disable()
                ok = EXEC.bus.disable_all(True, body.get("reason", "user"))
                EXEC._mark_operation("disable_all")
                EXEC.pending = None
                EXEC.preview = None
                EXEC.msg = "已全部失能"
                return self._json(200, {"ok": bool(ok)})
            if p == "/api/end_effector":
                EXEC.require_control(body)
                if EXEC.motion and EXEC.motion.status.get("busy"):
                    raise MotionError("运动/预演中不能换末端配置")
                return self._json(200, EXEC.set_end_effector(
                    str(body.get("end_effector") or ""), body.get("payload_kg")))
            if p == "/api/park/teach":
                EXEC.require_control(body)
                return self._json(200, EXEC.teach_park())
            if p == "/api/park":
                EXEC.require_control(body)
                return self._json(200, EXEC.park(
                    bool(body.get("preview", False)), body.get("prereq")))
            if p == "/api/park/ack":
                EXEC.require_control(body)
                return self._json(200, EXEC.park_ack())
            if p == "/api/park/unpark":
                EXEC.require_control(body)
                return self._json(200, EXEC.unpark(
                    bool(body.get("preview", False)), bool(body.get("confirmed"))))
            if p == "/api/recover":
                EXEC.require_control(body)
                return self._json(200, EXEC.recover())
            if p == "/api/park/drop":
                EXEC.require_control(body)
                return self._json(200, EXEC.park_drop(bool(body.get("confirmed"))))
            if p == "/api/park/support":
                EXEC.require_control(body)
                return self._json(200, EXEC.support_park(bool(body.get("confirmed"))))
            if p == "/api/debug/page_state":
                return self._json(200, EXEC.load_web_state())
            if p == "/api/sweep/plan":
                return self._json(200, {"ok": True,
                                        "plan": EXEC.sweep_plan(body.get("joint"))})
            if p == "/api/sweep/start":
                EXEC.require_control(body)
                return self._json(200, EXEC.start_sweep(
                    body.get("joint"), float(body.get("speed_deg_s", 3.0)),
                    bool(body.get("save", True))))
            if p == "/api/sweep/stop":
                EXEC.require_control(body)
                return self._json(200, EXEC.stop_sweep())
            if p == "/api/sweep/save":
                EXEC.require_control(body)
                return self._json(200, EXEC.sweep_save_fit())
            if p == "/api/program/record":
                EXEC.require_control(body)
                return self._json(200, EXEC.program_record(
                    str(body.get("name") or ""), float(body.get("dwell_s", 0.0))))
            if p == "/api/program/clear":
                EXEC.require_control(body)
                return self._json(200, EXEC.program_clear())
            if p == "/api/program/save":
                EXEC.require_control(body)
                return self._json(200, EXEC.program_save(
                    str(body.get("name") or ""), bool(body.get("overwrite", True))))
            if p == "/api/program/load":
                EXEC.require_control(body)
                return self._json(200, EXEC.program_load(str(body.get("name") or "")))
            if p == "/api/program/replay":
                EXEC.require_control(body)
                return self._json(200, EXEC.program_replay(
                    str(body.get("name") or ""), int(body.get("loops", 1)),
                    bool(body.get("preview", False)), bool(body.get("confirmed")),
                    body.get("point") if body.get("point") is not None else None))
            if p == "/api/kt/points":
                return self._json(200, EXEC.kt_points())
            if p == "/api/kt/goto":
                EXEC.require_control(body)
                return self._json(200, EXEC.kt_goto(body["q"],
                                                    bool(body.get("preview", False))))
            if p == "/api/kt/sample":
                EXEC.require_control(body)
                return self._json(200, EXEC.kt_sample(
                    body.get("joints"), float(body.get("load_kg", 0.0)),
                    str(body.get("label") or "")))
            if p == "/api/kt/fit":
                EXEC.require_control(body)
                return self._json(200, EXEC.kt_fit(bool(body.get("save", True))))
            if p == "/api/kt/reset":
                EXEC.require_control(body)
                return self._json(200, EXEC.kt_reset())
            if p == "/api/tcp":
                EXEC.require_control(body)
                EXEC._reject_if_parking()
                if EXEC.motion and EXEC.motion.status.get("busy"):
                    raise MotionError("运动/预演中不能换 TCP 预设")
                name = body.get("preset", "probe")
                if name not in EXEC.robot.tcp_presets:
                    raise MotionError(f"未知 TCP {name}")
                EXEC.tcp_preset = name
                pr = (EXEC.robot.tcp_presets or {}).get(name) or {}
                if pr.get("yaw_deg") is not None:
                    EXEC.yaw_deg = float(pr["yaw_deg"])
                    if EXEC.motion:
                        EXEC.motion.yaw_deg = EXEC.yaw_deg
                    EXEC.preview_motion.yaw_deg = EXEC.yaw_deg
                if EXEC.motion:
                    EXEC.motion.preset = name
                EXEC.preview_motion.preset = name
                EXEC.preview = None
                EXEC.pending = None
                return self._json(200, {"ok": True, "preset": name,
                                        "yaw": EXEC.yaw_deg})
            if p == "/api/yaw":
                EXEC.require_control(body)
                EXEC._reject_if_parking()
                if EXEC.motion and EXEC.motion.status.get("busy"):
                    raise MotionError("运动/预演中不能改偏航")
                EXEC.yaw_deg = float(body.get("yaw", 0.0))
                if EXEC.motion:
                    EXEC.motion.yaw_deg = EXEC.yaw_deg
                EXEC.preview_motion.yaw_deg = EXEC.yaw_deg
                return self._json(200, {"ok": True, "yaw": EXEC.yaw_deg})
            if p == "/api/idle/continue":
                EXEC.require_control(body)
                return self._json(200, EXEC.idle_continue())
            if p == "/api/speed_scale":
                EXEC.require_control(body)
                return self._json(200, EXEC.set_speed_scale(
                    float(body.get("scale", 0.5))))
            if p == "/api/exec_mode":
                EXEC.require_control(body)
                EXEC._reject_if_parking()
                mode = body.get("mode", "preview")
                if mode not in ("preview", "direct"):
                    raise MotionError("mode 只能是 preview 或 direct")
                EXEC.exec_mode = mode
                EXEC.msg = f"执行模式：{'直接执行' if mode == 'direct' else '预演'}"
                return self._json(200, {"ok": True, "exec_mode": mode})
            if p == "/api/reach":
                EXEC.require_control(body)
                return self._json(200, EXEC.reach(float(body.get("step", 20.0))))
            if p == "/api/msg":
                EXEC.msg = str(body.get("msg", ""))
                return self._json(200, {"ok": True})
            return self._json(404, {"ok": False, "error": "no such api"})
        except AuthError as exc:
            return self._json(409, {"ok": False, "error": str(exc)})
        except (MotionError, StartupRefused, calibration.GateRefused,
                CalibError, Calib59Error) as exc:
            EXEC.msg = str(exc)
            return self._json(400, {"ok": False, "error": str(exc)})
        except KeyError as exc:
            return self._json(400, {"ok": False, "error": f"缺字段 {exc}"})
        except Exception as exc:  # noqa: BLE001
            traceback.print_exc()
            return self._json(500, {"ok": False, "error": str(exc)})


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main(argv=None) -> int:
    global EXEC
    ap = argparse.ArgumentParser(description="阶段一 A 执行器（独立后台程序）")
    ap.add_argument("--host", default=None)
    ap.add_argument("--port", type=int, default=None)
    ap.add_argument("--ecb-ip", default=None)
    ap.add_argument("--ecb-port", type=int, default=None)
    ap.add_argument("--mock", action="store_true", help="启动即连模拟臂")
    ap.add_argument("--open", action="store_true", help="打开浏览器")
    ap.add_argument("--no-web", action="store_true", help="只提供 API，不服务网页")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--config", default=None,
                    help="执行器配置文件（默认 config/executor.json）。"
                         "28.3 第 2 条：笔记本上用它指仓库外的 mock-only 配置")
    ap.add_argument("--arm", default=None, choices=["old", "metal"],
                    help="41.1：选哪一套配置——old 旧臂（打印件）/ metal 金属臂（名义版，只进 mock）。"
                         "不写就读环境变量 ARM_CONFIG；两个都没有就不启动")
    args = ap.parse_args(argv)

    # 41.1：启动时必须明确选一套配置，不设默认值
    try:
        arm = cfgmod.select(args.arm)
    except cfgmod.MachineNotSelected as exc:
        print(f"✗ 不启动：{exc}", file=sys.stderr)
        return 2
    # 66 第 3 条：旧臂已经拆了。真机模式下 --arm old 不启动（mock 不管）；connect() 里还有一道
    if arm == "old" and not args.mock:
        print("✗ 不启动：旧臂已经拆了，用 --arm metal（真机模式下不启动 --arm old；mock 不受影响）",
              file=sys.stderr)
        return 2
    print(f"配置：{arm}（{cfgmod.CONFIG_DIR}/，URDF {cfgmod.URDF.name}）", flush=True)
    # 54.2 第 16 条：启动日志里写明读的是哪个 executor.json（两套臂都是 config/executor.json）
    print(f"执行器配置：{cfgmod.executor_path()}", flush=True)
    # 47.1 第 2 条 e：金属臂真机已经不整机拒绝启动了（47.3 第一颗上电就要连真机）。
    # 没标定完时的限制在执行器内部：不进保持、拒绝一切运动命令、只开放校准工具。
    if arm == "metal" and not args.mock:
        _gate = None
        try:
            from .joints import load_joint_configs as _ljc
            _cfg = _ljc()
            _miss = [n for n, c in _cfg.items()
                     if not (c.zero_date and c.sign_checked and c.sign is not None
                             and c.eeprom_limits_deg)]
            _gate = ("金属臂还没校准完：差 " + "、".join(_miss)) if _miss else ""
        except Exception:  # noqa: BLE001
            _gate = ""
        if _gate:
            print(f"⚠ {_gate}；真机可以连，但不会进保持、拒绝一切运动命令，"
                  f"只开放 47.3 的校准工具", flush=True)

    if args.config:
        import json as _json
        from pathlib import Path as _Path
        _p = _Path(args.config)
        if not _p.exists():
            print(f"✗ 配置文件不存在：{_p}", file=sys.stderr)
            return 2
        try:
            cfg = dict(_json.loads(_p.read_text(encoding="utf-8")))
        except Exception as exc:  # noqa: BLE001
            print(f"✗ 配置文件读不了：{exc}", file=sys.stderr)
            return 2
    else:
        cfg = cfgmod.load_executor()
    if args.host:
        cfg["bind_host"] = args.host
    if args.port:
        cfg["bind_port"] = args.port
    if args.ecb_ip:
        cfg["ecb_ip"] = args.ecb_ip
    if args.ecb_port:
        cfg["ecb_udp_port"] = args.ecb_port
    if args.no_web:
        cfg["serve_web"] = False
    EXEC = Executor(cfg)
    EXEC.start_watchdog()
    EXEC.start_poll()
    if args.mock or cfg.get("mock_on_start"):
        EXEC.connect("mock")
    srv = Server((EXEC.bind_host, EXEC.bind_port), Handler)
    url = f"http://{EXEC.bind_host}:{EXEC.bind_port}/"
    print(f"执行器 {url}  config_version={EXEC.config_version}  mode={EXEC.mode}  {EXEC.msg}")
    if args.open:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        EXEC.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
