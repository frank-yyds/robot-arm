#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G1 基本运动（第三十八节）批处理脚本：38.1 第 3、4 条。

做的事（一次一套 = 一条命令）：

    python3 tools/g1_batch.py --mode mock              # 38.1 第 4 条：mock 全跑 + 报用时
    python3 tools/g1_batch.py --mode hw --port 8770    # 38.2 真机（用户在场，按批确认）

批次（PC 2026-11-26 定，照 38.2）：
  第 1 批  单关节：从零位出发，其余保持 0；J1..J6 依次 0→+30→0→−30→0，各 3 遍
  第 2 批  同步到姿态 C=(0,60,30,0,−90,0) 再回零位，1 次（先预演，核预演期间没有写命令）
  第 3 批  零位 ↔ 收拢点往返 30 趟，分 3 组 × 10 趟，组间读温度；
           第 1 组第 5 趟去程一半请用户在网页点“停”；第 2、3 组第 5 趟用脚本发
           /api/stop（来源 agent）；每次报回拉量、kept，然后恢复并走完这一趟
  第 4 批  点动：脚本代替网页对每颗发 +5°、−5° 各一次（网页点动改走 /api/move_joints），
           由用户看表现是否和以前一样
  收尾      50% 停机回搁架

停止规则（38.2）：出现下面任一就“原地保持、不再发下一段”，整套停在这里，
        照常写报告，回报里写明是哪一段哪一条：
          0x0200 或别的报警 / 保持失效 / 目标不变却被带着走 / 读数异常 /
          电源或模式掉了 / 起步反向 >5°（26.2 会拦下）
        断线、心跳超时这类“执行器自己中止了”的情况也按停止处理。
        落后 >3°、按停回拉 >1° 不是停止条件：照常做完，记下来算 G1 没过。

每段记一行（38.3）：批、段号、关节、起点→终点、写入 v、用时、每颗起步反向和最大落后、
到位误差、重发次数、有没有中止；每批末尾一行汇总（段数、最大起步反向、最大落后、
重发总数、报警、六颗温度）。报告默认写 runs/<时间>_g1/g1_report.json + g1_report.md。

安全约束（写死在代码里，不靠记得）：
  - 开始前必须是“进过搁架/抬离”之后的零点摆位：第 1、2 批要求六颗都在 0（±0.5°）；
    第 3 批从零位走到收拢点只用 move_joints（抬离后 z 在 150 以上，move_joints 可走）；
    收尾 park() 走的是 20.8 固定下降公式。
  - 预演 / 围栏 / 力矩预检全部照旧走执行器自己的准备流程（_ready_for_motion、
    plan_joint_move、_check_q），本脚本不绕过任何一项。
  - 任何 MotionError 都当“原地保持”处理：不自动恢复，报告里写原文。
"""
from __future__ import annotations

import argparse
import threading
import copy
import os
import json
import shutil
import sys
import tempfile
import time
import traceback
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from arm import config as cfgmod   # noqa: E402

ZERO = [0.0] * 6
POSE_C = [0.0, 60.0, 30.0, 0.0, -90.0, 0.0]
ZERO_TOL_DEG = 0.5          # 第 1 批要求“从零位出发”：六颗都得在这个范围里
VERIFY_LAG_DEG = 3.0        # 落后 >3° 不算停止条件（38.2），只在报告里标红
STOP_BACKLASH_DEG = 1.0     # 按停回拉 >1° 不算停止条件，只记下来
TEMP_LIMIT_C = 60.0         # 38.2 温度：任何一颗电机到 60 ℃ 停这一批
# 52.5 第 7 条：真机上也读逆变器温度（0x60，PC 规定 50 ℃ 停）。mock 没有这个寄存器，
# 读不到时只按电机 60 ℃ 判，报告里写“mock 读不到”。
TEMP_INV_LIMIT_C = 50.0
# 54.2 第 11 条：连续这么久读不到逆变器温度就停（执行器 1 Hz、只在空闲/保持里读）
TEMP_INV_LOST_S = 10.0
SETTLE_S = 0.5              # 到位后再读一次位置再发下一段（每段之间至少隔 1 s，见下）
SEG_GAP_S = 1.0             # 38.1 第 3 条：每段之间至少隔 1 s
# 52.4 第 5 条：每批开头打印这一批要做什么，等用户输入“开始”
BATCH_PLAN = {
    "0 摆位到零位": "从搁架启动以后，先（必要时）离开搁架，再摆到零位。",
    "1 单关节 ±30° 各 1 遍": "J1…J6 一颗一颗：+30° → 0 → −30° → 0，各 1 遍（73.4 减量）。全程手在任何时候都能按停。",
    "2 同步到姿态 C": "六颗一起到姿态 C，再回零位。",
    "3 零位↔收拢点 10 趟": "10 趟（去/回）；第 5 趟去程走到一半时用户在网页上点一次“停”（73.4 减量）。"
                       "走完请说一下六个关节是不是连续转、有没有异响。",
    "4 点动": "六颗逐颗 +5° / −5°（网页同一个点动接口）。",
    "收尾 停机回搁架": "前提三项在网页上勾好，然后停机回搁架（等六颗按 J6→J1 失能）。",
}


# ---------------------------------------------------------------- 公用小工具
def now_s() -> float:
    return time.monotonic()


def fmt_q(q) -> str:
    return "(" + ", ".join(f"{float(v):+.2f}" for v in q) + ")"


class StopByRule(Exception):
    """触发 38.2 停止规则：原地保持，不再发下一段。"""

    def __init__(self, rule: str, where: str, detail: str = ""):
        self.rule = rule
        self.where = where
        self.detail = detail
        super().__init__(f"[{where}] {rule}：{detail}")


USER_WAIT_S = 600.0      # 第零节"等用户不超过 10 分钟"（58.2 第 8 条）


class WaitTimeout(StopByRule):
    """等用户回话超过了 USER_WAIT_S。臂交给执行器的空闲规则，脚本不发停机（58.2 第 8 条）。"""

    def __init__(self, where: str, asked: str, timeout_s: float = USER_WAIT_S):
        super().__init__("等用户超时", where,
                         f"{timeout_s / 60:.0f} 分钟内没有回话（问的是：{asked}）")


def ask_input(text: str, timeout_s: float | None = None) -> str:
    """input() 带超时（第零节"等用户不超过 10 分钟"）。timeout_s 不写就用现在的 USER_WAIT_S。

    stdin 有 fileno（终端 / 管道）时用 select 等到点；没有 fileno（自检里喂的 StringIO）
    就退回普通 input()。EOF 照旧抛 EOFError，由调用方处理。
    """
    if timeout_s is None:
        timeout_s = USER_WAIT_S
    try:
        fd = sys.stdin.fileno()
    except Exception:  # noqa: BLE001
        fd = None
    if fd is None:
        return input("    " + text).strip()
    import select
    t0 = now_s()
    print("    " + text + f"（最多等 {timeout_s / 60:g} 分钟）", end="", flush=True)
    while True:
        left = timeout_s - (now_s() - t0)
        if left <= 0:
            print("", flush=True)
            raise WaitTimeout("等用户回话", text, timeout_s)
        r, _, _ = select.select([sys.stdin], [], [], min(left, 1.0))
        if not r:
            continue
        line = sys.stdin.readline()
        if line == "":
            print("", flush=True)
            raise EOFError
        return line.strip()


class LegResult:
    """一段（一个 move_joints）的结果。"""

    def __init__(self, batch: str, seg_no: int, joint: str, q_from, q_to,
                 vel: float, duration: float, err, abort: str = "",
                 end_q=None, notes: str = ""):
        self.batch = batch
        self.seg_no = seg_no
        self.joint = joint
        self.q_from = list(q_from)
        self.q_to = list(q_to)
        self.vel = vel
        self.duration = duration
        self.err = err
        self.abort = abort
        self.end_q = list(end_q) if end_q else list(q_from)
        self.notes = notes

    def as_dict(self) -> dict:
        return {
            "batch": self.batch, "seg": self.seg_no, "joint": self.joint,
            "q_from": [round(float(v), 3) for v in self.q_from],
            "q_to": [round(float(v), 3) for v in self.q_to],
            "vel": round(float(self.vel), 3),
            "duration_s": round(float(self.duration), 3),
            "err": {k: (None if v is None else round(float(v), 3))
                    for k, v in (self.err or {}).items()},
            "abort": self.abort, "notes": self.notes,
        }


class Batcher:
    """对执行器的一层薄封装：规划、执行、读状态、查规则。

    real=True 时直接调 Executor 对象（真机或 mock 都在本进程里）；
    real=False 时走 HTTP（执行器由 nohup 另起的那个进程），真机默认走这个。
    两种路径调的执行器方法完全一样，报告格式也一样。
    """

    def __init__(self, execu=None, base_url: str = "", token: str = "",
                 timeout: float = 600.0, client_id: str = "g1_batch"):
        self.e = execu
        self.base = base_url.rstrip("/")
        self.token = token
        self.timeout = timeout
        self.client_id = client_id
        self.config_version = ""
        self._hb_at = 0.0
        self._trace_started_at = 0.0
        self._trace_seconds = 30.0
        self._force = False
        self.notes: list[str] = []
        self._hb_stop = None
        self._hb_thread = None

    # ---- 底层 ----
    def _post(self, path: str, body: dict | None = None) -> dict:
        self.heartbeat()
        b = dict(body or {})
        if self.token:
            b.setdefault("token", self.token)
        if self.config_version:
            b.setdefault("config_version", self.config_version)
        data = json.dumps(b).encode("utf-8")
        req = urllib.request.Request(self.base + path, data=data,
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                raw = r.read().decode("utf-8")
        except urllib.error.HTTPError as exc:
            raw = exc.read().decode("utf-8", "replace")
            try:
                j = json.loads(raw)
            except Exception:  # noqa: BLE001
                j = {"error": raw}
            raise RuntimeError(j.get("error") or f"HTTP {exc.code}") from None
        j = json.loads(raw) if raw else {}
        if j.get("ok") is False and j.get("error"):
            raise RuntimeError(j["error"])
        return j

    def _get(self, path: str) -> dict:
        with urllib.request.urlopen(self.base + path, timeout=self.timeout) as r:
            return json.loads(r.read().decode("utf-8"))

    # ---- 控制权 ----
    def acquire(self) -> dict:
        """拿控制权（39.3 第 1 条：网页**不用**关，它会自动变成“只看”）。

        - 网页已经持有控制权时，这里不去抢：打一条提示，等网页标签关掉
          （或者用户点“只查看”）以后脚本再 acquire；
        - token 存在 `runs/.g1_token.json`，断线重连复用同一个 client_id + token
          （执行器约定：同一个 client_id 再 acquire 必须带原 token）；
        - 连接时不再 acquire（等要动臂的时候才拿），这样网页没关也不影响只读准备。
        """
        if self.e is not None:
            return {"ok": True, "token": ""}
        if self.token:
            return {"ok": True, "token": self.token}
        s = self.state()
        # 52.4 第 2 条：拿控制权**不代用户确认**。网页那边有人在控制时先停下问用户，
        # 用户说可以（终端输入“接管”）才强制接管；原来是脚本直接发 confirmed: true。
        if s.get("control") and s["control"].get("owner"):
            owner = s["control"].get("owner")
            print(f"\n>>> 控制权在 {owner} 手里（通常是开着的网页）。")
            try:
                ans = ask_input("先在那个网页上点“只查看”/关掉标签；或者在这里输入“接管”强制夺取：")
            except EOFError:
                ans = ""
            if ans not in ("接管", "强制接管", "takeover"):
                # 58.2 第 1 条：用户照提示在网页上点了“只查看”（或关了标签）→ 控制权已经空出来，
                # 接着往下拿（原来还要重跑一次脚本）
                try:
                    if (self.state().get("control") or {}).get("owner"):
                        raise RuntimeError(
                            f"控制权在 {owner} 手里，脚本没有去抢（52.4 第 2 条）：先在网页上处理")
                except RuntimeError:
                    raise
                except Exception as exc:  # noqa: BLE001
                    raise RuntimeError(f"控制权在 {owner} 手里，脚本没有去抢（52.4 第 2 条）：先在网页上处理"
                                       f"（再读状态失败：{exc}）") from None
                self.notes.append(f"控制权：用户在网页上点了“只查看”，{owner} 交出以后脚本拿到")
            try:
                j = self._post("/api/takeover", {"client_id": self.client_id,
                                                 "config_version": str(s.get("config_version") or ""),
                                                 "confirmed": True})
                self.config_version = str(s.get("config_version") or "")
                self.token = str(j.get("token") or "")
                self._save_token(self.token)
                self._hb_at = now_s()
                self.notes.append(f"控制权：用户同意以后强制接管（原 {j.get('old_owner')}）")
                return j
            except Exception as exc:  # noqa: BLE001
                self.notes.append(f"强制接管失败，改用 acquire：{exc}")
        version = str(s.get("config_version") or "")
        self.config_version = version
        # 上次的 token（执行器重启过就作废，acquire 会报错 → 清掉重来）
        old = self._load_token()
        for tok in ([old] if old else []) + [""]:
            try:
                j = self._post("/api/acquire", {"client_id": self.client_id,
                                                "config_version": version,
                                                "token": tok})
            except RuntimeError as exc:
                if ("控制权在" in str(exc) or "被占用" in str(exc)) and not self._force:
                    raise RuntimeError(
                        "控制权在别人手里（通常是还开着的网页）：关掉网页标签，"
                        "或者重新跑一次让脚本强制接管") from None
                if tok:
                    self._save_token("")
                    continue
                raise
            self.token = str(j.get("token") or "")
            self._save_token(self.token)
            self._hb_at = now_s()
            return j
        return {"ok": False}

    def _token_path(self) -> Path:
        return ROOT / "runs" / ".g1_token.json"

    def _load_token(self) -> str:
        try:
            d = json.loads(self._token_path().read_text(encoding="utf-8"))
            return str(d.get("token") or "") if d.get("client_id") == self.client_id else ""
        except Exception:  # noqa: BLE001
            return ""

    def _save_token(self, tok: str) -> None:
        try:
            self._token_path().parent.mkdir(parents=True, exist_ok=True)
            self._token_path().write_text(
                json.dumps({"client_id": self.client_id, "token": tok}),
                encoding="utf-8")
        except Exception:  # noqa: BLE001
            pass

    def heartbeat(self) -> None:
        """续控制权心跳。执行器的超时是 0.5 s，这里必须比它快得多：
        原来 10 s 续一次，第一段一动就"心跳断了"被中止（12:00 那次）。改为 0.1 s。"""
        if self.e is not None or not self.token:
            return
        if now_s() - self._hb_at < 0.1:
            return
        self._hb_at = now_s()
        try:
            urllib.request.urlopen(urllib.request.Request(
                self.base + "/api/heartbeat",
                data=json.dumps({"token": self.token}).encode("utf-8"),
                headers={"Content-Type": "application/json"}), timeout=5.0).read()
        except Exception:  # noqa: BLE001
            # 丢掉旧 token，每拍再试着 acquire 一次（执行器重启/控制权被释放）
            old, self.token = self.token, ""
            self._save_token("")
            try:
                s = self._state_once()
                self.config_version = str(s.get("config_version") or self.config_version)
                jwt = self._post("/api/acquire", {"client_id": self.client_id,
                                                  "config_version": self.config_version,
                                                  "token": old})
                self.token = str(jwt.get("token") or "")
                self._save_token(self.token)
            except Exception:  # noqa: BLE001
                self.token = ""

    def start_heartbeat_thread(self) -> None:
        """后台每 0.1 s 续心跳：脚本等待运动/等用户按停的时候也不能让心跳断。"""
        if self.e is not None:
            return
        # 58.2 第 5 条：交出控制权时停、拿回时只起一个（原来每拿回一次多起一个）
        if self._hb_thread is not None and self._hb_thread.is_alive():
            return
        import threading

        def loop():
            while not self._hb_stop.is_set():
                try:
                    self.heartbeat()
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.1)
        self._hb_stop = threading.Event()
        self._hb_thread = threading.Thread(target=loop, daemon=True)
        self._hb_thread.start()

    def stop_heartbeat_thread(self) -> None:
        try:
            self._hb_stop.set()
        except Exception:  # noqa: BLE001
            pass
        th = self._hb_thread
        if th is not None and th is not threading.current_thread():
            th.join(timeout=2.0)
        self._hb_thread = None

    def ecb_alive(self) -> bool:
        """G2 断电/上电检测：直接打一帧 ECB 枚举（0x00/0x02），有应答 = 通电。

        **执行器连着 ECB 时必须先 disconnect_executor()**：ECB/can 的回包只发给
        先建立的那个源端口，执行器占着它的时候别人发的请求收不到回包，
        会被误判成"断电"（15:28 那次就是这么把电机判成"只回枚举"的）。
        断电/上电这两步 G2 已经先断开执行器；别处不要拿它当"电机好不好"的判断。
        """
        # 不经过执行器（执行器自己也是这条 UDP 链路）；用独立的短超时 sock
        import socket
        import struct
        ip = "192.168.1.30"
        port = 2000
        try:
            cfg = json.loads((ROOT / "config" / "executor.json")
                             .read_text(encoding="utf-8"))
            ip = cfg.get("ecb_ip") or ip
            port = int(cfg.get("ecb_udp_port") or port)
        except Exception:  # noqa: BLE001
            pass
        sock = None
        try:
            # 自己起一个 sock、自己绑定，别和执行器的 socket 混（同一台机器上两个
            # 不同源的 UDP 会互相抢回包，13:xx 那次"上电了却一直 False"就是这个）
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("", 0))
            sock.settimeout(0.8)
            # 帧：addr=0x00, cmd=0x02, data=""（和 transport.make_frame 同格式）
            hdr = bytes([0xAA, 0x55, 0x00, 0x02, 0x00, 0x00])
            # 校验：transport 里用的是和；这里直接复用它的 make_frame
            from arm.transport import make_frame
            # 发两次、收两拍，丢一帧不算断电
            sock.sendto(make_frame(0x00, 0x02), (ip, port))
            sock.sendto(make_frame(0x00, 0x02), (ip, port))
            for _ in range(2):
                try:
                    data, _ = sock.recvfrom(1024)
                except socket.timeout:
                    continue
                if data:
                    return True
            return False
        except Exception:  # noqa: BLE001
            return False
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:  # noqa: BLE001
                    pass

    def connect_hw(self, ip: str = "192.168.1.30", port: int = 2000) -> dict:
        """执行器连真机（和网页“连接（真机）”同一个接口）。"""
        if self.e is not None:
            return self.e.connect("hw", ip, port)
        return self._post("/api/connect", {"mode": "hw", "ip": ip, "port": port})

    def reconnect_after_power(self, ip: str = "192.168.1.30", port: int = 2000) -> dict:
        """断电重上电以后：执行器要重新连接（配置/使能都重来）。

        刚上电时 ECB/电机可能还在初始化，连接失败要重试，不能一次就判死
        （16:24 那次就是上电后 7 s 连了一次没成功）。
        """
        last = ""
        for i in range(10):
            try:
                self.connect_hw(ip, port)
            except Exception as exc:  # noqa: BLE001
                last = str(exc)
            s = self._state_once()
            if s.get("connected"):
                return s
            time.sleep(2.0)
        raise RuntimeError(f"重新连接真机失败（重试 10 次）：{last}")

    def disconnect_executor(self) -> dict:
        """断电后把执行器的连接断掉（它自己会在读不到 ECB 时一直重试，没必要）。"""
        if self.e is not None:
            return {"ok": True}
        try:
            return self._post("/api/disconnect", {})
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}

    def enable(self, confirmed_supported: bool = True,
               power_cycle_confirmed: bool = False) -> dict:
        if self.e is not None:
            return self.e.bus.enable_all(confirmed_supported, power_cycle_confirmed,
                                         allow_restart=True)
        return self._post("/api/enable", {"confirmed_supported": confirmed_supported,
                                          "power_cycle_confirmed": power_cycle_confirmed})

    def move_joints(self, q) -> None:
        self.execute([float(v) for v in q])

    def wait_idle(self, timeout: float = 120.0) -> str:
        """等这一段落定（G2 用；和 G1Runner.wait_idle 同语义）。"""
        t0 = now_s()
        while now_s() - t0 < timeout:
            if not self.busy():
                return "idle" if self.phase() not in ("aborted", "error") else self.phase()
            if self.phase() in ("aborted", "error"):
                return self.phase()
            time.sleep(0.05)
        return "timeout"

    def release(self) -> None:
        """交还控制权（网页就能再点）。脚本被判定停止后一定要放。"""
        if self.e is not None or not self.token:
            return
        try:
            self._post("/api/release", {"token": self.token})
        except Exception:  # noqa: BLE001
            pass
        self.token = ""
        try:
            self._save_token("")
        except Exception:  # noqa: BLE001
            pass

    def yield_control(self) -> None:
        """58.2 第 1 条：交出控制权、**不停任何东西**（网页那边就能点了）。

        先停心跳线程（58.2 第 5 条：不停的话会和交出撞上、又用旧 token 拿回去）；
        执行器在运动 / 停机进行中会拒，这里照实抛出去。
        """
        if self.e is not None or not self.token:
            return
        self.stop_heartbeat_thread()
        try:
            self._post("/api/yield", {"token": self.token})
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"交出控制权失败：{exc}；网页上的按钮点不了") from exc
        self.token = ""
        self._save_token("")

    def ask(self, text: str, accept, where: str, timeout_s: float | None = None) -> str:
        """问用户一句，只收 accept 里的词（55.3 第 8 条）；超过 timeout_s 没回话抛 WaitTimeout。"""
        try:
            ans = ask_input(text, timeout_s)
        except EOFError:
            ans = ""
        if ans not in accept:
            raise StopByRule("用户没有确认", where,
                             f"输入的是“{ans}”，要“{'/'.join(accept)}”")
        return ans

    def take_back_after_web(self, what: str, timeout_s: float | None = None) -> None:
        if timeout_s is None:
            timeout_s = USER_WAIT_S
        """58.2 第 1 条：用户在网页上做完这一步以后点“只查看”；脚本只读 state 等控制权
        空出来（不要控制权也能读），再拿回。网页一直不交出来 → WaitTimeout。"""
        if self.e is not None:
            return
        print(f"\n>>> 网页上“{what}”做完了：请在网页上点“只查看”（交出控制权，不停任何东西），"
              f"脚本拿回控制权（最多等 {timeout_s / 60:g} 分钟）。", flush=True)
        t0 = now_s()
        nxt = t0 + 60.0
        while True:
            if now_s() - t0 >= timeout_s:
                raise WaitTimeout("拿回控制权", "网页上点“只查看”", timeout_s)
            st = self._state_once()
            if not (st.get("control") or {}).get("owner"):
                break
            if now_s() >= nxt:
                nxt = now_s() + 60.0
                print("    仍在等网页点“只查看”……", flush=True)
            time.sleep(0.5)
        self.acquire()
        if not self.token:
            raise RuntimeError("控制权空出来了，但脚本没拿到")
        self.start_heartbeat_thread()
        print("    脚本已拿回控制权", flush=True)

    def note_park_id(self) -> None:
        """58.2 第 1 条：交出控制权**之前**先记下现在的 park_id——只认以后才开始的那一次停机
        （用户手快、脚本还没交出就点了停机，也不会把这一次当成旧的等满 15 分钟）。"""
        if getattr(self, "_park_id0", None) is not None:
            return
        try:
            self._park_id0 = (self.park_step() or {}).get("park_id")
        except Exception:  # noqa: BLE001
            self._park_id0 = None

    def hand_to_idle(self) -> str:
        """58.2 第 8 条：等用户超时——写报告、交出控制权（不在运动中才交；在运动中先等它停），
        由执行器的空闲规则接手。**脚本自己不发停机**（真机下不代用户确认，52.4）。"""
        st = self.state()
        idle = st.get("idle") or {}
        what = "回零位保持" if idle.get("action") == "home" else "自动停机回搁架"
        text = (f"等用户超时，臂交给空闲规则：{float(idle.get('limit_s') or 600):.0f} s 没操作就{what}"
                f"（还剩 {idle.get('remaining_s')} s；停机没成功以前不要断电）")
        print("\n>>> " + text, flush=True)
        if self.e is None and self.token:
            t0 = now_s()
            while now_s() - t0 < 180.0 and self.busy():
                time.sleep(0.2)
            try:
                self.yield_control()
            except Exception as exc:  # noqa: BLE001
                text += f"；交出控制权没做成：{exc}"
        return text

    def q_now(self):
        """现读一次六颗位置（不走 state 缓存；读不到返回 None）。"""
        try:
            r = self.e.park_read_q_now() if self.e is not None else self._post("/api/park/read_q", {})
        except Exception:  # noqa: BLE001
            return None
        q = (r or {}).get("q")
        if not (r or {}).get("ok") or not isinstance(q, list) or len(q) != 6 \
                or any(v is None for v in q):
            return None
        return [float(v) for v in q]

    def park_verify_off(self) -> dict:
        """58.2 第 2 条：提示“可以断电”以前现读一次（六颗电源、startup_done、位置对 parked_q、
        park_id、park_result）。只读，不写电机。"""
        if self.e is not None:
            return self.e.park_verify_off()
        return self._post("/api/park/verify_off", {})

    # ---- 状态 ----
    def q_at_stop(self) -> list[float] | None:
        """按停那一刻的真实位置。

        真机：执行器 stop_all 里从运动循环的 current_q 取的（state() 缓存有 50 Hz
        推送延迟，G1 第一轮读到 -0.00x° 就是这个坑）；取不到再退回 q_actual()。
        mock：直接用运动状态里的 current_q。
        """
        if self.e is not None:
            try:
                ms = self.e.motion.status or {}
                q = ms.get("current_q")
                if q and all(v is not None for v in q):
                    return [round(float(v), 3) for v in q]
            except Exception:  # noqa: BLE001
                pass
            return self.q_actual()
        try:
            st = self.state()
            ls = st.get("last_stop") or {}
            q = ls.get("q_at_stop")
            if q and all(v is not None for v in q):
                return [float(v) for v in q]
        except Exception:  # noqa: BLE001
            pass
        return self.q_actual()

    def q_actual(self) -> list[float] | None:
        # mock：state() 里的 out_deg 走得比 motion.read_q() 慢（缓存刷新节拍），
        # 脚本判断“走完一半/到位”用总线刚读的值，够准；读不到再退回 state()
        if self.e is not None and getattr(self.e, "bus", None) is not None \
                and getattr(self.e.bus, "is_mock", False):
            try:
                qm = [float(v) for v in self.e.motion.read_q()]
                if len(qm) == 6 and all(v == v for v in qm):
                    return qm
            except Exception:  # noqa: BLE001
                pass
        s = self.state()
        q = []
        for j in s.get("joints") or []:
            v = j.get("out_deg")
            if v is None:
                return None
            q.append(float(v))
        return q if len(q) == 6 else None

    def errs_deg(self, q: list[float]) -> dict:
        s = self.state()
        out = {}
        for i, j in enumerate(s.get("joints") or []):
            tgt = j.get("target_deg")
            if tgt is None or i >= len(q):
                out[j.get("name") or f"J{i+1}"] = None
            else:
                out[j.get("name") or f"J{i+1}"] = round(float(q[i]) - float(tgt), 3)
        return out

    def busy(self) -> bool:
        # 边沿：不在运动、也没在停机，前后各拍一次实际也不一样（脚本只用 motion/busy）
        s = self.state()
        ms = s.get("motion") or {}
        if ms.get("busy"):
            return True
        return bool((s.get("park") or {}).get("step", {}).get("phase")
                    in ("moving_pre", "contact", "disable"))

    def state(self) -> dict:
        """带重试的 state()：真机 HTTP 偶发超时不要把整轮当停止。"""
        last = None
        for _ in range(3):
            try:
                return self._state_once()
            except Exception as exc:  # noqa: BLE001
                last = exc
                time.sleep(0.3)
        raise RuntimeError(f"读执行器状态失败：{last}")

    def _state_once(self) -> dict:
        return self.e.state() if self.e is not None else self._get("/api/state")

    def press_sim(self, source: str = "web") -> None:
        """mock 用：第 1 组第 5 趟的“用户按停”（和网页 /api/stop 同一条路）。"""
        print(f"    [press_sim] 发 /api/stop source={source}；phase={self.phase()} busy={self.busy()}")
        self.stop(source=source)

    def phase(self) -> str:
        s = self.state()
        return str((s.get("motion") or {}).get("phase") or
                   (s.get("flow") or {}).get("phase") or "")

    def phase_reason(self) -> str:
        s = self.state()
        return str((s.get("motion") or {}).get("reason") or "")

    def hold_failure(self) -> dict | None:
        hf = self.state().get("hold_failure") or None
        return hf if (hf and hf.get("active") is not False) else None

    def idle_state(self) -> dict:
        return self.state().get("idle") or {}

    # ---- 温度 ----
    def temps(self) -> dict:
        s = self.state()
        motor = {j.get("name"): j.get("temp_c") for j in (s.get("joints") or [])}
        inv = {}
        if self.e is None:
            # 52.4 第 7 条：HTTP 模式也读逆变器温度（执行器每拍读一次放进 /api/state）
            # PC 12-22：电机温度执行器每颗保留最近一次全量读到的值（快读不覆盖），
            # full_age_s = 最近一次全量读读到数距今秒数；没有值或 >60 s 才算读不到
            got = s.get("inverter_temp") or {}
            return {"motor": motor, "full_age_s": s.get("full_age_s"),
                    "inverter": {n: got.get(n) for n in
                                 ("J1", "J2", "J3", "J4", "J5", "J6")}}
        if self.e is not None and getattr(self.e, "bus", None) is not None:
            bus = self.e.bus
            got = {}
            if hasattr(bus, "read_inverter_temps"):
                try:
                    got = dict(bus.read_inverter_temps() or {})
                except Exception:  # noqa: BLE001
                    got = {}
            from arm.sca import R_TEMP_INV  # noqa: E402
            for n in ("J1", "J2", "J3", "J4", "J5", "J6"):
                if n in got:
                    inv[n] = got[n]
                    continue
                m = getattr(bus, "motors", {}).get(n)
                try:
                    d = m._r(R_TEMP_INV, 2) if m is not None else None
                    inv[n] = None if not d else round(
                        int.from_bytes(d, "big", signed=True) / 256.0, 1)
                except Exception:  # noqa: BLE001
                    inv[n] = None
        return {"motor": motor, "inverter": inv}

    # ---- 动作 ----
    def speed_scale(self) -> float:
        if self.e is not None:
            return float(self.e.speed_scale)
        return float(self.config_payload().get("speed_scale") or 1.0)

    def config_payload(self) -> dict:
        if self.e is not None:
            return self.e.config_payload()
        return self._get("/api/config")

    def set_speed_scale(self, v: float) -> None:
        if self.e is not None:
            self.e.set_speed_scale(v)
        else:
            self._post("/api/speed_scale", {"scale": v})

    def clear_abort(self) -> None:
        """52.4 第 2 条：脚本**不再**自己放拦截（原来调 /api/force_continue 把
        aborted_hold、park_block 一次性放掉）。被拦下就停，打出拦截原文，等用户在
        网页上处理完、在终端输入“继续”再往下走（见 await_user_go）。"""
        return None

    def blocking(self) -> str:
        """现在有没有拦截（返回原文；没有返回空串）。"""
        try:
            st = self.state()
        except Exception as exc:  # noqa: BLE001
            return f"读状态失败：{exc}"
        ph = str((st.get("motion") or {}).get("phase") or "")
        if ph in ("aborted", "error"):
            return f"运动在中止保持（{ph}）：{(st.get('motion') or {}).get('reason') or ''}"
        pb = (st.get("park") or {}).get("block")
        if pb:
            return f"启停比对拦截：{pb}"
        if st.get("hold_failure"):
            return f"保持失效：{st.get('hold_failure')}"
        return ""

    def await_user_go(self, why: str, where: str) -> None:
        """被拦下：打出拦截原文，等用户在网页上处理完、在终端输入“继续”。"""
        detail = self.blocking() or why
        print(f"\n>>> 被拦下（{where}）：{detail}", flush=True)
        if self.e is not None:
            raise StopByRule("被拦下", where, detail)
        # 55.3 第 8 条 / 58.2 第 7 条：只收“继续”（原来 go / c / y / yes 都算）；最多等 10 分钟
        while True:
            self.ask("在网页上处理完以后，输入“继续”再往下走（其它输入 = 停）：", ("继续",), where)
            if not self.blocking():
                return
            print("    还有拦截：" + self.blocking(), flush=True)

    def plan(self, q_target) -> tuple[list[dict], float]:
        """只规划：返回分段和这一段的写入速度（=|位移|/T，最大的那颗）。"""
        self.clear_abort()
        m = self.e.motion if self.e is not None else None
        if m is not None:
            segs = m.plan_joint_move([float(v) for v in q_target], label="g1")
        else:
            j = self._post("/api/move_joints", {"q": list(q_target), "preview": True})
            segs = (j.get("preview") or {}).get("segments") or []
            if not segs:
                raise RuntimeError("预演没有返回分段")
        return segs, plan_speed(segs)

    def set_stop_after(self, seconds: float) -> None:
        """下一条 move_joints 让执行器自己在 N 秒后按停（38.2）。"""
        self._stop_after_s = float(seconds)

    def execute(self, q_target) -> None:
        """非阻塞起一段（规划已在 plan() 里成功过；这里会再规划一次，
        但参数一样，围栏/力矩检查也再走一遍——执行器不让跳过）。

        真机上“上一段刚走完、执行线程还没放 busy”会报“正在运动”：等 0.5 s 重试，
        最多 3 s；还是不行就把原文抛出去（当停止规则处理）。
        """
        self.clear_abort()
        sas = getattr(self, "_stop_after_s", None)
        last = None
        for _ in range(7):
            try:
                if self.e is not None:
                    self.e.move_joints([float(v) for v in q_target], preview=False,
                                       stop_after_s=sas)
                else:
                    body = {"q": list(q_target), "preview": False}
                    if sas:
                        body["stop_after_s"] = float(sas)
                    self._post("/api/move_joints", body)
                self._stop_after_s = None
                return
            except Exception as exc:  # noqa: BLE001
                last = exc
                if "正在运动" not in str(exc) and "busy" not in str(exc):
                    raise
                time.sleep(0.5)
        raise last  # type: ignore[misc]

    def _recent_event(self, text_head: str, within_s: float = 30.0) -> dict | None:
        """从执行器的 state.recent_events（有就用）里找最近一条匹配的事件。"""
        try:
            st = self.state()
            for ev in reversed(st.get("recent_events") or []):
                t = str(ev.get("text") or "")
                if text_head in t:
                    return ev
        except Exception:  # noqa: BLE001
            pass
        return None

    def stop_backlash_from_events(self, before=None) -> dict:
        """执行器在每次按停后 1.5 s 会记一条 stop_backlash 事件（38.2 定义的回拉 +
        刹车距离，六颗都有）。这里把它取回来放进报告。mock 直连时直接读执行器对象。

        before（55.3 第 6 条）：按停以前的那一份；取回来的和它一样就是上一次的，不算。
        """
        last = self.track().get("stop_backlash") or {}
        if self.e is not None:
            # mock 里 _backlash_last 是执行器后台线程过 1.5 s 才写的：等它
            t0 = now_s()
            while now_s() - t0 < 3.0:
                last = getattr(self.e, "_backlash_last", None) or last
                if last:
                    break
                time.sleep(0.2)
        elif before:
            t0 = now_s()
            while now_s() - t0 < 3.0 and last == before:
                time.sleep(0.2)
                last = self.track().get("stop_backlash") or {}
            if last == before:
                return {}
        # 52.4 第 4 条：从执行器的结构化字段取，不从中文事件文字里切
        if isinstance(last, dict) and last:
            out = {k: (v.get("backlash_deg") if isinstance(v, dict) else None)
                   for k, v in last.items()}
            return {"backlash": out, "event": {"source": "state.track.stop_backlash"}}
        ev = self._recent_event("按停回拉（38.2")
        out: dict = {}
        if not ev:
            return out
        txt = str(ev.get("text") or "")
        # 52.4 第 4 条：原来在第一个“：”切开，那个冒号在“38.2：”里，J1 的数被丢掉；
        # 现在只在“按停回拉（38.2：沿原方向最远点 − 保持位置）”（括号里的说明）之后切
        body = txt.split("保持位置）", 1)[-1]
        body = body.split("：", 1)[-1] if "：" in body else body
        for part in body.replace("；", ";").split(";"):
            part = part.strip()
            if "=" not in part:
                continue
            name, val = part.split("=", 1)
            if name.startswith("J") and val:
                try:
                    out[name] = float(val)
                except ValueError:
                    pass
        return {"backlash": out, "event": ev.get("wall")}

    def jog(self, joint: str, delta: float) -> None:
        """39.3 第 3 条：点动和网页点动走同一个接口、同样的参数（/api/jog → jog()）。

        网页上的点动按钮就是这个接口；“直接执行”模式下它立即动臂。
        """
        if self.e is not None:
            self.e.jog_joint(joint, float(delta), preview=False)
        else:
            self._post("/api/jog", {"joint": joint, "delta": float(delta),
                                    "preview": False})

    def stop(self, source: str = "agent") -> dict:
        if self.e is not None:
            return self.e.stop_all("用户按停", source=source)
        return self._post("/api/stop", {"source": source})

    def unpark(self, confirmed: bool = False) -> dict:
        """39.1：离开搁架（J2 单独抬到 30° → J3 和腕到收拢点）。

        52.4 第 2 条：**不再**默认 confirmed=True（脚本不代用户确认“确认抬回”）；
        被拦下就返回原文，由调用方停下、等用户。
        """
        if self.e is not None:
            return self.e.unpark(preview=False, confirmed=bool(confirmed))
        return self._post("/api/park/unpark", {"preview": False,
                                               "confirmed": bool(confirmed)})

    def recover(self) -> dict:
        if self.e is not None:
            return self.e.recover()
        return self._post("/api/recover", {})

    def park_ack(self) -> dict:
        if self.e is not None:
            return self.e.park_ack()
        return self._post("/api/park/ack", {})

    def start_trace(self, hz=200, seconds=30.0) -> dict:
        # trace 单次上限 60 s（执行器会夹到 60）
        seconds = min(60.0, max(1.0, float(seconds)))
        kwargs = dict(hz=hz, seconds=seconds, mode="cvp",
                      joints=["J1", "J2", "J3", "J4", "J5", "J6"])
        if self.e is not None:
            out = self.e.start_trace(**kwargs)
            self._trace_started_at = now_s()
            self._trace_seconds = seconds
            return {**(out or {}), "seconds": seconds}
        out = self._post("/api/trace/start", kwargs)
        self._trace_started_at = now_s()
        self._trace_seconds = seconds
        return {**(out or {}), "seconds": seconds}

    def trace_remaining(self) -> float:
        """这一段 trace 还剩多少秒（真机 trace 是异步停的，按开始时间算最稳）。"""
        started = getattr(self, "_trace_started_at", 0.0)
        if not started:
            return 0.0
        return max(0.0, float(getattr(self, "_trace_seconds", 30.0)) - (now_s() - started))

    def stop_trace(self) -> dict:
        if self.e is not None:
            return self.e.stop_trace()
        return self._post("/api/trace/stop", {})

    def trace_active(self) -> bool:
        s = self.state()
        tr = s.get("trace") or {}
        return bool(tr.get("active"))

    def poll_hold(self, on: bool) -> dict:
        if self.e is not None:
            return self.e.test_poll_hold(on)
        return self._post("/api/test/poll_hold", {"on": on})

    def park(self, prereq=None) -> None:
        """52.4 第 5 条：停机前提三项由用户在网页上勾，不由脚本代勾。

        prereq 不给 → 不传（执行器会以“前提没勾选”拒绝，脚本照实停下）。
        """
        body = {"preview": False}
        if prereq:
            body["prereq"] = dict(prereq)
        if self.e is not None:
            self.e.park(False, prereq=prereq)
            return
        # 54.3 第 1 条：**真机下脚本不发停机**（执行器只从请求里取三项前提，脚本不带就会被拒，
        # G1 收不了尾；带又是代用户勾）。改成请用户在网页上勾三项、点停机，脚本看 state。
        if not prereq:
            print("\n>>> 停机：请**在网页上勾**三项前提（夹爪里没有东西 / 工作区已清空 /"
                  " 搁架已放好），然后点“停机（18.3）”。脚本不代勾、也不发这条请求；"
                  "你点完以后脚本自动往下看结果。", flush=True)
            # 55.3 第 1 条：记下提示这一刻的停机 id，只认以后才开始的那一次（上一轮的 parked 不算）
            self.pending_park_manual = True
            self.note_park_id()
            return
        self._post("/api/park", body)

    def wait_manual_park(self, timeout: float = 900.0) -> dict:
        """54.3 第 1 条：等用户在网页上点完停机，返回停机结果（超时就报错）。"""
        t0 = now_s()
        id0 = getattr(self, "_park_id0", None)
        id_new = None
        try:
            while now_s() - t0 < timeout:
                r = self.park_result()
                # 55.3 第 1 条：先等这一次开始（park_id 变了），再等它的结果
                if id_new is None:
                    if r.get("park_id") in (None, id0):
                        time.sleep(0.5)
                        continue
                    id_new = r.get("park_id")
                if r.get("park_id") != id_new:
                    raise StopByRule("停机结果的 id 变了", "收尾",
                                     f"等的是第 {id_new} 次停机，state 里是第 {r.get('park_id')} 次")
                res = str(r.get("park_result") or r.get("phase") or "")
                if res in ("parked", "catch_failed", "contact_mismatch", "dropped_onto_shelf",
                           "disable_failed", "disable_aborted", "aborted", "error"):
                    return r
                time.sleep(0.5)
            raise StopByRule("等用户在网页上停机超时", "收尾",
                             f"{timeout:.0f} s 内没看到停机结果（state.park.park_result 一直是空）")
        finally:
            self._park_id0 = None

    def park_result(self) -> dict:
        """52.3 第 6 条：停机最后到了哪一步（park_step.park_result）+ 关键数。"""
        st = self.state()
        pk = (st.get("park") or {})
        step = pk.get("step") or {}
        return {"phase": step.get("phase"), "park_result": step.get("park_result"),
                "park_id": step.get("park_id"),
                "contact_z": step.get("contact_z"), "I0": step.get("I0"),
                "I1": step.get("I1"), "z": step.get("z"), "step": step.get("step"),
                "disabled": step.get("disabled"), "reason": step.get("reason"),
                "state": st}

    def track(self) -> dict:
        """52.4 第 4 条：执行器自己算的跟踪落后 / 按停回拉（结构化字段）。"""
        try:
            return self.state().get("track") or {}
        except Exception:  # noqa: BLE001
            return {}

    def park_step(self) -> dict:
        return (self.state().get("park") or {}).get("step") or {}


def plan_speed(segs: list[dict]) -> float:
    if not segs:
        return 0.0
    seg = segs[-1]
    vel = seg.get("vel_deg_s") or {}
    d = [abs(float(b) - float(a)) for a, b in zip(seg["q_from"], seg["q_target"])]
    best = 0.0
    for i, n in enumerate(("J1", "J2", "J3", "J4", "J5", "J6")):
        v = float(vel.get(n, 0.0))
        if v > best and d[i] > 0.05:
            best = v
    return best


def collect_errs(b: Batcher, q_from, q_to, q_end) -> dict:
    """每颗的到位误差：终点（目标）减实测；判据只看动了的关节。"""
    err = {}
    moved = [i for i in range(6) if abs(q_to[i] - q_from[i]) > 0.05]
    for i in moved:
        err[f"J{i+1}"] = round(float(q_end[i]) - float(q_to[i]), 3)
    return err


# ---------------------------------------------------------------- 主流程
class G1Runner:
    def __init__(self, b: Batcher, args):
        self.b = b
        self.args = args
        self.t0 = time.time()
        self.legs: list[LegResult] = []
        self.batches: list[dict] = []
        self.stop_events: list[dict] = []
        self.temp_log: list[dict] = []
        self.notes: list[str] = []
        self.report: dict = {"version": 1, "created": time.strftime("%Y-%m-%dT%H:%M:%S"),
                             "mode": args.mode, "args": vars(args)}
        self.seg_no = 0
        self.batch_name = ""
        self.batch_t0 = 0.0
        self.batch_stat = {}

    # ---- 公共等待 ----
    def wait_idle(self, timeout: float = 120.0) -> str:
        t0 = now_s()
        while now_s() - t0 < timeout:
            if not self.b.busy():
                return "idle"
            if self.b.phase() in ("aborted", "error"):
                return self.b.phase()
            time.sleep(0.05)
        return "timeout"

    def check_alarms(self, where: str) -> None:
        s = self.b.state()
        bad = []
        for j in s.get("joints") or []:
            e = j.get("error") or 0
            if int(e or 0) != 0:
                bad.append(f"{j.get('name')}=0x{int(e):04X}")
            if j.get("enabled") is False:
                bad.append(f"{j.get('name')} 失能")
            mode = j.get("mode")
            if mode is not None and int(mode) not in (6,):
                bad.append(f"{j.get('name')} 模式={mode}")
        if bad:
            raise StopByRule("报警 / 电源或模式掉了", where, "，".join(bad))
        hf = self.b.hold_failure()
        if hf:
            raise StopByRule("保持失效", where, str(hf))
        for j in s.get("joints") or []:
            if j.get("pos_invalid"):
                raise StopByRule("读数异常", where, str(j.get("name")))

    def _write_cmd_count(self):
        """54.3 第 6 条：执行器"写命令"的总计数（mock/直连直接读；HTTP 从 state 取）。"""
        try:
            if self.b.e is not None:
                bus = getattr(self.b.e, "bus", None)
                if bus is not None and hasattr(bus, "writes"):
                    return int(bus.writes)
                return None
            st = self.b.state()
            for key in ("writes", "write_count"):
                if st.get(key) is not None:
                    return int(st[key])
            return None
        except Exception:  # noqa: BLE001
            return None

    def check_temp(self, where: str) -> None:
        t = self.b.temps()
        self.temp_log.append({"at": where, "time": time.strftime("%H:%M:%S"),
                              "motor": t["motor"], "inverter": t["inverter"]})
        # 52.4 第 7 条：读不到（None）算“读不到”，停下（原来 None 直接放过 60 ℃ 判据）
        unread = {n: v for n, v in t["motor"].items() if v is None}
        # PC 12-22：真机执行器每颗保留最近一次全量读到的 temp_c（快读拍里也是这个值，
        # 不再是 None）；full_age_s = 最近一次全量读读到数距今秒数。没有值、
        # 或者 full_age_s > 60 s 才算读不到（60 ℃ 判据照旧）。mock 没有 full_age_s，照旧 None 即读不到。
        age = t.get("full_age_s")
        stale = age is not None and float(age) > 60.0
        if unread or stale:
            detail = f"电机温度 {list(unread)} 读不到"
            if stale:
                detail += f"（full_age_s={age}s > 60 s）"
            raise StopByRule("温度读不到", where, detail)
        hot = {n: v for n, v in t["motor"].items()
               if v is not None and float(v) >= TEMP_LIMIT_C}
        inv = t.get("inverter") or {}
        # 54.2 第 11 条：执行器改成 1 Hz、只在空闲/保持里读逆变器温度；G1 用最近一次
        # 读到的值。
        # 58.2 第 4 条：**任何一颗**连续 10 s 读不到就停（原来要六颗全是 None 才停）。
        # 每颗各记一个“从什么时候开始读不到”，读到数就清掉。
        now_t = now_s()
        since = getattr(self, "_inv_none_since", None) or {}
        self._inv_none_since = since
        for n, v in inv.items():
            if v is None:
                since.setdefault(n, now_t)
            else:
                since.pop(n, None)
        lost = sorted(n for n, t1 in since.items() if now_t - t1 >= TEMP_INV_LOST_S)
        if lost:
            # 73.1 第 1 条（P59）：逆变器温度读数缺失不算停止规则里的“电机温度 60 s 读不到”——
            # 记下来、屏幕上提示，接着做（原来 58.2 第 4 条会 StopByRule）。
            msg = (f"提示（不停）：逆变器温度连续 {TEMP_INV_LOST_S:.0f} s 读不到 "
                   f"{lost}：{ {n: inv.get(n) for n in lost} }；"
                   f"已读不到 { {n: round(now_t - since[n], 1) for n in lost} } s")
            print("    " + msg, flush=True)
            try:
                self.notes.append(f"{where}：{msg}")
            except Exception:  # noqa: BLE001
                pass
        hot_inv = {n: v for n, v in inv.items()
                   if v is not None and float(v) >= TEMP_INV_LIMIT_C}
        if hot or hot_inv:
            raise StopByRule("电机 / 逆变器温度到限", where,
                             f"电机≥{TEMP_LIMIT_C:g}℃ {hot} 逆变器≥{TEMP_INV_LIMIT_C:g}℃ {hot_inv}")

    def _plan_preview(self, q_to):
        """52.5 第 5 条：先要执行器的预览（它会给插段后的点列表）。"""
        try:
            if self.b.e is not None:
                return self.b.e.move_joints([float(v) for v in q_to], preview=True)
            return self.b._post("/api/move_joints", {"q": list(q_to), "preview": True})
        except Exception:  # noqa: BLE001
            return None

    def _note_trace(self, path) -> None:
        """这一批用过的 trace 文件（58.2 第 4 条：峰峰值按所有 trace 算）。"""
        if not path:
            return
        lst = self.__dict__.setdefault("_batch_trace_paths", [])
        if path not in lst:
            lst.append(path)

    # ---- 一段 ----
    def do_seg(self, batch: str, joint: str, q_target, where: str) -> LegResult | None:
        """预演 → 执行 → 等停 → 读终点误差。停止规则触发时抛 StopByRule；
        普通 MotionError（中止）记进 abort 并抛 StopByRule('执行器中止')。"""
        self.seg_no += 1
        # 54.3 第 6 条：batch_stat 真的更新（原来只在开头初始化，从来没变）
        try:
            self.batch_stat["legs"] = int(self.batch_stat.get("legs") or 0) + 1
        except Exception:  # noqa: BLE001
            pass
        q_from = self.b.q_actual()
        if q_from is None:
            raise StopByRule("读数异常", where, "读不到完整六关节位置，不发这一段")
        q_to = [float(v) for v in q_target]
        t_seg = time.time()
        try:
            # 52.5 第 5 条：先要执行器的预览——臂在搁架上方、这条命令要动 J1 时，
            # 执行器会插“先抬 J2 到 30°”并从新起点重规划；按它给出的点列表（最后一段的目标）走
            prev = self._plan_preview(q_to)
            guard = (prev or {}).get("shelf_guard") or {}
            if guard.get("inserted"):
                segs_pv = (prev.get("preview") or {}).get("segments") or []
                if segs_pv:
                    q_to = [float(v) for v in segs_pv[-1]["q_target"]]
                    self.notes.append(f"{where}：执行器插了“先抬 J2 到 30°”并从新起点重规划，"
                                      f"目标改成插段后的终点 {fmt_q(q_to)}")
            segs, vel = self.b.plan(q_to)
        except Exception as exc:  # noqa: BLE001
            raise StopByRule("预演被拒（围栏/力矩/限位）", where, str(exc)) from None
        # trace 单次最多 60 s；同一段里从“预演好”到“落定”可能更长（大动作 + 预演
        # 本身也要几秒），所以快到期就续一个（续 trace 不碰总线，见 start_trace）。
        tr_started = False
        tr_path = None
        tr_t0 = now_s()
        try:
            self.b.start_trace(hz=200, seconds=30.0)
            tr_started = True
            tr_path = (self.b.state().get("trace") or {}).get("path")
            self._note_trace(tr_path)
            try:
                self.b.poll_hold(True)
            except Exception:  # noqa: BLE001
                pass
        except Exception:  # noqa: BLE001
            tr_started = False

        def keep_trace():
            """快到期就换一个新的 trace 文件，保证整段都有记录。"""
            nonlocal tr_path
            if not tr_started:
                return
            try:
                if self.b.trace_remaining() > 8.0:
                    return
                self.b.stop_trace()
                time.sleep(0.05)
                self.b.start_trace(hz=200, seconds=30.0)
                tr_path = (self.b.state().get("trace") or {}).get("path")
                self._note_trace(tr_path)
                tr_t0 = now_s()
            except Exception:  # noqa: BLE001
                pass
        t_exec = now_s()
        t_stop_check = 3.0 + float(sum(float(s.get("T") or 0) for s in segs) or 0.0) * 3
        try:
            self.b.execute(q_to)
        except Exception as exc:  # noqa: BLE001
            if tr_started:
                self.b.stop_trace()
            raise StopByRule("执行器拒绝/中止", where, str(exc)) from None
        # 等这一段落定；中途每隔 1 s 查一次规则（报警/保持失效/电压/读数异常）
        last_check = now_s()
        state = "idle"
        while True:
            ph = self.b.phase()
            if not self.b.busy():
                state = "idle"
                break
            if ph in ("aborted", "error"):
                state = ph
                break
            if now_s() - last_check > 1.0:
                last_check = now_s()
                self.check_alarms(where + " 中途")
                keep_trace()
            time.sleep(0.05)
        dur = now_s() - t_exec
        time.sleep(SETTLE_S)
        if tr_started:
            try:
                self.b.stop_trace()
            except Exception:  # noqa: BLE001
                pass
        q_end = self.b.q_actual() or q_to
        err = collect_errs(self.b, q_from, q_to, q_end)
        abort = "" if state == "idle" else f"{state}：{self.b.phase_reason()}"
        leg = LegResult(batch, self.seg_no, joint, q_from, q_to, vel, dur, err,
                        abort=abort, end_q=q_end)
        self.legs.append(leg)
        # 起步反向 / 最大落后：从这一段自己的 trace 文件里算
        try:
            if tr_started and tr_path:
                leg.notes = self.analyse_trace(leg, tr_path,
                                               (t_exec - tr_t0) - 0.3,
                                               (now_s() - tr_t0) + 0.3)
            else:
                leg.notes = "trace 没起来：起步反向/落后没量"
            # 52.4 第 4 条：最大落后用执行器自己的跟踪落后（期望轨迹 − 实际），
            # 不用“离终点最近时还差多少”——到了终点它就是 0。
            tr = self.b.track() or {}
            ml = (tr.get("max_lag_deg") or {})
            moved = [f"J{i+1}" for i in range(6)
                     if abs(float(q_to[i]) - float(leg.q_from[i])) > 0.05]
            # 起步反向仍从 trace 里算（执行器只给落后）；最大落后换成执行器的数
            back_part = str(leg.notes or "")
            back_part = "；".join(x for x in back_part.split("；")
                                  if "反向" in x and "落后" not in x)
            if ml:
                cur = {n: ml.get(n) for n in moved if ml.get(n) is not None}
                if cur:
                    nmax = max(cur, key=lambda k: cur[k])
                    leg.notes = ((back_part + "；") if back_part else "") + \
                        "执行器落后 " + " ".join(f"{n} {cur[n]:.2f}°" for n in moved) + \
                        f"；最大落后 {nmax}：{cur[nmax]:.2f}°"
        except Exception as exc:  # noqa: BLE001
            leg.notes = f"trace 分析失败：{exc}"
        if abort:
            raise StopByRule("执行器中止（原地保持）", where, abort)
        try:
            self.check_alarms(where + " 段后")
        except StopByRule:
            raise
        # 段间至少 1 s
        gap = SEG_GAP_S - (time.time() - t_seg)
        if gap > 0:
            time.sleep(gap)
        return leg

    def hold_kept(self) -> dict:
        """按停/中止时 hold_all 记的 kept：mock 直接在 motion.status，真机看执行器记录。"""
        s = self.b.state()
        ms = s.get("motion") or {}
        for key in ("kept", "last_kept"):
            if ms.get(key):
                return ms[key]
        return {}

    def analyse_trace(self, leg: LegResult, path, t_a: float, t_b: float) -> str:
        """读 trace CSV（第 2、5 列 t_rel / pos_deg）：起步反向、最大落后。

        t_a / t_b 是会话内 t_rel（秒），由调用方从 trace 起点换算好。"""
        if not path:
            return "trace 文件没记录"
        p = Path(path)
        if not p.is_file():
            return f"trace 文件找不到：{path}"
        cols = None
        data: dict[str, list[tuple[float, float]]] = {}
        with p.open("r", encoding="utf-8", errors="replace") as fh:
            for ln in fh:
                if ln.startswith("#") or not ln.strip():
                    continue
                parts = ln.rstrip("\n").split(",")
                if cols is None:
                    cols = parts
                    continue
                row = dict(zip(cols, parts))
                try:
                    tr = float(row.get("t_rel") or 0)
                except Exception:  # noqa: BLE001
                    continue
                if tr < t_a - 0.3 or tr > t_b + 0.5:
                    continue
                j = row.get("joint")
                try:
                    pos = float(row.get("pos_deg"))
                except Exception:  # noqa: BLE001
                    continue
                data.setdefault(j, []).append((tr, pos))
        if not data:
            return "trace 时间窗内没数据"
        out = []
        for i in range(6):
            n = f"J{i+1}"
            pts = data.get(n) or []
            if len(pts) < 2 or abs(leg.q_to[i] - leg.q_from[i]) < 0.05:
                continue
            sgn = 1.0 if leg.q_to[i] > leg.q_from[i] else -1.0
            start = leg.q_from[i]
            back = 0.0
            for _tr, pos in pts:
                d = (pos - start) * sgn
                if d < 0:
                    back = max(back, -d)
            peak = max((pos - leg.q_to[i]) * sgn for _tr, pos in pts)
            maxlag = max(0.0, -peak)
            out.append(f"{n} 反向 {back:.2f}° 落后 {maxlag:.2f}°")
        return "；".join(out) or "trace 里没有动过"

    # ---- 批次 ----
    def begin_batch(self, name: str):
        """52.4 第 5 条：每批开头打印这一批要做什么，等用户输入“开始”才动。"""
        plan = BATCH_PLAN.get(name, "")
        print(f"\n=== 第 {name} 批开始：{plan}", flush=True)
        if not getattr(self.args, "auto_go", False) and self.b.e is None:
            # 55.3 第 8 条：只收“开始”（第零节第 18 条）；最多等 10 分钟
            self.b.ask("说要做什么了；“开始”再动（其它输入 = 停）：", ("开始",), f"第 {name} 批前")
        self.batch_name = name
        self.batch_t0 = now_s()
        self._batch_trace_paths = []
        self._inv_none_since = {}
        self.batch_stat = {"legs": 0, "max_back": 0.0, "max_back_at": "",
                           "max_lag": 0.0, "max_lag_at": "", "resend": 0,
                           "alarms": 0, "aborted": 0}

    def j5j6_peak(self, paths=None) -> dict:
        """52.4 第 8 条 + 58.2 第 4 条：J5、J6 **自己的目标不变**时位置的峰峰值，
        按**这一批所有的 trace 文件**算（原来只读最后一个）。

        每个 trace 里按目标值分段：目标一直是同一个值的那一段里取 max − min；
        各文件、各段里最大的那个写进报告。读不到就返回 None，报告里写“没量”。
        """
        out = {}
        paths = [p for p in (paths if paths is not None else self._batch_traces()) if p]
        try:
            tr = ((self.b.state().get("trace") or {}).get("path"))
        except Exception:  # noqa: BLE001
            tr = None
        if tr and tr not in paths:
            paths.append(tr)
        if not paths:
            return {"J5": None, "J6": None, "note": "没有 trace 文件，峰峰值没量", "traces": []}
        try:
            import csv as _csv

            peaks = {"J5": 0.0, "J6": 0.0}
            n_rows = {"J5": 0, "J6": 0}
            for tr_path in paths:
                p = Path(tr_path)
                if not p.is_file():
                    continue
                run: dict[str, list] = {}
                last_tgt: dict[str, str] = {}

                def flush(n):
                    vs = run.pop(n, None)
                    if not vs:
                        return
                    n_rows[n] += len(vs)
                    peaks[n] = max(peaks[n], max(vs) - min(vs))

                with open(p, "r", encoding="utf-8", errors="replace") as fh:
                    rd = _csv.reader(fh)
                    cols = None
                    for row in rd:
                        if not row or row[0].startswith("#"):
                            continue
                        if cols is None:
                            cols = row
                            continue
                        d = dict(zip(cols, row))
                        n = d.get("joint")
                        if n not in peaks:
                            continue
                        try:
                            pos = float(d.get("pos_deg"))
                        except Exception:  # noqa: BLE001
                            continue
                        tgt = d.get("target_deg")
                        if tgt != last_tgt.get(n):        # 目标变了：前面那一段收尾
                            flush(n)
                            run[n] = []
                            last_tgt[n] = tgt
                        run[n].append(pos)
                for n in list(run):
                    flush(n)
            for n in peaks:
                out[n] = round(peaks[n], 3) if n_rows[n] else None
            out["n_samples"] = n_rows
            out["traces"] = [str(x) for x in paths]
            out["note"] = f"{len(paths)} 个 trace 文件，按目标值分段取最大"
        except Exception as exc:  # noqa: BLE001
            return {"J5": None, "J6": None, "note": f"读 trace 失败：{exc}", "traces": []}
        return out

    def _batch_traces(self) -> list:
        return list(getattr(self, "_batch_trace_paths", None) or [])

    def end_batch(self, temp_note: str = ""):
        t = self.b.temps()
        extra = {"temp_note": temp_note}
        if self.batch_name.startswith("3"):
            # 52.4 第 8 条：第 3 批加“J5、J6 自己的目标不变时位置的峰峰值”一列
            extra["j5j6_peak"] = self.j5j6_peak()
        if self.batch_stat:
            extra["batch_stat"] = dict(self.batch_stat)
        self.batches.append({"batch": self.batch_name,
                             "wall_s": round(now_s() - self.batch_t0, 2),
                             **self.batch_stat, "temp": t, **extra})
        if temp_note:
            self.notes.append(f"{self.batch_name}：{temp_note}")
        self.temp_log.append({"at": f"{self.batch_name} 结束",
                              "time": time.strftime("%H:%M:%S"),
                              "motor": t["motor"], "inverter": t["inverter"]})

    # ---- 批次 0：摆位到零位 ----
    def go_zero(self):
        """第 0 批：从搁架启动后的第一次摆位。

        39.1：臂还在搁架上方时先走“离开搁架”（J2 单独抬到 30° → J3 和腕到收拢点，
        执行器 unpark 一个动作），然后才摆位到零位；这样不会让 J1 带着管子在
        V 槽里横着扫。臂已经在收拢点/零位时就不用 unpark。
        """
        self.begin_batch("0 摆位到零位")
        q = self.b.q_actual()
        if q is None:
            raise StopByRule("读数异常", "摆位", "读不到位置")
        on_shelf = bool((self.b.state().get("shelf_guard") or {}).get("over"))
        if max(abs(v) for v in q) <= ZERO_TOL_DEG:
            self.notes.append("摆位：六颗已经在零位（±0.5°），不用动")
        else:
            if on_shelf:
                self.seg_no += 1
                t0 = time.time()
                try:
                    self.b.unpark()
                except Exception as exc:  # noqa: BLE001
                    raise StopByRule("离开搁架被拒", "第0批", str(exc)) from None
                if not self.wait_until_idle(180.0, where="第0批 离开搁架"):
                    raise StopByRule("执行器中止（原地保持）", "第0批 离开搁架",
                                     self.b.phase_reason())
                self.notes.append("摆位：臂还在搁架上方 → 先走“离开搁架”"
                                  "（J2 单独抬到 30° → 收拢点）")
                self.legs.append(LegResult(
                    "0 摆位到零位", self.seg_no, "全部", q,
                    [float(v) for v in (self.b.q_actual() or q)], 0.0,
                    time.time() - t0, {}, end_q=self.b.q_actual(),
                    notes="离开搁架（unpark，39.1）"))
                q = self.b.q_actual() or q
            self.notes.append(f"摆位：{fmt_q(q)} → 零位（一次 move_joints）")
            self.do_seg("0 摆位到零位", "全部", ZERO, "摆位")
        self.end_batch()

    def wait_until_idle(self, timeout: float, where: str = "") -> bool:
        """等一段动作落定；中止/错误返回 False。"""
        t0 = now_s()
        while now_s() - t0 < timeout:
            ph = self.b.phase()
            if not self.b.busy():
                return ph not in ("aborted", "error")
            if ph in ("aborted", "error"):
                return False
            if where:
                self.check_alarms(where)
            time.sleep(0.05)
        return False

    # ---- 第 1 批：单关节 ----
    def batch1(self):
        # 73.4 C4（P59 减量）：每颗 0→+30°→0→−30°→0 各 **1 遍**（原 3 遍）
        self.begin_batch("1 单关节 ±30° 各 1 遍")
        for i, n in enumerate(("J1", "J2", "J3", "J4", "J5", "J6")):
            base = self.b.q_actual()
            if base is None or max(abs(v) for v in base) > ZERO_TOL_DEG:
                raise StopByRule("读数异常/不在零位", f"第1批 {n} 出发前",
                                 f"当前 {None if base is None else fmt_q(base)}")
            for rnd in range(1):
                for tgt in (+30.0, 0.0, -30.0, 0.0):
                    q = list(ZERO)
                    q[i] = tgt
                    self.do_seg("1 单关节", n, q, f"第1批 {n} 第{rnd+1}遍 →{tgt:+.0f}°")
        self.end_batch()

    # ---- 第 2 批：同步到 C ----
    def batch2(self):
        self.begin_batch("2 同步到姿态 C")
        q = self.b.q_actual()
        if q is None or max(abs(v) for v in q) > ZERO_TOL_DEG:
            raise StopByRule("读数异常/不在零位", "第2批 出发前",
                             f"当前 {None if q is None else fmt_q(q)}")
        # 54.3 第 6 条：真的核一下"预演期间没有写命令"（原来只有一句注释）。
        # 做法：预演 + 数执行器的写命令计数（mock/直连能直接问；HTTP 走 state）。
        try:
            n_before = self._write_cmd_count()
            # 只要"预演"（规划），不执行：走执行器的 preview 接口，不写任何电机
            self._plan_preview(POSE_C)
            n_after = self._write_cmd_count()
            if n_before is not None and n_after is not None:
                self.notes.append(f"第2批 预演期间写命令 {n_before} → {n_after}"
                                  + ("（没有写，0x0A 为 0）" if n_after == n_before else "（有写！）"))
                if n_after != n_before:
                    raise StopByRule("第2批 预演期间有写命令", "第2批",
                                     f"写命令计数 {n_before} → {n_after}")
        except StopByRule:
            raise
        except Exception as exc:  # noqa: BLE001
            self.notes.append(f"第2批 预演期间写命令没法核（{exc}）")
        self.do_seg("2 同步到 C", "全部", POSE_C, "第2批 →C")
        self.do_seg("2 同步到 C", "全部", ZERO, "第2批 C→零位")
        self.end_batch()

    # ---- 第 3 批：零位 ↔ 收拢点 30 趟 ----
    def tuck_pose(self) -> list[float]:
        s = self.b.state()
        pk = s.get("park") or {}
        poses = pk.get("poses") or {}
        t = poses.get("tuck")
        if not t:
            raise StopByRule("配置读不到", "第3批", "停机组里没有 tuck 点")
        return [float(v) for v in t]

    def round_trip(self, group: int, trip: int):
        tuck = self.tuck_pose()
        # 去程：零位 → 收拢点，中途可能按停
        self.trip_leg(group, trip, "去", ZERO, tuck)
        # 回程：收拢点 → 零位
        self.trip_leg(group, trip, "回", tuck, ZERO)

    def trip_leg(self, group: int, trip: int, leg_name: str, q_from, q_to):
        """第 3 批的一趟（去或回）。

        三组第 5 趟去程都**由脚本自己按停**（来源记 agent）：走到 press_at（默认一半）
        立刻发 /api/stop，不等它走完。原来第 1 组要求用户手点网页，实际通知到人再点
        早走完了，两次都白等（12:09、12:19）——手按这一项留作以后的专项验证，
        这里不再把它当必须项。--press-web 可以切回“等用户手按”。
        """
        where = f"第3批 第{group}组 第{trip}趟 {leg_name}"
        press_no = None
        if leg_name == "去" and trip == 5 and group in (1,):
            # 54.3 第 5 条：**默认让用户在网页上手按**；只有启动时明确给了 --press-sim
            # 才由脚本代按（原来反了：默认代按，给 --press-web 才让用户按）。
            press_no = "agent" if getattr(self.args, "press_sim", False) else "web"
        if press_no is None:
            self.do_seg("3 往返", "J1/J2/J3/J4", q_to, where)
            return
        self.seg_no += 1
        tuck_q = [float(v) for v in q_to]
        # 起点：执行前重新读一次（不用缓存：上一趟的旧值会让“走了一半”判据一开始就成立）
        self.wait_idle(5.0)
        start_q = self.b.q_actual() or [float(v) for v in q_from]
        segs, _vel = self.b.plan(tuck_q)
        # 先起记录（trace 的线程在真机上要 10–100 ms 才起来，按停那一刻才有 trace）
        # 54.3 第 7 条：按停前清掉上一次的回拉（否则第 2、3 组可能报的是上一次按停的数）
        try:
            if self.b.e is not None:
                self.b.e._backlash_last = None
        except Exception:  # noqa: BLE001
            pass
        # 55.3 第 6 条：真机（HTTP）下没有对象可清，改成记下“按停以前的那一份”，
        # 取的时候和它一样就当是上一次的
        self._bl_before = copy.deepcopy(self.b.track().get("stop_backlash") or None)
        self._trace_start(seconds=45.0)
        total_T = float(sum(float(sg.get("T") or 0) for sg in segs) or 30.0)
        frac_goal = float(self.args.press_at or 0.5)
        stop_after = max(0.3, total_T * frac_goal)
        # 按停时机交给执行器（它从“开始发目标”起算，不受脚本读状态的延迟影响）：
        # 12:31 那趟脚本还没起步就按、12:44 那趟整段走完才按，都是脚本侧判不准。
        self._stop_ctx = {"where": where, "q_start": list(start_q)}
        if press_no == "web":
            print(f"\n>>> 请用户在网页上点“停”：{where}", flush=True)
            self.b.execute(tuck_q)
        else:
            self.b.set_stop_after(stop_after)
            self.b.execute(tuck_q)
            self.notes.append(f"{where}：段落总时长 {total_T:.1f} s，执行器在 "
                              f"{stop_after:.1f} s（{frac_goal * 100:.0f}%）时自己按停")
        # 停生效 = 出现“中止保持”；等 5 s（mock 代发）/300 s（等用户，够了）
        pressed = False
        t_w = now_s()
        limit_w = 5.0 if self.args.press_sim else 300.0   # 54.3 第 5 条：等用户手按给 300 s
        nxt_note = t_w + 30.0
        while now_s() - t_w < limit_w:
            if self.b.phase() == "aborted":
                pressed = True
                break
            # mock 上“停”有时是把这一拍直接判成 done：同样说明停了
            if self.args.press_sim and not self.b.busy():
                pressed = True
                break
            if now_s() >= nxt_note:
                nxt_note = now_s() + 30.0
                rest = int(limit_w - (now_s() - t_w))
                msg = f">>> 还在等按停（还剩 {rest} s）：请现在点网页“停”或按空格"
                print(msg, flush=True)
                try:
                    self.b._post("/api/msg", {"msg": msg})
                except Exception:  # noqa: BLE001
                    pass
            time.sleep(0.01)
        if not pressed and self.args.press_sim:
            self.b.press_sim("web")
            self.notes.append(f"{where}：mock 里这一段直接走完（没留下中止保持），"
                              "回拉按 0 记、恢复跳过")
            pressed = True
        q_press = self.b.q_at_stop()
        self.wait_idle(30.0)
        q_hold = self.b.q_actual()
        kept = self.hold_kept()
        back = None
        if q_press and q_hold:
            sgn = 1.0 if tuck_q[0] > start_q[0] else -1.0
            back = round(max(0.0, (q_hold[0] - q_press[0]) * sgn), 3)
        try:
            self.b.stop_trace()
        except Exception:  # noqa: BLE001
            pass
        # 执行器在按停后 1.5 s 才记 stop_backlash，最多等 3 s 把它取回来
        ev_back = {}
        t_ev = now_s()
        while now_s() - t_ev < 3.0:
            try:
                ev_back = self.b.stop_backlash_from_events(getattr(self, "_bl_before", None))
            except Exception:  # noqa: BLE001
                ev_back = {}
            if ev_back.get("backlash"):
                break
            time.sleep(0.2)
        if press_no == "agent":
            press_no = "agent_script"
        # 52.4 第 3 条：中止原因必须是**这一次的按停**（来源 web / agent）才算“按停生效”；
        # 别的原因（起步反向、目标不变却被带着走、保持失效、心跳中止……）停下整批、报原文。
        reason_txt = str(self.b.phase_reason() or "")
        # 54.3 第 7 条：要和**这一次按停的来源**对上（"按停（来源没写）"不算；
        # 脚本代按只认"按停（agent）/脚本按停"，用户手按只认"按停（网页）"）。
        want = ("按停（agent）", "脚本按停") if press_no == "agent_script" else ("按停（网页）",)
        stop_src_ok = bool(pressed) and any(t in reason_txt for t in want) \
            and "来源没写" not in reason_txt
        self.stop_events.append({
            "where": where, "source": press_no, "pressed": pressed,
            "stop_source_ok": stop_src_ok, "reason": reason_txt,
            "q_at_press": q_press, "q_hold": q_hold, "kept": kept,
            "back_deg_J1": back,
            "within_1deg": (back is not None and back <= STOP_BACKLASH_DEG),
            "backlash_38_2": ev_back.get("backlash") or {},
            "brake_deg": ev_back.get("brake") or {},
        })
        if pressed and not stop_src_ok:
            raise StopByRule("按停生效但中止原因不是这一次的按停", where, reason_txt or "（没记原因）")
        if not pressed:
            raise StopByRule("按停没发生（等 60 s 没进入中止保持）", where,
                             f"段落总时长 {total_T:.1f} s、按停定在 {stop_after:.1f} s")
        self.wait_idle(30.0)
        if self.b.phase() in ("aborted", "error", "stopping"):
            # 52.4 第 3 条：recover 之前先把 hold_failure 原文记进报告（recover 会把它清掉）
            hf = None
            try:
                hf = self.b.hold_failure()
            except Exception:  # noqa: BLE001
                hf = None
            if hf:
                self.report.setdefault("hold_failure_before_recover", []).append(
                    {"where": where, "hold_failure": hf})
                raise StopByRule("保持失效（恢复之前先记下来）", where, str(hf))
            try:
                self.b.recover()
            except Exception as exc:  # noqa: BLE001
                raise StopByRule("恢复失败", where, str(exc)) from None
        self.do_seg("3 往返", "J1/J2/J3/J4", tuck_q, where + "（恢复后走完）")

    def jog_seg(self, joint: str, delta: float, where: str, q_expect) -> None:
        """第 4 批的一段：走网页点动同一个接口（/api/jog），记一行。"""
        self.seg_no += 1
        q_from = self.b.q_actual()
        if q_from is None:
            raise StopByRule("读数异常", where, "读不到完整六关节位置")
        t_seg = time.time()
        try:
            self.b.start_trace(hz=200, seconds=20.0)
            try:
                self.b.poll_hold(True)
            except Exception:  # noqa: BLE001
                pass
        except Exception:  # noqa: BLE001
            pass
        t_exec = now_s()
        try:
            self.b.jog(joint, delta)
        except Exception as exc:  # noqa: BLE001
            try:
                self.b.stop_trace()
            except Exception:  # noqa: BLE001
                pass
            raise StopByRule("执行器拒绝/中止", where, str(exc)) from None
        state = "idle"
        while True:
            ph = self.b.phase()
            if not self.b.busy():
                break
            if ph in ("aborted", "error"):
                state = ph
                break
            time.sleep(0.05)
        dur = now_s() - t_exec
        time.sleep(SETTLE_S)
        try:
            self.b.stop_trace()
        except Exception:  # noqa: BLE001
            pass
        q_end = self.b.q_actual() or list(q_expect)
        leg = LegResult("4 点动", self.seg_no, joint, q_from,
                        [float(v) for v in q_expect], 0.0, dur,
                        collect_errs(self.b, q_from, list(q_expect), q_end),
                        abort="" if state == "idle" else state,
                        end_q=q_end, notes="网页点动接口 /api/jog")
        self.legs.append(leg)
        if state != "idle":
            raise StopByRule("执行器中止（原地保持）", where,
                             f"{state}：{self.b.phase_reason()}")
        self.check_alarms(where + " 段后")
        gap = SEG_GAP_S - (time.time() - t_seg)
        if gap > 0:
            time.sleep(gap)

    def _trace_start(self, seconds: float = 45.0) -> bool:
        """按停那一趟先单独起一段 trace（≤60 s），保证按停那一刻有记录。"""
        try:
            if (self.b.state().get("trace") or {}).get("active"):
                self.b.stop_trace()
                time.sleep(0.05)
            self.b.start_trace(hz=200, seconds=min(60.0, float(seconds)))
            try:
                self.b.poll_hold(True)
            except Exception:  # noqa: BLE001
                pass
            return True
        except Exception:  # noqa: BLE001
            return False

    def batch3(self):
        # 73.4 C4（P59 减量）：零位↔收拢点 **10 趟**（原 3 组×10=30 趟）。
        # 第 5 趟去程走到一半时用户在网页上点一次“停”（只有这一次；不再另发两次 /api/stop）。
        self.begin_batch("3 零位↔收拢点 10 趟")
        for group in (1,):
            for trip in range(1, 11):
                self.round_trip(group, trip)
            if group < 1:
                self.check_temp(f"第3批 第{group}组 之后")
        # 第 3 组走完：请用户说顺不顺、有没有异响
        print("\n>>> 第 3 批走完（10 趟）：请用户看六个关节是不是连续转、有没有一卡一卡、有没有异响")
        # 54.3 第 5 条：要**等**用户回答（原来只记一句"用户说：____"就过去了）
        _ans3 = ""
        if self.b.e is None and not getattr(self.args, "auto_go", False):
            try:
                _ans3 = ask_input("六个关节是不是连续转、有没有异响？（说完按回车）")
            except EOFError:
                _ans3 = ""
        self.notes.append(f"第3批结束时问了用户顺不顺/异响（用户说：{_ans3 or '____'}）")
        self.end_batch()

    # ---- 第 4 批：点动 ----
    def batch4(self):
        """第 4 批：点动。

        52.4 第 4 条：`/api/jog` 是**相对当前位置**的——从 q0+5 点 −5° 到的是 q0
        （原来按 q0−5 算，每行都差 5°）。所以每一步的期望值都按“上一步的实际位置 + d”算，
        不按固定的 q0。
        --jog-manual：这一批真的跳过（按提示用户自己在网页点），不再“一下转 10°”。
        """
        self.begin_batch("4 点动")
        q0 = self.b.q_actual()
        if q0 is None:
            raise StopByRule("读数异常", "第4批", "读不到位置")
        if not self.args.jog_api:
            print("\n>>> 第 4 批（--jog-manual）：请用户在网页上逐颗点动 +5° / −5°，"
                  "点完在终端输入“继续”", flush=True)
            self.b.ask("点完输入“继续”：", ("继续",), "第4批")
            self.notes.append("第4批 --jog-manual：脚本跳过点动，由用户在网页上做")
            self.end_batch()
            return
        q_cur = list(q0)
        for i in range(6):
            for d in (+5.0, -5.0):
                q = list(q_cur)
                q[i] += d
                self.jog_seg(f"J{i+1}", d, f"第4批 J{i+1}{d:+.0f}°", q)
                q_cur = list(self.b.q_actual() or q)
        print("\n>>> 第 4 批点动走完：请用户看表现是否和以前一样（24 节 B3 第 4 条）")
        self.end_batch()

    # ---- 收尾：停机回搁架 ----
    # 55.3 第 7 条：补 disable_failed、dropped_onto_shelf
    PARK_END = ("parked", "catch_failed", "contact_mismatch", "aborted",
                "disable_aborted", "disable_failed", "dropped_onto_shelf", "error",
                "support_parked")

    def finish_park(self):
        """收尾：停机回搁架。

        52.4 第 1 条：`catch_failed` 也是结束（原来不在结束集合里，会等满 600 s）；
        停机结果不是 `parked` 时照实记下来，**不提示断电、不掉链**（断电由用户按
        18.5 / 47.4 的规定做，脚本这一轮就停在这里）。
        """
        self.begin_batch("收尾 停机回搁架")
        if self.b.e is None:
            # 55.3 第 2 条：脚本占着控制权时网页的“停机”是灰的——先交出去
            self.notes.append("收尾停机：控制权先交给网页（只查看，不停东西；真机由用户在网页上点）")
            print("\n>>> 收尾停机：前提三项请**在网页上勾**（脚本不再代勾）；"
                  "网页上点“停机”以后脚本自动往下看结果。", flush=True)
            # 55.3 第 8 条：只收“继续”（EOF、回车都算没确认 → 停）
            # 58.2 第 6 条：先等它静下来再交出（运动尾巴还 busy 时交出会被拒）
            self.b.wait_idle(20.0)
            # 58.2 第 1 条：交出以前先记下 park_id（用户手快先点了停机，也不能把这一次当成旧的）
            self.b.note_park_id()
            self.b.yield_control()
            if not self.args.auto_go:
                # 55.3 第 8 条：只收“继续”；最多等 10 分钟
                self.b.ask("看过搁架、可以停了就输入“继续”：", ("继续",), "收尾")
        try:
            # 52.4 第 5 条 + 54.3 第 1 条：真机脚本**不发停机**（前提三项要用户在网页上勾），
            # 只请用户去点、然后脚本看 state；mock 的“网页”就是脚本自己，按下三项。
            if self.b.e is not None:
                self.notes.append("收尾停机前提：mock 由脚本按下三项（真机要在网页上勾）")
                self.b.park(prereq={"gripper_empty": True, "workspace_clear": True,
                                    "shelf_ready": True})
            else:
                self.b.park()
                self.notes.append("收尾停机：请用户在网页上点（脚本没发这条请求）")
                res = self.b.wait_manual_park(900.0)
                self.notes.append(f"停机结果：第 {res.get('park_id')} 次，"
                                  f"{res.get('park_result') or res.get('phase')}")
                self.end_batch()
                if str(res.get("park_result") or res.get("phase")) != "parked":
                    raise StopByRule("收尾停机没成功（臂还在保持，**不要断电**）", "收尾",
                                     str(res.get("reason") or res.get("park_result")))
                # 58.2 第 1 条：停机走完（parked）以后，请用户在网页上点“只查看”，脚本再拿控制权。
                # 58.2 第 7 条：拿不回来照实记，不改写成“收尾停机被拒”——停机结果还在，
                # 下面“断电前现读”不要控制权也能做。
                try:
                    self.b.take_back_after_web("停机")
                except WaitTimeout:
                    raise
                except Exception as exc:  # noqa: BLE001
                    self.notes.append(f"拿回控制权失败（停机结果不受影响）：{exc}")
                    print(f"\n>>> 拿回控制权失败：{exc}；停机结果照实记，下面只读 state 核一遍", flush=True)
                # 58.2 第 2 条：提示断电以前现读一次（六颗电源、startup_done、位置对 parked_q、
                # park_id、park_result）；有一条不对就写“不要断电”，这一轮算没过。
                vo = self.b.park_verify_off()
                self.report["verify_off"] = vo
                if not vo.get("ok"):
                    raise StopByRule("停机以后现读不过（臂可能还在保持，**不要断电**）", "收尾",
                                     "；".join(vo.get("reasons") or []))
                self.notes.append(f"断电前现读（58.2 第 2 条）：六颗电源 {vo.get('power')}、"
                                  f"startup_done={vo.get('startup_done')}、"
                                  f"park_id={vo.get('park_id')}、park_result={vo.get('park_result')}"
                                  "：可以断电")
                print("\n>>> 停机以后现读：六颗电源都是 0、失能着、"
                      "还是这一次的 parked：**可以断电**", flush=True)
                return
        except Exception as exc:  # noqa: BLE001
            # 58.2 第 7 条：照实写是哪一步出的问题（原来一律写成“收尾停机被拒”）
            self.notes.append(f"收尾停机这一步停下：{type(exc).__name__}：{exc}")
            self.end_batch()
            raise
        t0 = now_s()
        phase = None
        while now_s() - t0 < 600.0:
            ps = self.b.park_step()
            phase = ps.get("phase")
            if phase in self.PARK_END:
                break
            time.sleep(0.2)
        res = {}
        try:
            res = self.b.park_result()
        except Exception:  # noqa: BLE001
            pass
        self.notes.append(f"停机 phase={phase}；park_result={res.get('park_result')}；"
                          f"接住高度 {res.get('contact_z')}")
        self.end_batch()
        if phase != "parked":
            raise StopByRule("收尾停机没成功（臂的状态请按原文处理）", "收尾",
                             f"{phase}：{res.get('reason') or self.b.phase_reason()}")
        # 58.2 第 2 条：断电前现读（mock 走同一个函数）
        vo = self.b.park_verify_off()
        self.report["verify_off"] = vo
        if not vo.get("ok"):
            raise StopByRule("停机以后现读不过（臂可能还在保持，**不要断电**）", "收尾",
                             "；".join(vo.get("reasons") or []))
        self.notes.append(f"断电前现读（58.2 第 2 条）：六颗电源 {vo.get('power')}、"
                          f"startup_done={vo.get('startup_done')}、"
                          f"park_id={vo.get('park_id')}、park_result={vo.get('park_result')}：可以断电")

    # ---- 汇总 ----
    def run(self):
        try:
            # 38.2：脚本自己要控制权（网页不用关，它会自动变成“只看”）。
            # 以前漏了这一步，第一段预演就报“没有控制权”直接停。
            try:
                self.b.acquire()
            except Exception as exc:  # noqa: BLE001
                raise StopByRule("拿不到控制权", "开始前", str(exc)) from None
            self.b.start_heartbeat_thread()
            self.check_alarms("开始前")
            self.check_temp("开始前")
            scale = self.b.speed_scale()
            self.notes.append(f"速度倍率 {scale * 100:.0f}%")
            if abs(scale - 0.5) > 1e-6:
                raise StopByRule("速度不是 50%", "开始前", f"当前 {scale}")
            part = getattr(self.args, "part", "full")
            if part == "from3":
                # 只跑第 3、4 批：臂现在在收拢点，先摆到零位
                self.notes.append("只跑第 3、4 批（--part from3）：先摆位到零位")
                self.go_zero()
                self.check_temp("零位")
            else:
                self.go_zero()
                self.check_temp("零位")
                self.batch1()
                self.check_temp("第1批 之后")
                self.batch2()
                self.check_temp("第2批 之后")
            self.batch3()
            self.batch4()
            self.check_temp("第4批 之后")
            self.finish_park()
            self.report["result"] = "完成"
        except WaitTimeout as wt:
            # 58.2 第 8 条：等用户超过 10 分钟——写报告、交出控制权（脚本不发停机），
            # 臂交给执行器的空闲规则；屏幕和报告里都写明
            self.report["result"] = "等用户超时（臂交给空闲规则）"
            self.report["stop"] = {"rule": wt.rule, "where": wt.where, "detail": wt.detail}
            print(f"\n!!! {wt}")
            self.notes.append(f"停止规则：{wt}")
            self.notes.append(self.b.hand_to_idle())
        except StopByRule as rule:
            self.report["result"] = "停止规则触发"
            self.report["stop"] = {"rule": rule.rule, "where": rule.where,
                                   "detail": rule.detail}
            print(f"\n!!! 停止规则触发：{rule}")
            self.notes.append(f"停止规则：{rule}")
        except KeyboardInterrupt:
            # 58.2 第 7 条：按 Ctrl-C 也要把报告写盘（原来直接 return，报告没有）
            self.report["result"] = "用户按了 Ctrl-C（脚本停了）"
            print("\n>>> 收到 Ctrl-C：G1 脚本停了。执行器照旧在保持；"
                  "**不要断电**，先看实物，再决定继续、停机还是扶持停机。", flush=True)
            self.notes.append("Ctrl-C：脚本停了。执行器照旧在保持；停机没成功以前**不要断电**")
        except Exception as exc:  # noqa: BLE001
            # 52.4 第 6 条：任何异常（规划失败、执行失败、停机被拒、读状态失败）都先把
            # 已经做完的段、按停、温度记录写盘，再退出（print 同步写文件，见 run_main）
            self.report["result"] = "异常退出"
            self.report["error"] = str(exc)
            self.report["traceback"] = traceback.format_exc()
            print(f"\n!!! 异常退出：{exc}")
            self.notes.append(f"异常：{exc}")
        finally:
            self.b.stop_heartbeat_thread()
            try:
                self.b.release()
            except Exception:  # noqa: BLE001
                pass
            try:
                if self.b.trace_active():
                    self.b.stop_trace()
            except Exception:  # noqa: BLE001
                pass
            self.report["legs"] = [l.as_dict() for l in self.legs]
            self.report["batches"] = self.batches
            self.report["stop_events"] = self.stop_events
            self.report["temp_log"] = self.temp_log
            self.report["notes"] = self.notes
            self.report["wall_s"] = round(time.time() - self.t0, 1)
            self.report["sum"] = summarise(self.legs)
        return self.report


def summarise(legs: list[LegResult]) -> dict:
    """38.3：每批一行汇总 + 全局最大起步反向/落后。"""
    def one(l: LegResult):
        rec = {"batch": l.batch, "seg": l.seg_no, "joint": l.joint,
               "q_to": l.q_to, "dur": round(l.duration, 2),
               "err": l.err, "abort": l.abort, "info": l.notes}
        for tok in str(l.notes).split("；"):
            if "反向" in tok:
                try:
                    rec["back"] = float(tok.split("反向")[1].split("°")[0])
                except Exception:  # noqa: BLE001
                    pass
            if "落后" in tok:
                try:
                    rec["lag"] = float(tok.split("落后")[1].split("°")[0])
                except Exception:  # noqa: BLE001
                    pass
        return rec

    rows = [one(l) for l in legs]
    by_batch: dict[str, list[dict]] = {}
    for r in rows:
        by_batch.setdefault(r["batch"], []).append(r)
    out = {"by_batch": {}}
    for b, rs in by_batch.items():
        backs = [(r.get("back"), r) for r in rs if r.get("back") is not None]
        lags = [(r.get("lag"), r) for r in rs if r.get("lag") is not None]
        bmax = max(backs, key=lambda t: t[0]) if backs else (None, None)
        lmax = max(lags, key=lambda t: t[0]) if lags else (None, None)
        out["by_batch"][b] = {
            "legs": len(rs),
            "max_back_deg": bmax[0],
            "max_back_at": None if bmax[1] is None else
                f"{bmax[1]['joint']} 第{bmax[1]['seg']}段",
            "max_lag_deg": lmax[0],
            "max_lag_at": None if lmax[1] is None else
                f"{lmax[1]['joint']} 第{lmax[1]['seg']}段",
            "aborts": sum(1 for r in rs if r["abort"]),
            "max_err": max((abs(v) for r in rs for v in (r["err"] or {}).values()
                            if v is not None), default=None),
        }
    return out


# ---------------------------------------------------------------- mock 入口
def run_mock(args) -> dict:
    from arm.executor import Executor  # noqa: E402

    # mock 里没有网页，第 1 组第 5 趟的“用户按停”由脚本代发一次 /api/stop（来源 web）
    args.press_sim = True
    if not args.press_at:
        args.press_at = 0.5

    runs_dir = Path(args.runs_dir) if args.runs_dir else Path(
        ROOT / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_g1mock")
    runs_dir.mkdir(parents=True, exist_ok=True)
    # 52.6 第 1 条：mock 要在“已标定”的配置上跑。配置整份复制到临时目录（副本里按
    # 47.3 工具自己的写盘函数生成六颗的记录），执行器指向副本——不碰真实配置。
    if cfgmod.machine() == "metal":
        from arm import config as _cfg
        from arm import calibration as _cal
        from arm.calib import calibrate_all_mock as _mkcal
        _tmp = Path(tempfile.mkdtemp(prefix="g1mock_cfg_"))
        for f in _cfg.CONFIG_DIR.glob("*.json"):
            shutil.copy2(f, _tmp / f.name)
        _cfg.CONFIG_DIR = _tmp
        _mkcal()
        st = _cal.status()
        print(f"[g1] mock 配置：{_tmp}（47.3 记录 {len(st.get('missing') or {})} 颗缺）",
              flush=True)
    cfg = {"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
           "idle_park_s": 3600, "push_hz": 50, "state_push_hz": 50,
           "runs_dir": str(runs_dir)}
    e = Executor(cfg)
    e.connect("mock")
    # 52.4 第 10 条：mock 里的搁架位按当前配置的 poses.park 取（原来写死旧臂的 J1 = +92.181，
    # 金属臂是 −90，G2 靠 confirmed=True 盖住了这 182°，“mock 全过”说明不了流程）。
    pk = e.park_config()
    q_park = [float(v) for v in ((pk.get("poses") or {}).get("park") or [0.0] * 6)]
    # 67.1：真机配置里 59.3 第 8 步存的 parked_q（“手放”，腕是垂着的，J4 = 57.9）和
    # poses.park（J4 = 90）差 32°。mock 从搁架启动要比对的就是这份 parked_q，所以起始姿态
    # 用它（没有才用 poses.park）；否则第一步“离开搁架”就被启停比对拦下（carry/64 上就是这样）。
    from arm.executor import _parked_q_list
    q_hand = _parked_q_list(pk)
    src = "poses.park"
    if q_hand:
        q_park = q_hand
        src = "park.json 的 parked_q（手放）"
    print(f"[g1] mock 起始姿态：{src} {q_park}", flush=True)
    start = {f"J{i + 1}": q_park[i] for i in range(6)}
    e.bus.q.update(start)
    e.bus.target.update(start)
    e.bus._targets.update(start)
    e.bus.startup_done = True
    e._on_shelf = True
    # 52.5 第 2 条：mock 的限流回读改成按配置了（金属臂 J2 6 A、J3 8 A），这里不再
    # 手工盖成 6 A（G1_MOCK_LIMIT_6A 开关去掉）。
    if args.scale:
        e.set_speed_scale(float(args.scale))
    b = Batcher(execu=e)
    r = G1Runner(b, args).run()
    try:
        e.disconnect()
    except Exception:  # noqa: BLE001
        pass
    return r


# ---------------------------------------------------------------- hw 入口
def run_hw(args) -> dict:
    base = args.base or f"http://127.0.0.1:{args.port}"
    b = Batcher(base_url=base)
    s = b.state()
    if not s.get("connected"):
        raise SystemExit("执行器还没连接：先在网页上连接（hw）并完成启动/抬离")
    ms = s.get("motion") or {}
    if ms.get("busy"):
        raise SystemExit("执行器正忙，先按停")
    if s.get("hold_failure"):
        raise SystemExit("保持失效中，先处理")
    if s.get("park_block"):
        raise SystemExit("启停比对拦截：看过实物后点“已确认”")
    return G1Runner(b, args).run()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="G1 基本运动批处理（第三十八节）")
    ap.add_argument("--mode", choices=("mock", "hw"), default="mock")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--base", default="")
    ap.add_argument("--runs-dir", default="")
    ap.add_argument("--scale", default="", help="mock 用：速度倍率，默认 0.5")
    ap.add_argument("--out", default="")
    ap.add_argument("--jog-api", dest="jog_api", action="store_true", default=True,
                    help="第 4 批点动走和网页同一个接口 /api/jog（默认）")
    ap.add_argument("--jog-manual", dest="jog_api", action="store_false",
                    help="第 4 批改成用户手点：脚本跳过，等用户点完再收尾")
    ap.add_argument("--press-at", default="0.5",
                    help="mock 用：按停触发在 J1 走完多少比例（默认 0.5）")
    ap.add_argument("--press-web", action="store_true",
                    help="（旧开关，现在默认就是等用户在网页手按；留着只为兼容老命令）")
    ap.add_argument("--part", choices=("full", "from3"), default="full",
                    help="full=全部；from3=只跑第 3、4 批和收尾（臂要已在收拢点/零位）")
    ap.add_argument("--press-sim", action="store_true",
                    help="mock/自检用：第 1 组第 5 趟由脚本代发按停（真机下这个参数会被拒绝）")
    ap.add_argument("--auto-go", action="store_true",
                    help="mock/自检用：每批不等用户输入“开始”（真机不要用）")
    args = ap.parse_args(argv)

    # 54.3 第 5 条：这几个开关是给 mock/自检用的，真机下一律拒绝
    if args.mode != "mock":
        bad = [n for n, on in (("--auto-go", getattr(args, "auto_go", False)),
                               ("--press-sim", getattr(args, "press_sim", False)))
               if on]
        if bad:
            raise SystemExit(f"✗ 真机下不能用 {'、'.join(bad)}：它们会替用户确认/按停。"
                             "请去掉这些参数重新跑")
    if args.mode == "mock":
        rep = run_mock(args)
    else:
        try:
            rep = run_hw(args)
        except KeyboardInterrupt:
            # 55.3 第 3 条：接 Ctrl-C。脚本停了，执行器照旧保持；停机没成功以前不要断电。
            print("\n>>> 收到 Ctrl-C：G1 脚本停了。执行器照旧在保持；"
                  "**不要断电**，先看实物，再决定继续、停机还是扶持停机。", flush=True)
            return 130
        except SystemExit:
            raise
        except Exception as exc:  # noqa: BLE001
            print(f"[g1] 真机模式没开始：{exc}")
            print("    先确认执行器（8770）连上真机、已启动并抬离，再跑本脚本。")
            return 2

    out = Path(args.out) if args.out else Path(
        ROOT / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_g1")
    out.mkdir(parents=True, exist_ok=True)
    (out / "g1_report.json").write_text(
        json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
    md = repo_md(rep)
    (out / "g1_report.md").write_text(md, encoding="utf-8")
    print("\n" + md)
    print(f"\n报告：{out / 'g1_report.json'}")
    return 0 if rep.get("result") == "完成" else 1


def repo_md(rep: dict) -> str:
    L = []
    L.append(f"# G1 批处理报告（{rep.get('mode')}）")
    L.append("")
    L.append(f"- 生成：{rep.get('created')}，用时 {rep.get('wall_s')} s")
    L.append(f"- 结果：**{rep.get('result')}**")
    st = rep.get("stop")
    if st:
        L.append(f"- 停止：{st.get('rule')} @ {st.get('where')}：{st.get('detail')}")
    if rep.get("error"):
        L.append(f"- 异常：{rep.get('error')}")
    L.append("")
    L.append("## 每批汇总（38.3）")
    L.append("")
    L.append("| 批 | 段数 | 最大起步反向 | 在哪段 | 最大落后 | 在哪段 | 中止 | 最大到位误差 |")
    L.append("|---|---|---|---|---|---|---|---|")
    for name, s in (rep.get("sum") or {}).get("by_batch", {}).items():
        L.append(f"| {name} | {s['legs']} | {s['max_back_deg']} | {s['max_back_at']} | "
                 f"{s['max_lag_deg']} | {s['max_lag_at']} | {s['aborts']} | {s['max_err']} |")
    L.append("")
    se = rep.get("stop_events") or []
    if se:
        L.append("## 按停")
        L.append("")
        L.append("| 位置 | 来源 | 按停位置(°) | 保持位置(°) | 刹车距离(°) | "
                 "回拉 38.2(°) | ≤1° | 中止原因 | kept |")
        L.append("|---|---|---|---|---|---|---|---|---|")
        for x in se:
            qa = x.get("q_at_press") or []
            qh = x.get("q_hold") or []
            a0 = "—" if not qa else f"{qa[0]:.3f}"
            h0 = "—" if not qh else f"{qh[0]:.3f}"
            brake = "—" if (not qa or not qh) else f"{abs(qh[0] - qa[0]):.3f}"
            bl = (x.get("backlash_38_2") or {}).get("backlash") or {}
            bls = "；".join(f"{k} {v}" for k, v in bl.items()) if bl else "—"
            L.append(f"| {x['where']} | {x['source']} | {a0} | {h0} | {brake} | "
                     f"{bls} | {x['within_1deg']} | {x.get('reason') or ''} | {x['kept']} |")
        L.append("")
    for bt in rep.get("batches") or []:
        if bt.get("j5j6_peak"):
            pk = bt["j5j6_peak"]
            L.append(f"- {bt['batch']}：J5 峰峰 {pk.get('J5')}°、J6 峰峰 {pk.get('J6')}°"
                     f"（{pk.get('note')}）")
    if any(bt.get("j5j6_peak") for bt in rep.get("batches") or []):
        L.append("")
    tl = rep.get("temp_log") or []
    if any(all((t.get("motor") or {}).get(n) is None for n in (f"J{i}" for i in range(1, 7)))
           for t in tl):
        L.append("> 温度读数不可用：ECB 的 0x1C/0x1D（温度）这次读不到，表中 None 就是这个原因；"
                 "不是没测，是取不到。热状态请看同场的 state.csv 里 ρ 和电流。")
        L.append("")
    if tl:
        L.append("## 温度")
        L.append("")
        L.append("| 时刻 | 时间 | J1 | J2 | J3 | J4 | J5 | J6 |")
        L.append("|---|---|---|---|---|---|---|---|")
        for t in tl:
            m = t.get("motor") or {}
            vals = " | ".join(str(m.get(n)) for n in (f"J{i}" for i in range(1, 7)))
            L.append(f"| {t['at']} | {t['time']} | {vals} |")
        L.append("")
    notes = rep.get("notes") or []
    if notes:
        L.append("## 备注")
        L.append("")
        for n in notes:
            L.append(f"- {n}")
    return "\n".join(L) + "\n"


if __name__ == "__main__":
    raise SystemExit(main())
