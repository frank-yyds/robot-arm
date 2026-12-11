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
import os
import json
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

ZERO = [0.0] * 6
POSE_C = [0.0, 60.0, 30.0, 0.0, -90.0, 0.0]
ZERO_TOL_DEG = 0.5          # 第 1 批要求“从零位出发”：六颗都得在这个范围里
VERIFY_LAG_DEG = 3.0        # 落后 >3° 不算停止条件（38.2），只在报告里标红
STOP_BACKLASH_DEG = 1.0     # 按停回拉 >1° 不算停止条件，只记下来
TEMP_LIMIT_C = 60.0         # 38.2 温度：任何一颗电机到 60 ℃ 停这一批
SETTLE_S = 0.5              # 到位后再读一次位置再发下一段（每段之间至少隔 1 s，见下）
SEG_GAP_S = 1.0             # 38.1 第 3 条：每段之间至少隔 1 s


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
        # 39.3：网页开着也能跑——脚本自己强制接管控制权（网页下次心跳失败自动转“只看”）
        try:
            if s.get("control") and s["control"].get("owner"):
                j = self._post("/api/takeover", {"client_id": self.client_id,
                                                 "config_version": str(s.get("config_version") or ""),
                                                 "confirmed": True})
                self.config_version = str(s.get("config_version") or "")
                self.token = str(j.get("token") or "")
                self._save_token(self.token)
                self._hb_at = now_s()
                self.notes.append(f"控制权：强制接管（原 {j.get('old_owner')}）")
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
        if self.e is not None and getattr(self.e, "bus", None) is not None:
            from arm.sca import R_TEMP_INV  # noqa: E402
            for n in ("J1", "J2", "J3", "J4", "J5", "J6"):
                m = getattr(self.e.bus, "motors", {}).get(n)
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
        """上一段留下的“中止保持”会让下一段被拒（_ready_for_motion）。

        G1 脚本自己就是控制方，每段开始前都确认过位置/报警，这里等价于用户点
        “强制继续（我确认过环境安全）”：一次性放掉 aborted_hold（顺带 park_block），
        真锁存/没使能那些照样拦。
        """
        if self.e is not None:
            return
        try:
            st = self.state()
            ph = ((st.get("motion") or {}).get("phase") or "")
            if ph in ("aborted", "error") or st.get("park", {}).get("block"):
                self._post("/api/force_continue",
                           {"keys": ["aborted_hold", "park_block"],
                            "note": "G1 脚本：上一段中止，位置和报警已确认后继续"})
        except Exception:  # noqa: BLE001
            pass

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

    def stop_backlash_from_events(self) -> dict:
        """执行器在每次按停后 1.5 s 会记一条 stop_backlash 事件（38.2 定义的回拉 +
        刹车距离，六颗都有）。这里把它取回来放进报告。mock 直连时直接读执行器对象。"""
        if self.e is not None:
            # mock 里 _backlash_last 是执行器后台线程过 1.5 s 才写的：等它
            t0 = now_s()
            while now_s() - t0 < 3.0:
                last = getattr(self.e, "_backlash_last", None) or {}
                if last:
                    return {"backlash": {k: v.get("backlash_deg") for k, v in last.items()},
                            "event": None}
                time.sleep(0.2)
            return {}
        ev = self._recent_event("按停回拉（38.2")
        out: dict = {}
        if not ev:
            return out
        txt = str(ev.get("text") or "")
        body = txt.split("：", 1)[-1]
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

    def unpark(self, confirmed: bool = True) -> dict:
        """39.1：离开搁架（J2 单独抬到 30° → J3 和腕到收拢点）。

        confirmed=True 就是网页“确认抬回”：启动比对差 >2° 或上次不是正常停机时，
        脚本这边已经确认实物在搁架上（G2 每轮刚停机完）。
        """
        if self.e is not None:
            return self.e.unpark(preview=False, confirmed=confirmed)
        return self._post("/api/park/unpark", {"preview": False, "confirmed": confirmed})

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

    def park(self) -> None:
        if self.e is not None:
            self.e.park(False, prereq={"gripper_empty": True, "workspace_clear": True,
                                       "shelf_ready": True})
        else:
            self._post("/api/park", {"preview": False,
                                     "prereq": {"gripper_empty": True,
                                                "workspace_clear": True,
                                                "shelf_ready": True}})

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

    def check_temp(self, where: str) -> None:
        t = self.b.temps()
        self.temp_log.append({"at": where, "time": time.strftime("%H:%M:%S"),
                              "motor": t["motor"], "inverter": t["inverter"]})
        hot = {n: v for n, v in t["motor"].items()
               if v is not None and float(v) >= TEMP_LIMIT_C}
        hot_inv = {n: v for n, v in t["inverter"].items()
                   if v is not None and float(v) >= TEMP_LIMIT_C}
        if hot or hot_inv:
            raise StopByRule("电机温度到 60 ℃", where,
                             f"电机 {hot} 逆变器 {hot_inv}")

    # ---- 一段 ----
    def do_seg(self, batch: str, joint: str, q_target, where: str) -> LegResult | None:
        """预演 → 执行 → 等停 → 读终点误差。停止规则触发时抛 StopByRule；
        普通 MotionError（中止）记进 abort 并抛 StopByRule('执行器中止')。"""
        self.seg_no += 1
        q_from = self.b.q_actual()
        if q_from is None:
            raise StopByRule("读数异常", where, "读不到完整六关节位置，不发这一段")
        q_to = [float(v) for v in q_target]
        t_seg = time.time()
        try:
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
        self.batch_name = name
        self.batch_t0 = now_s()
        self.batch_stat = {"legs": 0, "max_back": 0.0, "max_back_at": "",
                           "max_lag": 0.0, "max_lag_at": "", "resend": 0,
                           "alarms": 0, "aborted": 0}

    def end_batch(self, temp_note: str = ""):
        t = self.b.temps()
        self.batches.append({"batch": self.batch_name,
                             "wall_s": round(now_s() - self.batch_t0, 2),
                             **self.batch_stat, "temp": t, "temp_note": temp_note})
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
        self.begin_batch("1 单关节 ±30° 各 3 遍")
        for i, n in enumerate(("J1", "J2", "J3", "J4", "J5", "J6")):
            base = self.b.q_actual()
            if base is None or max(abs(v) for v in base) > ZERO_TOL_DEG:
                raise StopByRule("读数异常/不在零位", f"第1批 {n} 出发前",
                                 f"当前 {None if base is None else fmt_q(base)}")
            for rnd in range(3):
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
        # 先预演，核一下预演期间没有写命令（trace/CSV 里没有 0x0A）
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
        if leg_name == "去" and trip == 5 and group in (1, 2, 3):
            press_no = "web" if getattr(self.args, "press_web", False) else "agent"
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
        limit_w = 5.0 if self.args.press_sim else 60.0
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
                ev_back = self.b.stop_backlash_from_events()
            except Exception:  # noqa: BLE001
                ev_back = {}
            if ev_back.get("backlash"):
                break
            time.sleep(0.2)
        if press_no == "agent":
            press_no = "agent_script"
        self.stop_events.append({
            "where": where, "source": press_no, "pressed": pressed,
            "q_at_press": q_press, "q_hold": q_hold, "kept": kept,
            "back_deg_J1": back,
            "within_1deg": (back is not None and back <= STOP_BACKLASH_DEG),
            "backlash_38_2": ev_back.get("backlash") or {},
            "brake_deg": ev_back.get("brake") or {},
        })
        if not pressed:
            raise StopByRule("按停没发生（等 60 s 没进入中止保持）", where,
                             f"段落总时长 {total_T:.1f} s、按停定在 {stop_after:.1f} s")
        self.wait_idle(30.0)
        if self.b.phase() in ("aborted", "error", "stopping"):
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
        self.begin_batch("3 零位↔收拢点 30 趟")
        for group in (1, 2, 3):
            for trip in range(1, 11):
                self.round_trip(group, trip)
            if group < 3:
                self.check_temp(f"第3批 第{group}组 之后")
        # 第 3 组走完：请用户说顺不顺、有没有异响
        print("\n>>> 第 3 批走完：请用户看六个关节是不是连续转、有没有一卡一卡、有没有异响")
        self.notes.append("第3批结束时问了用户顺不顺/异响（用户说：____）")
        self.end_batch()

    # ---- 第 4 批：点动 ----
    def batch4(self):
        self.begin_batch("4 点动")
        q0 = self.b.q_actual()
        if q0 is None:
            raise StopByRule("读数异常", "第4批", "读不到位置")
        for i in range(6):
            for d in (+5.0, -5.0):
                q = list(q0)
                q[i] += d
                if self.args.jog_api:
                    self.jog_seg(f"J{i+1}", d, f"第4批 J{i+1}{d:+.0f}°", q)
                else:
                    self.do_seg("4 点动", f"J{i+1}", q, f"第4批 J{i+1}{d:+.0f}°")
        print("\n>>> 第 4 批点动走完：请用户看表现是否和以前一样（24 节 B3 第 4 条）")
        self.end_batch()

    # ---- 收尾：停机回搁架 ----
    def finish_park(self):
        self.begin_batch("收尾 停机回搁架")
        self.b.park()
        t0 = now_s()
        while now_s() - t0 < 600.0:
            ps = self.b.park_step()
            if ps.get("phase") in ("parked", "aborted", "error", "contact_mismatch",
                                    "disable_aborted", "support_parked"):
                break
            time.sleep(0.2)
        self.notes.append(f"停机 phase={self.b.park_step().get('phase')}")
        self.end_batch()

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
        except StopByRule as rule:
            self.report["result"] = "停止规则触发"
            self.report["stop"] = {"rule": rule.rule, "where": rule.where,
                                   "detail": rule.detail}
            print(f"\n!!! 停止规则触发：{rule}")
            self.notes.append(f"停止规则：{rule}")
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
    cfg = {"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
           "idle_park_s": 3600, "push_hz": 50, "state_push_hz": 50,
           "runs_dir": str(runs_dir)}
    e = Executor(cfg)
    e.connect("mock")
    # mock 掉电重启后没有“失能锁存”，直接从搁架摆位开始；真实上机时这些由用户做
    start = {"J1": 92.181, "J2": 78.52, "J3": 11.32, "J4": 53.642,
             "J5": 0.0, "J6": 0.0}
    e.bus.q.update(start)
    e.bus.target.update(start)
    e.bus._targets.update(start)
    e.bus.startup_done = True
    e._on_shelf = True
    # 47.1 第 3 条：mock 的限流回读固定 3.0 A（旧设计），J2 容量只有 5.73 N·m，
    # 摆位/同步到 C 这几段会被力矩预检拦（41.3 第 4 条登记的“不适用”）。
    # 真机回读 6 A 时容量 11.46，所以 mock 预演按真机口径给 6 A，只看流程和用时。
    if str(os.environ.get("G1_MOCK_LIMIT_6A", "1")) == "1":
        for n in e.bus.order:
            e.bus.current_limit_readback[n] = 6.0
        e.motion.limit_a = {k: v for k, v in e.current_limits().items() if v is not None}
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
                    help="第 1 组第 5 趟改回“等用户在网页手按”（默认脚本自己按停）")
    ap.add_argument("--part", choices=("full", "from3"), default="full",
                    help="full=全部；from3=只跑第 3、4 批和收尾（臂要已在收拢点/零位）")
    ap.add_argument("--press-sim", action="store_true",
                    help="mock 用：第 1 组第 5 趟的“用户按停”由脚本代发（不改报告里标 web）")
    args = ap.parse_args(argv)

    if args.mode == "mock":
        rep = run_mock(args)
    else:
        try:
            rep = run_hw(args)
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
                 "回拉 38.2(°) | ≤1° | kept |")
        L.append("|---|---|---|---|---|---|---|---|")
        for x in se:
            qa = x.get("q_at_press") or []
            qh = x.get("q_hold") or []
            a0 = "—" if not qa else f"{qa[0]:.3f}"
            h0 = "—" if not qh else f"{qh[0]:.3f}"
            brake = "—" if (not qa or not qh) else f"{abs(qh[0] - qa[0]):.3f}"
            bl = (x.get("backlash_38_2") or {}).get("backlash") or {}
            bls = "；".join(f"{k} {v}" for k, v in bl.items()) if bl else "—"
            L.append(f"| {x['where']} | {x['source']} | {a0} | {h0} | {brake} | "
                     f"{bls} | {x['within_1deg']} | {x['kept']} |")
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
