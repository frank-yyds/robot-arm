"""六关节高频诊断采样。

只在明确调用时运行，不参与控制。默认 100 Hz，采：
位置 0x06、电流 0x04、速度 0x05（每 2 个样本）、错误 0xFF（每 5 个样本）。
写 runs/trace_YYYYmmdd_HHMMSS.csv，一行一个关节。

注意：ECB/CAN 是共享总线。采样率越高，越可能和运动/停止命令抢总线；
所以它不是常开功能，只在诊断时开 5–10 秒。
"""
from __future__ import annotations

import csv
import struct
import threading
import time
from pathlib import Path

from .joints import JointState
from .sca import (DEG_PER_MOTOR_TURN, IQ24, R_CURRENT, R_ERROR, R_MODE,
                  R_POSITION, R_POWER, R_VELOCITY, VELOCITY_FULL_RPM)


class TraceSampler:
    def __init__(self, ex, hz: float = 100.0, seconds: float = 10.0,
                 joints=None, status_hz: float = 5.0, light: bool = False,
                 mode: str = ""):
        self.ex = ex
        # 27.3：mode="cvp" 时用 0x94 一次取位置/速度/电流（六颗一轮一条指令），
        # 才能到 ≥100 Hz；默认空 = 原来的逐条指令模式
        self.mode = str(mode or "")
        # B1 用：只采位置 + 电源/模式/报警，节拍能上 20 Hz
        self.light = bool(light)
        self.joints = ([str(x).upper() for x in joints] if joints else None)
        # 0x2B power / 0x55 mode 的采样频率；默认 5 Hz，诊断掉使能时可调到 10 Hz
        self.status_hz = max(0.5, min(float(status_hz or 5.0), float(hz)))
        self.hz = max(5.0, min(200.0, float(hz)))
        self.seconds = max(1.0, min(60.0, float(seconds)))
        self.path: Path | None = None
        # 37.1 后查：路径在 start() 里生成，但 status() 在 start() 返回后马上被调，
        # 那时线程可能还没跑起来、path 还是 None。放宽为“创建时就定”，
        # 让调用方（G1 批处理脚本）能当场拿到这一段自己的 trace 文件。
        try:
            self.path = Path(self.ex.runs_dir) / (
                f"trace_{time.strftime('%Y%m%d_%H%M%S')}_{int(time.time() * 1000) % 1000:03d}_"
                f"{id(self) % 1000:03d}.csv")
        except Exception:  # noqa: BLE001
            self.path = None
        self.error = ""
        self.started = 0.0
        self.finished = 0.0
        self.samples = 0
        self.actual_hz = 0.0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        # 37.1 第 1 条：最近一轮读数给执行器用（poll_hold 期间 _refresh 不再读总线，
        # 保持失效检测/保持力矩/围栏都用这一份）
        self.latest_states: dict[str, JointState] = {}
        self.latest_q: list[float | None] = []
        # 37.1 后查（G1 脚本）：最近一次“可见变化”的时刻。只读状态/心跳不算变化，
        # trace 每轮读数只有在运动状态（motion.busy）或位置真动过才刷新它；
        # 空闲 10 分钟自动停机用它判“有人在盯”，否则长时间 trace 会让臂
        # 一直空中保持、不自动停机。
        self.latest_change_at = 0.0
        self.latest_at = 0.0

    def start(self):
        if self._thread and self._thread.is_alive():
            raise RuntimeError("高频采样已经在跑")
        bus = self.ex.bus
        if bus is None or not getattr(bus, "connected", False):
            raise RuntimeError("还没有连接真机，不能高频采样")
        if not getattr(bus, "is_mock", False) and (
                not hasattr(bus, "link") or not hasattr(bus, "motors")):
            raise RuntimeError("当前不是真机 JointBus，不能高频采样")
        self._stop.clear()
        self.error = ""
        self.samples = 0
        self.actual_hz = 0.0
        self.started = time.time()
        self.finished = 0.0
        runs = Path(self.ex.runs_dir)
        runs.mkdir(parents=True, exist_ok=True)
        # 路径在 __init__ 里就定了（带毫秒 + 序号），这里不再改名，避免同一秒里
        # 两段 trace 撞同一个文件名；start() 时不覆盖。
        self.path = Path(self.path) if self.path else \
            runs / f"trace_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        t = self._thread
        if t and t.is_alive():
            t.join(timeout=1.5)
        with self._lock:
            active = bool(t and t.is_alive())
        return {"ok": True, "active": active}

    def status(self) -> dict:
        with self._lock:
            active = bool(self._thread and self._thread.is_alive())
            return {
                "active": active,
                "hz": self.hz,
                "seconds": self.seconds,
                "samples": self.samples,
                "actual_hz": round(self.actual_hz, 1),
                "started": self.started or None,
                "finished": self.finished or None,
                "path": (str(self.path) if self.path else None),
                "error": self.error,
            }

    def _publish_latest(self, states: dict[str, JointState], order):
        """把这一轮读数发出去；只有六颗全采时才给执行器当全量状态用。"""
        q = [states[n].out_deg if n in states else None for n in order]
        with self._lock:
            self.latest_states = dict(states)
            self.latest_q = q
            self.latest_at = time.time()
        if len(order) == 6:
            try:
                self.ex._on_trace_latest(self, states)
            except Exception:  # noqa: BLE001
                pass

    def _sample_cvp(self, f, w, bus, order, ids, cm, tick, status_every, t0, dt):
        """0x94 一轮取六颗位置/速度/电流；报警/电源/模式按原频率。"""
        tstamp = time.strftime("%Y-%m-%dT%H:%M:%S")
        tr = time.monotonic() - t0
        targets = dict(getattr(bus, "_targets", {}))
        cvp = {}
        try:
            cvp = bus.read_cvp_all(timeout=0.03, retries=1, names=order)
        except Exception as exc:  # noqa: BLE001
            self.error = f"0x94 读失败：{exc}"
        errs = {}
        pw = {}
        modes = {}
        if tick % 5 == 0:
            try:
                errs = bus.read_errors(timeout=0.03, retries=1)
            except Exception:  # noqa: BLE001
                errs = {}
        if tick % status_every == 0:
            try:
                rows = bus.read_status(timeout=0.05)
                for n, r in rows.items():
                    pw[n] = r.get("power")
                    modes[n] = r.get("mode")
            except Exception:  # noqa: BLE001
                pass
        for n in order:
            d = cvp.get(n) or {}
            pos = d.get("pos_deg") if d.get("ok") else None
            vel = d.get("vel_deg_s") if d.get("ok") else None
            cur = d.get("current_a") if d.get("ok") else None
            w.writerow([tstamp, f"{tr:.4f}", tick, n,
                        "" if pos is None else f"{pos:.4f}",
                        "" if targets.get(n) is None else f"{targets[n]:.4f}",
                        "" if cur is None else f"{cur:.4f}",
                        "" if vel is None else f"{vel:.3f}",
                        "" if errs.get(n) is None else f"0x{int(errs[n]):04X}",
                        "" if pw.get(n) is None else str(pw[n]),
                        "" if modes.get(n) is None else str(modes[n]),
                        f"{dt:.4f}"])
        states = {}
        for n in order:
            d = cvp.get(n) or {}
            ok = bool(d.get("ok"))
            states[n] = JointState(
                name=n, id=ids[n], enabled=True if ok else None,
                out_deg=d.get("pos_deg") if ok else None,
                current_a=d.get("current_a") if ok else None,
                velocity_deg_s=d.get("vel_deg_s") if ok else None,
                error=errs.get(n), target_deg=targets.get(n),
                mode=modes.get(n),
                pos_read_at=time.time() if ok else None)
        self._publish_latest(states, order)

    def _run_mock(self, bus):
        """mock 分支：37.1 的 poll_hold/自动停机自检要在 mock 上用同一套 trace。"""
        order = [n for n in (self.joints or list(bus.order)) if n in bus.cfg]
        period = 1.0 / self.hz
        t0 = time.monotonic()
        next_t = t0
        last_sample = t0
        tick = 0
        try:
            assert self.path is not None
            with self.path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time", "t_rel", "sample", "joint", "pos_deg",
                            "target_deg", "current_a", "velocity_deg_s",
                            "error", "power", "mode", "dt_s"])
                f.flush()
                while not self._stop.is_set():
                    tick += 1
                    now = time.monotonic()
                    if now - t0 > self.seconds:
                        break
                    dt = max(0.0, now - last_sample)
                    last_sample = now
                    states_all = bus.read_all(full=True)
                    states = {}
                    for n in order:
                        st = states_all.get(n)
                        if st is None:
                            continue
                        states[n] = st
                        w.writerow([
                            time.strftime("%Y-%m-%dT%H:%M:%S"),
                            f"{now - t0:.4f}", tick, n,
                            "" if st.out_deg is None else f"{st.out_deg:.4f}",
                            "" if st.target_deg is None else f"{st.target_deg:.4f}",
                            "" if st.current_a is None else f"{st.current_a:.4f}",
                            "" if st.velocity_deg_s is None else f"{st.velocity_deg_s:.3f}",
                            "" if st.error is None else f"0x{int(st.error):04X}",
                            "", "", f"{dt:.4f}"])
                    self._publish_latest(states, order)
                    self.samples = tick
                    if tick % 10 == 0:
                        f.flush()
                    elapsed = time.monotonic() - t0
                    self.actual_hz = tick / elapsed if elapsed > 0 else 0.0
                    next_t += period
                    sleep = next_t - time.monotonic()
                    if sleep > 0:
                        time.sleep(sleep)
                    elif sleep < -0.2:
                        next_t = time.monotonic()
                f.flush()
        except Exception as exc:  # noqa: BLE001
            self.error = f"采样异常：{exc}"
        finally:
            end_mono = time.monotonic()
            self.finished = time.time()
            with self._lock:
                self.actual_hz = self.samples / max(1e-6, end_mono - t0)
            try:
                self.ex._on_trace_finished(self)
            except Exception:  # noqa: BLE001
                pass

    def _run(self):
        bus = self.ex.bus
        if getattr(bus, "is_mock", False):
            return self._run_mock(bus)
        order = [n for n in (self.joints or list(bus.order)) if n in bus.motors]
        cm: dict[str, float | None] = {}
        # 电流满量程 0x53 只读一次；读不到就记 None
        for n in order:
            try:
                cm[n] = bus.motors[n].current_max_a(timeout=0.05, retries=1)
            except Exception:  # noqa: BLE001
                cm[n] = None
        ids = {n: bus.motors[n].mid for n in order}
        period = 1.0 / self.hz
        status_every = max(1, int(round(self.hz / self.status_hz)))
        t0 = time.monotonic()
        next_t = t0
        last_sample = t0
        tick = 0
        try:
            assert self.path is not None
            with self.path.open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["time", "t_rel", "sample", "joint", "pos_deg",
                            "target_deg", "current_a", "velocity_deg_s",
                            "error", "power", "mode", "dt_s"])
                f.flush()
                while not self._stop.is_set():
                    tick += 1
                    now = time.monotonic()
                    if now - t0 > self.seconds:
                        break
                    dt = max(0.0, now - last_sample)
                    last_sample = now
                    if self.mode == "cvp":
                        self._sample_cvp(f, w, bus, order, ids, cm, tick,
                                         status_every, t0, dt)
                        self.samples = tick
                        if tick % 10 == 0:
                            f.flush()
                        elapsed = time.monotonic() - t0
                        self.actual_hz = tick / elapsed if elapsed > 0 else 0.0
                        next_t += period
                        sleep = next_t - time.monotonic()
                        if sleep > 0:
                            time.sleep(sleep)
                        elif sleep < -0.2:
                            next_t = time.monotonic()
                        continue
                    items = []
                    for n in order:
                        mid = ids[n]
                        items.append((mid, R_POSITION, 4))
                        if not self.light:
                            items.append((mid, R_CURRENT, 4))
                        if tick % 2 == 0 and not self.light:
                            items.append((mid, R_VELOCITY, 4))
                        if tick % 5 == 0:
                            items.append((mid, R_ERROR, 2))
                        if tick % status_every == 0:
                            items.append((mid, R_POWER, 1))
                            items.append((mid, R_MODE, 1))
                    try:
                        # A2：走总线同一把锁（read_many_raw），不直接抢 link
                        got = (bus.read_many_raw(items, timeout=0.03, retries=1)
                               if hasattr(bus, "read_many_raw")
                               else bus.link.read_many(items, timeout=0.03, retries=1))
                    except Exception as exc:  # noqa: BLE001
                        got = {}
                        self.error = f"读总线失败：{exc}"
                    tr = now - t0
                    tstamp = time.strftime("%Y-%m-%dT%H:%M:%S")
                    targets = dict(getattr(bus, "_targets", {}))
                    for n in order:
                        mid = ids[n]
                        cfg = bus.cfg[n]
                        p = got.get((mid, R_POSITION))
                        pos = None
                        if p and len(p) >= 4:
                            pos = cfg.out_deg(struct.unpack(">i", p)[0] / IQ24)
                        c = got.get((mid, R_CURRENT))
                        cur = None
                        if c and len(c) >= 4 and cm.get(n):
                            cur = struct.unpack(">i", c)[0] / IQ24 * cm[n]
                        v = got.get((mid, R_VELOCITY))
                        vel = None
                        if v and len(v) >= 4:
                            rpm = struct.unpack(">i", v)[0] / IQ24 * VELOCITY_FULL_RPM
                            # 52.5 第 6 条：sign 是空的（没标定方向）不算速度、报原文，不当 +1
                            if cfg.sign is None:
                                raise RuntimeError(
                                    f"{n} 还没标定方向（sign 是空的）：先做 47.3 第 3 条 a")
                            vel = cfg.sign * rpm * DEG_PER_MOTOR_TURN / 60.0
                        e = got.get((mid, R_ERROR))
                        err = None
                        if e and len(e) >= 2:
                            err = struct.unpack(">H", e)[0]
                        pw = got.get((mid, R_POWER))
                        power = pw[0] if pw else None
                        md = got.get((mid, R_MODE))
                        mode = md[0] if md else None
                        w.writerow([tstamp, f"{tr:.4f}",
                                    tick, n,
                                    "" if pos is None else f"{pos:.4f}",
                                    "" if targets.get(n) is None else f"{targets[n]:.4f}",
                                    "" if cur is None else f"{cur:.4f}",
                                    "" if vel is None else f"{vel:.3f}",
                                    "" if err is None else f"0x{err:04X}",
                                    "" if power is None else str(power),
                                    "" if mode is None else str(mode),
                                    f"{dt:.4f}"])
                    states = {}
                    for n in order:
                        mid = ids[n]
                        cfg = bus.cfg[n]
                        p = got.get((mid, R_POSITION))
                        pos = None
                        if p and len(p) >= 4:
                            pos = cfg.out_deg(struct.unpack(">i", p)[0] / IQ24)
                        c = got.get((mid, R_CURRENT))
                        cur = None
                        if c and len(c) >= 4 and cm.get(n):
                            cur = struct.unpack(">i", c)[0] / IQ24 * cm[n]
                        v = got.get((mid, R_VELOCITY))
                        vel = None
                        if v and len(v) >= 4:
                            rpm = struct.unpack(">i", v)[0] / IQ24 * VELOCITY_FULL_RPM
                            # 52.5 第 6 条：sign 是空的（没标定方向）不算速度、报原文，不当 +1
                            if cfg.sign is None:
                                raise RuntimeError(
                                    f"{n} 还没标定方向（sign 是空的）：先做 47.3 第 3 条 a")
                            vel = cfg.sign * rpm * DEG_PER_MOTOR_TURN / 60.0
                        e = got.get((mid, R_ERROR))
                        err = None
                        if e and len(e) >= 2:
                            err = struct.unpack(">H", e)[0]
                        pw = got.get((mid, R_POWER))
                        md = got.get((mid, R_MODE))
                        states[n] = JointState(
                            name=n, id=mid, enabled=True if pos is not None else None,
                            out_deg=pos, current_a=cur, velocity_deg_s=vel,
                            error=err, target_deg=targets.get(n),
                            mode=(md[0] if md else None),
                            pos_read_at=time.time() if pos is not None else None)
                    self._publish_latest(states, order)
                    self.samples = tick
                    if tick % 10 == 0:
                        f.flush()
                    elapsed = time.monotonic() - t0
                    self.actual_hz = tick / elapsed if elapsed > 0 else 0.0
                    next_t += period
                    sleep = next_t - time.monotonic()
                    if sleep > 0:
                        time.sleep(sleep)
                    elif sleep < -0.2:
                        # 总线太慢，别无限补旧 tick
                        next_t = time.monotonic()
                f.flush()
        except Exception as exc:  # noqa: BLE001
            self.error = f"采样异常：{exc}"
        finally:
            end_mono = time.monotonic()
            self.finished = time.time()
            with self._lock:
                self.actual_hz = self.samples / max(1e-6, end_mono - t0)
            # 37.1 第 1 条：trace 正常结束/出错/被停，poll_hold 都要自动关
            try:
                self.ex._on_trace_finished(self)
            except Exception:  # noqa: BLE001
                pass
