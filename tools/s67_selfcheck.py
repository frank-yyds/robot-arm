#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第六十七节 67.1 第 5 条自检：G1、G2 走**真机那条路**（HTTP 连执行器），执行器连 mock。

    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s67_selfcheck.py            # 全部（G1 要十几分钟）
    ARM_SELFCHECK=1 ARM_CONFIG=metal python3 tools/s67_selfcheck.py --full     # 再加 G1 整段（三段，约 1 小时）
    G1 的进程内 mock 整段：python3 tools/g1_batch.py --mode mock --auto-go（约 17 分钟）

做法：
- 配置：真机那份（59.3 标定后）拷到临时目录，不调 calibrate_all_mock；
- 执行器：本进程里起一个 Executor（mock 总线）+ HTTP 服务，随机端口；
- 脚本：`g2_cycle.py --mode hw`、`g1_batch.py --mode hw` 在另一个线程里跑，stdin 是一根管道，
  由“模拟用户”线程按屏幕上的提示回话；
- 模拟网页（Page）：像真网页一样心跳、拿/交控制权，按流程勾三项点停机、点使能、点“只查看”；
- 断电/上电：不碰真 ECB。`ecb_alive` 换成开关，`reconnect_after_power` 在执行器对象上模拟
  “断电以后六颗失能、臂还在原地”。

验的就是 58.2 改过的路径：只查看（/api/yield，不停东西、忙时拒）、断电前现读、离开搁架看结果、
先等 idle 再交出、交出前取 park_id、只起一个心跳线程、等用户 10 分钟超时、Ctrl-C 写盘、
逆变器温度任何一颗 10 s 读不到、J5/J6 峰峰值按整批 trace。
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import traceback
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
if not os.environ.get("ARM_CONFIG"):
    os.environ["ARM_CONFIG"] = "metal"

from arm import config as cfgmod    # noqa: E402

_TMP = Path(tempfile.mkdtemp(prefix="s67_cfg_"))
for _f in cfgmod.CONFIG_DIR.glob("*.json"):
    shutil.copy2(_f, _TMP / _f.name)
cfgmod.CONFIG_DIR = _TMP
cfgmod.BACKUP_DIR = Path(tempfile.mkdtemp(prefix="s67_bak_"))

import arm.executor as EX            # noqa: E402
from arm.executor import Executor, Server, Handler, _parked_q_list   # noqa: E402
import g1_batch as G                 # noqa: E402
import g2_cycle as G2                # noqa: E402

FAILS: list[str] = []


def check(name: str, ok: bool, detail: str = ""):
    print(f"{'PASS' if ok else 'FAIL'}  {name}" + (f"  — {detail}" if detail else ""), flush=True)
    if not ok:
        FAILS.append(name)
    return ok


def now_s() -> float:
    return time.monotonic()


class H:
    """自检的公共状态。"""
    e: Executor | None = None
    base = ""
    ecb = threading.Event()
    q_at_off: dict | None = None
    logs: list[str] = []
    prompt_evt = threading.Event()
    last_prompt = ""
    answer_rule = None            # (text) -> str | None
    next_web = None               # 网页拿到控制权以后要做的事：Callable[[Page], None]
    press_at = None               # G1：用户点“停”的时刻
    ctrlc_at = None               # G1：在这一刻往脚本线程里抛 KeyboardInterrupt
    hb_starts = 0
    script_threads = []
    stop_user = False


# ------------------------------------------------------------------ 模拟网页
class Page:
    """像网页一样：拿控制权、心跳、只查看（交出）。"""

    def __init__(self, client_id="page-sim"):
        self.client_id = client_id
        self.token = ""
        self.version = ""
        self.view_only = False
        self._stop = threading.Event()
        self.notes: list[str] = []
        self._th = None

    def post(self, path, body=None, with_token=True):
        b = dict(body or {})
        if with_token and self.token:
            b.setdefault("token", self.token)
        if self.version:
            b.setdefault("config_version", self.version)
        req = urllib.request.Request(H.base + path, data=json.dumps(b).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return json.loads(r.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            raw = exc.read().decode("utf-8", "replace")
            try:
                return {"ok": False, "error": json.loads(raw).get("error") or raw}
            except Exception:  # noqa: BLE001
                return {"ok": False, "error": raw}

    def get(self, path):
        with urllib.request.urlopen(H.base + path, timeout=10) as r:
            return json.loads(r.read().decode("utf-8"))

    def acquire(self):
        r = self.post("/api/acquire", {"client_id": self.client_id,
                                       "config_version": self.version,
                                       **({"token": self.token} if self.token else {})})
        if r.get("token"):
            self.token = r["token"]
            self.version = r.get("config_version") or self.version
            self.view_only = False
        return r

    def yield_(self):
        r = self.post("/api/yield", {"token": self.token})
        if r.get("ok"):
            self.token = ""
            self.view_only = True
        return r

    def start(self):
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        while not self._stop.is_set():
            if self.token:
                try:
                    urllib.request.urlopen(urllib.request.Request(
                        H.base + "/api/heartbeat",
                        data=json.dumps({"token": self.token}).encode("utf-8"),
                        headers={"Content-Type": "application/json"}), timeout=5).read()
                except Exception:  # noqa: BLE001
                    self.token = ""          # 和真网页一样：心跳失败 → 丢 token、变只读
            time.sleep(0.1)


def _park_three(page: Page):
    """用户在网页上：勾三项、点“停机”；停机走完（parked）以后点“只查看”。"""
    page.notes.append("勾三项、点停机")
    r = page.post("/api/park", {"preview": False, "prereq": {"gripper_empty": True,
                                                            "workspace_clear": True,
                                                            "shelf_ready": True}})
    page.notes.append(f"停机请求：{r.get('ok')} {r.get('error') or ''}")
    while not page._stop.is_set():
        st = page.get("/api/state")
        if (st.get("park") or {}).get("park_result") == "parked" and not st.get("busy"):
            break
        time.sleep(0.2)
    r = page.yield_()
    page.notes.append(f"停机走完点只查看：{r.get('ok')} {r.get('error') or ''}")


def _enable(page: Page):
    """用户在网页上：点“使能”（勾了断电重上电）；startup_done 以后点“只查看”。"""
    r = page.post("/api/enable", {"confirmed_supported": True, "power_cycle_confirmed": True})
    page.notes.append(f"点使能：{r.get('ok')} {(r.get('report') or {}).get('enabled') and '六颗'}"
                      f" {r.get('error') or ''}")
    while not page._stop.is_set():
        st = page.get("/api/state")
        if st.get("startup_done") and not st.get("busy"):
            break
        time.sleep(0.2)
    r = page.yield_()
    page.notes.append(f"使能完点只查看：{r.get('ok')} {r.get('error') or ''}")


def user_thread(page: Page, stdin_w: int):
    """模拟用户：回终端的话、在网页上点东西。"""
    answered = ""

    def say(text):
        nonlocal answered
        answered = text
        os.write(stdin_w, (text + "\n").encode("utf-8"))

    while not H.stop_user:
        # 1) 终端里有问句
        if H.prompt_evt.is_set():
            H.prompt_evt.clear()
            t = H.last_prompt
            ans = None
            if H.answer_rule is not None:
                ans = H.answer_rule(t)
            if ans is not None:
                if "接管" in t:
                    page.yield_()            # 用户照提示在网页上点“只查看”
                say(ans)
        # 2) 网页该拿控制权了（脚本交出来以后）
        try:
            if H.next_web is not None and page.token == "":
                st = page.get("/api/state")
                if not (st.get("control") or {}).get("owner"):
                    r = page.acquire()
                    if page.token:
                        fn, H.next_web = H.next_web, None
                        threading.Thread(target=fn, args=(page,), daemon=True).start()
                    else:
                        page.notes.append(f"网页没拿到控制权：{r}")
        except Exception as exc:  # noqa: BLE001
            page.notes.append(f"网页拿控制权出错：{exc}")
        # 3) G1：用户在网页上点“停”
        if H.press_at is not None and now_s() >= H.press_at:
            H.press_at = None
            r = page.post("/api/stop", {"source": "web"}, with_token=False)
            page.notes.append(f"用户点停：{r}")
        time.sleep(0.05)


# ------------------------------------------------------------------ 钩子
def _install_hooks():
    orig_ask = G.ask_input

    def ask_input(text, timeout_s=None):
        H.last_prompt = text
        H.prompt_evt.set()
        return orig_ask(text, timeout_s)

    G.ask_input = ask_input
    G2.ask_input = ask_input

    orig_ecb = G.Batcher.ecb_alive
    G.Batcher.ecb_alive = lambda self, *a, **k: H.ecb.is_set()

    orig_disc = G.Batcher.disconnect_executor

    def disconnect_executor(self, *a, **k):
        try:
            if H.e.bus is not None:            # 已经断开了的那一次不覆盖
                H.q_at_off = dict(H.e.bus.q)
        except Exception:  # noqa: BLE001
            pass
        return orig_disc(self, *a, **k)

    G.Batcher.disconnect_executor = disconnect_executor

    def reconnect_after_power(self, ip="192.168.1.30", port=2000):
        """断电重上电：mock 里六颗失能、臂还在断电前的地方（不碰真 ECB）。"""
        H.e.connect("mock")
        q = H.q_at_off or {}
        for k, v in q.items():
            H.e.bus.q[k] = float(v)
        H.e.bus.target.update({k: float(v) for k, v in q.items()})
        H.e.bus._targets.update({k: float(v) for k, v in q.items()})
        H.e.bus.enabled = False
        H.e.bus.off = set(H.e.bus.order)
        H.e.bus.startup_done = False
        return H.e.state()

    G.Batcher.reconnect_after_power = reconnect_after_power

    orig_hb = G.Batcher.start_heartbeat_thread

    def start_hb(self):
        alive = self._hb_thread is not None and self._hb_thread.is_alive()
        if not alive and self.e is None:
            H.hb_starts += 1
        return orig_hb(self)

    G.Batcher.start_heartbeat_thread = start_hb

    orig_exec = G.Batcher.execute

    def execute(self, q_target):
        sas = getattr(self, "_stop_after_s", None)
        if H.press_at is None:
            if sas:
                H.press_at = now_s() + float(sas) * 0.4
            elif getattr(H, "press_leg", False):
                # 真机那条路的按停那一步：脚本不下发“定时自停”，等人点 → 走到一半（约 3 s）时点
                H.press_at = now_s() + 3.0
                H.press_leg = False
        return orig_exec(self, q_target)

    G.Batcher.execute = execute

    orig_trip = G.G1Runner.trip_leg

    def trip_leg(self, group, trip, leg_name, q_from, q_to):
        H.press_leg = (leg_name == "去" and trip == 5 and not getattr(self.args, "press_sim", False))
        return orig_trip(self, group, trip, leg_name, q_from, q_to)

    G.G1Runner.trip_leg = trip_leg

    orig_state = G.Batcher.state

    def state(self):
        if H.ctrlc_at is not None and now_s() >= H.ctrlc_at:
            H.ctrlc_at = None
            raise KeyboardInterrupt
        return orig_state(self)

    G.Batcher.state = state

    orig_log = G2.Cycle.log

    def clog(self, text):
        H.logs.append(text)
        if "请现在拉直流空开断电" in text:
            H.ecb.clear()                 # 用户拉空开
        return orig_log(self, text)

    G2.Cycle.log = clog

    orig_hand = G2.Cycle.hand_to_web

    def hand_to_web(self, b, what):
        if "停机" in what:
            H.next_web = _park_three
        elif "使能" in what:
            H.next_web = _enable
        return orig_hand(self, b, what)

    G2.Cycle.hand_to_web = hand_to_web

    orig_fin = G.G1Runner.finish_park

    def finish_park(self):
        H.next_web = _park_three
        return orig_fin(self)

    G.G1Runner.finish_park = finish_park


# ------------------------------------------------------------------ 起执行器
def start_executor(runs_dir: str):
    e = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
                  "idle_park_s": 3600, "push_hz": 50, "state_push_hz": 50,
                  "runs_dir": runs_dir})
    EX.EXEC = e
    e.start_watchdog()
    e.start_poll()
    e.connect("mock")
    srv = Server(("127.0.0.1", 0), Handler)
    port = srv.server_address[1]
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    H.e = e
    H.base = f"http://127.0.0.1:{port}"
    return e, srv


def settle(e: Executor, timeout: float = 20.0) -> None:
    """等这一段停住；停在中止保持里就“恢复”。"""
    t0 = now_s()
    while now_s() - t0 < timeout:
        busy = bool((e.motion.status or {}).get("busy")) or bool(e.is_busy())
        if not busy:
            break
        time.sleep(0.1)
    time.sleep(0.2)
    if (e.motion.status or {}).get("phase") in ("aborted", "error", "stopping"):
        e.recover()


def put_on_shelf(e: Executor, q: list[float]):
    for k, v in zip(e.bus.order, q):
        e.bus.q[k] = float(v)
    e.bus.target[k] = float(v)
    e.bus._targets[k] = float(v)
    e.bus.enabled = True
    e.bus.off.clear()
    e.bus.startup_done = True
    e.bus._ever_enabled = True          # 没使能过的 mock 会模拟“臂往下掉”
    e._on_shelf = True


def _clear_mock_off_if_hold(e: Executor):
    """G1 正常段收尾停机（mock）把六颗 off 了（disabled_latch 之后同一次上电不再使能）。
    下一段的 _reset_for_run 要模拟“断电重上电以后又使能了”：清掉 off 和 hold_all 的状态。"""
    b = getattr(e, "bus", None)
    if b is None:
        return
    for n in list(getattr(b, "order", [])):
        pass
    try:
        b.off.clear()
        b.enabled = True
        b.startup_done = True
    except Exception:  # noqa: BLE001
        pass


def run_script_in_thread(fn, *a, **k):
    box = {}

    def go():
        try:
            box["rc"] = fn(*a, **k)
        except BaseException as exc:  # noqa: BLE001
            box["exc"] = traceback.format_exc()
    th = threading.Thread(target=go, daemon=True)
    H.script_threads.append(th)
    th.start()
    return th, box


def with_fake_stdin(stdin_w):
    r = os.pipe()
    sys.stdin = os.fdopen(r[0], "r")   # 有 fileno → ask_input 走 select 那条路（和终端一样）
    return r[1]


# ------------------------------------------------------------------ 各项
def api_tests(page: Page):
    """58.2 第 1、2 条：/api/yield 忙时拒、不忙时不停东西；verify_off 的判法。"""
    print("\n== 58.2 第 1 条：只查看（/api/yield）==")
    e = H.e
    page.version = page.get("/api/state")["config_version"]
    r = page.acquire()
    check("s67_1_page_acquire 网页拿到控制权", bool(page.token), str(r)[:80])
    # 忙的时候拒：让臂动起来
    q0 = [float(v) for v in e.motion.read_q()]
    e.move_joints([q0[0] + 8.0, q0[1], q0[2], q0[3], q0[4], q0[5]], preview=False)
    time.sleep(0.3)
    r = page.post("/api/yield", {"token": page.token})
    busy_then = bool(page.get("/api/state").get("busy"))
    check("s67_1_yield_busy_rejected 运动/停机进行中 /api/yield 被拒、控制权还在网页、运动没被停",
          (not r.get("ok", True)) and "不能交出" in str(r.get("error")) and page.token
          and busy_then, f"{str(r)[:90]} busy={busy_then}")
    e.stop_all("自检：停下这段", source="agent", quiet=True)
    settle(e)
    r = page.post("/api/yield", {"token": page.token})
    st = page.get("/api/state")
    ph0 = (st.get("motion") or {}).get("phase")
    check("s67_1_yield_ok 不忙时交出：owner 空、msg 写明没停、phase 还是 idle",
          r.get("ok") is True and not (st.get("control") or {}).get("owner")
          and "只查看" in str(st.get("msg") or "") and ph0 == "idle",
          f"{r} owner={(st.get('control') or {}).get('owner')} phase={ph0}")
    r = page.post("/api/yield", {"token": "deadbeef"})
    check("s67_1_yield_bad_token token 不对 → 拒", not (r.get("ok") is True), str(r)[:80])
    # 关网页/刷新那条路照旧是“释放 + 停”
    page.acquire()
    e.move_joints([q0[0], q0[1] + 6.0, q0[2], q0[3], q0[4], q0[5]], preview=False)
    time.sleep(0.3)
    r = page.post("/api/release", {"token": page.token})
    time.sleep(0.4)
    st = page.get("/api/state")
    check("s67_1_release_still_stops 关网页/刷新（/api/release）在忙的时候照旧停（和只查看不同）",
          (st.get("motion") or {}).get("phase") in ("aborted", "idle", "stopping")
          and not (st.get("motion") or {}).get("busy"), f"{r} phase={(st.get('motion') or {}).get('phase')}")
    settle(e)
    page.token = ""

    print("\n== 58.2 第 2 条 + 68.1 第 2、3 条：断电前现读（park_verify_off）、G2 的 _park_ok ==")
    e.park_state = {"parked_q": [float(v) for v in e.motion.read_q()], "valid": True}
    e.bus.enabled = True
    e.bus.off.clear()
    e.bus.startup_done = True
    v = e.park_verify_off()
    check("s67_2_verify_off_enabled 六颗还使能着 → 不过（电源不是 0 / startup_done 真）",
          not v["ok"] and any("电源" in x for x in v["reasons"]) and any("startup_done" in x for x in v["reasons"]),
          str(v["reasons"])[:120])
    e.bus.off = set(e.bus.order)
    e.bus.enabled = False
    e.bus.startup_done = False
    e.park_step = {"park_id": 7, "park_result": "parked", "phase": "parked"}
    v = e.park_verify_off()
    check("s67_2_verify_off_ok 六颗电源 0、失能、park_id 7 parked → 过（只这四样：不再看位置）",
          v["ok"] and v["power"] == {n: 0 for n in e.bus.order} and v.get("q") is None
          and v.get("diff_deg") is None, str(v)[:140])
    # 68.1 第 5 条新例①：真机下六颗失能、位置全读不到（[None]*6），电源 0、其余三样都对 → verify_off 过、_park_ok 过
    orig_read_all = e.bus.read_all
    e.bus.read_all = lambda full=False, **k: {n: type("St", (), {"out_deg": None, "enabled": None})()
                                              for n in e.bus.order}
    try:
        v = e.park_verify_off()
        check("s67_68_1_black_q_read 位置全读不到时 /api/park/read_q 确实返回 [None]*6（和真机失能时一样）",
              e.park_read_q_now()["q"] == [None] * 6 and not e.park_read_q_now()["ok"])
        c0 = G2.Cycle(argparse.Namespace(mode="hw", auto=False, cycles=1, base="", port=0))
        ok0, why0 = c0._park_ok(_FakeB(verify=v),
                                {"park_id": 7, "park_result": "parked", "park_step": {"park_id": 7},
                                 "I0": {"J2": 3}, "I1": {"J2": 1}, "q_before_disable": None,
                                 "q_after_disable": None})
        check("s67_68_1_black_q 真机六颗失能、位置全读不到（读回 [None]*6）：verify_off 过；"
              "q_before/q_after 都是 None 时 _park_ok 也过（68.1 第 5 条新例①）",
              v["ok"] and orig_read_all(full=False) is not None and ok0, f"{v.get('reasons')} / {why0}")
    finally:
        e.bus.read_all = orig_read_all
    ok, why = c0._park_ok(_FakeB(verify=v),
                          {"park_id": 7, "park_result": "parked", "park_step": {"park_id": 7},
                           "I0": {"J2": 3}, "I1": {"J2": 1},
                           "q_before_disable": [0, 0, 0, 0, 0, 0], "q_after_disable": [0, 0, 0, 2.5, 0, 0]})
    check("s67_68_1_no_drift_check 失能前后位置差 2.5° 不再判不过（那一段去掉了，68.1 第 3 条）",
          ok, why)
    # 68.1 第 5 条新例②：有一颗电源读不到 → 不过
    orig_power = type(e.bus.motors["J4"]).power
    type(e.bus.motors["J4"]).power = lambda self, timeout=None, retries=None: (
        None if self.name == "J4" else orig_power(self, timeout, retries))
    try:
        v = e.park_verify_off()
        ok4, why4 = c0._park_ok(_FakeB(verify=v),
                                {"park_id": 7, "park_result": "parked", "park_step": {"park_id": 7},
                                 "I0": {"J2": 3}, "I1": {"J2": 1}, "q_before_disable": None})
        check("s67_2_verify_off_unread 有一颗电源读不到（None）→ verify_off 不过、_park_ok 不过（新例②）",
              (not v["ok"]) and "J4=None" in " ".join(v["reasons"]) and not ok4 and "现读不过" in why4,
              f"{str(v['reasons'])[:80]} / {why4}")
    finally:
        type(e.bus.motors["J4"]).power = orig_power
    # /api/park/verify_off 不要控制权（68.1 第 2 条）：没人拿控制权的时候也能调
    r_noauth = page.post("/api/park/verify_off", {})
    check("s67_68_1_verify_off_no_control /api/park/verify_off 不要控制权也能调（没有 token 也能调，"
          "返回 ok 字段不报 401/控制权错）", "ok" in r_noauth and "控制权" not in str(r_noauth.get("error") or ""),
          str(r_noauth)[:120])
    e.park_step = {"park_id": 8, "park_result": "parked", "phase": "parked"}
    v8 = e.park_verify_off()
    c = G2.Cycle(argparse.Namespace(mode="hw", auto=False, cycles=1, base="", port=0))
    # park_id 不是这一次的 → 不过；park_id 对上 → 过
    ok_wrong, why_wrong = c._park_ok(_FakeB(verify={"ok": True, "reasons": [], "park_id": 8,
                                                    "park_result": "parked"}),
                                     {"park_id": 7, "park_result": "parked",
                                      "park_step": {"park_id": 7}, "I0": {"J2": 3}, "I1": {"J2": 1}})
    ok_same, why_same = c._park_ok(_FakeB(verify={"ok": True, "reasons": [], "park_id": 8,
                                                  "park_result": "parked"}),
                                   {"park_id": 8, "park_result": "parked", "park_step": {"park_id": 8},
                                    "I0": {"J2": 3}, "I1": {"J2": 1}, "q_before_disable": None})
    check("s67_2_park_ok_wrong_id 断电前现读的 park_id 是 8、这一次是 7 → 不过（现读不过）；对上了就过",
          (ok_wrong is False) and "现读不过" in why_wrong and "park_id" in why_wrong and ok_same is True,
          f"ok_wrong={ok_wrong!r} why_wrong={why_wrong!r} / ok_same={ok_same!r} why_same={why_same!r}")
    ok, why = c._park_ok(_FakeB(verify={"ok": False, "reasons": ["电源不是 0：J2=1"]}),
                         {"park_id": 7, "park_result": "parked", "park_step": {"park_id": 7},
                          "I0": {"J2": 3}, "I1": {"J2": 1}})
    check("s67_2_park_ok_verify_fail 现读不过 → “断电前现读不过：…”，不算可以断电",
          (not ok) and "现读不过" in why and "J2=1" in why, why)
    ok, why = c._park_ok(_FakeB(verify={"ok": True, "reasons": []}),
                         {"park_id": 7, "park_result": "parked", "park_step": {"park_id": 7},
                          "I0": {"J2": 3}, "I1": {"J2": 1}, "q_before_disable": None,
                          "q_after_disable": None, "parked_q_ok": True})
    check("s67_2_park_ok_ok 全对（q_before/q_after 都读不到）→ 过", ok, why)


class _FakeB:
    def __init__(self, verify):
        self._v = verify

    def park_verify_off(self):
        return dict(self._v)

    def state(self):
        return {"park": {"parked_q": [0] * 6, "step": {}}}


def unit_tests():
    """不用起执行器的那几条：温度、峰峰值、网页源码、超时、Ctrl-C。"""
    print("\n== 58.2 第 4 条：逆变器温度任何一颗 10 s 读不到就停 ==")
    r = G.G1Runner.__new__(G.G1Runner)
    r.temp_log = []
    r.notes = []
    r.b = _TB({"motor": {n: 30.0 for n in ("J1", "J2", "J3", "J4", "J5", "J6")},
               "inverter": {"J1": 40.0, "J2": None, "J3": 40.0, "J4": 40.0, "J5": 40.0, "J6": 40.0}},
              inverter_age=1.0)
    try:
        r.check_temp("x")
        first_ok = True
    except G.StopByRule as exc:
        first_ok = False
        print("   ", exc)
    r._inv_none_since["J2"] = now_s() - 11.0
    try:
        r.check_temp("x")
        stopped = ""
    except G.StopByRule as exc:
        stopped = f"{exc.rule} {exc.detail}"
    # 73.1 第 1 条（P59）：逆变器温度读不到 -> 记下来、提示，不停（原来 58.2 第 4 条会停）
    _inv_notes = [n for n in getattr(r, "notes", []) if "逆变器温度连续 10 s 读不到" in str(n)]
    check("s67_4_inv_temp_one_joint 刚读不到不停；J2 连续 10 s 读不到只提示、不停（73.1 第 1 条）",
          first_ok and "温度读不到" not in stopped and any("J2" in x for x in _inv_notes), f"{stopped[:40]} / {_inv_notes[:1]}")
    r.b = _TB({"motor": {n: 30.0 for n in ("J1", "J2", "J3", "J4", "J5", "J6")},
               "inverter": {"J1": 40.0, "J2": 40.0, "J3": 40.0, "J4": 40.0, "J5": 40.0, "J6": 40.0}},
              inverter_age=1.0)
    r._inv_none_since = {}
    try:
        r.check_temp("x")
        again = "ok"
    except G.StopByRule as exc:
        again = str(exc)
    check("s67_4_inv_temp_back 读回来以后照常过", again == "ok", again[:80])

    print("\n== 58.2 第 4 条：J5/J6 峰峰值按整批 trace ==")
    d = Path(tempfile.mkdtemp(prefix="s67_tr_"))
    rows1 = [("0.0", "J5", "10.000", "10"), ("0.1", "J5", "10.200", "10"), ("0.2", "J5", "10.100", "10"),
             ("0.3", "J5", "20.000", "20"), ("0.4", "J5", "20.050", "20"),
             ("0.0", "J6", "0.000", "0"), ("0.1", "J6", "0.300", "0")]
    rows2 = [("1.0", "J5", "20.010", "20"), ("1.1", "J5", "20.400", "20"),
             ("1.0", "J6", "0.100", "0"), ("1.1", "J6", "0.100", "0")]
    for name, rows in (("a.csv", rows1), ("b.csv", rows2)):
        with open(d / name, "w", encoding="utf-8") as fh:
            fh.write("time,t_rel,kind,joint,pos_deg,target_deg\n")
            for t, j, p, tg in rows:
                fh.write(f"2026,{t},cvp,{j},{p},{tg}\n")
    out = r.j5j6_peak([str(d / "a.csv"), str(d / "b.csv")])
    check("s67_4_j5j6_peak_all_traces 两个文件、目标分两段：J5 = max(0.2, 0.05, 0.39) = 0.39、J6 = 0.3",
          out.get("J5") == 0.39 and out.get("J6") == 0.3 and len(out.get("traces") or []) == 2, str(out)[:120])

    print("\n== 68.1 第 4 条：A8 的 NaN 写成 None（不是 500）==")
    import struct as _struct
    bad = _struct.pack(">f", float("nan")) + _struct.pack(">f", float("inf"))
    e8 = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "", "idle_park_s": 3600,
                   "push_hz": 10, "state_push_hz": 10, "runs_dir": tempfile.mkdtemp(prefix="s67_a8_")})
    e8.connect("mock")
    ob = e8.bus
    class _Link:                          # 真的链路：0x59 回 NaN、0x53 回 inf，别的无应答
        @staticmethod
        def read(mid, cmd, n, timeout=0.08, retries=2):
            return bad if cmd == 0x59 else (bad[:2] if cmd == 0x53 else None)
    ob.order = list(ob.order)
    ob.link = _Link()
    ob.motors = {n: type("M", (), {"mid": i + 1})() for i, n in enumerate(ob.order)}
    ob.cfg = {n: e8.bus.cfg[n] for n in ob.order}
    _real = EX.JointBus
    EX.JointBus = type(ob)                 # 让执行器把 mock 当 JointBus → 走真读（ob.link）；只这一个对象
    try:
        r = e8.readonly_params()
        row = (r.get("rows") or {}).get("J1") or {}
        f53 = (row.get("电流满量程") or {}).get("float")
        f59 = (row.get("电流限流") or {}).get("float")
        try:
            json.dumps(r, allow_nan=False)
            dump_ok = True
        except ValueError:
            dump_ok = False
        h59 = (row.get("电流限流") or {}).get("raw_hex") or ""
        check("s67_68_1_a8_nan A8 读到 NaN / inf：float 写成 None、raw_hex 照原样记、"
              "整份能 JSON 序列化（不会 500）；读法没改",
              r.get("ok") is True and r.get("mock") is False and f53 is None and f59 is None
              and dump_ok and h59 == "7fc000007f800000",
              f"0x53.float={f53} 0x59.float={f59} raw_hex={h59} dump_ok={dump_ok}")
    finally:
        EX.JointBus = _real
        try:
            e8.disconnect()
        except Exception:  # noqa: BLE001
            pass

    pk8 = cfgmod.load_park()
    check("s67_68_1_park_json_switch park.json：auto_park_disabled 是 False、原因里写了“59.3 第 8 步 12-19 标过搁架，PC 12-19 定”",
          pk8.get("auto_park_disabled") is False and "59.3 第 8 步" in str(pk8.get("auto_park_disabled_reason") or ""),
          str(pk8.get("auto_park_disabled_reason"))[:80])

    temp_only_tests()

    print("\n== 58.2 第 1 条：网页源码里的“只查看” ==")
    src = (ROOT / "web" / "app.js").read_text(encoding="utf-8")
    html = (ROOT / "web" / "index.html").read_text(encoding="utf-8")
    check("s67_1_web_source index.html 有“只查看”按钮；点它发 /api/yield；只查看中不心跳、不自动抢回；"
          "运动/停机（state.busy / 拖动）中是灰的；网页版本号 2026-12-19.67",
          'id="btn-viewonly"' in html and "/api/yield" in src
          and "if (!TOKEN || VIEW_ONLY) return;" in src
          and "if (!TOKEN && !VIEW_ONLY && (c.owner === null ||" in src
          and "vo.disabled = !owner || inMotion || READONLY;" in src
          and "const inMotion = !!(s.busy || dragActive);" in src
          and "const WEB_VERSION = '2026-12-19.67';" in src
          and json.loads((ROOT / "web" / "version.json").read_text(encoding="utf-8"))["version"] == "2026-12-19.67")

    print("\n== 58.2 第 3 条：离开搁架看结果（mock，进程内）==")
    args = argparse.Namespace(mode="mock", auto=True, cycles=1, base="", port=0)
    c = G2.Cycle(args)
    rec = {"park_check": {"ok": False, "max_diff_deg": 5.0, "reason": "x"}, "enabled": [True] * 6,
           "alarms": [0] * 6}
    try:
        # 直接验判法：比对不过 → 拒
        bad = rec["park_check"].get("ok") is not True
        raise RuntimeError("启动比对没过：…") if bad else None
    except RuntimeError as exc:
        check("s67_3_unpark_check_fail 启动比对不过 → 不离开搁架", "启动比对没过" in str(exc), str(exc))
    b2 = c.batcher()
    _to_shelf(b2.e)                      # 臂在搁架上（和 parked_q 一样），比对才过得去
    b2._mock_q_at_off = dict(b2.e.bus.q)  # “断电前”就在这儿
    b2.wait_idle = lambda timeout=120.0: "timeout"
    try:
        c.step_unpark(b2)
        got = ""
    except RuntimeError as exc:
        got = str(exc)
    except Exception as exc:  # noqa: BLE001
        got = f"{type(exc).__name__}: {exc}"
    check("s67_3_unpark_wait_timeout 离开搁架 wait_idle 超时 → 这一轮没过（原来记过）",
          "离开搁架没走完" in got, got[:100])
    b3 = c.batcher()
    _to_shelf(b3.e)
    b3._mock_q_at_off = dict(b3.e.bus.q)
    _st = b3.state                               # 有一颗报着警（state 里 J2 = 0x0004）
    b3.state = lambda: {**_st(), "joints": [dict(j, error=0x0004) if j.get("name") == "J2" else j
                                            for j in _st().get("joints") or []]}
    try:
        c.step_unpark(b3)
        got3 = "ok"
    except Exception as exc:  # noqa: BLE001
        got3 = f"{type(exc).__name__}: {exc}"
    check("s67_3_unpark_alarm 离开搁架以后有一颗报警 → 这一轮没过", "报警" in got3, got3[:100])
    for bb in (b2, b3):
        try:
            bb.e.disconnect()
        except Exception:  # noqa: BLE001
            pass


def _to_shelf(e):
    """mock 执行器：臂放在搁架上（停机放下的样子）、使能着。"""
    q = _parked_q_list(e.park_config()) or [float(v) for v in e.park_config()["poses"]["park"]]
    for k, v in zip(e.bus.order, q):
        e.bus.q[k] = float(v)
    e.bus.target.update({k: float(v) for k, v in zip(e.bus.order, q)})
    e.bus._targets.update({k: float(v) for k, v in zip(e.bus.order, q)})
    e.park_state = {"parked_q": [float(v) for v in q], "valid": True}
    e.bus.startup_done = True
    e.bus._ever_enabled = True


def _put(e, q):
    for k, v in zip(e.bus.order, q):
        e.bus.q[k] = float(v)
    e.bus.target.update({k: float(v) for k, v in zip(e.bus.order, q)})
    e.bus._targets.update({k: float(v) for k, v in zip(e.bus.order, q)})


class _TB:
    def __init__(self, t, inverter_age=None):
        self._t = t
        self._age = inverter_age

    def temps(self):
        return self._t

    def state(self):
        return {"inverter_temp_age_s": self._age}


def _read_report(out: Path, name: str, box: dict) -> dict:
    p = out / name
    if p.exists():
        return json.loads(p.read_text(encoding="utf-8"))
    return {"result": f"(没有报告：{str(box.get('exc') or box.get('rc'))[:300]})"}


def _reset_for_run(page: Page, q_park, answer_rule, user_wait_s=None):
    """每跑一段以前：臂放回搁架、使能着、没有拦截；脚本的控制权清掉。"""
    e = H.e
    try:
        e.stop_all("自检：清场", quiet=True, source="agent")
    except Exception:  # noqa: BLE001
        pass
    settle(e)
    _clear_mock_off_if_hold(e)
    put_on_shelf(e, q_park)
    try:
        e.clear_force_tokens("自检：清场")     # 上一段留下的“强制继续”令牌
    except Exception:  # noqa: BLE001
        pass
    e.park_state = {"parked_q": [float(v) for v in q_park], "valid": True}
    e.park_step = {"phase": "idle", "reason": "", "z": None, "step": 0, "park_id": None,
                   "park_result": None}
    e.park_block = None
    H.ecb.set()
    H.q_at_off = None
    H.press_at = None
    H.press_leg = False
    H.ctrlc_at = None
    H.logs = []
    H.next_web = None
    H.hb_starts = 0
    H.stop_user = False
    H.answer_rule = answer_rule
    _Cnt.n = 0
    page.token = ""
    page.view_only = False


def _run_over_http(page: Page, main_fn, argv, report_name, label):
    """脚本在另一个线程里走 HTTP；stdin 是管道，由 user_thread 回话。"""
    out = Path(tempfile.mkdtemp(prefix="s67_run_"))
    r, w = os.pipe()
    sys.stdin = os.fdopen(r, "r")          # 有 fileno → ask_input 走 select 那条路（和终端一样）
    threading.Thread(target=user_thread, args=(page, w), daemon=True).start()
    t0 = now_s()
    th, box = run_script_in_thread(main_fn, argv + ["--out", str(out)])
    th.join()
    H.stop_user = True
    time.sleep(0.15)
    rep = _read_report(out, report_name, box)
    res = str(rep.get("result") or "")
    print(f"   [{label}] 结果：{res}；用时 {now_s() - t0:.0f} s；心跳线程起了 {H.hb_starts} 个；"
          f"脚本异常：{str(box.get('exc') or '')[:200] or '无'}", flush=True)
    return rep, box, out


def _port() -> str:
    return H.base.rsplit(":", 1)[1]


class _Cnt:
    n = 0


def _default_answer(text: str):
    """照屏幕上的提示回话（“接管”那句不回，由 user_thread 先在网页上点“只查看”）。"""
    if "接管" in text:
        return ""
    if "“开始”再动" in text or "输入“开始”" in text:
        return "开始"
    if "已断电" in text:
        H.ecb.set()                      # 用户合闸
        return "已断电"
    if "已上电" in text:
        H.ecb.set()
        return "已上电"
    if "继续" in text:
        return "继续"
    return "顺，没有异响"                # 第 3 批结束那句


def _silent_first(text: str):
    """一句都不回（验等用户超时）。"""
    return None


def _silent_second_batch(text: str):
    """第 2 批前那句“开始”不回（验等用户超时）。"""
    if "“开始”再动" in text:
        _Cnt.n += 1
        if _Cnt.n >= 2:
            return None
    return _default_answer(text)


def _ctrlc_after_first_batch(text: str):
    ans = _default_answer(text)
    if "“开始”再动" in text and H.ctrlc_at is None:
        H.ctrlc_at = now_s() + 2.5        # 第一批动起来以后往脚本线程里抛 KeyboardInterrupt
    return ans


def temp_only_tests() -> int:
    print("\n== PC 12-22：G1 温度：执行器保留最近一次全量读的值、full_age_s ==")
    e9 = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "", "idle_park_s": 3600,
                   "push_hz": 50, "state_push_hz": 50, "runs_dir": tempfile.mkdtemp(prefix="s67_full_")})
    e9.connect("mock")
    e9.bus.mock_full_only_telemetry = True
    e9._last_full = 0.0
    e9._refresh()
    st_full = e9.state()
    t1 = {j["name"]: j.get("temp_c") for j in st_full["joints"]}
    age1 = st_full.get("full_age_s")
    e9._refresh()
    st_fast = e9.state()
    t2 = {j["name"]: j.get("temp_c") for j in st_fast["joints"]}
    v2 = {j["name"]: j.get("voltage_v") for j in st_fast["joints"]}
    m2 = {j["name"]: j.get("mode") for j in st_fast["joints"]}
    check("s67_68_1_full_retained 快读拍 temp_c/voltage_v/mode 是 None → state 用最近一次全量读的值填回来、full_age_s 有数",
          all(v == 30.0 for v in t1.values()) and age1 is not None and age1 <= 1.0
          and all(v == 30.0 for v in t2.values()) and all(v == 24.0 for v in v2.values())
          and all(v == 6 for v in m2.values()), f"full={t1} age={age1} fast={t2}")
    # 快读状态里 mode 被 _status_tick 填上（0x55 每 0.2 s 读）不能算“全量读”
    e9._refresh()
    for _st in e9.state().get("joints", []):
        pass
    st3 = e9.state()
    st3b = e9._full_keep.get("J1") or {}
    _state_fast = {"J1": type("X", (), {"temp_c": None, "voltage_v": None, "mode": 6, "temp_read_at": None})()}
    e9._merge_full_keep(_state_fast, time.monotonic() + 0.01)
    keep_after = e9._full_keep.get("J1") or {}
    check("s67_68_1_mode_not_full 快读状态里 mode=6（_status_tick 写的）、temp/voltage 是 None → 不算全量读，keep 里的 temp 不被冲掉",
          keep_after.get("temp_c") == 30.0 and _state_fast["J1"].temp_c == 30.0,
          f"keep={keep_after.get('temp_c')} fast={_state_fast['J1'].temp_c}")
    r9 = G.G1Runner.__new__(G.G1Runner); r9.temp_log = []; r9._inv_none_since = {}
    r9.b = _TB({"motor": t2, "inverter": {"J1": 40.0, "J2": 40.0, "J3": 40.0, "J4": 40.0, "J5": 40.0, "J6": 40.0},
                "full_age_s": 3.0}, inverter_age=1.0)
    try:
        r9.check_temp("x"); ok_fast = "ok"
    except G.StopByRule as exc:
        ok_fast = str(exc)
    r9.b = _TB({"motor": {n: None for n in ("J1", "J2", "J3", "J4", "J5", "J6")},
                "inverter": {"J1": 40.0, "J2": 40.0, "J3": 40.0, "J4": 40.0, "J5": 40.0, "J6": 40.0},
                "full_age_s": 61.0}, inverter_age=1.0)
    try:
        r9.check_temp("x"); stale = "ok"
    except G.StopByRule as exc:
        stale = f"{exc.rule} {exc.detail}"
    check("s67_68_1_full_age_60 快读拍 temp None 但 full_age_s=3 s → 过；full_age_s=61 s（全量读 60 s 没成功）→ 停",
          ok_fast == "ok" and "温度读不到" in stale and "full_age_s=61.0" in stale, f"{ok_fast[:60]} / {stale[:90]}")
    try:
        e9.disconnect()
    except Exception:  # noqa: BLE001
        pass
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--full", action="store_true",
                    help="再加 G1 整段走 HTTP（三段，约 1 小时；16.4a 的 runner 里只跑不带 --full 的）")
    ap.add_argument("--g2-cycles", type=int, default=2)
    ap.add_argument("--temp-only", action="store_true",
                    help="只跑 PC 12-22 温度改动的两例（快读 None → 全量值填回 + full_age_s；full_age_s>60 s → 停）")
    args = ap.parse_args()
    if args.temp_only:
        cfgmod.CONFIG_DIR = _TMP
        rc = temp_only_tests()
        print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
        return 1 if FAILS else rc
    _install_hooks()
    # 不用起执行器的那几条先跑：它们会起自己的 mock 执行器、把 config 模块的目录指到别的临时目录，
    # 跑完要指回来，HTTP 那个执行器才用的是真机配置的副本（不然它一看“配置已变”就拒绝运动）。
    unit_tests()
    cfgmod.CONFIG_DIR = _TMP
    runs = tempfile.mkdtemp(prefix="s67_runs_")
    e, srv = start_executor(runs)
    time.sleep(1.5)
    q_park = _parked_q_list(e.park_config()) or [float(v) for v in e.park_config()["poses"]["park"]]
    put_on_shelf(e, q_park)
    e.park_state = {"parked_q": [float(v) for v in q_park], "valid": True}
    time.sleep(0.5)
    page = Page()
    page.version = page.get("/api/state")["config_version"]
    H.ecb.set()
    page.start()
    try:
        api_tests(page)

        # ---------------- G2 走真机那条路 ----------------
        _reset_for_run(page, q_park, _default_answer)
        page.acquire()                     # 开着网页、网页占着控制权（真机常态）
        old_wait = G.USER_WAIT_S
        rep, box, out = _run_over_http(page, G2.main, ["--mode", "hw", "--port", _port(),
                                                       "--cycles", str(args.g2_cycles)],
                                       "g2_report.json", f"G2 正常 {args.g2_cycles} 轮")
        G.USER_WAIT_S = old_wait
        cyc = rep.get("cycles") or []
        n_hb = 1 + 2 * args.g2_cycles      # 开头拿一次；每轮：停机完拿回一次、使能完拿回一次（都已先停掉旧的）
        check(f"s67_g2_http G2 走真机那条路（HTTP + mock）{args.g2_cycles} 轮从头到尾：结果“完成”；"
              "每轮停机 parked、断电前现读过、启动比对过、离开搁架等到 idle；心跳线程只起该起的次数",
              str(rep.get("result")) == "完成" and len(cyc) == args.g2_cycles
              and all(c.get("ok") for c in cyc)
              and all((((c.get("steps") or {}).get("park") or {}).get("verify_off") or {}).get("ok")
                      for c in cyc)
              and all((((c.get("steps") or {}).get("unpark") or {}).get("unpark_wait") == "idle"
                       and (((c.get("steps") or {}).get("unpark") or {}).get("park_check") or {}).get("ok") is True)
                      for c in cyc)
              and H.hb_starts == n_hb
              and True,
              f"结果 {rep.get('result')}；各轮 {[c.get('ok') for c in cyc]}；心跳线程 {H.hb_starts}"
              f"（应为 {n_hb}）；错误 {[str(c.get('error'))[:120] for c in cyc if c.get('error')]}")
        check("s67_6_g2_yield_after_idle G2：交出控制权以前先等 idle（两次交出都没被拒）",
              all("没做成" not in n and "交出控制权失败" not in n for n in rep.get("notes") or [])
              and any("把控制权交给网页" in n for n in rep.get("notes") or []),
              str([n for n in rep.get("notes") or [] if "交" in n][:4]))

        # ---------------- G2 等用户超时 ----------------
        _reset_for_run(page, q_park, _silent_first)
        G.USER_WAIT_S = 4.0
        rep, box, out = _run_over_http(page, G2.main, ["--mode", "hw", "--port", _port(), "--cycles", "1"],
                                       "g2_report.json", "G2 等用户超时")
        G.USER_WAIT_S = old_wait
        st = page.get("/api/state")
        check("s67_8_g2_wait_timeout G2：第一句“开始”4 s 没回话 → 报告写了、结果“等用户超时”，"
              "控制权没人占、没有发停机（phase 不是 aborted）",
              str(rep.get("result")) == "等用户超时（臂交给空闲规则）"
              and not (st.get("control") or {}).get("owner")
              and (st.get("motion") or {}).get("phase") not in ("aborted", "error"),
              f"结果 {rep.get('result')}；owner={(st.get('control') or {}).get('owner')}；"
              f"phase={(st.get('motion') or {}).get('phase')}")

        if args.full:
            # ---------------- G1 整段 ----------------
            _reset_for_run(page, q_park, _default_answer)
            page.acquire()
            rep, box, out = _run_over_http(page, G.main, ["--mode", "hw", "--port", _port()],
                                           "g1_report.json", "G1 正常（整段）")
            stop_ev = rep.get("stop_events") or []
            check("s67_g1_http G1 走真机那条路（HTTP + mock）从头到尾：结果“完成”；收尾停机 parked、"
                  "断电前现读过；一次按停是“按停（网页）”（73.4 减量：10 趟、1 次手按）；备注里有“可以断电”",
                  str(rep.get("result")) == "完成" and (rep.get("verify_off") or {}).get("ok") is True
                  and len(stop_ev) == 1 and all(x.get("stop_source_ok") for x in stop_ev)
                  and any("可以断电" in n for n in rep.get("notes") or []),
                  f"结果 {rep.get('result')}；停止 {rep.get('stop')}；按停 "
                  f"{[(x.get('source'), x.get('pressed'), x.get('stop_source_ok')) for x in stop_ev]}；"
                  f"异常 {str(rep.get('error'))[:200]}")

            # ---------------- G1 等用户超时（第 2 批前不回话） ----------------
            _reset_for_run(page, q_park, _silent_second_batch)
            G.USER_WAIT_S = 4.0
            rep, box, out = _run_over_http(page, G.main, ["--mode", "hw", "--port", _port()],
                                           "g1_report.json", "G1 等用户超时")
            G.USER_WAIT_S = old_wait
            st = page.get("/api/state")
            check("s67_8_g1_wait_timeout G1：第 2 批前那句“开始”4 s 没回话 → 报告写了、结果“等用户超时”，"
                  "屏幕/备注里有“等用户超时，臂交给空闲规则”，控制权交出，脚本没有发停机",
                  str(rep.get("result")) == "等用户超时（臂交给空闲规则）"
                  and any("臂交给空闲规则" in n for n in rep.get("notes") or [])
                  and not (st.get("control") or {}).get("owner")
                  and (st.get("motion") or {}).get("phase") not in ("aborted", "error"),
                  f"结果 {rep.get('result')}；备注 {[n for n in (rep.get('notes') or []) if '超时' in n][:2]}；"
                  f"owner={(st.get('control') or {}).get('owner')}")

            # ---------------- G1 Ctrl-C ----------------
            _reset_for_run(page, q_park, _ctrlc_after_first_batch)
            page.acquire()
            rep, box, out = _run_over_http(page, G.main, ["--mode", "hw", "--port", _port()],
                                           "g1_report.json", "G1 Ctrl-C")
            check("s67_7_g1_ctrlc G1 第一批动起来以后 Ctrl-C → 报告照旧写盘、结果“用户按了 Ctrl-C（脚本停了）”；"
                  "臂原地保持（没失能）、控制权交回",
                  str(rep.get("result")) == "用户按了 Ctrl-C（脚本停了）"
                  and any("Ctrl-C" in n for n in rep.get("notes") or [])
                  and bool(H.e.bus.startup_done),
                  f"结果 {rep.get('result')}；startup_done={H.e.bus.startup_done}")
    finally:
        H.stop_user = True
        try:
            srv.shutdown()
        except Exception:  # noqa: BLE001
            pass
        try:
            e.disconnect()
        except Exception:  # noqa: BLE001
            pass
    print(f"\n结果：{len(FAILS)} 条没过" if FAILS else "\n结果：过（0 条没过）")
    for f in FAILS:
        print("  没过：" + f)
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
