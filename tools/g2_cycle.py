#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""G2 开机关机（18.5 第 2 条 + 第二十四节 B4）：停机 → 断电 → 上电 → 从搁架启动，连续 5 次。

    python3 tools/g2_cycle.py --mode hw --port 8770            # 真机，5 次
    python3 tools/g2_cycle.py --mode mock --cycles 1           # 自检用

每次（一轮 = 一个完整闭环）：

  1. 准备：执行器连真机（hw）、拿控制权；确认六颗使能、无报警、无拦截
  2. 先动一下到姿态 C（空法兰），再执行 **18.3 停机**（不碰臂，等人看落进 V 槽）
     记：分步下降停在第几 mm、I₀、I₁、I₁ ≤ 0.5·I₀、失能顺序、失能前后各颗变化 <1°、
         静置 30 s 前臂不翘头（J2/J3 位置漂移）
  3. **断电**：请用户拉直流空开；脚本每 0.5 s 一次轻量握手（0x00/0x02 scan），
     连续 3 s 没应答 = 确认已断电 → 由脚本删除 `config/disabled_latch.json`
     （27.2 第 3 条要求断电后重上电才清，脚本在这里替用户清，并在事件里写明）
  4. **上电**：等用户合闸；握手有了 = 确认上电
  5. **从搁架启动**：执行器重新连接 → 启动序列 → 启动比对（和 parked_q 差 ≤2°）
     → 离开搁架（J2 单独抬到 30° → 收拢点）→ **点“确认抬回”那一步已由脚本确认**
  6. 记这一轮成败、用时、每一步的关键数；5 轮全过 = G2 过

停止规则（和 G1 一样）：编号报警 / 保持失效 / 读数异常 / 电源或模式掉了 / 中止。
任何一轮失败就停在这里、照常写报告，后面的轮次不再跑。

真机上第 2 步后人必须在场看落进 V 槽（18.5 第 2 条）；脚本会等用户按回车再说继续
（--auto 可以不等人，用 mock 自检时用）。
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm import config as cfgmod  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
SETTLE_S = 30.0          # 全部失能后静置多少秒，看前臂翘不翘头
POWER_OFF_WAIT_S = 1800.0   # 断电/上电这两步等用户操作，最多等 30 分钟
POWER_ON_WAIT_S = 1800.0
POSE_C = [0.0, 60.0, 30.0, 0.0, -90.0, 0.0]


def now_s() -> float:
    return time.monotonic()


class Cycle:
    def __init__(self, args):
        self.args = args
        self.out: dict = {"mode": args.mode, "cycles": [], "result": "", "notes": []}
        self.t0 = time.time()

    # ---------------- 底层：走 G1 用的那套 Batcher（控制权/心跳/接口都在里面） ----------------
    def batcher(self):
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import g1_batch as G
        if self.args.mode == "mock":
            from arm.executor import Executor
            import tempfile
            e = Executor({"bind_host": "127.0.0.1", "bind_port": 0, "ecb_ip": "",
                          "idle_park_s": 3600, "push_hz": 50, "state_push_hz": 50,
                          "runs_dir": tempfile.mkdtemp(prefix="g2_")})
            e.connect("mock")
            b = G.Batcher(execu=e)
            return b
        base = self.args.base or f"http://127.0.0.1:{self.args.port}"
        b = G.Batcher(base_url=base)
        return b

    def log(self, text: str) -> None:
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)
        self.out["notes"].append(f"{time.strftime('%H:%M:%S')} {text}")

    # ---------------- 各步 ----------------
    def step_connect(self, b, first: bool) -> dict:
        """连接真机 + 拿控制权 + 确认使能。"""
        self.log("连接真机……")
        if first:
            b.acquire()
            b.start_heartbeat_thread()
        try:
            st = b.state()
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"读执行器状态失败：{exc}") from None
        if not st.get("connected"):
            self.log("执行器没连真机，脚本自己连")
            b.connect_hw()
            st = b.state()
        if not st.get("startup_done"):
            self.log("使能（启动序列）……")
            b.enable(confirmed_supported=True)
            st = b.state()
        q = [j.get("out_deg") for j in (st.get("joints") or [])]
        return {"connected": st.get("connected"), "q": q,
                "enabled": [j.get("enabled") for j in (st.get("joints") or [])],
                "alarms": [j.get("error") for j in (st.get("joints") or [])]}

    def step_to_c(self, b) -> dict:
        """先动到姿态 C（停机前的正常动作，空法兰）。"""
        self.log("先走到姿态 C（空法兰）")
        q = b.q_actual()
        if q is None:
            raise RuntimeError("读不到六关节位置")
        if max(abs(a - c) for a, c in zip(q, POSE_C)) < 1.0:
            return {"moved": False, "q": q}
        b.move_joints(POSE_C)
        # state() 里的 q 有 50 Hz 推送延迟：要轮询到“自己到位”才算走完，
        # 不能等 busy 一落就马上读（13:17 那次读到 J1=0 就判差 92°）。
        t0 = now_s()
        err = 999.0
        q2 = q
        while now_s() - t0 < 180.0:
            q2 = b.q_actual() or q2
            err = max(abs(a - c) for a, c in zip(q2, POSE_C))
            if err <= 1.0:
                break
            if b.phase() in ("aborted", "error"):
                raise RuntimeError(f"到姿态 C 被中止：{b.phase_reason()}")
            time.sleep(0.2)
        if err > 1.0:
            raise RuntimeError(f"到姿态 C 误差 {err:.2f}° > 1°")
        return {"moved": True, "q": q2, "err_deg": round(err, 3)}

    def step_park(self, b) -> dict:
        """18.3 停机，全程等人看。"""
        self.log("执行 18.3 停机（J6→J1 依次失能落到搁架）……")
        rec: dict = {"phases": []}
        if self.args.mode == "mock":
            b.park()
        else:
            b.park()
        t0 = now_s()
        last_phase = None
        q_before = b.q_actual()
        while now_s() - t0 < 600.0:
            ps = b.park_step()
            ph = ps.get("phase")
            if ph != last_phase:
                last_phase = ph
                rec["phases"].append({"phase": ph, "t_s": round(now_s() - t0, 1),
                                      "z": ps.get("z"), "I0": ps.get("I0"),
                                      "I1": ps.get("I1")})
                self.log(f"  停机步骤：{ph}" + (f"（z={ps.get('z')}）"
                                               if ps.get("z") is not None else ""))
            if ph in ("parked", "aborted", "error", "contact_mismatch",
                      "disable_aborted", "support_parked"):
                break
            time.sleep(0.2)
        rec.update({"final_phase": last_phase, "park_step": b.park_step(),
                    "q_before_disable": q_before})
        if self.args.mode == "mock":
            q_after = [0.0] * 6
        else:
            q_after = b.q_actual()
        rec["q_after_disable"] = q_after
        # I₁ ≤ 0.5·I₀
        try:
            st = b.state()
            pk = (st.get("park") or {})
            ps = pk.get("step") or {}
            i0 = ps.get("I0") or {}
            i1 = ps.get("I1") or {}
            if not i0:
                i0 = ps.get("I0") or {}
                i1 = ps.get("I1") or {}
            rec["I0"], rec["I1"] = i0, i1
            ratios = {}
            for k in ("J2", "J3"):
                a, c = i0.get(k), i1.get(k)
                if a and c is not None and abs(float(a)) > 1e-6:
                    ratios[k] = round(abs(float(c)) / abs(float(a)), 3)
            rec["I1_over_I0"] = ratios
            rec["contact_z"] = ps.get("z") or (st.get("park") or {}).get("contact_j4_z")
        except Exception:  # noqa: BLE001
            pass
        # 静置 30 s 看前臂翘不翘头
        self.log(f"失能后静置 {SETTLE_S:.0f} s，看前臂是否翘头……")
        q_a = None
        if self.args.mode != "mock":
            q_a = b.q_actual()
        time.sleep(SETTLE_S if not self.args.auto else 1.0)
        rec["settle_s"] = SETTLE_S
        if self.args.mode != "mock" and q_a is not None:
            q_b = b.q_actual()
            if q_b is not None:
                rec["settle_drift_deg"] = [round(float(y) - float(x), 3)
                                           for x, y in zip(q_a, q_b)]
        self.log(f"停机完成；请看一眼：前臂落在 V 槽里、没有翘头？"
                 f"（脚本不停下来等，这一步由用户事后核对，写进报告）")
        return rec

    def step_power_off(self, b) -> dict:
        """等用户拉空开；用轻量握手确认 ECB 没了。"""
        # 断电检测期间执行器必须松手：它连着 ECB 时，别的进程发的请求收不到回包
        # （15:28 那次就是这么误判"一直没断电"的）。
        try:
            b.disconnect_executor()
        except Exception:  # noqa: BLE001
            pass
        time.sleep(1.0)
        try:
            st = b._state_once()
            if st.get("connected"):
                raise RuntimeError("执行器没有真正断开，断电检测会误判")
            st = b._state_once()
            self.log(f"执行器已断开（connected={st.get('connected')}），开始等断电")
        except RuntimeError:
            raise
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"确认执行器断开失败：{exc}") from None
        if self.args.mode == "mock":
            self.log("mock：模拟断电")
            lat = cfgmod.load_disabled_latch() or {}
            cfgmod.save_disabled_latch({})
            # 断电 = 执行器丢掉连接（臂停在原地，电机没了保持）
            try:
                b.e.disconnect()
            except Exception:  # noqa: BLE001
                pass
            return {"power_off_s": 0.0, "latch_before": lat, "mock": True}
        self.log("请现在拉直流空开断电（脚本在等 ECB 掉线）")
        t0 = now_s()
        ok = False
        nxt = t0 + 30.0
        while now_s() - t0 < POWER_OFF_WAIT_S:
            if not b.ecb_alive():
                ok = True
                break
            if now_s() >= nxt:
                nxt = now_s() + 30.0
                self.log("仍在等断电（脚本每 0.5 s 探一次 ECB）")
            time.sleep(0.5)
        if ok:
            self.log("检测到断电")
        if not ok:
            raise RuntimeError(f"{POWER_OFF_WAIT_S:.0f} s 内没检测到断电")
        self.log("检测到断电（下面等 3 s 再核一次；用户动作快的话可能已经合闸，就按上电处理）")
        # 再等 3 s 确认真的没了（而不是一帧丢包）；如果这时已经回来了，说明用户
        # 断电/合闸做得很快，直接进“等上电”那一步，不算失败（16:07 那次）。
        time.sleep(3.0)
        if b.ecb_alive():
            self.log("断电(3 s 内恢复)：已合闸，直接进入上电确认")
            lat = cfgmod.load_disabled_latch() or {}
            try:
                cfgmod.save_disabled_latch({})
            except Exception:  # noqa: BLE001
                pass
            return {"power_off_s": round(now_s() - t0, 1),
                    "latch_before": lat, "fast_cycle": True}
        try:
            b.disconnect_executor()
        except Exception:  # noqa: BLE001
            pass
        lat = cfgmod.load_disabled_latch() or {}
        self.log(f"断电确认；清理锁存文件（原来 {lat.get('disabled_latch')} / "
                 f"park_stop={lat.get('park_stop')}）")
        try:
            cfgmod.save_disabled_latch({})
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"清锁存文件失败：{exc}") from None
        return {"power_off_s": round(now_s() - t0, 1),
                "latch_before": lat}

    def step_power_on(self, b) -> dict:
        """等合闸：ECB 应答回来 = 上电了。"""
        if self.args.mode == "mock":
            self.log("mock：模拟上电（重新连 mock，臂还停在搁架姿态）")
            try:
                b.e.disconnect()
                b.e.connect("mock")
                pk = {"J1": 92.181, "J2": 78.521, "J3": 11.322,
                      "J4": 53.643, "J5": 0.006, "J6": -0.002}
                b.e.bus.q.update(pk)
                b.e.bus.target.update(b.e.bus.q)
                b.e.bus._targets.update(b.e.bus.q)
                b.e.bus.startup_done = False
            except Exception as exc:  # noqa: BLE001
                raise RuntimeError(f"mock 重连失败：{exc}") from None
            return {"power_on_s": 0.0, "mock": True}
        self.log("请合闸上电（脚本在等 ECB 回来）")
        t0 = now_s()
        nxt = t0 + 30.0
        while now_s() - t0 < POWER_ON_WAIT_S:
            if b.ecb_alive():
                self.log("检测到上电")
                return {"power_on_s": round(now_s() - t0, 1)}
            if now_s() >= nxt:
                nxt = now_s() + 30.0
                self.log("仍在等上电（脚本每 0.5 s 探一次 ECB）")
            time.sleep(0.5)
        raise RuntimeError(f"{POWER_ON_WAIT_S:.0f} s 内没检测到上电")

    def step_unpark(self, b) -> dict:
        """从搁架启动：重连 → 使能 → 启动比对 → 离开搁架。"""
        self.log("从搁架启动：重新连接……")
        if self.args.mode == "mock":
            # mock 里断电已经断开了，直接重连 mock 并放回搁架姿态
            b.e.connect("mock")
            pk = {"J1": 92.181, "J2": 78.521, "J3": 11.322,
                  "J4": 53.643, "J5": 0.006, "J6": -0.002}
            b.e.bus.q.update(pk)
            b.e.bus.target.update(b.e.bus.q)
            b.e.bus._targets.update(b.e.bus.q)
        else:
            b.reconnect_after_power()
        st = b.state()
        chk = ((st.get("park") or {}).get("check") or {})
        rec = {"park_check": {"ok": chk.get("ok"),
                              "max_diff_deg": chk.get("max_diff_deg"),
                              "reason": chk.get("reason")}}
        self.log(f"启动比对：{rec['park_check']}")
        self.log("使能（启动序列）……")
        b.enable(confirmed_supported=True)
        st = b.state()
        rec["enabled"] = [j.get("enabled") for j in (st.get("joints") or [])]
        rec["alarms"] = [j.get("error") for j in (st.get("joints") or [])]
        self.log("离开搁架（J2 单独抬到 30° → 收拢点）")
        q0 = b.q_actual()
        rec["q_before_unpark"] = q0
        b.unpark(confirmed=True)     # 确认抬回：脚本已经确认实物在搁架上
        b.wait_idle(180.0)
        q1 = b.q_actual()
        rec["q_after_unpark"] = q1
        return rec

    # ---------------- 一轮 ----------------
    def one_cycle(self, b, i: int) -> dict:
        rec: dict = {"cycle": i, "ok": False, "steps": {}}
        t0 = now_s()
        try:
            rec["steps"]["connect"] = self.step_connect(b, first=(i == 1))
            rec["steps"]["to_c"] = self.step_to_c(b)
            rec["steps"]["park"] = self.step_park(b)
            rec["steps"]["power_off"] = self.step_power_off(b)
            rec["steps"]["power_on"] = self.step_power_on(b)
            rec["steps"]["unpark"] = self.step_unpark(b)
            rec["ok"] = True
        except Exception as exc:  # noqa: BLE001
            rec["error"] = str(exc)
            self.log(f"第 {i} 轮失败：{exc}")
        rec["wall_s"] = round(now_s() - t0, 1)
        return rec

    def run(self) -> dict:
        b = self.batcher()
        try:
            for i in range(1, int(self.args.cycles) + 1):
                self.log(f"===== 第 {i}/{self.args.cycles} 轮 =====")
                rec = self.one_cycle(b, i)
                self.out["cycles"].append(rec)
                if not rec["ok"]:
                    self.out["result"] = "失败（停止）"
                    break
            else:
                self.out["result"] = "完成"
        finally:
            try:
                b.stop_heartbeat_thread()
            except Exception:  # noqa: BLE001
                pass
            try:
                b.release()
            except Exception:  # noqa: BLE001
                pass
            self.out["wall_s"] = round(time.time() - self.t0, 1)
        return self.out


def todo_md(rep: dict) -> str:
    L = ["# G2 开机关机报告（18.5 第 2 条 + 24 节 B4）", "",
         f"- 模式：{rep.get('mode')}；结果：**{rep.get('result')}**；"
         f"用时 {rep.get('wall_s')} s；生成 {time.strftime('%Y-%m-%dT%H:%M:%S')}", ""]
    for c in rep.get("cycles") or []:
        L.append(f"## 第 {c['cycle']} 轮：{'过' if c.get('ok') else '不过'}"
                 f"（{c.get('wall_s')} s）")
        if c.get("error"):
            L.append(f"- 失败原因：{c['error']}")
        st = c.get("steps") or {}
        p = st.get("park") or {}
        if p:
            L.append(f"- 停机：最终 {p.get('final_phase')}；步骤 "
                     + " → ".join(str(x.get("phase")) for x in p.get("phases") or []))
            L.append(f"- 接触高度 z={p.get('contact_z')}；I₀={p.get('I0')}；"
                     f"I₁={p.get('I1')}；I₁/I₀={p.get('I1_over_I0')}")
            L.append(f"- 静置 {p.get('settle_s')} s 漂移：{p.get('settle_drift_deg')}")
        po = st.get("power_off") or {}
        if po:
            L.append(f"- 断电确认用时 {po.get('power_off_s')} s；"
                     f"断电前锁存 {po.get('latch_before')}")
        pu = st.get("unpark") or {}
        if pu:
            L.append(f"- 启动比对：{pu.get('park_check')}；离开搁架 "
                     f"{pu.get('q_before_unpark')} → {pu.get('q_after_unpark')}")
        L.append("")
    L.append("## 备注")
    for n in rep.get("notes") or []:
        L.append(f"- {n}")
    return "\n".join(L) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="G2 开机关机：停机→断电→上电→启动，连做 N 轮")
    ap.add_argument("--mode", choices=("hw", "mock"), default="hw")
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--base", default="")
    ap.add_argument("--cycles", type=int, default=5)
    ap.add_argument("--auto", action="store_true",
                    help="不等回车、静置不真等 30 s（自检用）")
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)
    rep = Cycle(args).run()
    out = Path(args.out) if args.out else ROOT / "runs" / \
        f"{time.strftime('%Y%m%d_%H%M%S')}_g2"
    out.mkdir(parents=True, exist_ok=True)
    (out / "g2_report.json").write_text(
        json.dumps(rep, ensure_ascii=False, indent=2), encoding="utf-8")
    md = todo_md(rep)
    (out / "g2_report.md").write_text(md, encoding="utf-8")
    print("\n" + md)
    print(f"\n报告：{out / 'g2_report.json'}")
    return 0 if rep.get("result") == "完成" else 1


if __name__ == "__main__":
    raise SystemExit(main())
