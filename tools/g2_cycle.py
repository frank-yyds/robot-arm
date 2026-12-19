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
import os
import shutil
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm import config as cfgmod  # noqa: E402
from g1_batch import WaitTimeout, ask_input  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
SETTLE_S = 30.0          # 全部失能后静置多少秒，看前臂翘不翘头
POWER_OFF_WAIT_S = 1800.0   # 断电/上电这两步等用户操作，最多等 30 分钟
POWER_ON_WAIT_S = 1800.0
POSE_C = [0.0, 60.0, 30.0, 0.0, -90.0, 0.0]
# 52.4 第 1 条：停机结束的几种结果（parked 以外一律停下、不提示断电）
# 55.3 第 7 条：补 disable_failed（原来缺，会等满 600 s）和 dropped_onto_shelf（就地失能）
PARK_END = ("parked", "catch_failed", "contact_mismatch", "aborted",
            "disable_aborted", "disable_failed", "dropped_onto_shelf", "error",
            "support_parked")
# 52.4 第 9 条：ECB 连续多久没应答才算断电
ECB_OFF_CONFIRM_S = 10.0


class ParkNotDone(RuntimeError):
    """停机没成功：臂还在保持，不能断电。"""

    def __init__(self, phase: str, detail: str):
        super().__init__(f"停机没成功（{phase}）：{detail}")
        self.phase = phase
        self.detail = detail


def _parked_q_model(b) -> dict:
    """mock 里“臂停在搁架上”的读数：断电以前 mock 停在哪就在哪（存过的话）；
    没存过按当前配置的 poses.park（52.4 第 10 条）。

    67.1：原来一律用 poses.park（J4 = 90），断电重上电以后臂就“跳”回去了；真机上臂
    断电以后还在停机放下的地方，所以这里把断电前的读数存下来（`b._mock_q_at_off`）。
    """
    q = getattr(b, "_mock_q_at_off", None)
    try:
        if not q:
            pk = b.e.park_config()
            q = (pk.get("poses") or {}).get("park") or [0.0] * 6
            q = {f"J{i + 1}": float(q[i]) for i in range(6)}
    except Exception:  # noqa: BLE001
        q = {f"J{i + 1}": 0.0 for i in range(6)}
    return {k: float(v) for k, v in dict(q).items()}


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
            # 52.6 第 1 条：mock 要在“已标定”的配置上跑——配置整份复制到临时目录
            # （副本里按 47.3 工具自己的写盘函数生成六颗的记录），执行器指向副本。
            from arm import config as _cfg
            from arm.calib import calibrate_all_mock as _mkcal
            _tmp = Path(tempfile.mkdtemp(prefix="g2mock_cfg_"))
            for f in _cfg.CONFIG_DIR.glob("*.json"):
                shutil.copy2(f, _tmp / f.name)
            _cfg.CONFIG_DIR = _tmp
            _mkcal()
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

    # ---------------- 55.3 第 2、8 条：要用户在网页上做的那一步 ----------------
    def _ask(self, text: str, accept=("继续",)) -> str:
        """真机下问用户；只收 accept 里的那几个词（EOF、回车、别的都算没确认 → 停）。
        58.2 第 8 条：最多等 10 分钟，到了抛 WaitTimeout（由 one_cycle 接住）。"""
        if self.args.mode == "mock" or self.args.auto:
            return accept[0]
        try:
            ans = ask_input(text)
        except EOFError:
            ans = ""
        except WaitTimeout as wt:
            raise RuntimeError(f"{wt.detail}：停在这一步") from wt
        if ans not in accept:
            raise RuntimeError(f"用户没有确认（输入的是“{ans}”，要“{'/'.join(accept)}”）：停在这一步")
        return ans

    def hand_to_web(self, b, what: str) -> None:
        """55.3 第 2 条：脚本占着控制权时网页的按钮是灰的。要用户在网页上点的那一步，
        脚本先把控制权交回去。

        58.2 第 6 条：先等运动静下来再交（尾巴还 busy 时交出会被拒）；
        58.2 第 1 条：交出用“只查看”那条路（`/api/yield`），**不停任何东西**——
        原来 release 在忙的时候会 stop_all，停机每轮都被停在半路。
        """
        try:
            b.wait_idle(20.0)
        except Exception:  # noqa: BLE001
            pass
        self.log(f"把控制权交给网页（只查看，不停东西）：{what}")
        self.out["notes"].append(f"控制权交给网页：{what}")
        try:
            b.yield_control()
        except Exception as exc:  # noqa: BLE001
            raise RuntimeError(f"交出控制权失败：{exc}；网页上的按钮点不了") from exc

    def take_back(self, b, what: str) -> None:
        """58.2 第 1 条：用户在网页上做完（停机走完 / 使能做完）以后点“只查看”，
        脚本只读 state 等控制权空出来再拿回；网页一直不交出来就等用户超时。"""
        b.take_back_after_web(what)
        self.log("脚本已拿回控制权")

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
            # 54.3 第 4 条：**不代用户确认"臂已支撑"**——真机下由用户在网页上点使能；
            # mock 里才由脚本按下（报告里写明）。
            if self.args.mode == "mock":
                self.out["notes"].append("使能：mock 由脚本按下 confirmed_supported（真机要在网页上点）")
                b.enable(confirmed_supported=True)
            else:
                # 55.3 第 2 条：真机下启动由用户在网页上点（脚本不代点）。脚本先交出控制权，
                # 等网页把启动序列走完，再拿回来。
                self.out["notes"].append("使能：真机由用户在网页上点（脚本交出控制权，做完再拿回）")
                if b.token:
                    self.hand_to_web(b, "请在网页上点“使能”，走完启动序列")
                t0 = now_s()
                while now_s() - t0 < 600.0:
                    st = b.state()
                    if st.get("startup_done"):
                        break
                    time.sleep(0.5)
                else:
                    raise RuntimeError("10 分钟内网页上没有完成使能（startup_done 还是假）：停在这一步")
                self.take_back(b, "使能")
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
        """18.3 停机，全程等人看。

        52.4 第 5 条：停机前提三项由**用户在网页上勾**，脚本不代勾（原来直接传 True）。
        前提没勾，执行器会拒绝，脚本照实停下等用户。
        """
        self.log("执行 18.3 停机（J6→J1 依次失能落到搁架）……")
        print("\n>>> 停机前提三项（夹爪里没有东西 / 工作区已清空 / 搁架已放好）"
              "请在网页上勾好，再在终端输入“继续”", flush=True)
        # 58.2 第 1 条：交出控制权**之前**先取 park_id（原来交出在取之前）
        id0 = (b.park_step() or {}).get("park_id")
        if self.args.mode != "mock":
            # 55.3 第 2 条：停机由用户在网页上点（三项也在网页上勾）。脚本先交出控制权，
            # 然后只读 state 等停机走完；走完（parked）以后再请用户点“只查看”、拿回控制权。
            self.hand_to_web(b, "请在网页上勾三项、点“停机”")
        rec: dict = {"phases": []}
        # 姿态 C 那一段还没完全落定（state 里 busy 还在）时停机会被“正在运动，先按停”拒掉；
        # 先等它静下来（最多 20 s）
        try:
            b.wait_idle(20.0)
        except Exception:  # noqa: BLE001
            pass
        # 52.4 第 5 条：真机脚本不代勾前提（park 不带 prereq）；mock 的“网页”就是脚本自己，
        # 这里按下三项并在备注里写明（真机不能省）。
        if self.args.mode == "mock":
            self.out["notes"].append("停机前提：mock 由脚本按下三项（真机要在网页上勾）")
            b.park(prereq={"gripper_empty": True, "workspace_clear": True,
                           "shelf_ready": True})
        else:
            # 54.3 第 1 条：真机脚本不发停机，用户在网页上点（55.3 第 2 条：控制权已经交出去了）
            self.out["notes"].append("停机：请用户在网页上勾三项、点停机（脚本没发这条请求）")
        # 55.3 第 1 条：只认提示以后才开始的那一次停机——等 park_id 变了才算开始
        t0 = now_s()
        id_new = id0
        while now_s() - t0 < 300.0:
            ps = b.park_step() or {}
            if ps.get("park_id") not in (None, id0):
                id_new = ps.get("park_id")
                break
            time.sleep(0.2)
        else:
            raise ParkNotDone("（没开始）", "提示以后 5 分钟内停机没有开始（park_id 没变）：用户没有点，或者被拒了")
        rec["park_id"] = id_new
        t0 = now_s()
        last_phase = None
        # 54.3 第 3 条：`q_before` 不能取姿态 C（停机刚开始时还在 C，和搁架位差 90°）；
        # 拿"失能那一步之前"的读数，和失能之后的比。
        q_before = None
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
            # 54.3 第 3 条：在"要开始失能"这一刻记一次读数（那时臂已在搁架上）
            # 58.2 第 2 条同类：现读（state 里的 q 在失能以后是预演的 0，拿它比等于没比）；
            # 读不到就是 None，下面 _park_ok 按“判据缺一项”判不过
            if q_before is None and (ph == "at_park" or str(ph).startswith("disabled_")):
                q_before = b.q_now()
            # 52.4 第 1 条：catch_failed 也是结束（原来不在结束集合里，会等满 600 s）
            if ph in PARK_END:
                break
            time.sleep(0.2)
        ps_final = b.park_step() or {}
        rec.update({"final_phase": last_phase, "park_result": ps_final.get("park_result"),
                    "park_step": ps_final, "q_before_disable": q_before})
        # 58.2 第 1 条：停机走完以后才拿回控制权（停机进行中不许交出，也不许拿）。
        # 58.2 第 7 条同类：拿不回来照实写，停机结果和“不要断电”那句不丢——
        # 下面的现读不要控制权也能做。
        if self.args.mode != "mock":
            try:
                self.take_back(b, "停机")
            except WaitTimeout:
                raise
            except Exception as exc:  # noqa: BLE001
                self.out["notes"].append(f"拿回控制权失败（停机结果照实记）：{exc}")
                self.log(f"拿回控制权失败：{exc}；停机结果照实记，下面只读 state 核一遍")
        # 55.3 第 1 条：结果必须是这一次（park_id 对得上）的；上一轮的 parked 不算
        if ps_final.get("park_id") != id_new:
            raise ParkNotDone(last_phase or "（空）",
                             f"停机结果的 id 是 {ps_final.get('park_id')}，不是这一次的 {id_new}")
        if self.args.mode == "mock":
            q_after = [0.0] * 6
        else:
            q_after = b.q_now()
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
        # 54.3 第 2、3 条：**先判**，只有 parked 且判据都过才写"可以断电"、才问"已上电"。
        try:
            st = b.state()
            pk = (st.get("park") or {})
            ps = pk.get("step") or {}
            rec["I0"], rec["I1"] = ps.get("I0") or {}, ps.get("I1") or {}
        except Exception:  # noqa: BLE001
            pass
        if self.args.mode == "mock":
            rec["q_after_disable"] = [0.0] * 6
        else:
            rec["q_after_disable"] = b.q_now()
        rec["q_before_disable"] = q_before
        verdict, why = self._park_ok(b, rec)
        rec["ok"] = verdict
        rec["verdict"] = why
        if not verdict:
            msg = (f"停机没成功（{last_phase or '（空）'}）：{why}。臂还在保持，"
                   "**不要断电**；请用户看一眼实物，再决定重新停机 / 扶持停机")
            self.out["notes"].append(msg)
            raise ParkNotDone(last_phase or "（空）", why)
        # 到这里才可以说"可以断电"
        self.log("停机判据全过（parked + I₁/I₀ + 失能时其余关节 <1° + parked_q 已写）：可以断电")
        self.out["notes"].append("可以断电（判据全过）")
        # 静置 30 s 看前臂翘不翘头
        self.log(f"失能后静置 {SETTLE_S:.0f} s，看前臂是否翘头……")
        q_a = None
        if self.args.mode != "mock":
            q_a = b.q_now()
        time.sleep(SETTLE_S if not self.args.auto else 1.0)
        rec["settle_s"] = SETTLE_S
        if self.args.mode != "mock" and q_a is not None:
            q_b = b.q_now()
            if q_b is not None:
                rec["settle_drift_deg"] = [round(float(y) - float(x), 3)
                                           for x, y in zip(q_a, q_b)]
        self.log("停机完成；请看一眼：前臂落在搁架里、没有翘头？"
                 "（脚本不停下来等，这一步由用户事后核对，写进报告）")
        return rec

    def _park_ok(self, b, rec: dict) -> tuple[bool, str]:
        phase = rec.get("park_result") or rec.get("final_phase")
        if (rec.get("park_step") or {}).get("park_id") != rec.get("park_id"):
            return False, "停机结果不是这一次的（park_id 对不上）"
        if phase != "parked":
            return False, f"停机最后一步是 {phase}（不是 parked）"
        ratios = rec.get("I1_over_I0") or {}
        bad = {k: v for k, v in ratios.items() if v is not None and v > 0.5}
        if bad:
            return False, f"I₁/I₀ 超 0.5：{bad}"
        # 54.3 第 7 条：I₀、I₁ 缺也算**不过**（原来缺了当没判、放过去）
        i0 = rec.get("I0") or {}
        i1 = rec.get("I1") or {}
        if not i0 or i0.get("J2") is None:
            return False, "I₀ 没读/读不到（判据缺一项）"
        if not i1 or i1.get("J2") is None:
            return False, "I₁ 没读/读不到（判据缺一项）"
        # mock 没有“失能以后臂会掉一点”的物理，q_after_disable 是 [0]*6，这一项只能在真机判
        if self.args.mode != "mock":
            qb, qa = rec.get("q_before_disable"), rec.get("q_after_disable")
            # 58.2 第 2 条：q_before 拿不到算“判据缺一项”，不过（原来悄悄跳过）
            if not (isinstance(qb, list) and len(qb) == 6 and all(v is not None for v in qb)):
                return False, "失能前的位置没读到（判据缺一项）"
            if not (isinstance(qa, list) and len(qa) == 6 and all(v is not None for v in qa)):
                return False, "失能后的位置没读到（判据缺一项）"
            drift = [abs(float(a) - float(c)) for a, c in zip(qb, qa)]
            if max(drift) >= 1.0:
                return False, f"失能时有的关节变了 {round(max(drift), 2)}°（要 <1°）"
        # 58.2 第 2 条：提示“可以断电”之前**现读一次**——六颗 power 都是 0（读不到算不过）、
        # startup_done 假、q 和 parked_q 每颗差 <1°、park_id 还是这一次、park_result 还是 parked
        try:
            vo = b.park_verify_off()
        except Exception as exc:  # noqa: BLE001
            return False, f"断电前现读失败：{exc}"
        rec["verify_off"] = vo
        if not vo.get("ok"):
            return False, "断电前现读不过：" + "；".join(vo.get("reasons") or [])
        try:
            # 52.3 第 6 条：/api/state 的 park.parked_q 是执行器 18.3 第 7 步写下的读数
            st = b.state()
            if not (st.get("park") or {}).get("parked_q"):
                return False, "parked_q 没写（18.3 第 7 步）"
        except Exception as exc:  # noqa: BLE001
            # 54.3 第 7 条：读状态失败算**不过**（原来当成过）
            return False, f"读执行器状态失败：{exc}"
        return True, ""

    def step_power_off(self, b) -> dict:
        """等用户拉空开；用轻量握手确认 ECB 没了。

        52.4 第 9 条（P39）：**ECB 连续 10 s 没应答才算断电**，然后等用户在终端输入“已断电”。
        原来一次没应答（两帧、0.8 s）就算断电，3 s 后复查有应答又当“快速断电重上电”照样
        删锁存——等于没确认。
        """
        # 断电检测期间执行器必须松手：它连着 ECB 时，别的进程发的请求收不到回包
        # （15:28 那次就是这么误判"一直没断电"的）。
        # 52.4 第 10 条：脚本不删锁存文件；要删也只删当前配置目录下的——没设 ARM_CONFIG 就拒绝运行

        if self.args.mode == "mock":
            self.log("mock：模拟断电（不走 ECB 断电检测）")
            lat = cfgmod.load_disabled_latch() or {}
            try:
                b._mock_q_at_off = dict(b.e.bus.q)      # 臂断电以后还在这儿
            except Exception:  # noqa: BLE001
                pass
            try:
                b.e.disconnect()
            except Exception:  # noqa: BLE001
                pass
            return {"power_off_s": 0.0, "latch_before": lat, "mock": True}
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
        # 52.4 第 9 条：脚本**不删锁存文件**；断电重上电后照 16.4 第 1 条启动，
        # 启动比对照常做、不自动填 confirmed_supported。
            # （67.1 顺手：这里原来多着一句 return {..., "mock": True}——真机一轮都没等断电就返回、
            #   lat 没定义还会抛 NameError，后面等 ECB 的代码成了死代码。删掉。）
        self.log("请现在拉直流空开断电（脚本在等 ECB 连续 10 s 没应答）")
        t0 = now_s()
        ok = False
        nxt = t0 + 30.0
        dead_since = None
        while now_s() - t0 < POWER_OFF_WAIT_S:
            alive = b.ecb_alive()
            if alive:
                dead_since = None          # 有应答：从头算
            else:
                if dead_since is None:
                    dead_since = now_s()
                elif now_s() - dead_since >= ECB_OFF_CONFIRM_S:
                    # 52.4 第 9 条：ECB **连续 10 s** 没应答才算断电（原来一次没应答、
                    # 两帧 0.8 s 就算，3 s 后复查有应答就当“快速断电重上电”）
                    ok = True
                    break
            if now_s() >= nxt:
                nxt = now_s() + 30.0
                self.log("仍在等断电（脚本每 0.5 s 探一次 ECB）")
            time.sleep(0.5)
        if not ok:
            raise RuntimeError(f"{POWER_OFF_WAIT_S:.0f} s 内没确认断电")
        self.log(f"确认断电（ECB 连续 {ECB_OFF_CONFIRM_S:.0f} s 没应答）")
        try:
            b.disconnect_executor()
        except Exception:  # noqa: BLE001
            pass
        lat = cfgmod.load_disabled_latch() or {}
        self.log(f"断电前的锁存：disabled_latch={lat.get('disabled_latch')} / "
                 f"park_stop={lat.get('park_stop')}（脚本不删锁存文件）")
        # 52.4 第 9 条：ECB 连续 10 s 没应答以后，等用户确认“已断电”再往下（正对实物断电的人是他）
        if self.args.mode != "mock" and not self.args.auto:
            # 55.3 第 8 条：只收“已断电”（EOF、回车、别的都算没确认）
            self._ask("ECB 连续 10 s 没应答；拉下直流空开以后输入“已断电”：", ("已断电",))
            self.log("用户确认已断电")
        return {"power_off_s": round(now_s() - t0, 1), "latch_before": lat}

    def step_power_on(self, b) -> dict:
        """等合闸：ECB 应答回来 = 上电了。"""
        if self.args.mode == "mock":
            self.log("mock：模拟上电（重新连 mock，臂还停在搁架姿态）")
            try:
                b.e.disconnect()
                b.e.connect("mock")
                pk = _parked_q_model(b)
                b.e.bus.q.update(pk)
                b.e.bus.target.update(b.e.bus.q)
                b.e.bus._targets.update(b.e.bus.q)
                b.e.bus.startup_done = False
            except Exception as exc:  # noqa: BLE001
                raise RuntimeError(f"mock 重连失败：{exc}") from None
            return {"power_on_s": 0.0, "mock": True}
        # 52.4 第 9 条：断电 ≥10 s 以后，等用户输入“已上电”，再连 ECB
        # 55.3 第 8 条：只收“已上电”；后面还要 ECB 真的应答才算上电
        self._ask("断电 ≥10 s、合闸上电以后，在终端输入“已上电”：", ("已上电",))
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
            # mock 里断电已经断开了，直接重连 mock 并放回搁架姿态（52.4 第 10 条：
            # 按当前配置的 poses.park 取，不写死旧臂的数）
            b.e.connect("mock")
            pk = _parked_q_model(b)
            b.e.bus.q.update(pk)
            b.e.bus.target.update(b.e.bus.q)
            b.e.bus._targets.update(b.e.bus.q)
            # 52.3 第 3 条：模拟“断电以后六颗都失能了”（真机断电就是这个样子）；
            # 不断电的话 mock 里六颗还“使能着”，启动序列会按“还有在保持”拒绝
            b.e.bus.enabled = False
            b.e.bus.off = set(b.e.bus.order)
            b.e.bus.startup_done = False
        else:
            b.reconnect_after_power()
        st = b.state()
        chk = ((st.get("park") or {}).get("check") or {})
        rec = {"park_check": {"ok": chk.get("ok"),
                              "max_diff_deg": chk.get("max_diff_deg"),
                              "reason": chk.get("reason")}}
        self.log(f"启动比对：{rec['park_check']}")
        self.log("使能（启动序列）……")
        if self.args.mode == "mock":
            self.out["notes"].append("使能：mock 由脚本按下 confirmed_supported（真机要在网页上点）")
            b.enable(confirmed_supported=True)
        else:
            # 55.3 第 2 条：真机下由用户在网页上点“使能”（脚本原来发 confirmed_supported=False，
            # 一定被拒；而且脚本占着控制权，网页按钮是灰的）。
            self.out["notes"].append("使能：真机由用户在网页上点（脚本交出控制权，做完再拿回）")
            self.hand_to_web(b, "请在网页上点“使能”（勾“已经断电重上电”），走完启动序列")
            t0 = now_s()
            while now_s() - t0 < 600.0:
                st = b.state()
                chk = ((st.get("park") or {}).get("check") or {})
                rec["park_check"] = {"ok": chk.get("ok"), "max_diff_deg": chk.get("max_diff_deg"),
                                     "reason": chk.get("reason")}
                if st.get("startup_done"):
                    break
                time.sleep(0.5)
            else:
                raise RuntimeError("10 分钟内网页上没有完成使能：停在这一步（臂还在搁架上）")
            self.take_back(b, "使能")
        # 58.2 第 3 条：state 有推送延迟（刚使能那一拍还可能是 q=0 的旧缓存，mock 里就比出过
        # 90° 的假差）。先等状态刷新过至少一轮，再等六颗都有位置、而且不是全 0
        # （预演的 q=0 就是那个旧缓存），才拿来比对。
        time.sleep(0.6)
        t0 = now_s()
        while now_s() - t0 < 5.0:
            st = b.state()
            q_now = [j.get("out_deg") for j in (st.get("joints") or [])]
            fresh = (st.get("startup_done") and len(q_now) == 6
                     and all(v is not None for v in q_now)
                     and not all(abs(float(v)) < 1e-6 for v in q_now))
            if fresh:
                break
            time.sleep(0.1)
        else:
            raise RuntimeError("使能以后 5 s 内 state 里六颗的位置还没刷新：这一轮没过"
                               f"（startup_done={st.get('startup_done')} q={[j.get('out_deg') for j in st.get('joints') or []]}）")
        chk = ((st.get("park") or {}).get("check") or {})
        rec["park_check"] = {"ok": chk.get("ok"), "max_diff_deg": chk.get("max_diff_deg"),
                             "reason": chk.get("reason")}
        self.log(f"启动比对：{rec['park_check']}")
        rec["enabled"] = [j.get("enabled") for j in (st.get("joints") or [])]
        rec["alarms"] = [j.get("error") for j in (st.get("joints") or [])]
        # 58.2 第 3 条：离开搁架以前先判——启动比对要过、六颗都要使能着、没有报警
        if rec["park_check"].get("ok") is not True:
            raise RuntimeError(f"启动比对没过：{rec['park_check']}")
        bad = []
        for j in st.get("joints") or []:
            if int(j.get("error") or 0) != 0:
                bad.append(f"{j.get('name')}=0x{int(j.get('error') or 0):04X}")
            if j.get("enabled") is not True:
                bad.append(f"{j.get('name')} 没使能（{j.get('enabled')}）")
            if j.get("pos_invalid"):
                bad.append(f"{j.get('name')} 读数异常")
        if bad:
            raise RuntimeError("离开搁架前有报警 / 没使能 / 读数异常：" + "，".join(bad))
        self.log("离开搁架（J2 单独抬到 30° → 收拢点）")
        q0 = b.q_actual()
        rec["q_before_unpark"] = q0
        # 52.4 第 2 条：不代用户确认“确认抬回”（原来 confirmed=True）
        try:
            b.unpark(confirmed=False)
        except Exception as exc:  # noqa: BLE001
            b.await_user_go(f"离开搁架被拒：{exc}", "离开搁架")
            b.unpark(confirmed=False)
        waited = b.wait_idle(180.0)
        rec["unpark_wait"] = waited
        if waited != "idle":
            raise RuntimeError(f"离开搁架没走完（wait_idle={waited}：{b.phase_reason()}）：这一轮没过")
        st = b.state()
        ph2 = str((st.get("motion") or {}).get("phase") or "")
        if ph2 in ("aborted", "error"):
            raise RuntimeError(f"离开搁架被中止（{ph2}：{b.phase_reason()}）：这一轮没过")
        bad = [f"{j.get('name')}=0x{int(j.get('error') or 0):04X}" for j in st.get("joints") or []
               if int(j.get("error") or 0) != 0]
        if bad:
            raise RuntimeError(f"离开搁架后有报警：{bad}：这一轮没过")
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
        except WaitTimeout as exc:
            # 58.2 第 8 条：等用户超过 10 分钟——写报告、交出控制权（不在运动中才交），
            # 臂交给执行器的空闲规则；**脚本自己不发停机**。
            rec["error"] = str(exc)
            rec["no_power_off"] = True
            msg = f"第 {i} 轮等用户超时（{exc}）。臂交给执行器的空闲规则；脚本没有发停机。"
            print(f"\n>>> {msg}", flush=True)
            self.log(msg)
            try:
                self.out["notes"].append(b.hand_to_idle())
            except Exception as exc2:  # noqa: BLE001
                self.out["notes"].append(f"交给空闲规则时出错：{exc2}")
        except ParkNotDone as exc:
            # 52.4 第 1 条：停机没成功 → **不许叫用户断电**。执行器保持连接，
            # 屏幕写“停机没成功（__），臂还在保持，不要断电”，等用户。
            rec["error"] = str(exc)
            rec["no_power_off"] = True
            msg = (f"停机没成功（{exc.phase}）：{exc.detail}。臂还在保持，"
                   "**不要断电**；请用户看一眼实物，再决定重新停机 / 扶持停机")
            print(f"\n>>> {msg}", flush=True)
            self.log(msg)
            rec["error"] = msg
            try:
                b._post("/api/msg", {"msg": msg})
            except Exception:  # noqa: BLE001
                pass
        except Exception as exc:  # noqa: BLE001
            rec["error"] = str(exc)
            self.log(f"第 {i} 轮失败：{exc}")
            # 55.3 第 3 条：没走到“已断电”就失败的，臂可能还在保持 → **不要断电**
            if "power_off" not in rec["steps"]:
                rec["no_power_off"] = True
                msg = (f"第 {i} 轮停在这一步：{exc}。臂可能还在保持，**不要断电**；"
                       "请用户看一眼实物，再决定重新停机 / 扶持停机")
                print(f"\n>>> {msg}", flush=True)
                self.log(msg)
                try:
                    b._post("/api/msg", {"msg": msg})
                except Exception:  # noqa: BLE001
                    pass
        rec["wall_s"] = round(now_s() - t0, 1)
        return rec

    def run(self) -> dict:
        # 54.3 第 7 条：ARM_CONFIG 的检查挪到最前面（原来在停机以后才查，白跑一轮）
        if not os.environ.get("ARM_CONFIG"):
            raise RuntimeError("没设 ARM_CONFIG（不知道是哪套配置）：请用 "
                               "ARM_CONFIG=metal 或 ARM_CONFIG=old 启动本脚本")
        if self.args.mode != "mock" and self.args.auto:
            raise RuntimeError("真机下不能用 --auto：它会跳过“已断电”“已上电”和 30 s 静置")
        b = self.batcher()
        # 55.3 第 8 条：第 1 次循环之前先要一句“开始”（mock / --auto 不问）
        try:
            self._ask("真机 G2 要开始了：人坐在直流空开旁、看清楚臂周围了，输入“开始”：", ("开始",))
        except RuntimeError as exc:
            if "分钟内没有回话" not in str(exc):
                raise
            self.out["result"] = "等用户超时（臂交给空闲规则）"
            self.out["notes"].append(str(exc))
            print(f"\n>>> {exc} 臂交给执行器的空闲规则（还没开始动臂）。", flush=True)
            return self.out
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
        except KeyboardInterrupt:
            # 55.3 第 3 条：接 Ctrl-C。脚本停了，执行器照旧保持；没断电成功以前不要断电。
            self.out["result"] = "用户按了 Ctrl-C（脚本停了）"
            self.out["notes"].append("Ctrl-C：脚本停了。执行器照旧在保持；停机没成功以前**不要断电**")
            print("\n>>> 收到 Ctrl-C：脚本停了。执行器照旧保持；"
                  "还没确认“已断电”的，**不要断电**，先看实物。", flush=True)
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
            vo = p.get("verify_off") or {}
            if vo:
                L.append(f"- 断电前现读（58.2 第 2 条）：{'过' if vo.get('ok') else '不过'}；电源 {vo.get('power')}；"
                         f"startup_done={vo.get('startup_done')}；和 parked_q 每颗差 {vo.get('diff_deg')}；"
                         f"park_id={vo.get('park_id')}；{vo.get('reasons') or ''}")
        po = st.get("power_off") or {}
        if po:
            L.append(f"- 断电确认用时 {po.get('power_off_s')} s；"
                     f"断电前锁存 {po.get('latch_before')}")
        pu = st.get("unpark") or {}
        if pu:
            L.append(f"- 启动比对：{pu.get('park_check')}；离开搁架等到了 {pu.get('unpark_wait')}；"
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
    try:
        rep = Cycle(args).run()
    except KeyboardInterrupt:
        print("\n>>> 收到 Ctrl-C：脚本停了（还没开始动臂）。", flush=True)
        return 130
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
