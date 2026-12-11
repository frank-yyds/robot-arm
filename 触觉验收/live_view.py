#!/usr/bin/env python3
"""第三十三节：全屏窗口 —— 电子秤（你手敲）vs 传感器。

    ~/third_party/paxini-toolkit/.venv/bin/python 触觉验收/live_view.py --tag 甲

用 curses 独占屏幕：读数区每 0.25 s 只重写自己那几行，**输入行从来不碰**，
所以打字不会被刷新盖掉（之前的版本用 print 刷新，你打的字会被整屏重画冲掉）。

屏幕：
    ┌ 标题 ────────────────────────────┐
    │ |F|  …  Fz …                    │   每 0.25 s 刷新
    │ 秤（手报）… 按基准折算 … 差 …     │   每 0.25 s 刷新
    │ 提示                              │
    │ 最近几个基准点                    │
    │ > 这里打字，回车确认              │   永远不动，光标常驻
    └──────────────────────────────────┘

按键：数字/回车 = 基准点（敲电子秤上的克数）；c = 空载清零；q = 退出。
"""
from __future__ import annotations

import argparse
import curses
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import read_tactile as rt

G = 0.00981          # 克 → 牛顿（33.4 第 3 条给的系数）
MAX_N = 20.0         # 33.1 红线：法向最多 20 N


def run(stdscr, args) -> int:
    curses.curs_set(1)
    stdscr.keypad(True)
    curses.noecho()

    rd = rt.Reader(args.port)
    try:
        rd._open().close()
    except Exception as exc:
        raise SystemExit(f"打不开 {args.port}：{exc}")

    state = {"last": (0.0, 0.0, 0.0, 0.0), "base_g": None, "base_n": None,
             "hint": "正在清零……这 3 秒什么都别碰", "n": 0, "t0": time.time(),
             "marks": [], "stop": False, "reads": []}
    history: list[tuple] = []

    def pump() -> None:
        while not state["stop"]:
            try:
                ev = rd.q.get(timeout=0.05)
            except Exception:
                continue
            if ev["kind"] == "frame":
                fx, fy, fz, _ = ev["v"]
                mag = (fx * fx + fy * fy + fz * fz) ** 0.5
                state["last"] = (fx, fy, fz, mag)
                state["n"] += 1
                history.append((round(time.time() - state["t0"], 2), round(mag, 2), round(fz, 2)))

    rd.start()
    if not args.no_calibrate:
        time.sleep(0.7)
        rd.calibrate.set()
        time.sleep(1.6)
        state["hint"] = "零点好了。慢慢压，然后敲电子秤上的克数 + 回车"
    threading.Thread(target=pump, daemon=True).start()

    typed = ""
    last_draw = 0.0

    def draw_input(scr, text: str) -> None:
        """输入行只在这里画；上面读数区的刷新从来不碰这一行。"""
        hh, ww = scr.getmaxyx()
        row = hh - 2
        scr.move(row, 0)
        scr.clrtoeol()
        scr.addnstr(row, 0, "  > " + text, ww - 1)
        scr.move(row, min(len("  > ") + len(text), ww - 2))
        scr.refresh()

    draw_input(stdscr, "")          # 开屏先把输入行画出来
    try:
        while True:
            # ── 只重写读数区（0..行-3），输入行是倒数第二行，永远不碰 ──
            if time.time() - last_draw >= 0.25:
                last_draw = time.time()
                h, w = stdscr.getmaxyx()
                fx, fy, fz, mag = state["last"]
                t = time.time() - state["t0"]
                lines = [
                    f" 电子秤 vs 传感器（{args.tag}）  {args.port}",
                    "",
                    f"  |F| {mag:6.2f} N     Fz {fz:6.2f} N     Fx {fx:+5.2f}  Fy {fy:+5.2f}"
                    f"     {state['n'] / max(t, 0.1):4.0f} Hz    时间 {t:6.1f} s",
                    "",
                ]
                bg, bn = state["base_g"], state["base_n"]
                if bg is None:
                    lines.append("  秤（手报）  —        按基准折算  —          差  —")
                else:
                    conv = mag / (bn if bn and bn > 0.05 else 1.0) * bg
                    diff_n = (conv - bg) * G
                    pct = f"{(conv - bg) / bg * 100:+5.1f}%" if bg >= 50 else "  -   "
                    warn = "     ★ 到 20 N 了，松一点！" if mag > MAX_N * 0.95 else ""
                    lines.append(f"  秤（手报） {bg:5.0f} g    按基准折算 {conv:5.0f} g    "
                                 f"差 {diff_n:+5.2f} N ({pct}){warn}")
                lines += ["", f"  {state['hint']}", ""]
                for r in state["reads"][-3:]:
                    pct = f"{(r['mean'] - r['g'] * G) / (r['g'] * G) * 100:+6.1f}%" if r["g"] >= 5 else "   -   "
                    lines.append(f"  秤 {r['g']:5.0f} g = {r['g'] * G:5.2f} N  → 传感器 {r['n']:3d} 次均 "
                                 f"{r['mean']:5.2f} N（{r['min']:.2f}~{r['max']:.2f}）  Fz均 {r['fz']:5.2f}  差 {pct}")
                lines += ["", "  敲电子秤上的克数 + 回车 = 记一个基准点；c = 清零；q = 停"]
                for i, text in enumerate(lines[: h - 3]):
                    if 0 <= i < h - 2:
                        stdscr.addnstr(i, 0, text.ljust(w - 1), w - 1)
                stdscr.refresh()

            stdscr.timeout(250)
            ch = stdscr.getch()
            if ch == -1:
                continue
            last_draw = 0.0             # 按键后立刻重画读数区（提示信息跟着更新）
            if ch in (ord("q"), ord("Q")):
                break
            elif ch in (ord("c"), ord("C")):
                rd.calibrate.set()
                state["base_g"] = state["base_n"] = None
                state["hint"] = "正在清零……什么都别碰"
                continue
            elif ch in (curses.KEY_BACKSPACE, 127, 8):
                typed = typed[:-1]
            elif ch in (curses.KEY_ENTER, 10, 13):
                s = typed.strip()
                typed = ""
                try:
                    g = float(s)
                except ValueError:
                    state["hint"] = f"看不懂 “{s}”，敲电子秤上的克数，比如 1020"
                    continue
                # 收到秤上的克数以后，连读 N 次（默认 100 次 ≈ 0.5 s），拿平均当这一档的读数
                n0 = state["n"]
                t_wait = time.time()
                while state["n"] - n0 < args.reads and time.time() - t_wait < 5.0:
                    time.sleep(0.005)
                got = len(history)
                # 取这期间记录下来的帧
                seg = history[-args.reads:] if got >= args.reads else history[:]
                mags = [r[1] for r in seg] or [state["last"][3]]
                fzs = [r[2] for r in seg] or [state["last"][2]]
                mean_n = sum(mags) / len(mags)
                mean_fz = sum(fzs) / len(fzs)
                state["base_g"], state["base_n"] = g, mean_n
                rec = {"g": g, "n": len(mags), "mean": mean_n, "min": min(mags), "max": max(mags),
                       "fz": mean_fz, "t": round(time.time() - state["t0"], 2)}
                state["marks"].append((g, mean_n))
                state["reads"].append(rec)
                rng = f"|{min(mags):.2f}~{max(mags):.2f}|"
                state["hint"] = (f"基准点：秤 {g:.0f} g（{g * G:.2f} N）  传感器 {rec['n']} 次平均 {mean_n:.2f} N "
                                 f"{rng}  Fz均 {mean_fz:.2f} N  差 {mean_n - g * G:+.2f} N"
                                 f"（{(mean_n - g * G) / (g * G) * 100:+.1f}%）" if g >= 5 else
                                 f"基准点：秤 {g:.0f} g（{g * G:.2f} N）  传感器 {rec['n']} 次平均 {mean_n:.2f} N "
                                 f"差 {mean_n - g * G:+.2f} N")
            elif 32 <= ch < 127:
                typed += chr(ch)
            draw_input(stdscr, typed)   # 只有按键时才重画输入行（和刷新彻底分开）
    finally:
        state["stop"] = True
        rd.stop.set()
        rd.join(timeout=2.0)

    out = Path(args.log) / datetime.now().strftime("%Y-%m-%d")
    out.mkdir(parents=True, exist_ok=True)
    p = out / f"{args.tag}_live_{datetime.now().strftime('%H%M%S')}.csv"
    with open(p, "w", encoding="utf-8") as fh:
        fh.write("t_s,|F|_N,Fz_N\n")
        for r in history:
            fh.write(",".join(str(v) for v in r) + "\n")
    # 每个基准点的统计也单独存一份
    from json import dumps
    Path(str(p).replace(".csv", "_readings.json")).write_text(
        dumps(state["reads"], ensure_ascii=False, indent=2), encoding="utf-8")
    return len(history), str(p)


def main() -> int:
    ap = argparse.ArgumentParser(description="实时对比：电子秤读数（手敲）vs 传感器")
    ap.add_argument("--port", default="/dev/cu.usbmodem5C930246721")
    ap.add_argument("--tag", default="甲")
    ap.add_argument("--no-calibrate", action="store_true")
    ap.add_argument("--reads", type=int, default=100, help="敲完克数回车以后连读多少次（默认 100）")
    ap.add_argument("--log", default=str(Path(__file__).resolve().parent / "数据"))
    args = ap.parse_args()
    try:
        n, p = curses.wrapper(run, args)
        print(f"停。{n} 帧，存到 {p}")
    except SystemExit as e:
        print(e)
        return 2
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
