#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""hasee 状态监控：CPU / 内存 / 温度 / GPU（Intel 核显 + NVIDIA 独显）

用法:
    hasee-mon            # 动态刷新，q 或 Ctrl+C 退出
    REFRESH=0.5 hasee-mon # 自定义刷新间隔（秒）
    hasee-mon --once     # 只打印一屏后退出（适合 ssh 单次取数）
"""

import os
import sys
import time
import signal
import select
import subprocess
import threading

REFRESH = float(os.environ.get("REFRESH", "1.0"))

CPU_MODEL = ""
try:
    with open("/proc/cpuinfo") as f:
        for line in f:
            if line.startswith("model name"):
                CPU_MODEL = line.split(":", 1)[1].strip()
                break
except OSError:
    pass


# ---------------------------------------------------------------- GPU 采样
class IntelGpu(threading.Thread):
    """后台读 intel_gpu_top 的表格输出（需要 root，走 sudo -n）"""

    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.data = None          # {"freq":..., "rc6":..., "pkg":..., "engines":{...}}
        self.engines = ["RCS", "BCS", "VCS", "VECS"]

    def run(self):
        while True:
            try:
                proc = subprocess.Popen(
                    ["sudo", "-n", "intel_gpu_top", "-l", "-s", "1000"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                )
                for line in proc.stdout:
                    cols = line.split()
                    if not cols:
                        continue
                    if cols[0] == "Freq":                     # 表头：引擎顺序
                        names = [c.split("/")[0] for c in cols
                                 if c.split("/")[0] in ("RCS", "BCS", "VCS", "VECS", "CCS")]
                        if names:
                            self.engines = names
                        continue
                    if cols[0] == "req":
                        continue
                    if len(cols) < 8 + 3 * len(self.engines):
                        continue
                    sample = {
                        "freq": float(cols[1]),
                        "rc6": float(cols[3]),
                        "pkg": float(cols[5]),
                        "engines": {name: float(cols[8 + 3 * i])
                                    for i, name in enumerate(self.engines)},
                    }
                    with self.lock:
                        self.data = sample
            except Exception:
                pass
            time.sleep(2)

    def snapshot(self):
        with self.lock:
            return dict(self.data) if self.data else None


class NvidiaGpu(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.data = None
        self.name = "NVIDIA"

    def run(self):
        try:
            first = subprocess.run(
                ["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"],
                capture_output=True, text=True, timeout=5,
            ).stdout.strip().splitlines()
            if first:
                self.name = first[0].strip()
        except Exception:
            return
        while True:
            try:
                out = subprocess.run(
                    ["nvidia-smi",
                     "--query-gpu=utilization.gpu,temperature.gpu,memory.used,memory.total",
                     "--format=csv,noheader,nounits"],
                    capture_output=True, text=True, timeout=5,
                ).stdout.strip().splitlines()
                if out:
                    util, temp, used, total = [x.strip() for x in out[0].split(",")]
                    with self.lock:
                        self.data = {"util": float(util), "temp": float(temp),
                                     "mem_used": float(used), "mem_total": float(total)}
            except Exception:
                pass
            time.sleep(2)

    def snapshot(self):
        with self.lock:
            return dict(self.data) if self.data else None


# ---------------------------------------------------------------- CPU / 内存 / 温度
def read_cpu_times():
    cores = []
    with open("/proc/stat") as f:
        for line in f:
            if line.startswith("cpu") and line[3:4].isdigit():
                v = [int(x) for x in line.split()[1:]]
                idle = v[3] + (v[4] if len(v) > 4 else 0)
                cores.append((sum(v), idle))
    return cores


def cpu_percents(prev, cur):
    out = []
    for (t0, i0), (t1, i1) in zip(prev, cur):
        dt, di = t1 - t0, i1 - i0
        out.append(100.0 * (dt - di) / dt if dt > 0 else 0.0)
    return out


def read_meminfo():
    info = {}
    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":", 1)
            info[k] = int(v.split()[0])   # kB
    total = info["MemTotal"]
    avail = info.get("MemAvailable", info.get("MemFree", 0))
    used = total - avail
    st, sf = info.get("SwapTotal", 0), info.get("SwapFree", 0)
    gib = 1024.0 * 1024.0
    return used / gib, total / gib, (st - sf) / gib, st / gib


def read_temps():
    """返回 {"package": 62.0, "cores": [..], "acpi": 51.0, "other": [(name, t), ...]}"""
    res = {"package": None, "cores": [], "acpi": None, "other": []}
    for hw in sorted((p for p in os.listdir("/sys/class/hwmon") if p.startswith("hwmon"))):
        base = "/sys/class/hwmon/" + hw
        try:
            with open(base + "/name") as f:
                name = f.read().strip()
        except OSError:
            continue
        for entry in sorted(p for p in os.listdir(base) if p.endswith("_input")):
            if not entry.startswith("temp"):
                continue
            try:
                with open(base + "/" + entry) as f:
                    val = int(f.read().strip()) / 1000.0
            except (OSError, ValueError):
                continue
            label = ""
            lab_path = base + "/" + entry.replace("_input", "_label")
            try:
                with open(lab_path) as f:
                    label = f.read().strip()
            except OSError:
                pass
            if name == "coretemp":
                if label.lower().startswith("package"):
                    res["package"] = val
                elif label.lower().startswith("core"):
                    res["cores"].append(val)
            elif name == "acpitz":
                if res["acpi"] is None or val > res["acpi"]:
                    res["acpi"] = val
            else:
                res["other"].append((name + ("/" + label if label else ""), val))
    return res


def cpu_freqs():
    mhz = []
    for cpu in sorted(p for p in os.listdir("/sys/devices/system/cpu")
                      if p.startswith("cpu") and p[3:].isdigit()):
        try:
            with open("/sys/devices/system/cpu/%s/cpufreq/scaling_cur_freq" % cpu) as f:
                mhz.append(int(f.read().strip()) / 1000.0)
        except (OSError, ValueError):
            pass
    return mhz


# ---------------------------------------------------------------- 渲染
RED, YEL, GRN, DIM, RST = "\033[31m", "\033[33m", "\033[32m", "\033[2m", "\033[0m"


def color(value, yel=70, red=85):
    if value >= red:
        return RED
    if value >= yel:
        return YEL
    return GRN


def render(prev_cpu, intel, nvidia):
    cur = read_cpu_times()
    percents = cpu_percents(prev_cpu, cur) if prev_cpu else [0.0] * len(cur)
    total_pct = sum(percents) / len(percents) if percents else 0.0
    mem_used, mem_total, swap_used, swap_total = read_meminfo()
    mem_pct = 100.0 * mem_used / mem_total if mem_total else 0
    temps = read_temps()
    freqs = cpu_freqs()
    load = os.getloadavg()
    try:
        with open("/proc/uptime") as f:
            up = float(f.read().split()[0])
    except OSError:
        up = 0
    up_s = "%dh%02dm" % (int(up // 3600), int(up % 3600 // 60))

    L = []
    L.append(" hasee 状态  %s   运行 %s   负载 %.2f %.2f %.2f"
             % (time.strftime("%H:%M:%S"), up_s, load[0], load[1], load[2]))
    L.append("─" * 78)

    freq_txt = ""
    if freqs:
        freq_txt = "  %.2f GHz（当前最高）" % (max(freqs) / 1000.0)
    L.append(" CPU  %s  %d 核  总占用 %s%5.1f%%%s%s"
             % (CPU_MODEL or "CPU", len(percents), color(total_pct),
                total_pct, RST, freq_txt))
    per_line = []
    for i, p in enumerate(percents):
        per_line.append("c%d %s%3.0f%%%s" % (i, color(p, 80, 95), p, RST))
    for chunk in [per_line[i:i + 4] for i in range(0, len(per_line), 4)]:
        L.append("      " + "   ".join(chunk))

    L.append(" MEM  已用 %s%5.1f%%%s  %.1f / %.1f GiB   交换 %.1f / %.1f GiB"
             % (color(mem_pct, 80, 92), mem_pct, RST, mem_used, mem_total,
                swap_used, swap_total))

    pkg, cores, acpi = temps["package"], temps["cores"], temps["acpi"]
    hot = pkg if pkg is not None else (max(cores) if cores else None)
    temp_txt = " 封装 %s%.0f°C%s" % (color(hot or 0, 78, 90), hot or 0, RST) if hot else " 封装 n/a"
    if cores:
        temp_txt += "   核心 " + "/".join("%.0f" % c for c in cores)
        temp_txt += "   最高 %s%.0f°C%s" % (color(max(cores), 78, 90), max(cores), RST)
    if acpi is not None:
        temp_txt += "   ACPI %.0f°C" % acpi
    for name, val in temps["other"][:2]:
        temp_txt += "   %s %.0f°C" % (name, val)
    L.append(" TEMP" + temp_txt)

    if intel:
        eng = intel["engines"]
        render_pct = eng.get("RCS")
        video_pct = eng.get("VCS")
        gpu_line = " GPU  Intel  %s%.0f MHz%s  RC6 %.0f%%" % (DIM, intel["freq"], RST, intel["rc6"])
        if render_pct is not None:
            gpu_line += "   渲染 %s%.0f%%%s" % (color(render_pct), render_pct, RST)
        if video_pct is not None:
            gpu_line += "   视频编码 %s%.0f%%%s" % (color(video_pct), video_pct, RST)
        gpu_line += "   封装功耗 %.1fW" % intel["pkg"]
        L.append(gpu_line)
    else:
        L.append(" GPU  Intel  采样中 ...")

    if nvidia:
        L.append("      NVIDIA  %s利用率 %.0f%%%s  温度 %s%.0f°C%s  显存 %.0f/%.0f MB"
                 % (color(nvidia["util"]), nvidia["util"], RST,
                    color(nvidia["temp"], 75, 88), nvidia["temp"], RST,
                    nvidia["mem_used"], nvidia["mem_total"]))
    else:
        L.append("      NVIDIA  未就绪（无独显或驱动无响应）")

    L.append("─" * 78)
    L.append(DIM + " 按 q 退出" + RST)
    return "\n".join(L), cur


def main():
    once = "--once" in sys.argv or not sys.stdout.isatty()
    intel = IntelGpu()
    intel.start()
    nvidia = NvidiaGpu()
    nvidia.start()

    prev = read_cpu_times()
    time.sleep(0.25)   # 给后台线程一点时间出第一个样本

    if once:
        time.sleep(1.2)
        frame, _ = render(prev, intel.snapshot(), nvidia.snapshot())
        print(frame)
        return 0

    def on_exit(signum, _frame):
        sys.stdout.write("\033[?25h\033[0m\n")
        sys.exit(0)

    signal.signal(signal.SIGINT, on_exit)
    signal.signal(signal.SIGTERM, on_exit)

    sys.stdout.write("\033[?25l")
    start = time.time()
    while True:
        frame, prev = render(prev, intel.snapshot(), nvidia.snapshot())
        sys.stdout.write("\033[H" + frame + "\033[J")
        sys.stdout.flush()

        deadline = time.time() + REFRESH
        while time.time() < deadline:
            if select.select([sys.stdin], [], [], 0.05)[0]:
                ch = sys.stdin.read(1)
                if ch in ("q", "Q", "\x03"):
                    sys.stdout.write("\033[?25h\033[0m\n")
                    return 0


if __name__ == "__main__":
    sys.exit(main())
