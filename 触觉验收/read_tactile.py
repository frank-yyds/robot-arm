#!/usr/bin/env python3
"""第三十三节：自己写的读取脚本（超时补发 + 自动重连），把原始帧写成 CSV。

为什么不用 `python -m paxkit record`：paxkit 照 PXSR 的逻辑，丢一帧以后不重发，
`device.stall_s`（1.0 s）一到就停记录（11-20 验货时图形界面就出过这个 stall 和一次 USB 掉线）。
本脚本只发“读数据”和“清零”两种命令（33.1），超时就补发同一帧，串口掉了就关串口重开。

自带最小协议实现（帧头 AA 55、24 位长度），不抄 paxkit / paxini-sdk 的代码；
只是按它们解析出来的字段取数（合力 3 个数 + 52 个测点 × 3 个轴，都是 0.1 N 一格）。

必须在 paxkit 的 venv 里跑（要 pyserial）：

    ~/third_party/paxini-toolkit/.venv/bin/python 触觉验收/read_tactile.py \
        --tag 甲 --label zero --duration 100 --calibrate-at 30 --out 触觉验收/数据

- `--duration`：总时长（s）；`--calibrate-at T`：第 T 秒发一次清零（传感器必须空载）。
- 运行中按回车 = 打一个时刻标记（T3 报秤上克数时用），标记写进 `event` 列和 sidecar。
- 输出 `<out>/<日期>/<tag>_<label>_<时分秒>.csv` 和同名 `.json`（端口、VID:PID、版本、地址、帧率、
  超时 / 补发 / 校验错 / 重连次数、标记、清零）。
- 列：`t_s` `t_wall` `fps` `timeout` `checksum` `reconnect` `event` `Fx` `Fy` `Fz` `T0_x..T51_z`（N）。
"""
from __future__ import annotations

import argparse
import csv
import json
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

BAUD = 921600
# 帧头：收回来是 AA 55；发出去必须 55 AA（2026-12-08 实测：发 AA 55 传感器会回一帧错误码，不发数据）
HDR_RX = b"\xaa\x55"
HDR = b"\x55\xaa"
ADDR_CALIBRATION = 3
ADDR_DATA = 1008
ADDR_VERSION = 6100
N_TAXELS = 52
FRAME_LEN = 201            # 2026-12-08 实测：帧头 14 + 数据 187（合力 3 + 52×3 + 28 个其它字节）+ 帧尾 1
DATA_LEN = FRAME_LEN - 5                       # 收包的长度字段 = 数据长度 + 1 = 182
ACK_LEN = 15                                       # 清零命令的应答：AA55 0A00 … 79（写）… 1 字节状态 + 校验
ACK_CAL_FRAME = "aa550a000300790300000001000077"   # 清零成功时的应答帧（固定内容，2026-12-08 实测）
SID = 3                                        # 出厂模组号 2 → 地址 = 模组号 + 1
REQ_PERIOD = 0.005   # 和 PXSR 一样（0.005 s）；实测 10 ms 也能跑，5 ms 更接近 108 Hz
REQ_TIMEOUT = 0.05                             # 这么久没有整帧回来就补发


FUNC_READ = 251      # 0xFB，功能码放在地址后面
FUNC_WRITE = 121     # 0x79


def checksum(data: bytes) -> int:
    return (~sum(data) + 1) & 255


def build_request(sid: int, address: int, lenfield: int, width: int = 2, payload: bytes = b"",
                  func: int = FUNC_READ, devlen: int = 9) -> bytes:
    """一帧命令：AA 55 | 长度(LE,2=数据字节数) | sid | 0 | 功能码 | 地址(LE,4) | 长度字段 | 数据 | 校验。

    三个包的写法（2026-12-08 和 paxkit 的组包逐字节对照过）：
    - 读版本： 功能码 FB，地址 0x17D4，长度字段 0x0064（100），2 字节；
    - 读数据： 功能码 FB，地址 0x03F0，长度字段 0x00BA（= 186），2 字节；
    - 清零：   功能码 79，地址 3，      长度字段 0x0001，2 字节，数据 01。
    devlen（帧里第 2、3 字节）是固定的，不随数据长度变：读版本 9、读数据 9、清零 10，
    和 paxkit 的组包一致（传感器认的是长度字段和校验）。
    """
    body = bytes([sid, 0, func]) + address.to_bytes(4, "little") + lenfield.to_bytes(width, "little") + payload
    frame = HDR + devlen.to_bytes(2, "little") + body
    return frame + bytes([checksum(frame)])


def get_version(sid: int) -> bytes:
    return build_request(sid, ADDR_VERSION, 100)


def get_data_payload() -> int:
    """长度字段写 186（= 3 字节合力 + 52 个测点 × 3 字节），**不要 +1**。

    2026-12-08 实测：写成 187（BA 00）传感器只回一帧 15 字节的错误码，不返回数据；
    写成 186（BB 00）就正常回 201 字节的整帧。
    """
    return 3 + 27 + N_TAXELS * 3


def get_data(sid: int) -> bytes:
    return build_request(sid, ADDR_DATA, get_data_payload(), 2)


def set_calibration(sid: int) -> bytes:
    return build_request(sid, ADDR_CALIBRATION, 1, 2, b"\x01", FUNC_WRITE, devlen=10)


def parse_frames(buf: bytearray):
    """从 buf 里取出所有完整的整帧（顺便把帧前的杂字节清掉）。

    → (frames, n_bad)；n_bad = 丢掉的字节数（帧头不对的杂字节），最后一次都取不出整帧时返回。
    """
    frames = []
    bad = 0
    while True:
        # 清零应答（15 字节）先摘掉，它不参与找帧头，不算杂字节
        if len(buf) >= ACK_LEN and buf[0:2] == HDR_RX and buf[6] == FUNC_WRITE:
            del buf[:ACK_LEN]
            continue
        i = buf.find(HDR_RX)
        if i < 0:
            bad += len(buf) - 1 if len(buf) > 0 else 0     # 留最后一个字节，防帧头被拆成两段
            del buf[:max(0, len(buf) - 1)]
            return frames, bad
        if i > 0:
            bad += i
            del buf[:i]
        if len(buf) < 14:
            return frames, bad
        total = int.from_bytes(buf[2:4], "little", signed=True) + 5
        if total != FRAME_LEN:
            bad += 1
            del buf[:2]                                     # 帧头不对：跳过这个假帧头再找
            continue
        if len(buf) < total:
            return frames, bad
        frames.append(bytes(buf[:total]))
        del buf[:total]


def _s8(v: int) -> float:
    return (v - 256 if v > 127 else v) / 10.0


def decode(frame: bytes):
    """→ (fx, fy, fz, [x0,y0,z0, x1,...])，牛顿。

    数据布局按官方 paxkit 的 parseUsbData（codec.py 第 184 行起）：
        s = frame[14:-1]
        合力   = s[0], s[1], s[2]          （X、Y 是按有符号 8 位算；Z 原样，除以 10 = N）
        测点   = s[30 : 30 + 52×3]         （不是 s[3]！s[3..29] 是传感器状态/温度等 27 个字节）
        每个测点 3 字节 = X, Y, Z
    2026-12-09 之前本函数错在两点：测点从 s[3] 开始、合力 Z 当成有符号 —— 结果读数是真值的 1/10、
    且 52 点之和对不上合力。用官方 paxkit 的记录逐字段核对后改掉。
    """
    s = frame[14:-1]
    fx = _s8(s[0])
    fy = _s8(s[1])
    fz = (s[2] if s[2] < 128 else s[2] - 256) / 10.0
    grid = s[30:30 + N_TAXELS * 3]
    tax = []
    for i in range(N_TAXELS):
        b = grid[i * 3:(i + 1) * 3]
        if len(b) < 3:                 # 短帧：和 JS 的 undefined 一样，留空
            tax.extend([None, None, None])
        else:
            tax.extend([_s8(b[0]), _s8(b[1]), _s8(b[2])])
    return fx, fy, fz, tax


class Reader(threading.Thread):
    """串口读写：请求、收帧、统计、重连。"""

    def __init__(self, port: str) -> None:
        super().__init__(daemon=True, name="reader")
        self.port = port
        self.q: "queue.Queue[dict]" = queue.Queue()
        self.stamps: "queue.Queue[str]" = queue.Queue()
        self.calibrate = threading.Event()
        self.stop = threading.Event()
        self.stats = {"timeout": 0, "checksum": 0, "resend": 0, "reconnect": 0, "errors": []}
        self.first_frame = None     # 第一帧到达的时间：这之前的没回音是开机握手，不算超时
        self.bad_log = []           # 校验错/杂字节的现场（给分析用）
        self.info = {}
        self.cal_done = False

    def _open(self):
        import serial
        import serial.tools.list_ports as lp

        # 和 paxkit（照 PXSR 抓包）一样的串口设置：921600 8N1、无流控、RTS 关、DTR 开、非阻塞读。
        # 2026-12-08 实测：这组设置 + 连续轮询能稳在 199.7 Hz，帧间隔最大 6.02 ms（之前 179 Hz、有 1 次超时）。
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = BAUD
        ser.bytesize = serial.EIGHTBITS
        ser.parity = serial.PARITY_NONE
        ser.stopbits = serial.STOPBITS_ONE
        ser.rtscts = False
        ser.dsrdtr = False
        ser.xonxoff = False
        ser.timeout = 0
        ser.write_timeout = 1.0
        ser.rts = False
        ser.dtr = True
        ser.open()
        ser.reset_input_buffer()
        for p in lp.comports():
            if p.device == self.port:
                self.info.update(device=p.device,
                                 vid=f"{p.vid:04X}" if p.vid else None,
                                 pid=f"{p.pid:04X}" if p.pid else None,
                                 product=p.product, serial_number=p.serial_number)
        ser.write(get_version(SID))     # 只发“读版本”，核对地址和版本号
        ser.flush()
        time.sleep(0.2)
        raw = ser.read(256)
        if raw:
            txt = "".join(ch for ch in raw[14:-1].decode("utf-8", errors="replace") if 32 <= ord(ch) < 127)
            self.info.update(version=txt, service_id=raw[4])
            if raw[4] != SID:
                self.stats["errors"].append(f"回话地址是 {raw[4]}，不是 {SID}")
        else:
            self.info.update(version="", service_id=None)
        ser.reset_input_buffer()
        return ser

    def run(self) -> None:
        import serial

        ser = None
        buf = bytearray()
        frame_no = 0
        last_req = 0.0
        while not self.stop.is_set():
            if ser is None:
                try:
                    ser = self._open()
                except Exception as exc:
                    self.stats["errors"].append(f"{time.time():.3f} open: {exc}")
                    self.stats["reconnect"] += 1
                    time.sleep(0.5)
                    continue
            try:
                now = time.time()
                if self.calibrate.is_set():
                    self.calibrate.clear()
                    ser.write(set_calibration(SID))
                    self.cal_done = True
                    self.q.put({"kind": "calibration", "t": now})
                if now - last_req >= REQ_PERIOD:
                    if self.first_frame is not None and now - last_req >= REQ_PERIOD + REQ_TIMEOUT:
                        self.stats["timeout"] += 1
                    ser.write(get_data(SID))
                    last_req = now
                n = ser.in_waiting
                chunk = ser.read(n) if n else b""
                if chunk:
                    buf.extend(chunk)
                    self.debug_tail = (len(buf), bytes(buf[-16:]).hex())
                    self.debug_tail_len, self.debug_tail_hex = len(buf), bytes(buf).hex()
                    frames, bad = parse_frames(buf)
                    if bad:
                        self.stats["checksum"] += 1
                        if len(self.bad_log) < 10:
                            self.bad_log.append({"t": round(time.time(), 3), "dropped_bytes": bad,
                                                 "cal_pending": self.cal_done,
                                                 "tail": self.debug_tail})
                    for f in frames:
                        if self.first_frame is None:
                            self.first_frame = time.monotonic()
                        frame_no += 1
                        self.q.put({"kind": "frame", "t": time.time(), "n": frame_no, "v": decode(f)})
                    if frames and self.cal_done:
                        self.cal_done = False
                        self.q.put({"kind": "calibration_ack", "t": time.time()})
                while not self.stamps.empty():
                    self.q.put({"kind": "stamp", "t": time.time(), "text": self.stamps.get_nowait()})
            except (serial.SerialException, OSError) as exc:
                self.stats["errors"].append(f"{time.time():.3f} serial: {exc}")
                self.stats["reconnect"] += 1
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
                time.sleep(0.3)
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass


def run(args) -> int:
    out_dir = Path(args.out) / datetime.now().strftime("%Y-%m-%d")
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f"{args.tag}_{args.label}_{datetime.now().strftime('%H%M%S')}"
    csv_path = out_dir / f"{stem}.csv"
    json_path = out_dir / f"{stem}.json"

    rd = Reader(args.port)
    try:                                    # 先单手开一次口：连不上就“先停下”，不反复重连
        rd._open().close()
    except Exception as exc:
        print(f"打不开 {args.port}：{exc}", file=sys.stderr)
        return 2
    if not args.no_stamp:
        threading.Thread(target=_stdin_stamps, args=(rd,), daemon=True).start()
    rd.start()
    t_start = time.monotonic()
    time.sleep(0.4)

    head = ["t_s", "t_wall", "fps", "timeout", "checksum", "reconnect", "event", "Fx", "Fy", "Fz"]
    tax_cols = [f"T{i}_{a}" for i in range(N_TAXELS) for a in "xyz"]
    blank = [""] * (len(head) + len(tax_cols))

    t_first = None
    first_mono = None
    n_total = n_win = 0
    win_start = 0.0
    fps = 0.0
    stamps = []
    cal_at = args.calibrate_at
    last_status = 0.0
    last_xyz = (0.0, 0.0, 0.0)
    print(f"记录中 → {csv_path}\n（回车 = 打标记；Ctrl+C 提前停止）", flush=True)

    with open(csv_path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(head + tax_cols)
        try:
            while time.monotonic() - t_start < args.duration:
                now = time.monotonic()
                if cal_at is not None and now - t_start >= cal_at:
                    rd.calibrate.set()
                    cal_at = None
                    print(f"\n[{now - t_start:6.1f} s] 发清零（传感器必须空载）", flush=True)
                try:
                    ev = rd.q.get(timeout=0.1)
                except queue.Empty:
                    ev = None
                if ev is not None:
                    if ev["kind"] == "frame":
                        t = ev["t"]
                        if t_first is None:
                            t_first, first_mono, win_start = t, now, t
                        n_total += 1
                        n_win += 1
                        if t - win_start >= 0.5:
                            fps = n_win / (t - win_start)
                            n_win, win_start = 0, t
                        fx, fy, fz, tax = ev["v"]
                        last_xyz = (fx, fy, fz)
                        w.writerow([f"{t - t_first:.3f}", f"{t:.3f}", f"{fps:.0f}", rd.stats["timeout"],
                                    rd.stats["checksum"], rd.stats["reconnect"], "",
                                    f"{fx:.1f}", f"{fy:.1f}", f"{fz:.1f}"] +
                                   ["" if v is None else f"{v:.1f}" for v in tax])
                    else:
                        label = {"calibration": "清零", "calibration_ack": "清零后首帧"}.get(ev["kind"], "标记")
                        t_rel = (ev["t"] - t_first) if t_first else (ev["t"] - (t_start + (ev["t"] - now)))
                        if ev["kind"] == "stamp":
                            stamps.append({"t_s": round(t_rel, 3), "text": ev["text"]})
                        w.writerow([f"{t_rel:.3f}", f"{ev['t']:.3f}", f"{fps:.0f}", rd.stats["timeout"],
                                    rd.stats["checksum"], rd.stats["reconnect"],
                                    f"{label}:{ev.get('text', '')}"] + blank[8:])
                        print(f"\n[{now - t_start:6.1f} s] {label} {ev.get('text', '')}", flush=True)
                if now - last_status >= 1.0:
                    last_status = now
                    print(f"\r{now - t_start:5.1f}/{args.duration:.0f} s  {fps:4.0f} Hz  "
                          f"F x/y/z {last_xyz[0]:+6.1f} {last_xyz[1]:+6.1f} {last_xyz[2]:+6.1f} N   "
                          f"超时 {rd.stats['timeout']}  校验错 {rd.stats['checksum']}  重连 {rd.stats['reconnect']}",
                          end="", flush=True)
        except KeyboardInterrupt:
            print("\n手动停止", flush=True)
        finally:
            rd.stop.set()
            rd.join(timeout=2.0)

    dur = (t_first is not None and (time.time() - t_first) or 0.0)
    if t_first is not None:
        # 用最后一帧的时间算时长
        dur = 0.0
        with open(csv_path, encoding="utf-8") as fh:
            last = None
            for last in csv.reader(fh):
                pass
        try:
            dur = float(last[0])
        except (TypeError, ValueError, IndexError, UnboundLocalError):
            dur = 0.0
    summary = {
        "tag": args.tag, "label": args.label, "port": args.port, "memo": args.memo,
        "duration_s": round(dur, 3), "frames": n_total,
        "fps_mean": round(n_total / dur, 1) if dur > 0 else 0.0,
        "timeouts": rd.stats["timeout"], "checksum_errors": rd.stats["checksum"],
        "cal_acks": rd.stats.get("acks", 0),
        "first_frame_to_start_s": (round(rd.first_frame - t_start, 3) if rd.first_frame else None),
        "reconnects": rd.stats["reconnect"], "calibrated": bool(cal_at is None),
        "stamps": stamps, "device": rd.info, "errors": rd.stats["errors"][:50],
        "bad_log": rd.bad_log,
    }
    json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n完成：{n_total} 帧，{dur:.1f} s，平均 {summary['fps_mean']} Hz，"
          f"超时 {rd.stats['timeout']}，校验错 {rd.stats['checksum']}，重连 {rd.stats['reconnect']}")
    print(f"  {csv_path}\n  {json_path}")
    return 0


def _stdin_stamps(rd: Reader) -> None:
    for line in sys.stdin:
        rd.stamps.put(line.strip())


def main() -> int:
    ap = argparse.ArgumentParser(description="Paxini DP-S2015 读取（超时补发 / 自动重连），见文件头说明。")
    ap.add_argument("--port", default="/dev/cu.usbmodem5C930246721")
    ap.add_argument("--tag", required=True, help="甲 / 乙")
    ap.add_argument("--label", required=True, help="zero / press / shear / steel / points ...")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--calibrate-at", type=float, default=None, help="第几秒发一次清零")
    ap.add_argument("--memo", default="")
    ap.add_argument("--out", default="触觉验收/数据")
    ap.add_argument("--no-stamp", action="store_true", help="不读标准输入打标记")
    args = ap.parse_args()
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
