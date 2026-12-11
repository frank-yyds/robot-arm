#!/usr/bin/env python3
"""底层串口探针：向地址 0-8 发版本查询，打印原始回包。

用途：判断传感器是否回话、回在哪个地址（S2015 出厂模组号 2 → 地址 3）。
必须在 paxkit 的 venv 里跑（用到它的 codec）：

    ~/third_party/paxini-toolkit/.venv/bin/python probe_serial.py [端口]

端口不给时自动找 /dev/cu.usbmodem*。
"""
from __future__ import annotations

import glob
import sys
import time

import serial

from paxkit.device import codec

BAUD = 921600


def find_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        sys.exit("no /dev/cu.usbmodem* port found; plug the receiver in")
    return ports[0]


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    ser = serial.Serial(port, BAUD, timeout=0.05, write_timeout=1.0)
    print(f"open {ser.name} @ {BAUD}")
    try:
        for sid in range(9):
            ser.reset_input_buffer()
            cmd = codec.usb_get_version(sid)
            ser.write(cmd)
            ser.flush()
            time.sleep(0.12)
            data = ser.read(256)
            tail = data[:40].hex()
            print(f"{sid} sent {cmd.hex()} recv {len(data):3d} {tail}")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
