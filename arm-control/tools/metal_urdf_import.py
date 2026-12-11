#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""41.2 第 6 条：把 PC 给的 `gluon_2l6_metal.urdf` 收进 `urdf/`，改成程序内部的名字。

PC 那份是 ROS 风格：根 link `base_link`、关节 `joint1..joint6`、法兰关节 `joint6-flange`、
法兰 link `flange`。本程序（和旧 urdf/gluon_2l6_4l3.urdf）用的是
`base` / `J1..J6` / 法兰关节 `flange` / 法兰 link `flange_link`。
这个脚本只改名字（link 的 name、joint 的 name、parent/child 引用的 link），
几何、坐标、限位、惯性一律不动；文件头加一行导入记录（原文件 sha256）。

用法：
    cd arm-control && python3 tools/metal_urdf_import.py <gluon_2l6_metal.urdf>
"""
from __future__ import annotations

import hashlib
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEST = ROOT / "urdf" / "gluon_2l6_metal.urdf"
JOINT_RENAME = {f"joint{i}": f"J{i}" for i in range(1, 7)}
JOINT_RENAME["joint6-flange"] = "flange"          # PC 那份里的法兰固定关节
LINK_RENAME = {"base_link": "base", "flange": "flange_link"}


def convert(src: Path, dest: Path = DEST) -> dict:
    raw = src.read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    text = raw.decode("utf-8")
    counts = {"joints": 0, "links": 0, "refs": 0}

    def jname(m):                       # <joint name="jointN"
        counts["joints"] += 1
        return f'{m.group(1)}{JOINT_RENAME[m.group(2)]}"'

    def lname(m):                       # <link name="base_link" / <link name="flange"
        counts["links"] += 1
        return f'{m.group(1)}{LINK_RENAME[m.group(2)]}"'

    def ref(m):                         # <parent link="..." / <child link="..."
        counts["refs"] += 1
        return f'{m.group(1)}{LINK_RENAME[m.group(2)]}"'

    text = re.sub(r'(<joint\s+name=")(joint[1-6]|joint6-flange)"', jname, text)
    text = re.sub(r'(<link\s+name=")(base_link|flange)"', lname, text)
    text = re.sub(r'(<(?:parent|child)\s+link=")(base_link|flange)"', ref, text)
    comment = (
        f"  <!-- 导入：tools/metal_urdf_import.py，原文件 sha256 {sha}。"
        f"只把 base_link→base、joint1..6→J1..J6、joint6-flange→flange、flange→flange_link，"
        f"几何不变。 -->\n")
    m = re.search(r"<robot\b[^>]*>\n", text)
    if not m:
        raise SystemExit("✗ 找不到 <robot> 开头")
    text = text[:m.end()] + comment + text[m.end():]
    dest.parent.mkdir(parents=True, exist_ok=True)
    dest.write_text(text, encoding="utf-8")
    return {"src": str(src), "dest": str(dest), "src_sha256": sha, **counts}


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) != 1:
        print("用法：python3 tools/metal_urdf_import.py <gluon_2l6_metal.urdf>")
        return 2
    src = Path(argv[0])
    if not src.exists():
        print(f"✗ 找不到 {src}")
        return 2
    r = convert(src)
    print(f"导入 {src} → {r['dest']}")
    print(f"  原文件 sha256 {r['src_sha256']}")
    print(f"  改名：关节 {r['joints']} 个、link {r['links']} 个、parent/child 引用 {r['refs']} 处")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
