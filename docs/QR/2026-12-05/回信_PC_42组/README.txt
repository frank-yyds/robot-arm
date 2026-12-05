回信_PC_2026-12-05_42组.md · RBQ2 分片
共 2 张，批次 4FE4D1C3，PPMd8 order=16（PG），Base44 载荷
原始文件 6804 字节；压缩后 3119 字节

1) 逐张扫描，每行形如 RBQ2:01/02:4FE4D1C3:PG:...
   头部固定 23 个字符，载荷里会有冒号和斜杠，不能按冒号切。
2) 把扫到的所有行存成 chunks.txt（每行一条）。
3) 解码：python3 QR/extract_rbq2.py chunks.txt --name 回信_PC_2026-12-05_42组.md
   需要 pyppmd；仓库 QR/vendor 已内置。

all.png = 2 张排一起；print_A4.pdf = 每页一张，可直接打印。

原始文件 sha256  88561dc808e00e98113486ec9fce3d2021fcaf18d9ccb962aa2d45b699555640
压缩载荷 sha256  4fe4d1c308d0f2b9da6ad4ad46c0f4a9fb758bcb2079783bf6c0ad6d4a6fd632
