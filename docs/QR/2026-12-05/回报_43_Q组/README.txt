回报_2026-12-05_43_Q组.md · RBQ2 分片
共 2 张，批次 69CFC40A，PPMd8 order=16（PG），Base44 载荷
原始文件 4303 字节；压缩后 2190 字节

1) 逐张扫描，每行形如 RBQ2:01/02:69CFC40A:PG:...
   头部固定 23 个字符，载荷里会有冒号和斜杠，不能按冒号切。
2) 把扫到的所有行存成 chunks.txt（每行一条）。
3) 解码：python3 QR/extract_rbq2.py chunks.txt --name 回报_2026-12-05_43_Q组.md
   需要 pyppmd；仓库 QR/vendor 已内置。

all.png = 2 张排一起；print_A4.pdf = 每页一张，可直接打印。

原始文件 sha256  9b1a5fa6b0326dbac61c1abb8c1837292c0c43531364deb51e7a81d466b0c1c2
压缩载荷 sha256  69cfc40a102eeff93d0d4503a1943b283d3276418e4a7e6c36e82f85c807bf7f
