回报_2026-12-05_42_R组_P32.md · RBQ2 分片
共 2 张，批次 E2136A46，PPMd8 order=16（PG），Base44 载荷
原始文件 5657 字节；压缩后 2574 字节

1) 逐张扫描，每行形如 RBQ2:01/02:E2136A46:PG:...
   头部固定 23 个字符，载荷里会有冒号和斜杠，不能按冒号切。
2) 把扫到的所有行存成 chunks.txt（每行一条）。
3) 解码：python3 QR/extract_rbq2.py chunks.txt --name 回报_2026-12-05_42_R组_P32.md
   需要 pyppmd；仓库 QR/vendor 已内置。

all.png = 2 张排一起；print_A4.pdf = 每页一张，可直接打印。

原始文件 sha256  041360688808cdfa6e0afd8b818ab36c0403bd9511e444bfb59fe0e80bf8a2ed
压缩载荷 sha256  e2136a46ab9c1e0ee2081d4cac27d34b4f2d4c349eeeb7878a731a52d5003b68
