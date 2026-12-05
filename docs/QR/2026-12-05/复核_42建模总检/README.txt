复核_2026-12-05_42建模总检.md · RBQ2 分片
共 2 张，批次 716B4EBA，PPMd8 order=16（PG），Base44 载荷
原始文件 4487 字节；压缩后 2252 字节

1) 逐张扫描，每行形如 RBQ2:01/02:716B4EBA:PG:...
   头部固定 23 个字符，载荷里会有冒号和斜杠，不能按冒号切。
2) 把扫到的所有行存成 chunks.txt（每行一条）。
3) 解码：python3 QR/extract_rbq2.py chunks.txt --name 复核_2026-12-05_42建模总检.md
   需要 pyppmd；仓库 QR/vendor 已内置。

all.png = 2 张排一起；print_A4.pdf = 每页一张，可直接打印。

原始文件 sha256  54eab11a7eae98da3a890df4abb06fe7370d0e2958d82a8bf0a4824d3c0db260
压缩载荷 sha256  716b4ebae46375fdaf2270b34c12f6f77e8244616790553b5e3b1b115297e585
