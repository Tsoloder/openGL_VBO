"""生成一个 NGON_n + NFACE_n 的多面体 CGNS 样例（CGNS 4.x 表示法）。

两个单元：
  cell0 = 五棱柱（2 个五边形面 + 5 个四边形侧面）
  cell1 = 立方体，与五棱柱共用面 f2
面表 12 个，其中 f2 被两个单元共用 → 边界面应为 11 个。
面里既有五边形也有四边形，用来验证任意节点数的面与“内面要被丢掉”。

数据布局（CGNS/SIDS 7.3）：
  Elements_t 的 data = [ElementType, ElementSize]
  ElementStartOffset：0 基，长度 = 元素数 + 1，最后一项 = ElementConnectivity 总长
  NFACE_n 的连通性填“面号”（1 基、可带负号表示法向相反）
"""
import sys
import numpy as np
import h5py

CHARS = lambda s: np.array([ord(c) for c in s] + [0], dtype='int8')

NODES = [
    (0.0, 0.0, 0.0),    # 0  pentagon p0
    (1.0, 0.0, 0.0),    # 1  pentagon p1
    (1.5, 0.5, 0.0),    # 2
    (0.75, 1.0, 0.0),   # 3
    (0.0, 1.0, 0.0),    # 4
    (0.0, 0.0, 1.0),    # 5  top
    (1.0, 0.0, 1.0),    # 6
    (1.5, 0.5, 1.0),    # 7
    (0.75, 1.0, 1.0),   # 8
    (0.0, 1.0, 1.0),    # 9
    (0.0, -1.0, 0.0),   # 10 cube
    (1.0, -1.0, 0.0),   # 11
    (1.0, -1.0, 1.0),   # 12
    (0.0, -1.0, 1.0),   # 13
]

# 1 基节点号
FACES = [
    [1, 2, 3, 4, 5],          # f0 pentagon bottom
    [6, 7, 8, 9, 10],         # f1 pentagon top
    [1, 2, 7, 6],             # f2 共面（五棱柱侧面 0-1 = 立方体 y=0 面）
    [2, 3, 8, 7],             # f3
    [3, 4, 9, 8],             # f4
    [4, 5, 10, 9],            # f5
    [5, 1, 6, 10],            # f6
    [11, 12, 2, 1],           # f7  z=0
    [14, 13, 7, 6],           # f8  z=1
    [11, 14, 13, 12],         # f9  y=-1
    [12, 2, 7, 13],           # f10 x=1
    [11, 1, 6, 14],           # f11 x=0
]

# 面号引用（1 基，可为负）；f2 → 面号 3
CELLS = [
    [1, 2, 3, 4, 5, 6, 7],
    [8, 9, 10, -3, 11, 12],
]


def offsets(lists):
    off = [0]
    for l in lists:
        off.append(off[-1] + len(l))
    return np.array(off, dtype=np.int32)


def flat(lists):
    out = []
    for l in lists:
        out.extend(l)
    return np.array(out, dtype=np.int32)


def main():
    if len(sys.argv) < 2:
        print('用法: make_cgns_poly.py <out.cgns>')
        return 1
    out = sys.argv[1]

    pts = np.array(NODES, dtype=np.float64)
    nface = len(FACES)
    ncell = len(CELLS)
    face_first = 1
    cell_first = face_first + nface

    with h5py.File(out, 'w') as f:
        v = f.create_group('CGNSLibraryVersion')
        v.create_dataset(' data', data=np.array([4.1], dtype=np.float64))

        b = f.create_group('Base')
        b.create_dataset(' data', data=np.array([3, 3], dtype=np.int32))

        z = b.create_group('Zone 1')
        z.create_dataset(' data', data=np.array([len(NODES), ncell, 0], dtype=np.int32))
        zt = z.create_group('ZoneType')
        zt.create_dataset(' data', data=CHARS('Unstructured'))

        gc = z.create_group('GridCoordinates')
        for ax, col in (('CoordinateX', 0), ('CoordinateY', 1), ('CoordinateZ', 2)):
            g = gc.create_group(ax)
            g.create_dataset(' data', data=pts[:, col])

        fs = z.create_group('FlowSolution')
        g = fs.create_group('Pressure')
        g.create_dataset(' data', data=pts[:, 0] + 2.0 * pts[:, 1] + 3.0 * pts[:, 2])

        ngon = z.create_group('NGON_n')
        ngon.create_dataset(' data', data=np.array([22, nface], dtype=np.int32))
        ngon.create_group('ElementStartOffset').create_dataset(' data', data=offsets(FACES))
        ngon.create_group('ElementConnectivity').create_dataset(' data', data=flat(FACES))
        ngon.create_group('ElementRange').create_dataset(
            ' data', data=np.array([face_first, face_first + nface - 1], dtype=np.int32))

        nfaceg = z.create_group('NFACE_n')
        nfaceg.create_dataset(' data', data=np.array([23, ncell], dtype=np.int32))
        nfaceg.create_group('ElementStartOffset').create_dataset(' data', data=offsets(CELLS))
        nfaceg.create_group('ElementConnectivity').create_dataset(' data', data=flat(CELLS))
        nfaceg.create_group('ElementRange').create_dataset(
            ' data', data=np.array([cell_first, cell_first + ncell - 1], dtype=np.int32))

    used = sum(1 for fi in range(nface) if sum(1 for c in CELLS if (fi + 1) in [abs(x) for x in c]) == 1)
    print('written %s  nodes=%d faces=%d cells=%d boundary_faces=%d'
          % (out, len(NODES), nface, ncell, used))
    return 0


if __name__ == '__main__':
    sys.exit(main())
