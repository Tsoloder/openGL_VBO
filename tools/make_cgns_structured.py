"""生成一个结构化 Zone 的 CGNS 样例（HDF5 容器），给读取器做验证。

布局按 CGNS/SIDS 的 HDF5 映射：
  /Base/Zone 1/ data                    VertexSize = [ni,nj,nk]（节点数，不是单元数）
        /ZoneType/ data                 "Structured"
        /GridCoordinates/CoordinateX..Z 三维数组，形状 (nk,nj,ni)，i 最快
        /FlowSolution/Pressure          节点标量，形状同坐标

--warp 0 时是轴对齐均匀格（读取器应能据此填 header 的 dim/origin/grid_cell，
切片才可用）；--warp > 0 时是弯曲网格（读取器必须不把它当均匀格）。
"""
import argparse
import numpy as np
import h5py

CHARS = lambda s: np.array([ord(c) for c in s] + [0], dtype='int8')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--ni', type=int, default=13)
    ap.add_argument('--nj', type=int, default=9)
    ap.add_argument('--nk', type=int, default=7)
    ap.add_argument('--cell', type=float, default=0.05)
    ap.add_argument('--warp', type=float, default=0.0)
    ap.add_argument('--2d', dest='two_d', action='store_true',
                    help='生成 2D 结构化 Zone（VertexSize 只有 ni,nj）')
    a = ap.parse_args()

    if a.two_d:
        ni, nj = a.ni, a.nj
        c = a.cell
        i = np.arange(ni, dtype=np.float64)[None, :]
        j = np.arange(nj, dtype=np.float64)[None, :].T
        i, j = np.broadcast_arrays(i, j)
        x = i * c
        y = j * c
        z = np.zeros_like(x)
        if a.warp != 0.0:
            w = a.warp * c
            x = x + w * np.sin(np.pi * j / (nj - 1))
            y = y + w * np.sin(np.pi * i / (ni - 1))
        p = x + 2.0 * y
        with h5py.File(a.out, 'w') as f:
            v = f.create_group('CGNSLibraryVersion')
            v.create_dataset(' data', data=np.array([4.1], dtype=np.float64))
            b = f.create_group('Base')
            b.create_dataset(' data', data=np.array([2, 2], dtype=np.int32))
            z_ = b.create_group('Zone 1')
            z_.create_dataset(' data', data=np.array([ni, nj], dtype=np.int32))
            zt = z_.create_group('ZoneType')
            zt.create_dataset(' data', data=CHARS('Structured'))
            gc = z_.create_group('GridCoordinates')
            for name, arr in (('CoordinateX', x), ('CoordinateY', y), ('CoordinateZ', z)):
                g = gc.create_group(name)
                g.create_dataset(' data', data=arr)
            fs = z_.create_group('FlowSolution')
            g = fs.create_group('Pressure')
            g.create_dataset(' data', data=p)
        print('written %s  2D VertexSize=[%d,%d] nodes=%d cells=%d'
              % (a.out, ni, nj, ni * nj, (ni - 1) * (nj - 1)))
        return

    ni, nj, nk = a.ni, a.nj, a.nk
    c = a.cell
    # i 最快变化 → 先把一维索引铺在 (k,j,i) 上再 reshape
    i = np.arange(ni, dtype=np.float64)[None, None, :]
    j = np.arange(nj, dtype=np.float64)[None, :, None]
    k = np.arange(nk, dtype=np.float64)[:, None, None]
    i, j, k = np.broadcast_arrays(i, j, k)

    x = i * c
    y = j * c
    z = k * c
    if a.warp != 0.0:
        w = a.warp * c
        sx = np.sin(np.pi * j / (nj - 1)) * np.sin(np.pi * k / (nk - 1))
        sy = np.sin(np.pi * i / (ni - 1)) * np.sin(np.pi * k / (nk - 1))
        sz = np.sin(np.pi * i / (ni - 1)) * np.sin(np.pi * j / (nj - 1))
        x = x + w * sx
        y = y + w * sy
        z = z + w * sz
    p = x + 2.0 * y + 3.0 * z

    with h5py.File(a.out, 'w') as f:
        v = f.create_group('CGNSLibraryVersion')
        v.create_dataset(' data', data=np.array([4.1], dtype=np.float64))

        b = f.create_group('Base')
        b.create_dataset(' data', data=np.array([3, 3], dtype=np.int32))

        z_ = b.create_group('Zone 1')
        z_.create_dataset(' data', data=np.array([ni, nj, nk], dtype=np.int32))
        zt = z_.create_group('ZoneType')
        zt.create_dataset(' data', data=CHARS('Structured'))

        gc = z_.create_group('GridCoordinates')
        for name, arr in (('CoordinateX', x), ('CoordinateY', y), ('CoordinateZ', z)):
            g = gc.create_group(name)
            g.create_dataset(' data', data=arr)

        fs = z_.create_group('FlowSolution')
        g = fs.create_group('Pressure')
        g.create_dataset(' data', data=p)

    print('written %s  VertexSize=[%d,%d,%d] cell=%g warp=%g  nodes=%d cells=%d'
          % (a.out, ni, nj, nk, c, a.warp, ni * nj * nk, (ni - 1) * (nj - 1) * (nk - 1)))


if __name__ == '__main__':
    main()
