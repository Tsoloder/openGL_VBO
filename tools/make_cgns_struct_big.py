"""流式生成大尺寸结构化 CGNS（HDF5 容器），用于亿级网格的压力测试。

与 make_cgns_structured.py 的区别：坐标与场按 k 分层写入 dataset，内存占用
只跟单层尺寸有关，不随总节点数增长。1 亿节点也只需要几十 MB 峰值。

布局与 make_cgns_structured.py 一致（读取器认同一套路径）：
  /Base/Zone 1/ data                     VertexSize = [ni, nj, nk]
        /GridCoordinates/CoordinateX..Z  形状 (nk, nj, ni)
        /FlowSolution/Pressure
"""
import argparse
import numpy as np
import h5py

CHARS = lambda s: np.array([ord(c) for c in s] + [0], dtype='int8')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--ni', type=int, default=465)
    ap.add_argument('--nj', type=int, default=465)
    ap.add_argument('--nk', type=int, default=465)
    ap.add_argument('--cell', type=float, default=1.0)
    ap.add_argument('--warp', type=float, default=0.0)
    ap.add_argument('--layer', type=int, default=8, help='每次写入的 k 层数')
    a = ap.parse_args()

    ni, nj, nk = a.ni, a.nj, a.nk
    c = a.cell
    nodes = ni * nj * nk
    cells = (ni - 1) * (nj - 1) * (nk - 1)
    print('nodes=%d cells=%d  (%.2f GB 坐标, f64)' % (nodes, cells, nodes * 3 * 8 / 1e9))

    xi = np.arange(ni, dtype=np.float64) * c
    yj = np.arange(nj, dtype=np.float64) * c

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
        dsx = gc.create_group('CoordinateX').create_dataset(' data', shape=(nk, nj, ni), dtype=np.float64)
        dsy = gc.create_group('CoordinateY').create_dataset(' data', shape=(nk, nj, ni), dtype=np.float64)
        dsz = gc.create_group('CoordinateZ').create_dataset(' data', shape=(nk, nj, ni), dtype=np.float64)
        dsp = z_.create_group('FlowSolution').create_group('Pressure').create_dataset(
            ' data', shape=(nk, nj, ni), dtype=np.float64)

        lay = max(1, a.layer)
        for k0 in range(0, nk, lay):
            k1 = min(nk, k0 + lay)
            kk = np.arange(k0, k1, dtype=np.float64) * c
            shape = (k1 - k0, nj, ni)
            X = np.broadcast_to(xi[None, None, :], shape)
            Y = np.broadcast_to(yj[None, :, None], shape)
            Z = np.broadcast_to(kk[:, None, None], shape)
            if a.warp != 0.0:
                w = a.warp * c
                sx = np.sin(np.pi * Y / (nj * c if nj > 1 else 1.0)) * np.sin(np.pi * Z / (nk * c if nk > 1 else 1.0))
                X = X + w * sx
            dsx[k0:k1] = X
            dsy[k0:k1] = Y
            dsz[k0:k1] = Z
            dsp[k0:k1] = X + 2.0 * Y + 3.0 * Z
            del X, Y, Z

    print('written %s' % a.out)


if __name__ == '__main__':
    main()
