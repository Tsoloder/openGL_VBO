"""流式生成大尺寸非结构 CGNS（HDF5），TETRA_4 体单元 + TRI_3 边界面段。

用途：测非结构亿级规模下的读取与显示通路。立方体域按六面体切 6 个四面体
（Kuhn 分解），相邻格的内部面天然一致；边界面单独写成 TRI_3 段，这样读取器
不必靠 derive_boundary 去扫全部单元面（那条路在亿级上内存必爆）。

布局：
  /Base/Zone 1/ data                    [nNodes, nCells, nBnd]
        /ZoneType/ data                 "Unstructured"
        /GridCoordinates/CoordinateX..Z
        /TetraElements/ Elements_t      [10, 0]   (TETRA_4)
                     / ElementConnectivity / ElementRange
        /BndTri/ Elements_t             [5, 0]    (TRI_3)
              / ElementConnectivity / ElementRange
"""
import argparse
import numpy as np
import h5py

CHARS = lambda s: np.array([ord(c) for c in s] + [0], dtype='int8')
TETRA_4 = 10
TRI_3 = 5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--n', type=int, default=128, help='每方向六面体格数')
    ap.add_argument('--cell', type=float, default=1.0)
    ap.add_argument('--layer', type=int, default=8)
    a = ap.parse_args()

    N = a.n
    c = a.cell
    np1 = N + 1
    nodes = np1 * np1 * np1
    cells = N * N * N * 6
    bnd = 6 * N * N * 2
    print('nodes=%d tets=%d bnd_tri=%d  conn=%.2f GB'
          % (nodes, cells, bnd, cells * 4 * 4 / 1e9))

    def nid(i, j, k):
        return (k * np1 + j) * np1 + i + 1        # CGNS 1 基

    with h5py.File(a.out, 'w') as f:
        v = f.create_group('CGNSLibraryVersion')
        v.create_dataset(' data', data=np.array([4.1], dtype=np.float64))
        b = f.create_group('Base')
        b.create_dataset(' data', data=np.array([3, 3], dtype=np.int32))
        z_ = b.create_group('Zone 1')
        z_.create_dataset(' data', data=np.array([nodes, cells, bnd], dtype=np.int32))
        zt = z_.create_group('ZoneType')
        zt.create_dataset(' data', data=CHARS('Unstructured'))

        gc = z_.create_group('GridCoordinates')
        lay = max(1, a.layer)
        for name, axis in (('CoordinateX', 0), ('CoordinateY', 1), ('CoordinateZ', 2)):
            ds = gc.create_group(name).create_dataset(' data', shape=(nodes,), dtype=np.float64)
            base = np.arange(np1, dtype=np.float64) * c
            for k0 in range(0, np1, lay):
                k1 = min(np1, k0 + lay)
                cnt = (k1 - k0) * np1 * np1
                g = np.empty(cnt, dtype=np.float64)
                step = np1 * np1
                for kk in range(k0, k1):
                    off = (kk - k0) * step
                    if axis == 0:
                        g[off:off + step] = np.tile(base, np1)
                    elif axis == 1:
                        g[off:off + step] = np.repeat(base, np1)
                    else:
                        g[off:off + step] = base[kk]
                ds[k0 * step:(k0 * step) + cnt] = g

        # ---- 四面体 ----
        # 段头直接是 ' data'：读取器找的是 sec + "/ data"（Elements_t 是逻辑名，
        # 在 HDF5 映射里就是段组下那个无名 dataset，不是名为 Elements_t 的子组）
        te = z_.create_group('TetraElements')
        te.create_dataset(' data', data=np.array([TETRA_4, 0], dtype=np.int32))
        ds = te.create_dataset('ElementConnectivity/ data', shape=(cells * 4,), dtype=np.int32)
        te.create_dataset('ElementRange/ data', data=np.array([1, cells], dtype=np.int32))

        # ---- 边界面（TRI_3）----
        bt = z_.create_group('BndTri')
        bt.create_dataset(' data', data=np.array([TRI_3, 0], dtype=np.int32))
        dbs = bt.create_dataset('ElementConnectivity/ data', shape=(bnd * 3,), dtype=np.int32)
        bt.create_dataset('ElementRange/ data', data=np.array([1, bnd], dtype=np.int32))

        # 逐 k 层生成四面体，避免整块 N^3 数组
        i3 = np.arange(N, dtype=np.int64)
        I, J = np.meshgrid(i3, i3, indexing='ij')
        I = I.ravel()
        J = J.ravel()
        chunk = max(1, a.layer)
        pos = 0
        for k0 in range(0, N, chunk):
            k1 = min(N, k0 + chunk)
            ks = np.arange(k0, k1, dtype=np.int64)
            K = np.repeat(ks, I.size)
            I2 = np.tile(I, ks.size)
            J2 = np.tile(J, ks.size)
            c000 = nid(I2, J2, K)
            c100 = nid(I2 + 1, J2, K)
            c110 = nid(I2 + 1, J2 + 1, K)
            c010 = nid(I2, J2 + 1, K)
            c001 = nid(I2, J2, K + 1)
            c101 = nid(I2 + 1, J2, K + 1)
            c111 = nid(I2 + 1, J2 + 1, K + 1)
            c011 = nid(I2, J2 + 1, K + 1)
            tets = np.empty((I2.size * 6, 4), dtype=np.int32)
            order = [(c000, c100, c110, c111), (c000, c110, c010, c111),
                     (c000, c010, c011, c111), (c000, c011, c001, c111),
                     (c000, c001, c101, c111), (c000, c101, c100, c111)]
            for t, q in enumerate(order):
                tets[t::6, 0] = q[0]
                tets[t::6, 1] = q[1]
                tets[t::6, 2] = q[2]
                tets[t::6, 3] = q[3]
            n = tets.size
            ds[pos:pos + n] = tets.ravel()
            pos += n

        # 边界面：六个面各 2*N^2 个三角形
        pos = 0
        for axis in range(3):
            for side in (0, N):
                tris = []
                if axis == 2:
                    for kk in (side,):
                        a0 = nid(I, J, np.full_like(I, kk))
                        a1 = nid(I + 1, J, np.full_like(I, kk))
                        a2 = nid(I + 1, J + 1, np.full_like(I, kk))
                        a3 = nid(I, J + 1, np.full_like(I, kk))
                        tris.append(np.stack([a0, a1, a2], 1))
                        tris.append(np.stack([a0, a2, a3], 1))
                elif axis == 1:
                    a0 = nid(I, np.full_like(I, side), J)
                    a1 = nid(I + 1, np.full_like(I, side), J)
                    a2 = nid(I + 1, np.full_like(I, side), J + 1)
                    a3 = nid(I, np.full_like(I, side), J + 1)
                    tris.append(np.stack([a0, a1, a2], 1))
                    tris.append(np.stack([a0, a2, a3], 1))
                else:
                    a0 = nid(np.full_like(I, side), I, J)
                    a1 = nid(np.full_like(I, side), I + 1, J)
                    a2 = nid(np.full_like(I, side), I + 1, J + 1)
                    a3 = nid(np.full_like(I, side), I, J + 1)
                    tris.append(np.stack([a0, a1, a2], 1))
                    tris.append(np.stack([a0, a2, a3], 1))
                for t in tris:
                    n = t.size
                    dbs[pos:pos + n] = t.astype(np.int32).ravel()
                    pos += n

    print('written %s' % a.out)


if __name__ == '__main__':
    main()
