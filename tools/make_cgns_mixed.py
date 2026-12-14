"""把结构化 Zone 与多面体（NGON_n/NFACE_n）Zone 拼进同一个 CGNS 文件。

用来验证「一个算例里结构区与非结构区混合显示」：
  Zone 1 = 结构化（来自 struct_uniform.cgns，原样）
  Zone 2 = 多面体（来自 poly_ngon.cgns，坐标沿 X 平移 shift，避免重叠）
"""
import sys
import h5py
import numpy as np


def shift_zone_x(g, dx):
    for k in g.keys():
        if k.strip() == 'GridCoordinates':
            gc = g[k]
            key = [x for x in gc.keys() if x.strip() == 'CoordinateX'][0]
            node = gc[key]
            dkey = [x for x in node.keys() if x.strip() == 'data'][0]
            node[dkey][...] = node[dkey][:] + dx
        elif k.strip() == 'FlowSolution':
            pass   # 场是按坐标算的标量，平移不影响云图形状


def main():
    if len(sys.argv) < 4:
        print('用法: make_cgns_mixed.py <structured.cgns> <poly.cgns> <out.cgns> [shift]')
        return 1
    src_a, src_b, out = sys.argv[1], sys.argv[2], sys.argv[3]
    shift = float(sys.argv[4]) if len(sys.argv) > 4 else 3.0

    with h5py.File(out, 'w') as fo:
        with h5py.File(src_a, 'r') as fa, h5py.File(src_b, 'r') as fb:
            # 根上的元信息照抄一份
            v = fo.create_group('CGNSLibraryVersion')
            v.create_dataset(' data', data=np.array([4.1], dtype=np.float64))
            base = fo.create_group('Base')
            base.create_dataset(' data', data=np.array([3, 3], dtype=np.int32))

            fa.copy('Base/Zone 1', base, 'Zone 1')
            fb.copy('Base/Zone 1', base, 'Zone 2')
            shift_zone_x(base['Zone 2'], shift)

    with h5py.File(out, 'r') as f:
        zs = [k for k in f['Base'].keys() if k.strip().startswith('Zone')]
        print('written %s zones=%s shift=%g' % (out, zs, shift))
    return 0


if __name__ == '__main__':
    sys.exit(main())
