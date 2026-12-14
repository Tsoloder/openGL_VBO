"""把单 Zone 的 CGNS 改成双 Zone，用来验证多 Zone 合并。

做法：整棵树复制一份，把新 Zone 的坐标沿 X 偏移，避免两区重叠。
"""
import h5py
import numpy as np
import sys

src = sys.argv[1]
dst = sys.argv[2]
shift = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0

with h5py.File(src, 'r') as fin, h5py.File(dst, 'w', libver='latest') as fout:
    # 根上的东西整体拷贝（format / hdf5version / CGNSLibraryVersion）
    for k in fin.keys():
        if k.strip() == 'Base':
            continue
        fin.copy(k, fout, k)

    base = fout.create_group('Base')
    for k in fin['Base'].keys():
        if k.strip().startswith('Zone'):
            continue
        fin.copy('Base/' + k, base, k)

    zones = [k for k in fin['Base'].keys() if k.strip().startswith('Zone')]
    # 每个原 Zone 复制一份并偏移，前一份保持原位
    for zi, zname in enumerate(zones):
        for copy_i in range(2):
            target = zname if copy_i == 0 else 'Zone %d' % (len(zones) + zi + 1)
            fin.copy('Base/' + zname, base, target)
            if copy_i > 0:
                g = base[target]
                gd = [k for k in g.keys() if k.strip() == 'GridCoordinates'][0]
                for ax, off in (('X', shift), ('Y', 0.0), ('Z', 0.0)):
                    key = [k for k in g[gd].keys() if k.strip() == 'Coordinate' + ax][0]
                    node = g[gd][key]
                    dkey = [k for k in node.keys() if k.strip() == 'data'][0]
                    arr = node[dkey][:]
                    node[dkey][...] = arr + off

with h5py.File(dst, 'r') as f:
    zs = [k for k in f['Base'].keys() if k.strip().startswith('Zone')]
    print('written %s, zones=%s' % (dst, zs))
