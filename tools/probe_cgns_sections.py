import h5py, sys

p = sys.argv[1] if len(sys.argv) > 1 else 'cgns_data/cgnslib_vers-4400.cgns'
ET = {5: 'TRI_3', 7: 'QUAD_4', 10: 'TETRA_4', 12: 'HEXA_8', 14: 'PENTA_6',
      17: 'HEXA_8', 20: 'PYRA_5', 22: 'MIXED', 0: 'NGON_n'}


def find(group, want):
    """按去空白后的名字找子节点"""
    for k in group.keys():
        if k.strip() == want:
            return k
    return None


with h5py.File(p, 'r') as f:
    base = f['Base']
    for zname in [k for k in base.keys() if k.strip().startswith('Zone')]:
        z = base[zname]
        kd = find(z, 'data')
        print('ZONE %-10r dims=%s' % (zname, z[kd][:].ravel()))
        kt = find(z, 'ZoneType')
        print('  ZoneType =', bytes(z[kt][find(z[kt], 'data')][:]).decode('ascii', 'ignore').strip('\x00 '))
        for sec in z.keys():
            o = z[sec]
            if not isinstance(o, h5py.Group):
                continue
            kd2 = find(o, 'data')
            kc = find(o, 'ElementConnectivity')
            if kd2 is None or kc is None:
                continue
            t, s = o[kd2][:]
            kr = find(o, 'ElementRange')
            rng = o[kr][find(o[kr], 'data')][:] if kr else (0, 0)
            conn = o[kc][find(o[kc], 'data')][:]
            print('  %-16r type=%-8s n=%-5d range=[%d,%d] conn=%d nodes/el=%s'
                  % (sec, ET.get(int(t), 'type%d' % t), s, rng[0], rng[1], conn.size,
                     conn.size / s if s else 0))
