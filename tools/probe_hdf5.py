import h5py, h5py.h5o as h5o, struct, sys

p = sys.argv[1] if len(sys.argv) > 1 else 'cgns_data/cgnslib_vers-4400.cgns'
data = open(p, 'rb').read()
U = 0xFFFFFFFFFFFFFFFF


def msgs_at(addr):
    assert data[addr:addr+4] == b'OHDR', data[addr:addr+4]
    flags = data[addr+5]
    q = addr + 6
    if flags & 0x20:
        q += 16
    if flags & 0x10:
        q += 4
    fsz = 1 << (flags & 3)
    chunk = struct.unpack('<Q', data[q:q+fsz].ljust(8, b'\0'))[0]
    q += fsz
    out = []
    end = q + chunk
    while q + 4 <= end:
        t = data[q]
        sz = struct.unpack('<H', data[q+1:q+3])[0]
        body = data[q+4:q+4+sz]
        out.append((t, sz, body))
        q += 4 + sz
    return out


def linkinfo(b):
    fl = b[1]
    k = 2
    if fl & 0x01:
        k += 8
    heap = struct.unpack('<Q', b[k:k+8])[0]
    btree = struct.unpack('<Q', b[k+8:k+16])[0]
    return fl, heap, btree


with h5py.File(p, 'r') as f:
    dense = []
    maxlinks = 0

    def visit(name, obj):
        global maxlinks
        if isinstance(obj, h5py.Group):
            addr = h5o.get_info(obj.id).addr
            n = len(obj)
            if n > maxlinks:
                maxlinks = n
            for t, sz, b in msgs_at(addr):
                if t == 2:
                    fl, heap, bt = linkinfo(b)
                    if heap != U:
                        dense.append((name, n, heap))

    f.visititems(visit)
    print('max links in any group =', maxlinks)
    print('groups with dense links =', len(dense))
    for name, n, heap in dense:
        print('   %-40s nlinks=%d heap=0x%X' % (name, n, heap))
