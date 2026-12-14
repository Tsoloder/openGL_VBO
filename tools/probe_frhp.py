import struct, sys

p = sys.argv[1] if len(sys.argv) > 1 else 'cgns_data/cgnslib_vers-4400.cgns'
addr = int(sys.argv[2], 0) if len(sys.argv) > 2 else 0x59FDE
data = open(p, 'rb').read()


def u(off, n):
    return struct.unpack('<Q', data[off:off+n].ljust(8, b'\0'))[0]


print('FRHP at 0x%X' % addr)
assert data[addr:addr+4] == b'FRHP', data[addr:addr+4]
q = addr + 4
ver = data[q]; q += 1
hid_len = struct.unpack('<H', data[q:q+2])[0]; q += 2
filt_len = struct.unpack('<H', data[q:q+2])[0]; q += 2
flags = data[q]; q += 1
max_obj = struct.unpack('<I', data[q:q+4])[0]; q += 4
print('  version=%d heap_id_len=%d filter_len=%d flags=0x%02X max_managed_obj=%d'
      % (ver, hid_len, filt_len, flags, max_obj))

next_huge_id = u(q, 8); q += 8
huge_btree = u(q, 8); q += 8
free_in_blocks = u(q, 8); q += 8
free_mgr_addr = u(q, 8); q += 8
managed_space = u(q, 8); q += 8
alloc_space = u(q, 8); q += 8
dblock_iter_off = u(q, 8); q += 8
n_managed = u(q, 8); q += 8
huge_size = u(q, 8); q += 8
n_huge = u(q, 8); q += 8
tiny_size = u(q, 8); q += 8
n_tiny = u(q, 8); q += 8
print('  n_managed=%d managed_space=%d free_in_blocks=%d' % (n_managed, managed_space, free_in_blocks))
print('  huge: size=%d n=%d  tiny: size=%d n=%d' % (huge_size, n_huge, tiny_size, n_tiny))

table_width = struct.unpack('<H', data[q:q+2])[0]; q += 2
start_block = u(q, 8); q += 8
max_direct = u(q, 8); q += 8
max_heap_bits = struct.unpack('<H', data[q:q+2])[0]; q += 2
start_rows = struct.unpack('<H', data[q:q+2])[0]; q += 2
root_addr = u(q, 8); q += 8
cur_rows = struct.unpack('<H', data[q:q+2])[0]; q += 2
print('  table_width=%d start_block=%d max_direct=%d max_heap_bits=%d'
      % (table_width, start_block, max_direct, max_heap_bits))
print('  start_rows=%d cur_rows=%d root_block=0x%X' % (start_rows, cur_rows, root_addr))

print()
print('root block at 0x%X : %r' % (root_addr, data[root_addr:root_addr+4]))
if data[root_addr:root_addr+4] == b'FHDB':
    rq = root_addr + 4
    rver = data[rq]; rq += 1
    heap_hdr = u(rq, 8); rq += 8
    block_off = u(rq, 8); rq += 8
    print('  FHDB version=%d heap_hdr=0x%X block_offset=%d' % (rver, heap_hdr, block_off))
    print('  object area starts at 0x%X' % rq)
    print('  first 200 bytes:')
    chunk = data[rq:rq+200]
    for i in range(0, len(chunk), 16):
        h = ' '.join('%02X' % b for b in chunk[i:i+16])
        a = ''.join(chr(b) if 32 <= b < 127 else '.' for b in chunk[i:i+16])
        print('    +%04X  %-47s  |%s|' % (i, h, a))
