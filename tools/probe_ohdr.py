import struct, sys

p = sys.argv[1]
addr = int(sys.argv[2], 0)
data = open(p, 'rb').read()

MT = {0: 'NIL', 1: 'Dataspace', 2: 'LinkInfo', 3: 'Datatype', 5: 'FillValue', 6: 'Link',
      8: 'Layout', 10: 'GroupInfo', 11: 'FilterPipeline', 12: 'Attribute', 16: 'Continuation',
      17: 'SymbolTable', 21: 'AttributeInfo'}

sig = data[addr:addr+4]
print('sig=%r at 0x%X' % (sig, addr))
if sig == b'OHDR':
    ver = data[addr+4]
    flags = data[addr+5]
    print('  version=%d flags=0x%02X' % (ver, flags))
    q = addr + 6
    if flags & 0x20:
        print('  times:', data[q:q+16].hex())
        q += 16
    if flags & 0x10:
        print('  attr limits:', data[q:q+4].hex())
        q += 4
    fsz = 1 << (flags & 3)
    chunk = struct.unpack('<Q', data[q:q+fsz].ljust(8, b'\0'))[0]
    print('  fsz=%d chunk0=%d (0x%X)' % (fsz, chunk, chunk))
    q += fsz
    print('  messages start at 0x%X' % q)
    end = q + chunk
    while q + 4 <= end:
        t = data[q]
        sz = struct.unpack('<H', data[q+1:q+3])[0]
        body = data[q+4:q+4+sz]
        print('    @0x%X type=%d(%s) size=%d' % (q, t, MT.get(t, '?'), sz))
        if t == 2 and len(body) >= 18:
            fl = body[1]
            k = 2 + (8 if fl & 1 else 0)
            print('        LinkInfo ver=%d flags=0x%02X heap=0x%X btree=0x%X'
                  % (body[0], fl,
                     struct.unpack('<Q', body[k:k+8])[0],
                     struct.unpack('<Q', body[k+8:k+16])[0]))
        if t == 16:
            print('        Continuation addr=0x%X len=%d'
                  % (struct.unpack('<Q', body[0:8])[0], struct.unpack('<Q', body[8:16])[0]))
        q2 = q + 4 + sz
        q = q2
