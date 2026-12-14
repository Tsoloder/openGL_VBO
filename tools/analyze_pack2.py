#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mvpack 结构体检 v2：绕序（定向）一致性 / 封闭体符号体积 / 量化步长。

判据两条，都不依赖“相对块中心”的猜测：
  A. 邻接边方向冲突：流形一致定向时，共享边的两个三角形对该边的走向必然相反。
     同一走向重复出现 = 绕序不一致。
  B. 符号体积：封闭外壳的 ∑ a·(b×c)/6 为正表示整体朝外（CCW 外法向）。
"""
import struct
import sys
import math

HDR_FMT = '<8sIIQQQII6ddQQQIIQIIIIII3dd8s'
assert struct.calcsize(HDR_FMT) == 208
BLK_FMT = '<IIII' + 'Q' * 6 + 'IIII' + 'ddd' + 'f' * 3 + 'x' * 4 + 'd' * 6 + 'QQ'
assert struct.calcsize(BLK_FMT) == 184


class Pack:
    def __init__(self, path):
        self.buf = open(path, 'rb').read()
        v = struct.unpack_from(HDR_FMT, self.buf, 0)
        (magic, version, grid_type, ncell, nnode, nface, nblock, nfield,
         bb0, bb1, bb2, bb3, bb4, bb5, unit_scale, blocks_off, fields_off,
         data_off, max_block_id, entity_count, entities_off, root_entity,
         r0, nx, ny, nz, r1, gx, gy, gz, gcell, rsv) = v
        assert magic == b'MVBOPACK'
        self.h = dict(version=version, grid_type=grid_type, ncell=ncell, nnode=nnode,
                      nface=nface, nblock=nblock, max_block_id=max_block_id,
                      blocks_off=blocks_off, data_off=data_off,
                      entity_count=entity_count, dim=(nx, ny, nz),
                      bbox=(bb0, bb1, bb2, bb3, bb4, bb5))
        self.blocks = []
        for i in range(nblock):
            off = blocks_off + i * BLK_FMT.__sizeof__() if False else blocks_off + i * 184
            (bid, kind, lod, gtype) = struct.unpack_from('<IIII', self.buf, off)
            (cell_begin, cell_count, voff, vbytes, ioff, ibytes) = struct.unpack_from('<QQQQQQ', self.buf, off + 16)
            (itype, stride, refrec, eid) = struct.unpack_from('<IIII', self.buf, off + 64)
            org = struct.unpack_from('<3d', self.buf, off + 80)
            sc = struct.unpack_from('<3f', self.buf, off + 104)
            bbox = struct.unpack_from('<6d', self.buf, off + 120)
            self.blocks.append(dict(i=i, id=bid, kind=kind, lod=lod,
                                    voff=voff, vbytes=vbytes, ioff=ioff, ibytes=ibytes,
                                    itype=itype, ref=refrec, ent=eid,
                                    origin=org, scale=sc, bbox=bbox))

    def verts(self, b):
        base = self.h['data_off'] + b['voff']
        out = bytearray(b['vbytes'])
        out[:] = self.buf[base:base + b['vbytes']]
        return struct.unpack_from('<%dH' % (b['vbytes'] // 2), bytes(out))

    def positions(self, b):
        q = self.verts(b)
        o, s = b['origin'], b['scale']
        n = len(q) // 4
        return [(o[0] + q[i * 4] * s[0], o[1] + q[i * 4 + 1] * s[1], o[2] + q[i * 4 + 2] * s[2])
                for i in range(n)]

    def indices(self, b):
        base = self.h['data_off'] + b['ioff']
        n = b['ibytes'] // b['itype']
        return struct.unpack_from('<%d%s' % (n, 'H' if b['itype'] == 2 else 'I'), self.buf, base)


def check(path):
    p = Pack(path)
    h = p.h
    print("=" * 74)
    print("%s" % path)
    print("  v%d grid_type=%d cells=%d nodes=%d faces=%d records=%d blocks=%d"
          % (h['version'], h['grid_type'], h['ncell'], h['nnode'], h['nface'],
             h['nblock'], h['max_block_id']))

    by_block = {}
    for b in p.blocks:
        by_block.setdefault(b['id'], []).append(b)

    tot_conflict = tot_shared = 0
    vol_rows = []
    for bid in sorted(by_block):
        recs = by_block[bid]
        facerecs = [b for b in recs if b['kind'] == 0]
        allrecs = [b for b in recs if b['kind'] in (0, 1)]
        if not facerecs:
            continue
        # 顶点来自共享缓冲的源头记录（或自身）
        pos_cache = {}
        edge_dir = {}
        vol = 0.0
        ntri = 0
        for b in allrecs:
            src = b if b['ref'] == 0 else p.blocks[b['ref'] - 1] if b['ref'] <= len(p.blocks) else None
            if src is None:
                continue
            key = src['i']
            if key not in pos_cache:
                pos_cache[key] = p.positions(src)
            pos = pos_cache[key]
            if not b['ibytes']:
                continue
            ii = p.indices(b)
            nv = len(pos)
            if b['kind'] != 0:
                continue
            for k in range(0, len(ii) - 2, 3):
                i0, i1, i2 = ii[k], ii[k + 1], ii[k + 2]
                if i0 >= nv or i1 >= nv or i2 >= nv:
                    continue
                a, bb, c = pos[i0], pos[i1], pos[i2]
                vol += (a[0] * (bb[1] * c[2] - bb[2] * c[1])
                        - a[1] * (bb[0] * c[2] - bb[2] * c[0])
                        + a[2] * (bb[0] * c[1] - bb[1] * c[0])) / 6.0
                ntri += 1
                for (u, v) in ((i0, i1), (i1, i2), (i2, i0)):
                    key2 = (u, v) if u < v else (v, u)
                    d = 1 if u < v else -1
                    edge_dir.setdefault(key2, []).append(d)
        conflict = sum(1 for k, lst in edge_dir.items()
                       if len(lst) == 2 and lst[0] == lst[1])
        shared = sum(1 for lst in edge_dir.values() if len(lst) == 2)
        tot_conflict += conflict
        tot_shared += shared
        vol_rows.append((bid, ntri, vol, conflict, shared))

    print("  三角形总数 %d" % sum(r[1] for r in vol_rows))
    print("  共享边 %d 条，其中走向冲突 %d 条 (%.2f%%)"
          % (tot_shared, tot_conflict,
             (100.0 * tot_conflict / tot_shared) if tot_shared else 0.0))
    print("  %-6s %-9s %-16s %s" % ("block", "tris", "signed volume", "edge conflicts/shared"))
    for bid, ntri, vol, cf, sh in vol_rows[:16]:
        flag = ""
        if vol < 0:
            flag = "  <== 整体朝内(与 CCW 外法向相反)"
        print("  %-6d %-9d %-16.6g %d/%d%s" % (bid, ntri, vol, cf, sh, flag))
    if len(vol_rows) > 16:
        print("  ... 共 %d 个块" % len(vol_rows))
    # 只列整体朝内的块
    inward = [r for r in vol_rows if r[2] < 0]
    if inward:
        print("  !! 整体朝内的块 %d/%d 个: %s"
              % (len(inward), len(vol_rows), ", ".join(str(r[0]) for r in inward[:20])))


if __name__ == '__main__':
    for f in sys.argv[1:]:
        try:
            check(f)
        except Exception as ex:
            print("解析失败 %s: %r" % (f, ex))
