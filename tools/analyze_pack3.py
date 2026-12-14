#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mvpack 定向体检 v3：按 (块, LOD) 分组，检查绕序一致性与整体朝向。

为什么按 LOD 分组：LOD 是简化生成的另一套索引。如果 L0 朝外而 L2 朝内，
那么开背面剔除时，LOD 切换的瞬间整块会翻面/消失。这类问题必须分层看。
"""
import struct
import sys

HDR_FMT = '<8sIIQQQII6ddQQQIIQIIIIII3dd8s'
assert struct.calcsize(HDR_FMT) == 208
BLK_SIZE = 184


class Pack:
    def __init__(self, path):
        self.buf = open(path, 'rb').read()
        v = struct.unpack_from(HDR_FMT, self.buf, 0)
        (magic, version, grid_type, ncell, nnode, nface, nblock, nfield,
         bb0, bb1, bb2, bb3, bb4, bb5, unit_scale, blocks_off, fields_off,
         data_off, max_block_id, entity_count, entities_off, root_entity,
         r0, nx, ny, nz, r1, gx, gy, gz, gcell, rsv) = v
        assert magic == b'MVBOPACK'
        self.h = dict(version=version, ncell=ncell, nnode=nnode, nface=nface,
                      nblock=nblock, max_block_id=max_block_id,
                      blocks_off=blocks_off, data_off=data_off)
        self.blocks = []
        for i in range(nblock):
            off = blocks_off + i * BLK_SIZE
            (bid, kind, lod, gtype) = struct.unpack_from('<IIII', self.buf, off)
            (cb, cc, voff, vbytes, ioff, ibytes) = struct.unpack_from('<QQQQQQ', self.buf, off + 16)
            (itype, stride, refrec, eid) = struct.unpack_from('<IIII', self.buf, off + 64)
            org = struct.unpack_from('<3d', self.buf, off + 80)
            sc = struct.unpack_from('<3f', self.buf, off + 104)
            self.blocks.append(dict(i=i, id=bid, kind=kind, lod=lod, voff=voff, vbytes=vbytes,
                                    ioff=ioff, ibytes=ibytes, itype=itype, ref=refrec,
                                    origin=org, scale=sc))

    def positions(self, b):
        base = self.h['data_off'] + b['voff']
        raw = self.buf[base:base + b['vbytes']]
        q = struct.unpack_from('<%dH' % (len(raw) // 2), raw)
        o, s = b['origin'], b['scale']
        return [(o[0] + q[i * 4] * s[0], o[1] + q[i * 4 + 1] * s[1], o[2] + q[i * 4 + 2] * s[2])
                for i in range(len(q) // 4)]

    def indices(self, b):
        base = self.h['data_off'] + b['ioff']
        n = b['ibytes'] // b['itype']
        return struct.unpack_from('<%d%s' % (n, 'H' if b['itype'] == 2 else 'I'), self.buf, base)


def check(path):
    p = Pack(path)
    print("=" * 78)
    print(path)
    print("  cells=%d faces=%d blocks=%d" % (p.h['ncell'], p.h['nface'], p.h['max_block_id']))

    by_block = {}
    for b in p.blocks:
        by_block.setdefault(b['id'], []).append(b)

    # 表头
    print("  %-6s %-4s %-8s %-16s %s" % ("block", "lod", "tris", "signed volume", "edge-conflict/shared"))
    inward_by_lod = {}
    conflict_by_lod = {}
    for bid in sorted(by_block):
        groups = {}
        for b in by_block[bid]:
            if b['kind'] != 0:
                continue
            groups.setdefault(b['lod'], []).append(b)
        for lod in sorted(groups):
            pos_cache = {}
            edge_dir = {}
            vol = 0.0
            ntri = 0
            for b in groups[lod]:
                src = b if b['ref'] == 0 else (p.blocks[b['ref'] - 1] if b['ref'] <= len(p.blocks) else None)
                if src is None or not b['ibytes']:
                    continue
                key = src['i']
                if key not in pos_cache:
                    pos_cache[key] = p.positions(src)
                pos = pos_cache[key]
                nv = len(pos)
                ii = p.indices(b)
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
                        k2 = (u, v) if u < v else (v, u)
                        edge_dir.setdefault(k2, []).append(1 if u < v else -1)
            conflict = sum(1 for lst in edge_dir.values() if len(lst) == 2 and lst[0] == lst[1])
            shared = sum(1 for lst in edge_dir.values() if len(lst) == 2)
            print("  %-6d %-4d %-8d %-16.6g %d/%d%s"
                  % (bid, lod, ntri, vol, conflict, shared, "  <-朝内" if vol < 0 else ""))
            inward_by_lod.setdefault(lod, []).append(vol < 0)
            conflict_by_lod.setdefault(lod, []).append((conflict, shared))

    print("  ---- 分层汇总 ----")
    for lod in sorted(inward_by_lod):
        flags = inward_by_lod[lod]
        cf = conflict_by_lod[lod]
        tot_cf = sum(c for c, s in cf)
        tot_sh = sum(s for c, s in cf)
        print("  lod %d: 块 %d 个，朝内 %d 个，边冲突 %d/%d (%.2f%%)"
              % (lod, len(flags), sum(1 for f in flags if f), tot_cf, tot_sh,
                 (100.0 * tot_cf / tot_sh) if tot_sh else 0.0))


if __name__ == '__main__':
    for f in sys.argv[1:]:
        try:
            check(f)
        except Exception as ex:
            print("解析失败 %s: %r" % (f, ex))
