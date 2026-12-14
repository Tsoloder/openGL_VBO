#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""检测块之间的共面重叠面片。

块按八叉树切分时，块交界处的面会被相邻两块各导出一次，位置完全相同。
两份共面片深度相等，开启 polygon offset 后仍然是同一偏移量，交界处会
出现像素级争抢（旋转时表现为沿交界线的斑驳/闪烁）。
"""
import struct
import sys

HDR_FMT = '<8sIIQQQII6ddQQQIIQIIIIII3dd8s'
BLK_SIZE = 184


class Pack:
    def __init__(self, path):
        self.buf = open(path, 'rb').read()
        v = struct.unpack_from(HDR_FMT, self.buf, 0)
        (magic, version, grid_type, ncell, nnode, nface, nblock, nfield,
         bb0, bb1, bb2, bb3, bb4, bb5, unit_scale, blocks_off, fields_off,
         data_off, max_block_id, entity_count, entities_off, root_entity,
         r0, nx, ny, nz, r1, gx, gy, gz, gcell, rsv) = v
        self.h = dict(ncell=ncell, nface=nface, max_block_id=max_block_id,
                      blocks_off=blocks_off, data_off=data_off, nblock=nblock)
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


def check(path, ndigits=4):
    p = Pack(path)
    print("=" * 70)
    print(path)

    seen = {}
    per_block_faces = 0
    for b in p.blocks:
        if b['kind'] != 0 or b['lod'] != 0:
            continue
        src = b if b['ref'] == 0 else p.blocks[b['ref'] - 1]
        pos = p.positions(src)
        ii = p.indices(b)
        nv = len(pos)
        for k in range(0, len(ii) - 2, 3):
            tri = (ii[k], ii[k + 1], ii[k + 2])
            if max(tri) >= nv:
                continue
            key = tuple(sorted((round(pos[t][0], ndigits),
                                round(pos[t][1], ndigits),
                                round(pos[t][2], ndigits)) for t in tri))
            per_block_faces += 1
            seen.setdefault(key, []).append((b['id'], b['ent'] if 'ent' in b else 0))

    dup = {k: v for k, v in seen.items() if len(v) > 1}
    cross_block = {k: v for k, v in dup.items() if len(set(x[0] for x in v)) > 1}
    print("  三角形总数 %d，唯一位置 %d" % (per_block_faces, len(seen)))
    print("  位置重复的三角形 %d 个（占 %.2f%%）"
          % (len(dup), 100.0 * len(dup) / max(1, len(seen))))
    print("  其中跨块重复（块交界共面）%d 个（占 %.2f%%）"
          % (len(cross_block), 100.0 * len(cross_block) / max(1, len(seen))))
    if cross_block:
        # 统计哪些块对重叠得最多
        pair = {}
        for v in cross_block.values():
            ids = sorted(set(x[0] for x in v))
            for i in range(len(ids)):
                for j in range(i + 1, len(ids)):
                    pair[(ids[i], ids[j])] = pair.get((ids[i], ids[j]), 0) + 1
        top = sorted(pair.items(), key=lambda kv: -kv[1])[:6]
        print("  重叠最多的块对: " + ", ".join("block %d-%d: %d" % (a, b2, c) for (a, b2), c in top))


if __name__ == '__main__':
    for f in sys.argv[1:]:
        try:
            check(f)
        except Exception as ex:
            print("解析失败 %s: %r" % (f, ex))
