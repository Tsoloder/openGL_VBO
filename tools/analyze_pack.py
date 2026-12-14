#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mvpack 结构体检：绕序一致性 / 量化误差 / 索引健全性。

只读解析，不依赖 C++ 代码。布局与 include/meshview/pack_format.h 对应。
"""
import struct
import sys
import math

HDR_FMT = '<8sIIQQQII6ddQQQIIQIIIIII3dd8s'
assert struct.calcsize(HDR_FMT) == 208, struct.calcsize(HDR_FMT)

BLK_FMT = '<IIIIQQQQQQIIII3d3xxxxxx6dQQ'
# 校验实际大小
BLK_FMT = '<IIIIQQQQQQIIII3d9d3d'
# 上面两种拼法容易错，改用显式顺序构造
BLK_FMT = '<IIII' + 'Q' * 6 + 'IIII' + 'ddd' + 'f' * 3 + 'x' * 4 + 'd' * 6 + 'QQ'
BLK_SIZE = struct.calcsize(BLK_FMT)
assert BLK_SIZE == 184, BLK_SIZE

ENT_FMT = '<IIII32s6d'
ENT_SIZE = struct.calcsize(ENT_FMT)
assert ENT_SIZE == 96, ENT_SIZE


class Pack:
    def __init__(self, path):
        self.buf = open(path, 'rb').read()
        (magic, version, grid_type, ncell, nnode, nface, nblock, nfield,
         bb0, bb1, bb2, bb3, bb4, bb5, unit_scale, blocks_off, fields_off,
         data_off, max_block_id, entity_count, entities_off, root_entity,
         r0, nx, ny, nz, r1, gx, gy, gz, gcell, rsv) = struct.unpack_from(HDR_FMT, self.buf, 0)
        assert magic == b'MVBOPACK', magic
        self.h = dict(version=version, grid_type=grid_type, ncell=ncell, nnode=nnode,
                      nface=nface, nblock=nblock, nfield=nfield,
                      bbox=(bb0, bb1, bb2, bb3, bb4, bb5),
                      blocks_off=blocks_off, data_off=data_off, max_block_id=max_block_id,
                      entity_count=entity_count, entities_off=entities_off,
                      dim=(nx, ny, nz))
        self.blocks = []
        for i in range(nblock):
            off = blocks_off + i * BLK_SIZE
            (bid, kind, lod, gtype) = struct.unpack_from('<IIII', self.buf, off)
            (cell_begin, cell_count, voff, vbytes, ioff, ibytes) = struct.unpack_from('<QQQQQQ', self.buf, off + 16)
            (itype, stride, refrec, eid) = struct.unpack_from('<IIII', self.buf, off + 64)
            org = struct.unpack_from('<3d', self.buf, off + 80)
            sc = struct.unpack_from('<3f', self.buf, off + 104)
            bbox = struct.unpack_from('<6d', self.buf, off + 120)
            (aoff, abytes) = struct.unpack_from('<QQ', self.buf, off + 168)
            self.blocks.append(dict(i=i, id=bid, kind=kind, lod=lod, gtype=gtype,
                                    cell_begin=cell_begin, cell_count=cell_count,
                                    voff=voff, vbytes=vbytes, ioff=ioff, ibytes=ibytes,
                                    itype=itype, stride=stride, ref=refrec, ent=eid,
                                    origin=org, scale=sc, bbox=bbox, aux=(aoff, abytes)))

    def verts(self, b):
        base = self.h['data_off'] + b['voff']
        n = b['vbytes'] // 8
        out = []
        for i in range(n):
            q = struct.unpack_from('<4H', self.buf, base + i * 8)
            out.append((b['origin'][0] + q[0] * b['scale'][0],
                        b['origin'][1] + q[1] * b['scale'][1],
                        b['origin'][2] + q[2] * b['scale'][2]))
        return out

    def idx(self, b):
        base = self.h['data_off'] + b['ioff']
        n = b['ibytes'] // b['itype']
        return struct.unpack_from('<%d%s' % (n, 'H' if b['itype'] == 2 else 'I'), self.buf, base)


def tri_normal(a, b, c):
    ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
    vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
    return (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)


def report(path):
    p = Pack(path)
    h = p.h
    print("=" * 72)
    print(path)
    print("  version=%d grid_type=%d cells=%d nodes=%d faces=%d records=%d blocks=%d"
          % (h['version'], h['grid_type'], h['ncell'], h['nnode'], h['nface'],
             h['nblock'], h['max_block_id']))
    print("  bbox=(%.6g %.6g %.6g) - (%.6g %.6g %.6g)"
          % (h['bbox'][0], h['bbox'][1], h['bbox'][2],
             h['bbox'][3], h['bbox'][4], h['bbox'][5]))

    # 按块汇总
    per_block = {}
    for b in p.blocks:
        per_block.setdefault(b['id'], []).append(b)

    bad_wind = []
    total_out = total_in = total_degen_oob = 0
    quant_err_max = 0.0
    for bid in sorted(per_block):
        faces = [b for b in per_block[bid] if b['kind'] == 0 and b['lod'] == 0]
        if not faces:
            continue
        # 块中心：优先用面 L0 的 bbox
        bb = faces[0]['bbox']
        cx = (bb[0] + bb[3]) * 0.5
        cy = (bb[1] + bb[4]) * 0.5
        cz = (bb[2] + bb[5]) * 0.5
        # 共享顶点：ref 指向的记录决定真实顶点表
        src = None
        for b in faces:
            if b['ref'] == 0:
                src = b
                break
        if src is None:
            src = p.blocks[faces[0]['ref'] - 1]
        vs = p.verts(src)
        n_out = n_in = n_degen = n_oob = 0
        for b in faces:
            ii = p.idx(b) if b['ibytes'] else range(len(vs))
            for k in range(0, len(ii) - 2, 3):
                i0, i1, i2 = ii[k], ii[k + 1], ii[k + 2]
                if i0 >= len(vs) or i1 >= len(vs) or i2 >= len(vs):
                    n_oob += 1
                    continue
                a, b2, c = vs[i0], vs[i1], vs[i2]
                nrm = tri_normal(a, b2, c)
                ln = math.sqrt(nrm[0] ** 2 + nrm[1] ** 2 + nrm[2] ** 2)
                if ln < 1e-30:
                    n_degen += 1
                    continue
                mx = (a[0] + b2[0] + c[0]) / 3.0 - cx
                my = (a[1] + b2[1] + c[1]) / 3.0 - cy
                mz = (a[2] + b2[2] + c[2]) / 3.0 - cz
                d = nrm[0] * mx + nrm[1] * my + nrm[2] * mz
                if d > 0:
                    n_out += 1
                elif d < 0:
                    n_in += 1
        tot = n_out + n_in
        total_out += n_out
        total_in += n_in
        total_degen_oob += n_degen + n_oob
        if tot and min(n_out, n_in) > 0.02 * tot:
            bad_wind.append((bid, n_out, n_in, n_degen, n_oob))

    print("  三角形朝向（相对块中心）: 朝外 %d / 朝内 %d / 退化或越界 %d"
          % (total_out, total_in, total_degen_oob))
    if bad_wind:
        print("  !! 绕序不统一的块（两侧都超过 2%%）:")
        for bid, o, i_, dg, ob in bad_wind[:12]:
            print("     block %-4d out=%-7d in=%-7d degen=%d oob=%d  (外向内比 %.2f)"
                  % (bid, o, i_, dg, ob, (o / float(i_) if i_ else 0.0)))
    else:
        print("  绕序在块内一致（无混杂块）")

    # 量化步长
    print("  量化步长（scale）: ")
    for b in p.blocks[:6]:
        ex = [b['scale'][k] for k in range(3)]
        print("     rec%-3d id=%-3d kind=%d lod=%d scale=(%.4g %.4g %.4g)"
              % (b['i'], b['id'], b['kind'], b['lod'], ex[0], ex[1], ex[2]))


if __name__ == '__main__':
    for f in sys.argv[1:]:
        try:
            report(f)
        except Exception as ex:
            print("解析失败 %s: %r" % (f, ex))

