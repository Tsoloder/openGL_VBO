#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""生成混合网格 OpenFOAM 算例：左半是六面体，右半剖成四面体。

用途：验证“一个算例里同时有结构网格和非结构网格”的显示通路。
左半的边界面是四边形，右半是三角形，同一套节点，交界处共享顶点。

输出：<out>/constant/polyMesh/{points,faces,owner,neighbour,boundary}
"""
import os
import sys


def write_foam(path, cls, obj, body):
    with open(path, "w", encoding="utf-8") as f:
        f.write("FoamFile\n{\n")
        f.write("    version     2.0;\n")
        f.write("    format      ascii;\n")
        f.write("    class       %s;\n" % cls)
        f.write("    object      %s;\n" % obj)
        f.write("}\n")
        f.write(body)


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "of_hybrid_case"
    nx, ny, nz = 4, 2, 2          # 单元数
    hx = nx // 2                  # 前 hx 层是六面体，其余是四面体
    mesh_dir = os.path.join(out, "constant", "polyMesh")
    os.makedirs(mesh_dir, exist_ok=True)

    sx, sy, sz = nx + 1, ny + 1, nz + 1

    def nid(i, j, k):
        return i + sx * (j + sy * k)

    pts = []
    for k in range(sz):
        for j in range(sy):
            for i in range(sx):
                pts.append((float(i), float(j), float(k)))

    faces = []          # 每个元素是 (顶点元组, owner)
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                v = [nid(i, j, k), nid(i + 1, j, k), nid(i, j + 1, k), nid(i + 1, j + 1, k),
                     nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i, j + 1, k + 1), nid(i + 1, j + 1, k + 1)]
                cid = i + nx * (j + ny * k)
                if i < hx:
                    # 六面体：六个四边形面
                    quads = [
                        (v[0], v[2], v[6], v[4]),   # x-
                        (v[1], v[5], v[7], v[3]),   # x+
                        (v[0], v[4], v[5], v[1]),   # y-
                        (v[2], v[3], v[7], v[6]),   # y+
                        (v[0], v[1], v[3], v[2]),   # z-
                        (v[4], v[6], v[7], v[5]),   # z+
                    ]
                    for q in quads:
                        faces.append((q, cid))
                else:
                    # 六面体剖成 6 个四面体（沿 0-7 对角线）
                    tets = [
                        (0, 1, 3, 7), (0, 3, 2, 7), (0, 2, 6, 7),
                        (0, 6, 4, 7), (0, 4, 5, 7), (0, 5, 1, 7),
                    ]
                    for t in tets:
                        a, b, c, d = v[t[0]], v[t[1]], v[t[2]], v[t[3]]
                        for tri in ((a, b, c), (a, c, d), (a, d, b), (b, d, c)):
                            faces.append((tri, cid))

    # 去重：顶点集合相同算同一个面（同一方向）
    key_to_idx = {}
    uniq = []
    for verts, owner in faces:
        key = tuple(sorted(verts))
        if key in key_to_idx:
            uniq[key_to_idx[key]]["cells"].append(owner)
        else:
            key_to_idx[key] = len(uniq)
            uniq.append({"verts": verts, "cells": [owner]})

    internal = [f for f in uniq if len(f["cells"]) == 2]
    boundary = [f for f in uniq if len(f["cells"]) == 1]
    bnd_o = [f for f in boundary if f["cells"][0] < hx * ny * nz]
    bnd_t = [f for f in boundary if f["cells"][0] >= hx * ny * nz]
    ordered = internal + bnd_o + bnd_t

    lines = ["\n%d\n(\n" % len(ordered)]
    for f in ordered:
        v = f["verts"]
        lines.append("%d(%s)\n" % (len(v), " ".join(str(x) for x in v)))
    lines.append(")\n")
    write_foam(os.path.join(mesh_dir, "faces"), "faceList", "faces", "".join(lines))

    own = [f["cells"][0] for f in ordered]
    nei = [f["cells"][1] for f in internal]
    write_foam(os.path.join(mesh_dir, "owner"), "labelList", "owner",
               "\n%d\n(\n" % len(own) + "".join("%d\n" % c for c in own) + ")\n")
    write_foam(os.path.join(mesh_dir, "neighbour"), "labelList", "neighbour",
               "\n%d\n(\n" % len(nei) + "".join("%d\n" % c for c in nei) + ")\n")

    bnd = "\n2\n(\n"
    bnd += "    structWalls\n    {\n        type wall;\n"
    bnd += "        nFaces %d;\n        startFace %d;\n    }\n" % (len(bnd_o), len(internal))
    bnd += "    tetWalls\n    {\n        type wall;\n"
    bnd += "        nFaces %d;\n        startFace %d;\n    }\n" % (len(bnd_t), len(internal) + len(bnd_o))
    bnd += ")\n"
    write_foam(os.path.join(mesh_dir, "boundary"), "polyBoundaryMesh", "boundary", bnd)

    plines = ["\n%d\n(\n" % len(pts)]
    for p in pts:
        plines.append("(%g %g %g)\n" % p)
    plines.append(")\n")
    write_foam(os.path.join(mesh_dir, "points"), "vectorField", "points", "".join(plines))

    nq = sum(1 for f in ordered if len(f["verts"]) == 4)
    nt = len(ordered) - nq
    print("cells=%d (hex %d / tet %d)  faces=%d (quad %d / tri %d)  internal=%d"
          % (nx * ny * nz, hx * ny * nz, (nx - hx) * ny * nz * 6,
             len(ordered), nq, nt, len(internal)))
    print("written to %s" % mesh_dir)


if __name__ == "__main__":
    main()