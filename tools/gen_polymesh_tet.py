#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""生成一个最小 OpenFOAM polyMesh 测试算例：立方体切成 6 个四面体。

用途：验证非结构网格（三角面片）的读取与显示通路。
输出目录结构：<out>/constant/polyMesh/{points,faces,owner,neighbour,boundary}

面全部是三角形，显示出来应该一眼能看出是三角面片。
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
    out = sys.argv[1] if len(sys.argv) > 1 else "of_tet_case"
    mesh_dir = os.path.join(out, "constant", "polyMesh")
    os.makedirs(mesh_dir, exist_ok=True)

    # 立方体 8 个顶点（边长 1）
    pts = [
        (0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0),
        (0, 0, 1), (1, 0, 1), (0, 1, 1), (1, 1, 1),
    ]
    # 沿对角线 0-7 的 6 四面体分解
    tets = [
        (0, 1, 3, 7), (0, 3, 2, 7), (0, 2, 6, 7),
        (0, 6, 4, 7), (0, 4, 5, 7), (0, 5, 1, 7),
    ]

    # 收集所有面，key 用排序后的三元组
    face_map = {}
    face_order = []
    for ci, tet in enumerate(tets):
        for tri in ((0, 1, 2), (0, 1, 3), (0, 2, 3), (1, 2, 3)):
            v = (tet[tri[0]], tet[tri[1]], tet[tri[2]])
            key = tuple(sorted(v))
            if key not in face_map:
                face_map[key] = {"verts": v, "cells": []}
                face_order.append(key)
            face_map[key]["cells"].append(ci)

    internal = [k for k in face_order if len(face_map[k]["cells"]) == 2]
    boundary = [k for k in face_order if len(face_map[k]["cells"]) == 1]
    ordered = internal + boundary

    # faces
    lines = ["\n%d\n(\n" % len(ordered)]
    for k in ordered:
        v = face_map[k]["verts"]
        lines.append("3(%d %d %d)\n" % v)
    lines.append(")\n")
    write_foam(os.path.join(mesh_dir, "faces"), "faceList", "faces", "".join(lines))

    # owner / neighbour
    own = [face_map[k]["cells"][0] for k in ordered]
    nei = [face_map[k]["cells"][1] for k in internal]
    write_foam(os.path.join(mesh_dir, "owner"), "labelList", "owner",
               "\n%d\n(\n" % len(own) + "".join("%d\n" % c for c in own) + ")\n")
    write_foam(os.path.join(mesh_dir, "neighbour"), "labelList", "neighbour",
               "\n%d\n(\n" % len(nei) + "".join("%d\n" % c for c in nei) + ")\n")

    # boundary：边界面全部归一个 patch
    n_bnd = len(boundary)
    bnd = "\n1\n(\n    walls\n    {\n        type wall;\n"
    bnd += "        nFaces %d;\n        startFace %d;\n    }\n)\n" % (n_bnd, len(internal))
    write_foam(os.path.join(mesh_dir, "boundary"), "polyBoundaryMesh", "boundary", bnd)

    # points
    plines = ["\n%d\n(\n" % len(pts)]
    for p in pts:
        plines.append("(%g %g %g)\n" % p)
    plines.append(")\n")
    write_foam(os.path.join(mesh_dir, "points"), "vectorField", "points", "".join(plines))

    print("cells=%d faces=%d internal=%d boundary=%d"
          % (len(tets), len(ordered), len(internal), len(boundary)))
    print("written to %s" % mesh_dir)


if __name__ == "__main__":
    main()