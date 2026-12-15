// OpenFOAM polyMesh → .mvpack
//
// 只做 ASCII 格式。边界面的归属靠 owner 单元决定：
// 一个三角形分到其所属单元所在的块里。
#include "meshview/import_openfoam.h"
#include "meshview/pack_io.h"
#include "meshview/octree.h"
#include "meshview/quality.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <utility>
#include <map>
#include <vector>
#include <string>
#include <algorithm>

namespace mvw {

OpenFoamPackOptions::OpenFoamPackOptions()
    : max_cells_per_block(500000), verbose(true) {}

StructPackParams::StructPackParams() : cell(0.0) {
    for (int i = 0; i < 3; ++i) { dim[i] = 0; origin[i] = 0.0; }
}

// ---------------------------------------------------------------------------
// v11：从面表反推「单元 → 面」。用 CSR（计数 + 前缀和 + 填充）而不是
// vector<vector>：后者每个单元一个 vector，亿级单元光容器开销就上 GB。
// 这里只占 (单元数 + 2×面数) × 4 字节，且可以按块继续流式处理。
// ---------------------------------------------------------------------------
static Status derive_cell_faces(const OpenFoamMesh& mesh, u64 ncell,
                                std::vector<u32>& out_off,
                                std::vector<u32>& out_face) {
    const size_t n = (size_t)ncell;
    out_off.clear();
    out_face.clear();
    if (n == 0) return kOk;
    out_off.assign(n + 1, 0);
    const u64 nf = mesh.face_count();

    // 计数：owner 与 neighbour 各算一次
    for (u64 f = 0; f < nf; ++f) {
        const u32 owner = (f < mesh.face_owner.size())
                          ? mesh.face_owner[(size_t)f] : 0xFFFFFFFFu;
        const u32 nb = (f < mesh.face_neighbour.size())
                       ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu;
        if (owner < ncell) out_off[(size_t)owner + 1]++;
        if (nb != 0xFFFFFFFFu && nb < ncell) out_off[(size_t)nb + 1]++;
    }
    for (size_t c = 0; c < n; ++c) out_off[c + 1] += out_off[c];

    // 填充：out_off 先当游标用，填完再还原成前缀和
    out_face.resize(out_off[n]);
    std::vector<u32> cur(out_off.begin(), out_off.end() - 1);
    for (u64 f = 0; f < nf; ++f) {
        const u32 owner = (f < mesh.face_owner.size())
                          ? mesh.face_owner[(size_t)f] : 0xFFFFFFFFu;
        const u32 nb = (f < mesh.face_neighbour.size())
                       ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu;
        if (owner < ncell) out_face[cur[(size_t)owner]++] = (u32)f;
        if (nb != 0xFFFFFFFFu && nb < ncell) out_face[cur[(size_t)nb]++] = (u32)f;
    }
    return kOk;
}

// ---------------------------------------------------------------------------
// v10：一个块的单元拓扑。
// 顶点区写块内全部节点的量化坐标（u16 x3，stride 6），附加区写
// CellTopoAux + 单元节点偏移 + 局部节点号 + 全局单元号。
// ---------------------------------------------------------------------------
static Status build_cell_topo_block(const OpenFoamMesh& mesh,
                                    const std::vector<u32>& cell_off,
                                    const std::vector<u32>& cell_nodes,
                                    const std::vector<u32>* cf_off,
                                    const std::vector<u32>* cf_face,
                                    const std::vector<u64>& cell_order,
                                    const BlockSplit& blk,
                                    std::vector<u32>& stamp,
                                    std::vector<u32>& local,
                                    u32 stamp_id,
                                    bool want_node_map,
                                    std::vector<u16>& verts,
                                    std::vector<u8>& aux,
                                    BlockRecord& rec) {
    const u64 npt = mesh.point_count();
    const u32 ncell = (u32)blk.cell_count;
    verts.clear();
    aux.clear();
    if (ncell == 0) return kOk;
    const bool use_csr = (cf_off && cf_face && cf_off->size() >= 2);
    if (!use_csr && cell_off.size() < 2) return kOk;

    std::vector<u32> nodes;            // 局部号 -> 全局节点号
    std::vector<u32> cell_off_local;
    std::vector<u32> cell_node_local;
    std::vector<u32> cell_global;
    nodes.reserve((size_t)ncell);
    cell_off_local.reserve((size_t)ncell + 1);
    cell_node_local.reserve((size_t)ncell * 8);
    cell_global.reserve(ncell);
    cell_off_local.push_back(0);

    BBox3d bb;
    u32 max_npe = 0;

    for (u32 k = 0; k < ncell; ++k) {
        const u64 ci = cell_order[(size_t)(blk.cell_begin + k)];
        cell_global.push_back((u32)ci);
        u32 npe = 0;
        auto add_node = [&](u32 g) {
            if (g >= npt) return;
            // 这里要同时满足两件事，混在一起写会出错：
            //   1) 块内登记：一个节点只进 nodes 一次，局部号固定；
            //   2) 单元内去重：同一个节点被相邻面重复引用时不能重复进本单元，
            //      否则一个四面体会被记成 12 个节点（3 节点 × 4 面），棱模板全对不上。
            // stamp 是块级标记（同一块里所有单元共用 stamp_id），只能管第 1 件事；
            // 第 2 件事在单元范围内线性查一次即可，单元节点数最多几十个。
            if (stamp[(size_t)g] != stamp_id) {
                stamp[(size_t)g] = stamp_id;
                local[(size_t)g] = (u32)nodes.size();
                nodes.push_back(g);
                bb.expand(Vec3d(mesh.points[(size_t)g * 3 + 0],
                                mesh.points[(size_t)g * 3 + 1],
                                mesh.points[(size_t)g * 3 + 2]));
            }
            const u32 ln = local[(size_t)g];
            const u32 begin = cell_off_local.back();
            for (u32 q = begin; q < (u32)cell_node_local.size(); ++q)
                if (cell_node_local[(size_t)q] == ln) return;
            cell_node_local.push_back(ln);
            ++npe;
        };
        if (use_csr) {
            if (ci + 1 >= (u64)cf_off->size()) return kCorrupt;
            for (u32 q = (*cf_off)[(size_t)ci]; q < (*cf_off)[(size_t)ci + 1]; ++q) {
                const u32 f = (*cf_face)[(size_t)q];
                if (f >= (u32)mesh.face_count()) continue;
                const u32 fb = mesh.face_offsets[(size_t)f];
                const u32 fe = mesh.face_offsets[(size_t)f + 1];
                for (u32 j = fb; j < fe; ++j) add_node(mesh.face_verts[(size_t)j]);
            }
        } else {
            if (ci + 1 >= (u64)cell_off.size()) return kCorrupt;
            const u32 b = cell_off[(size_t)ci];
            const u32 e = cell_off[(size_t)ci + 1];
            for (u32 j = b; j < e; ++j) {
                if ((size_t)j >= cell_nodes.size()) break;
                add_node(cell_nodes[(size_t)j]);
            }
        }
        if (npe > max_npe) max_npe = npe;
        cell_off_local.push_back((u32)cell_node_local.size());
    }
    if (nodes.empty()) { verts.clear(); return kOk; }

    const Vec3d ex = bb.extent();
    const f64 sx = ex.x > 0 ? ex.x / 65535.0 : 1.0;
    const f64 sy = ex.y > 0 ? ex.y / 65535.0 : 1.0;
    const f64 sz = ex.z > 0 ? ex.z / 65535.0 : 1.0;

    verts.assign((size_t)nodes.size() * 3, 0);
    for (size_t i = 0; i < nodes.size(); ++i) {
        const u32 g = nodes[i];
        verts[i * 3 + 0] = (u16)((mesh.points[(size_t)g * 3 + 0] - bb.mn.x) / sx + 0.5);
        verts[i * 3 + 1] = (u16)((mesh.points[(size_t)g * 3 + 1] - bb.mn.y) / sy + 0.5);
        verts[i * 3 + 2] = (u16)((mesh.points[(size_t)g * 3 + 2] - bb.mn.z) / sz + 0.5);
    }

    const u32 hdr = (u32)sizeof(CellTopoAux);
    const u32 off_coff = hdr;
    const u32 off_cnode = off_coff + (u32)(cell_off_local.size() * 4);
    const u32 off_cglob = off_cnode + (u32)(cell_node_local.size() * 4);
    const u32 off_nglob = want_node_map
                          ? (off_cglob + (u32)(cell_global.size() * 4)) : 0u;
    const size_t aux_bytes = (size_t)off_cglob + (size_t)cell_global.size() * 4
                             + (want_node_map ? (size_t)nodes.size() * 4 : 0);
    aux.assign(aux_bytes, 0);

    CellTopoAux* th = (CellTopoAux*)aux.data();
    th->ncell = ncell;
    th->nnode = (u32)nodes.size();
    th->off_cell_off = off_coff;
    th->off_cell_node = off_cnode;
    th->off_cell_global = off_cglob;
    th->off_node_global = off_nglob;
    th->max_npe = max_npe;
    u32* coff = (u32*)(aux.data() + off_coff);
    for (size_t i = 0; i < cell_off_local.size(); ++i) coff[i] = cell_off_local[i];
    u32* cnode = (u32*)(aux.data() + off_cnode);
    for (size_t i = 0; i < cell_node_local.size(); ++i) cnode[i] = cell_node_local[i];
    u32* cglob = (u32*)(aux.data() + off_cglob);
    for (size_t i = 0; i < cell_global.size(); ++i) cglob[i] = cell_global[i];
    if (want_node_map) {
        u32* nglob = (u32*)(aux.data() + off_nglob);
        for (size_t i = 0; i < nodes.size(); ++i) nglob[i] = nodes[i];
    }

    rec.cell_begin = blk.cell_begin;
    rec.cell_count = blk.cell_count;
    rec.origin[0] = bb.mn.x; rec.origin[1] = bb.mn.y; rec.origin[2] = bb.mn.z;
    rec.scale[0] = (f32)sx; rec.scale[1] = (f32)sy; rec.scale[2] = (f32)sz;
    rec.bbox[0] = bb.mn.x; rec.bbox[1] = bb.mn.y; rec.bbox[2] = bb.mn.z;
    rec.bbox[3] = bb.mx.x; rec.bbox[4] = bb.mx.y; rec.bbox[5] = bb.mx.z;
    return kOk;
}

Status pack_openfoam_to_mvpack(const char* polyMeshDir, const char* outPath,
                               const OpenFoamPackOptions& opt) {
    if (!polyMeshDir || !outPath) return kInvalidArg;

    OpenFoamMesh mesh;
    Status st = read_openfoam_polymesh(polyMeshDir, mesh);
    if (st != kOk) {
        log_error("读取 polyMesh 失败: %s", status_name(st));
        return st;
    }
    if (opt.verbose) {
        log_info("polyMesh: points=%llu faces=%llu cells=%llu",
                 (unsigned long long)mesh.point_count(),
                 (unsigned long long)mesh.face_count(),
                 (unsigned long long)mesh.cell_count());
    }

    // R6：polyMesh 没有单元节点表，六面体的 8 个角点要从面表反推，
    // 才写得出 4 条质量场。MVW_QUALITY=0 时整段跳过（也就不必做这次遍历）。
    bool want_quality = true;
    if (const char* e = std::getenv("MVW_QUALITY")) {
        if (e[0] == '0') want_quality = false;
    }
    PackExtras ex;
    std::vector<u32> hex_off, hex_nodes, hex_ids;
    u64 hex_count = 0, hex_skipped = 0;
    // 超过质量场上限时不做这次遍历：打包器会按 qmax 跳过质量场，
    // 先造一份全网格的 8 节点表只是白占内存。
    if (want_quality && (u64)mesh.cell_count() <= (u64)quality_max_cells()) {
        const Status hs = openfoam_hex_cells(mesh, hex_off, hex_nodes, hex_ids,
                                             hex_count, hex_skipped);
        if (hs != kOk) {
            log_warn("六面体角点反推失败(%s)，跳过质量场", status_name(hs));
        } else {
            if (opt.verbose)
                log_info("hex 反推: %llu 个六面体单元，%llu 个跳过（非 6 面 × 4 节点）",
                         (unsigned long long)hex_count,
                         (unsigned long long)hex_skipped);
            if (hex_count > 0) {
                ex.partial_cell_offsets = &hex_off;
                ex.partial_cell_nodes = &hex_nodes;
                ex.partial_cell_ids = &hex_ids;
            }
        }
    }
    return pack_faces_to_mvpack(mesh, outPath, opt, want_quality ? &ex : 0);
}

// 通用入口：只要拿到「节点坐标 + 面表 + owner/neighbour」就能打包，
// 不关心它来自哪个格式的解析器（OpenFOAM、CGNS 或别的）。
Status pack_faces_to_mvpack(const OpenFoamMesh& mesh, const char* outPath,
                            const OpenFoamPackOptions& opt,
                            const PackExtras* extras) {
    if (!outPath) return kInvalidArg;
    Status st = kOk;

    std::vector<u32> btris;
    u64 bfaces = 0;
    st = openfoam_boundary_triangles(mesh, btris, bfaces);
    if (st != kOk) return st;

    // v11：结构化索引空间路径。跳过单元中心与八叉树：中心数组本身在 1 亿单元
    // 时就是 2.4 GB，结构化网格按索引区间切块即可（设计文档 §3.3 的原意）。
    const bool sgrid = (extras && extras->structured && extras->structured_points &&
                        extras->cell_dim[0] && extras->cell_dim[1] && extras->cell_dim[2]);
    const bool s_uniform = sgrid && extras->struct_params != 0;
    const u32 snx = sgrid ? extras->cell_dim[0] : 0;
    const u32 sny = sgrid ? extras->cell_dim[1] : 0;
    const u32 snz = sgrid ? extras->cell_dim[2] : 0;
    const f64* spoints = sgrid ? extras->structured_points->data() : 0;
    const u32 sni = snx + 1, snj = sny + 1;

    u64 ncell = mesh.cell_count();
    if (sgrid) ncell = (u64)snx * sny * snz;
    if (ncell == 0) return kCorrupt;

    struct SBlock {
        u32 i0, i1, j0, j1, k0, k1;
    };
    std::vector<SBlock> sblocks;
    std::vector<u32> iblk, jblk, kblk;      // 索引 → 块号（三个轴的组合成块号）
    u32 sxs = 1, sys = 1, szs = 1;

    std::vector<f64> centers;
    OctreeResult ot;
    std::vector<u32> block_of_cell;

    if (sgrid) {
        const u64 maxc = opt.max_cells_per_block ? opt.max_cells_per_block : 500000u;
        u64 per = (u64)snx * sny * snz;
        int guard = 0;
        while (per > maxc && guard++ < 4096) {
            const double cx = (double)snx / sxs;
            const double cy = (double)sny / sys;
            const double cz = (double)snz / szs;
            if (cx >= cy && cx >= cz && sxs < snx) ++sxs;
            else if (cy >= cz && sys < sny) ++sys;
            else if (szs < snz) ++szs;
            else if (sxs < snx) ++sxs;
            else if (sys < sny) ++sys;
            else break;
            per = (u64)((snx + sxs - 1) / sxs) * ((sny + sys - 1) / sys) *
                  ((snz + szs - 1) / szs);
        }

        iblk.resize(snx);
        jblk.resize(sny);
        kblk.resize(snz);
        sblocks.clear();
        for (u32 bk = 0; bk < szs; ++bk) {
            const u32 k0 = (u32)((u64)bk * snz / szs);
            const u32 k1 = (u32)((u64)(bk + 1) * snz / szs);
            for (u32 k = k0; k < k1; ++k) kblk[k] = bk;
            for (u32 bj = 0; bj < sys; ++bj) {
                const u32 j0 = (u32)((u64)bj * sny / sys);
                const u32 j1 = (u32)((u64)(bj + 1) * sny / sys);
                for (u32 j = j0; j < j1; ++j) jblk[j] = bj;
                for (u32 bi = 0; bi < sxs; ++bi) {
                    const u32 i0 = (u32)((u64)bi * snx / sxs);
                    const u32 i1 = (u32)((u64)(bi + 1) * snx / sxs);
                    for (u32 i = i0; i < i1; ++i) iblk[i] = bi;

                    SBlock sb;
                    sb.i0 = i0; sb.i1 = i1; sb.j0 = j0; sb.j1 = j1; sb.k0 = k0; sb.k1 = k1;
                    sblocks.push_back(sb);

                    BBox3d bb;
                    for (u32 kk = k0; kk <= k1; ++kk)
                        for (u32 jj = j0; jj <= j1; ++jj)
                            for (u32 ii = i0; ii <= i1; ++ii) {
                                const u64 v = ((u64)kk * snj + jj) * sni + ii;
                                bb.expand(Vec3d(spoints[v * 3 + 0],
                                                spoints[v * 3 + 1],
                                                spoints[v * 3 + 2]));
                            }
                    BlockSplit b;
                    b.cell_begin = 0;
                    b.cell_count = (u64)(i1 - i0) * (j1 - j0) * (k1 - k0);
                    b.bbox = bb;
                    b.depth = 0;
                    ot.blocks.push_back(b);
                }
            }
        }
        if (opt.verbose)
            log_info("结构化分块: %ux%ux%u → %u 块", snx, sny, snz,
                     (unsigned)ot.blocks.size());
    } else {
        if (extras && extras->cell_centers &&
            extras->cell_centers->size() >= (size_t)mesh.cell_count() * 3) {
            // 调用方已经算好了（CGNS 按单元节点平均比按边界推准）
            centers = *extras->cell_centers;
        } else {
            st = openfoam_cell_centers(mesh, centers);
            if (st != kOk) return st;
        }

        CellCenters cc;
        cc.xyz = centers.data();
        cc.count = ncell;

        OctreeParams op;
        op.max_cells_per_block = opt.max_cells_per_block;

        st = build_octree(cc, op, ot);
        if (st != kOk) return st;
        if (opt.verbose)
            log_info("分块完成: %zu 块", ot.blocks.size());

        // 块号：按重排后的新下标 → 块
        block_of_cell.assign((size_t)ncell, 0);
        for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
            const BlockSplit& b = ot.blocks[bi];
            for (u64 k = b.cell_begin; k < b.cell_begin + b.cell_count; ++k)
                block_of_cell[(size_t)ot.cell_order[(size_t)k]] = (u32)bi;
        }
    }

    // ---- 每个边界面所属单元 → 块 ----
    // 面列表顺序与 face_owner 一致，但三角化跳过了内部面，所以直接扫面。
    const u64 nf = mesh.face_count();
    std::vector<std::vector<u32> > block_tris(ot.blocks.size());
    // 原始图元的边（成对存放）。四边形给 4 条、三角形给 3 条，
    // 这样线框里不会出现“四边形中间多一条对角线”。
    std::vector<std::vector<u32> > block_edges(ot.blocks.size());
    // 面附加表：每面一个 u32 = 所属单元号（低 28 位）| 原始顶点数（高 4 位）。
    // 顶点数让拾取能准确报“这是四边形还是三角形”，混合包里不能靠猜。
    std::vector<std::vector<u32> > block_faceaux(ot.blocks.size());
    // BC 分组：每个三角形属于哪个 BC（下标与三角形编号对齐），
    // 以及本块出现了哪些 BC。实体树靠它按边界条件分组显隐。
    const u32 nbc = (extras && extras->face_bc)
                    ? (u32)extras->bc_names.size() : 0u;
    std::vector<std::vector<u32> > block_tri_bc(ot.blocks.size());
    // v9：按三角形记录所属单元。以前归到 block_faceaux（按原面一个），
    // 打包时却按三角形序号去取，四边形面拆成两个三角形后就错位了，
    // quad->cell 整张表跟着错，拾取单元号也对不上。
    std::vector<std::vector<u32> > block_tri_cell(ot.blocks.size());
    std::vector<std::vector<u32> > block_bc_list(ot.blocks.size());
    for (u64 f = 0; f < nf; ++f) {
        const bool boundary = (f >= mesh.face_neighbour.size()) ||
                              (mesh.face_neighbour[(size_t)f] == 0xFFFFFFFFu);
        if (!boundary) continue;
        if (f >= mesh.face_owner.size()) continue;
        const u32 cell = mesh.face_owner[(size_t)f];
        if ((u64)cell >= ncell) continue;
        u32 bi;
        if (sgrid) {
            const u32 ci = cell % snx;
            const u32 cj = (u32)(((u64)cell / snx) % sny);
            const u32 ck = (u32)((u64)cell / ((u64)snx * sny));
            if (ci >= snx || cj >= sny || ck >= snz) continue;
            bi = (kblk[ck] * sys + jblk[cj]) * sxs + iblk[ci];
        } else {
            bi = block_of_cell[(size_t)cell];
        }
        if (bi >= block_tris.size()) continue;

        const u32 b0 = mesh.face_offsets[(size_t)f];
        const u32 e0 = mesh.face_offsets[(size_t)f + 1];
        if (e0 < b0 + 3) continue;

        const u32 bc = (nbc && extras->face_bc && f < extras->face_bc->size())
                       ? (*extras->face_bc)[(size_t)f] : 0xFFFFFFFFu;

        std::vector<u32>& dst = block_tris[bi];
        u32 ntri = 0;
        for (u32 k = b0 + 1; k + 1 < e0; ++k) {
            dst.push_back(mesh.face_verts[b0]);
            dst.push_back(mesh.face_verts[k]);
            dst.push_back(mesh.face_verts[k + 1]);
            ++ntri;
        }
        std::vector<u32>& tbc = block_tri_bc[bi];
        for (u32 k = 0; k < ntri; ++k) tbc.push_back(bc);
        std::vector<u32>& tcell = block_tri_cell[bi];
        for (u32 k = 0; k < ntri; ++k)
            tcell.push_back((cell & 0x0FFFFFFFu) | (3u << 28));   // 三角形顶 3 个
        if (bc != 0xFFFFFFFFu) {
            std::vector<u32>& lst = block_bc_list[bi];
            if (std::find(lst.begin(), lst.end(), bc) == lst.end()) lst.push_back(bc);
        }

        std::vector<u32>& ev = block_edges[bi];
        const u32 nv = e0 - b0;
        for (u32 k = 0; k < nv; ++k) {
            ev.push_back(mesh.face_verts[b0 + k]);
            ev.push_back(mesh.face_verts[b0 + ((k + 1) % nv)]);
        }
        // 面附加表：单元号 + 原始顶点数（最高 15 以内就够）
        block_faceaux[bi].push_back((cell & 0x0FFFFFFFu) | ((nv & 0xFu) << 28));
    }

    // ---- 打包 ----
    FileHeader h;
    std::memset(&h, 0, sizeof(h));
    std::memcpy(h.magic, kPackMagic, 8);
    h.version      = kPackVersion;
    // 混合判定：面的顶点数里既有三角形又有四边形以上，说明结构区与非结构区并存
    {
        u64 n_tri = 0, n_quad = 0;
        for (u64 fi = 0; fi < mesh.face_count(); ++fi) {
            const u32 k = mesh.face_offsets[(size_t)fi + 1] - mesh.face_offsets[(size_t)fi];
            if (k == 3) ++n_tri;
            else if (k >= 4) ++n_quad;
        }
        h.grid_type = (n_tri > 0 && n_quad > 0) ? kGridHybrid : kGridUnstructured;
    }
    // 调用方知道的比面表更多（比如“这是结构化 Zone”），以调用方为准
    if (extras && extras->grid_type >= 0) h.grid_type = (u32)extras->grid_type;
    h.cell_count   = ncell;
    h.node_count   = mesh.point_count();
    h.face_count   = bfaces;
    h.unit_scale   = 1.0;
    h.max_block_id = (u32)ot.blocks.size();

    BBox3d gb;
    for (u64 i = 0; i + 2 < mesh.points.size(); i += 3)
        gb.expand(Vec3d(mesh.points[(size_t)i], mesh.points[(size_t)i + 1], mesh.points[(size_t)i + 2]));
    h.bbox[0] = gb.mn.x; h.bbox[1] = gb.mn.y; h.bbox[2] = gb.mn.z;
    h.bbox[3] = gb.mx.x; h.bbox[4] = gb.mx.y; h.bbox[5] = gb.mx.z;

    // 结构化参数（可选）：只有均匀轴对齐格才给，切片几何直接靠它生成。
    // 单元号也必须按 (k*ny + j)*nx + i 排，所以多 Zone 合并时调用方不会给。
    if (extras && extras->struct_params) {
        const StructPackParams& sp = *extras->struct_params;
        if (sp.dim[0] && sp.dim[1] && sp.dim[2] && sp.cell > 0.0 &&
            (u64)sp.dim[0] * sp.dim[1] * sp.dim[2] == ncell) {
            h.dim[0] = sp.dim[0]; h.dim[1] = sp.dim[1]; h.dim[2] = sp.dim[2];
            h.grid_origin[0] = sp.origin[0];
            h.grid_origin[1] = sp.origin[1];
            h.grid_origin[2] = sp.origin[2];
            h.grid_cell = sp.cell;
        }
    }

    PackWriter w;
    w.set_header(h);

    // 实体表：根 → 每个块 → （每个 BC 的网格面 + 网格线 + 网格点）
    // 有 BC 分组时面按 BC 拆成多条记录，实体树里就能按边界条件单独显隐。
    std::vector<u32> block_ent(ot.blocks.size(), 0);
    std::vector<std::vector<u32> > bc_ent(ot.blocks.size());
    std::vector<u32> edge_ent(ot.blocks.size(), 0);
    std::vector<u32> point_ent(ot.blocks.size(), 0);
    {
        EntityRecord ent;
        std::memset(&ent, 0, sizeof(ent));
        ent.id = 0;
        ent.type = kEntityRoot;
        ent.parent = kNoEntity;
        std::strncpy(ent.name, "Mesh", sizeof(ent.name) - 1);
        ent.bbox[0] = gb.mn.x; ent.bbox[1] = gb.mn.y; ent.bbox[2] = gb.mn.z;
        ent.bbox[3] = gb.mx.x; ent.bbox[4] = gb.mx.y; ent.bbox[5] = gb.mx.z;
        st = w.add_entity(ent);
        if (st != kOk) return st;

        u32 next_id = 1;
        for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
            const BlockSplit& b = ot.blocks[bi];
            EntityRecord be;
            std::memset(&be, 0, sizeof(be));
            be.id = next_id++;
            be.type = kEntityBlock;
            be.parent = 0;
            std::snprintf(be.name, sizeof(be.name), "Block %04llu",
                          (unsigned long long)(bi + 1));
            be.bbox[0] = b.bbox.mn.x; be.bbox[1] = b.bbox.mn.y; be.bbox[2] = b.bbox.mn.z;
            be.bbox[3] = b.bbox.mx.x; be.bbox[4] = b.bbox.mx.y; be.bbox[5] = b.bbox.mx.z;
            st = w.add_entity(be);
            if (st != kOk) return st;
            block_ent[bi] = be.id;

            // BC 子实体：取文件里的 BC 名
            bc_ent[bi].resize(block_bc_list[bi].size(), 0);
            for (size_t k = 0; k < block_bc_list[bi].size(); ++k) {
                const u32 bcid = block_bc_list[bi][k];
                EntityRecord ce;
                std::memset(&ce, 0, sizeof(ce));
                ce.id = next_id++;
                ce.type = kEntityMeshSurface;
                ce.parent = be.id;
                const char* nm = (bcid < extras->bc_names.size())
                                 ? extras->bc_names[bcid].c_str() : "patch";
                std::snprintf(ce.name, sizeof(ce.name), "%s", nm);
                ce.bbox[0] = be.bbox[0]; ce.bbox[1] = be.bbox[1]; ce.bbox[2] = be.bbox[2];
                ce.bbox[3] = be.bbox[3]; ce.bbox[4] = be.bbox[4]; ce.bbox[5] = be.bbox[5];
                st = w.add_entity(ce);
                if (st != kOk) return st;
                bc_ent[bi][k] = ce.id;
            }

            const char* kids[2] = { "edges", "nodes" };
            const u32 ktypes[2] = { kEntityCadLine, kEntityCadPoint };
            for (int c = 0; c < 2; ++c) {
                EntityRecord ce;
                std::memset(&ce, 0, sizeof(ce));
                ce.id = next_id++;
                ce.type = ktypes[c];
                ce.parent = be.id;
                std::snprintf(ce.name, sizeof(ce.name), "%s", kids[c]);
                ce.bbox[0] = be.bbox[0]; ce.bbox[1] = be.bbox[1]; ce.bbox[2] = be.bbox[2];
                ce.bbox[3] = be.bbox[3]; ce.bbox[4] = be.bbox[4]; ce.bbox[5] = be.bbox[5];
                st = w.add_entity(ce);
                if (st != kOk) return st;
                if (c == 0) edge_ent[bi] = ce.id;
                else        point_ent[bi] = ce.id;
            }
        }
    }

    const u64 npt = mesh.point_count();
    std::vector<u32> stamp;
    std::vector<u32> local;
    try {
        stamp.assign((size_t)npt, 0);
        local.resize((size_t)npt);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    std::vector<u16> verts;
    std::vector<u32> idx;
    std::vector<u32> nodes;

    // ---- v11：块内单元拓扑（可选）。调用方给了就用；没给就从面表反推。----
    // 体积按 46 字节/单元估。亿级真实非结构会到 4.6 GB，默认超过 2 GB 就不写，
    // 用 MVW_CELL_TOPO=1 强制、=0 关闭。
    bool want_topo = (std::getenv("MVW_NO_CELL_TOPO") == 0);
    bool topo_forced = false;
    if (const char* e = std::getenv("MVW_CELL_TOPO")) {
        if (e[0] == '0') want_topo = false;
        else if (e[0] == '1') { want_topo = true; topo_forced = true; }
    }
    if (want_topo && !sgrid) {
        // 均匀轴对齐格靠 header 的 dim/grid_cell 就能切，不需要再存一份拓扑。
        if (extras && extras->struct_params) want_topo = false;
    }
    if (want_topo && !sgrid) {
        const u64 est = ncell * 46ull;
        if (!topo_forced && est > (2ull << 30)) {
            want_topo = false;
            log_warn("单元拓扑预计 %.1f GB，超过 2 GB 预算，默认跳过（MVW_CELL_TOPO=1 可强制）",
                     (double)est / 1073741824.0);
        }
    }
    const std::vector<u32>* topo_off = (extras && want_topo) ? extras->cell_offsets : 0;
    const std::vector<u32>* topo_nodes = (extras && want_topo) ? extras->cell_nodes : 0;
    // 从面表反推时先建「单元 → 面」的 CSR，再按块流式生成。没有 500 万硬上限。
    std::vector<u32> cf_off;
    std::vector<u32> cf_face;
    if (want_topo && !sgrid && (!topo_off || !topo_nodes || topo_off->empty())) {
        if (derive_cell_faces(mesh, ncell, cf_off, cf_face) != kOk) {
            cf_off.clear();
            cf_face.clear();
        }
    }
    // 节点映射只在包里真有节点场时才写，省 4 字节/节点。
    bool has_node_field = false;
    if (extras) {
        for (size_t i = 0; i < extras->fields.size(); ++i)
            if (extras->fields[i].assoc == kAssocNode) has_node_field = true;
        if (!extras->node_fields.empty()) has_node_field = true;
    }
    const u32 topo_stamp_base = (u32)ot.blocks.size() + 1;
    u64 topo_cells = 0;
    u64 topo_bytes = 0;
    const std::vector<u32> kNoVec;

    u64 total_vb = 0, total_ib = 0, built = 0;

    // 每个块写一条 kGeomCellTopo 记录。没有边界面的内部块也要写，
    // 否则它只能被拾取到却永远看不见，也切不出切片。
    auto write_cell_topo = [&](size_t bi) -> Status {
        const bool use_csr = !cf_off.empty();
        if (!use_csr && (!topo_off || !topo_nodes || topo_off->empty())) return kOk;
        BlockRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        std::vector<u16> tv;
        std::vector<u8> ta;
        Status ts = build_cell_topo_block(
            mesh,
            use_csr ? kNoVec : *topo_off,
            use_csr ? kNoVec : *topo_nodes,
            use_csr ? &cf_off : 0,
            use_csr ? &cf_face : 0,
            ot.cell_order, ot.blocks[bi], stamp, local,
            topo_stamp_base + (u32)bi, has_node_field, tv, ta, rec);
        if (ts != kOk || tv.empty()) return ts;
        rec.id = (u32)bi;
        rec.kind = kGeomCellTopo;
        rec.lod = 0;
        rec.entity_id = block_ent[bi];
        rec.vertex_stride = 6;
        topo_cells += ot.blocks[bi].cell_count;
        topo_bytes += (u64)tv.size() * 2 + (u64)ta.size();
        return w.add_block(rec, tv.data(), (u64)tv.size() * 2, 0, 0,
                           ta.data(), (u64)ta.size());
    };

    // v11：结构化拓扑。只存块内节点坐标加索引空间描述，连接与全局号由查看器
    // 按 (i,j,k) 算术推出。均匀轴对齐格连这份都不写（header 的 dim/grid_cell 够用）。
    auto write_cell_topo_structured = [&](size_t bi) -> Status {
        if (s_uniform) return kOk;
        const SBlock& sb = sblocks[bi];
        const u32 bnx = sb.i1 - sb.i0 + 1;
        const u32 bny = sb.j1 - sb.j0 + 1;
        const u32 bnz = sb.k1 - sb.k0 + 1;
        const u64 nnode = (u64)bnx * bny * bnz;
        const u64 blk_cells = (u64)(sb.i1 - sb.i0) * (sb.j1 - sb.j0) * (sb.k1 - sb.k0);
        if (nnode == 0 || blk_cells == 0) return kOk;

        BBox3d bb;
        for (u32 kk = sb.k0; kk <= sb.k1; ++kk)
            for (u32 jj = sb.j0; jj <= sb.j1; ++jj)
                for (u32 ii = sb.i0; ii <= sb.i1; ++ii) {
                    const u64 v = ((u64)kk * snj + jj) * sni + ii;
                    bb.expand(Vec3d(spoints[v * 3 + 0], spoints[v * 3 + 1], spoints[v * 3 + 2]));
                }
        const Vec3d ex = bb.extent();
        const f64 sxq = ex.x > 0 ? ex.x / 65535.0 : 1.0;
        const f64 syq = ex.y > 0 ? ex.y / 65535.0 : 1.0;
        const f64 szq = ex.z > 0 ? ex.z / 65535.0 : 1.0;

        std::vector<u16> tv((size_t)nnode * 3, 0);
        for (u32 kk = 0; kk < bnz; ++kk)
            for (u32 jj = 0; jj < bny; ++jj)
                for (u32 ii = 0; ii < bnx; ++ii) {
                    const u64 g = ((u64)(sb.k0 + kk) * snj + (sb.j0 + jj)) * sni + (sb.i0 + ii);
                    const u64 l = ((u64)kk * bny + jj) * bnx + ii;
                    tv[(size_t)l * 3 + 0] = (u16)((spoints[g * 3 + 0] - bb.mn.x) / sxq + 0.5);
                    tv[(size_t)l * 3 + 1] = (u16)((spoints[g * 3 + 1] - bb.mn.y) / syq + 0.5);
                    tv[(size_t)l * 3 + 2] = (u16)((spoints[g * 3 + 2] - bb.mn.z) / szq + 0.5);
                }

        std::vector<u8> ta(sizeof(CellTopoAux), 0);
        CellTopoAux* th = (CellTopoAux*)ta.data();
        th->ncell = (u32)blk_cells;
        th->nnode = (u32)nnode;
        th->format = 1;
        th->max_npe = 8;
        th->sdim[0] = sb.i1 - sb.i0;
        th->sdim[1] = sb.j1 - sb.j0;
        th->sdim[2] = sb.k1 - sb.k0;
        th->sbase[0] = sb.i0; th->sbase[1] = sb.j0; th->sbase[2] = sb.k0;
        th->snode[0] = bnx; th->snode[1] = bny; th->snode[2] = bnz;
        th->nbase[0] = sb.i0; th->nbase[1] = sb.j0; th->nbase[2] = sb.k0;
        th->gcell[0] = snx; th->gcell[1] = sny; th->gcell[2] = snz;
        th->gnode[0] = sni; th->gnode[1] = snj; th->gnode[2] = snz + 1;

        BlockRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        rec.id = (u32)bi;
        rec.kind = kGeomCellTopo;
        rec.lod = 0;
        rec.entity_id = block_ent[bi];
        rec.vertex_stride = 6;
        rec.cell_count = blk_cells;
        rec.origin[0] = bb.mn.x; rec.origin[1] = bb.mn.y; rec.origin[2] = bb.mn.z;
        rec.scale[0] = (f32)sxq; rec.scale[1] = (f32)syq; rec.scale[2] = (f32)szq;
        rec.bbox[0] = bb.mn.x; rec.bbox[1] = bb.mn.y; rec.bbox[2] = bb.mn.z;
        rec.bbox[3] = bb.mx.x; rec.bbox[4] = bb.mx.y; rec.bbox[5] = bb.mx.z;
        topo_cells += blk_cells;
        topo_bytes += (u64)tv.size() * 2 + (u64)ta.size();
        return w.add_block(rec, tv.data(), (u64)tv.size() * 2, 0, 0,
                           ta.data(), (u64)ta.size());
    };

    auto write_topo = [&](size_t bi) -> Status {
        return sgrid ? write_cell_topo_structured(bi) : write_cell_topo(bi);
    };

    for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
        const std::vector<u32>& tris = block_tris[bi];
        if (tris.empty()) {
            st = write_topo(bi);
            if (st != kOk) return st;
            continue;
        }
        const u32 stamp_id = (u32)(bi + 1);

        // 收集节点
        nodes.clear();
        u32 nlocal = 0;
        for (size_t i = 0; i < tris.size(); ++i) {
            const u32 v = tris[i];
            if (v >= npt) continue;
            if (stamp[(size_t)v] != stamp_id) {
                stamp[(size_t)v] = stamp_id;
                local[(size_t)v] = nlocal++;
                nodes.push_back(v);
            }
        }
        if (nlocal == 0) continue;

        // 块包围盒
        BBox3d bb;
        for (size_t i = 0; i < nodes.size(); ++i) {
            const u32 v = nodes[i];
            bb.expand(Vec3d(mesh.points[(size_t)v * 3 + 0],
                            mesh.points[(size_t)v * 3 + 1],
                            mesh.points[(size_t)v * 3 + 2]));
        }
        const Vec3d ex = bb.extent();
        const f64 sxq = ex.x > 0 ? ex.x / 65535.0 : 1.0;
        const f64 syq = ex.y > 0 ? ex.y / 65535.0 : 1.0;
        const f64 szq = ex.z > 0 ? ex.z / 65535.0 : 1.0;

        verts.assign((size_t)nlocal * 4, 0);
        {
            // 节点标量（可选）：已归一化到 0..1，直接写进第 4 个 u16，云图用
            const std::vector<f32>* ns = (extras && extras->node_scalar &&
                                          extras->node_scalar->size() >= (size_t)npt)
                                         ? extras->node_scalar : 0;
            for (size_t i = 0; i < nodes.size(); ++i) {
                const u32 v = nodes[i];
                const u32 li = local[(size_t)v];
                const f64 px = mesh.points[(size_t)v * 3 + 0];
                const f64 py = mesh.points[(size_t)v * 3 + 1];
                const f64 pz = mesh.points[(size_t)v * 3 + 2];
                verts[(size_t)li * 4 + 0] = (u16)((px - bb.mn.x) / sxq + 0.5);
                verts[(size_t)li * 4 + 1] = (u16)((py - bb.mn.y) / syq + 0.5);
                verts[(size_t)li * 4 + 2] = (u16)((pz - bb.mn.z) / szq + 0.5);
                if (ns) {
                    f32 t = (*ns)[(size_t)v];
                    if (t < 0.0f) t = 0.0f;
                    if (t > 1.0f) t = 1.0f;
                    verts[(size_t)li * 4 + 3] = (u16)((f64)t * 65535.0 + 0.5);
                }
            }
        }

        // 索引
        idx.clear();
        idx.reserve(tris.size());
        for (size_t i = 0; i + 2 < tris.size(); i += 3) {
            const u32 a = tris[i], b = tris[i + 1], c = tris[i + 2];
            if (a >= npt || b >= npt || c >= npt) continue;
            idx.push_back(local[(size_t)a]);
            idx.push_back(local[(size_t)b]);
            idx.push_back(local[(size_t)c]);
        }
        if (idx.empty()) continue;

        BlockRecord base;
        std::memset(&base, 0, sizeof(base));
        base.id = (u32)bi;
        base.entity_id = block_ent[bi];
        base.grid_type = kGridUnstructured;
        base.cell_begin = ot.blocks[bi].cell_begin;
        base.cell_count = ot.blocks[bi].cell_count;
        base.index_type = kIndexU32;
        base.vertex_stride = 8;
        base.origin[0] = bb.mn.x; base.origin[1] = bb.mn.y; base.origin[2] = bb.mn.z;
        base.scale[0] = (f32)sxq; base.scale[1] = (f32)syq; base.scale[2] = (f32)szq;
        base.bbox[0] = bb.mn.x; base.bbox[1] = bb.mn.y; base.bbox[2] = bb.mn.z;
        base.bbox[3] = bb.mx.x; base.bbox[4] = bb.mx.y; base.bbox[5] = bb.mx.z;

        // 面：有 BC 分组时按 BC 拆成多条记录（实体树可以按边界条件显隐），
        // 否则整块一条。顶点只写一次，后续记录用 ref_record 共享。
        u32 first_face_rec = 0;
        {
            const std::vector<u32>& tbc = block_tri_bc[bi];
            const std::vector<u32>& bcl = block_bc_list[bi];
            const std::vector<u32>& tcell = block_tri_cell[bi];
            const size_t ngroups = bcl.empty() ? 1u : bcl.size();
            bool wrote_first = false;

            // v9：附加区带完整的 TopoAux 头与拓扑表。
            // 非结构网格的面是三角形，所以 face_edges_per = 3；
            // 单元 8 点表只对六面体有意义，这里不写（off_cell_nodes = 0）。
            // v10：第一组面上再挂一份「局部顶点 → 全局节点号」，变量切换要用。
            std::vector<u8> auxbuf;
            std::vector<u32> fe, enodes, efaces;
            auto build_aux = [&](const std::vector<u32>& gidx,
                                 const std::vector<u32>& cells,
                                 bool with_vmap) {
                fe.clear(); enodes.clear(); efaces.clear();
                const size_t ntri = gidx.size() / 3;
                fe.resize(ntri * 3);
                std::map<u64, u32> emap;
                for (size_t t = 0; t < ntri; ++t) {
                    const u32 v[3] = { gidx[t * 3], gidx[t * 3 + 1], gidx[t * 3 + 2] };
                    for (int k = 0; k < 3; ++k) {
                        u32 a = v[k], b2 = v[(k + 1) % 3];
                        if (a > b2) { u32 tmp = a; a = b2; b2 = tmp; }
                        const u64 key = ((u64)a << 32) | (u64)b2;
                        std::map<u64, u32>::iterator it = emap.find(key);
                        u32 e;
                        if (it == emap.end()) {
                            e = (u32)(enodes.size() / 2);
                            emap[key] = e;
                            enodes.push_back(a); enodes.push_back(b2);
                            efaces.push_back((u32)t); efaces.push_back(0xFFFFFFFFu);
                        } else {
                            e = it->second;
                            if (efaces[(size_t)e * 2 + 1] == 0xFFFFFFFFu)
                                efaces[(size_t)e * 2 + 1] = (u32)t;
                        }
                        fe[t * 3 + (size_t)k] = e;
                    }
                }
                u32 nedge = (u32)(enodes.size() / 2);
                // 拓扑表的边号/面号是 u16。超过 65535 就不写表，只留 quad->cell
                // 与顶点映射：宁可少一张表，也不让截断把拓扑悄悄写坏。
                const bool topo_fits = (ntri <= 65535u) && (nedge <= 65535u);
                if (!topo_fits) {
                    nedge = 0;
                    fe.clear(); enodes.clear(); efaces.clear();
                }
                const u32 vmap_bytes = with_vmap ? (u32)(nodes.size() * 4) : 0;
                auxbuf.assign((size_t)sizeof(TopoAux)
                              + cells.size() * 4
                              + (topo_fits ? ntri * 3 * 2 : 0)
                              + (size_t)nedge * 2 * 2
                              + (size_t)nedge * 2 * 2
                              + vmap_bytes, 0);
                TopoAux* th = (TopoAux*)auxbuf.data();
                th->nquad = (u32)ntri;
                th->nedge = nedge;
                th->off_quad_cell = (u32)sizeof(TopoAux);
                th->off_face_edge = th->off_quad_cell + (u32)cells.size() * 4;
                th->off_edge_node = th->off_face_edge + (topo_fits ? (u32)ntri * 3 * 2 : 0u);
                th->off_edge_face = th->off_edge_node + nedge * 2 * 2;
                th->off_cell_nodes = 0;
                th->face_edges_per = 3;
                th->off_vertex_node = with_vmap ? (th->off_edge_face + nedge * 2 * 2) : 0u;
                u32* qc = (u32*)(auxbuf.data() + th->off_quad_cell);
                for (size_t i = 0; i < cells.size(); ++i) qc[i] = cells[i];
                if (topo_fits) {
                    u16* pfe = (u16*)(auxbuf.data() + th->off_face_edge);
                    for (size_t i = 0; i < fe.size(); ++i) pfe[i] = (u16)fe[i];
                    u16* pen = (u16*)(auxbuf.data() + th->off_edge_node);
                    for (size_t i = 0; i < enodes.size(); ++i) pen[i] = (u16)enodes[i];
                    u16* pef = (u16*)(auxbuf.data() + th->off_edge_face);
                    for (size_t i = 0; i < efaces.size(); ++i)
                        pef[i] = (efaces[i] == 0xFFFFFFFFu) ? kTopoNoFace : (u16)efaces[i];
                }
                if (with_vmap && vmap_bytes) {
                    u32* vn = (u32*)(auxbuf.data() + th->off_vertex_node);
                    for (size_t i = 0; i < nodes.size(); ++i) vn[i] = nodes[i];
                }
                return std::make_pair((const void*)auxbuf.data(), (u64)auxbuf.size());
            };

            for (size_t gi = 0; gi < ngroups; ++gi) {
                const u32 gbc = bcl.empty() ? 0xFFFFFFFFu : bcl[gi];
                std::vector<u32> gidx;
                std::vector<u32> gcell;
                for (size_t t = 0; t + 2 < tris.size(); t += 3) {
                    const size_t ti = t / 3;
                    if (!bcl.empty()) {
                        const u32 t_bc = (ti < tbc.size()) ? tbc[ti] : 0xFFFFFFFFu;
                        if (t_bc != gbc) continue;
                    }
                    const u32 a = tris[t], b = tris[t + 1], c = tris[t + 2];
                    if (a >= npt || b >= npt || c >= npt) continue;
                    gidx.push_back(local[(size_t)a]);
                    gidx.push_back(local[(size_t)b]);
                    gidx.push_back(local[(size_t)c]);
                    if (ti < tcell.size()) gcell.push_back(tcell[ti]);
                }
                if (gidx.empty()) continue;

                BlockRecord r = base;
                r.kind = kGeomFace; r.lod = 0;
                if (!bcl.empty() && gi < bc_ent[bi].size())
                    r.entity_id = bc_ent[bi][gi];

                std::pair<const void*, u64> ax = build_aux(gidx, gcell, !wrote_first);
                if (!wrote_first) {
                    st = w.add_block(r, verts.data(), (u64)verts.size() * 2,
                                     gidx.data(), (u64)gidx.size() * 4,
                                     ax.first, ax.second);
                    if (st != kOk) return st;
                    total_vb += (u64)verts.size() * 2;
                    total_ib += (u64)gidx.size() * 4;
                    first_face_rec = w.block_count() - 1;
                    wrote_first = true;
                } else {
                    r.ref_record = first_face_rec + 1;   // 顶点复用第一条
                    st = w.add_block(r, 0, 0, gidx.data(), (u64)gidx.size() * 4,
                                     ax.first, ax.second);
                    if (st != kOk) return st;
                    total_ib += (u64)gidx.size() * 4;
                }
            }
        }
        (void)idx;
        const u32 face_rec = first_face_rec;

        // 边：按原始图元生成（四边形 4 条、三角形 3 条），去重后写入，
        // 顶点区复用面记录的，不重复存一份。
        {
            std::vector<u32>& ev = block_edges[bi];
            std::vector<u64> keys;
            keys.reserve(ev.size() / 2);
            for (size_t i = 0; i + 1 < ev.size(); i += 2) {
                u32 A = ev[i], B = ev[i + 1];
                if (A == B || A >= npt || B >= npt) continue;
                if (stamp[(size_t)A] != stamp_id || stamp[(size_t)B] != stamp_id) continue;
                if (A > B) { const u32 t = A; A = B; B = t; }
                keys.push_back(((u64)A << 32) | (u64)B);
            }
            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
            if (!keys.empty()) {
                for (u32 lv = 0; lv <= 4; ++lv) {
                    const size_t step = (size_t)1 << lv;
                    if (lv > 0 && keys.size() < step * 8) break;
                    std::vector<u32> eidx;
                    eidx.reserve(keys.size() / step * 2 + 2);
                    for (size_t i = 0; i < keys.size(); i += step) {
                        const u32 A = (u32)(keys[i] >> 32);
                        const u32 B = (u32)(keys[i] & 0xffffffffu);
                        eidx.push_back(local[(size_t)A]);
                        eidx.push_back(local[(size_t)B]);
                    }
                    BlockRecord re = base;
                    re.kind = kGeomEdge; re.lod = lv;
                    re.entity_id = edge_ent[bi];
                    re.ref_record = face_rec + 1;      // 顶点复用面记录
                    st = w.add_block(re, 0, 0, eidx.data(), (u64)eidx.size() * 4);
                    if (st != kOk) return st;
                    total_ib += (u64)eidx.size() * 4;
                }
            }
        }

        BlockRecord rp = base;
        rp.kind = kGeomPoint; rp.lod = 1;
        rp.entity_id = point_ent[bi];
        st = w.add_block(rp, verts.data(), (u64)verts.size() * 2, 0, 0);
        if (st != kOk) return st;
        total_vb += (u64)verts.size() * 2;

        st = write_topo(bi);
        if (st != kOk) return st;

        ++built;
    }

    // ---- 场数据（可选）----
    // 先写旧的 cell_fields / node_fields（合成网格与老调用方在用），
    // 再写 v10 的统一字段表。同名同关联只保留一份，避免打包后出现两条 Pressure。
    if (extras) {
        std::vector<std::string> added_name;
        std::vector<u32> added_assoc;

        auto add_one = [&](const std::string& name, u32 assoc,
                           const std::vector<f32>& vals) -> Status {
            if (vals.empty()) return kOk;
            const u64 want = (assoc == kAssocCell) ? ncell : npt;
            if ((u64)vals.size() != want) {
                log_warn("场 %s 长度 %llu 与%s数 %llu 不符，跳过",
                         name.c_str(), (unsigned long long)vals.size(),
                         assoc == kAssocCell ? "单元" : "节点", (unsigned long long)want);
                return kOk;
            }
            for (size_t i = 0; i < added_name.size(); ++i)
                if (added_assoc[i] == assoc && added_name[i] == name) return kOk;
            FieldRecord fr;
            std::memset(&fr, 0, sizeof(fr));
            std::strncpy(fr.name, name.c_str(), sizeof(fr.name) - 1);
            fr.assoc = assoc;
            fr.type  = kFieldScalar;
            fr.comps = 1;
            fr.count = (u64)vals.size();
            const Status s2 = w.add_field(fr, vals.data(), (u64)vals.size() * sizeof(f32));
            if (s2 == kOk) {
                added_name.push_back(name);
                added_assoc.push_back(assoc);
            }
            return s2;
        };

        for (int pass = 0; pass < 2; ++pass) {
            const std::vector<std::pair<std::string, std::vector<f32> > >& src =
                (pass == 0) ? extras->cell_fields : extras->node_fields;
            const u32 assoc = (pass == 0) ? kAssocCell : kAssocNode;
            for (size_t fi = 0; fi < src.size(); ++fi) {
                st = add_one(src[fi].first, assoc, src[fi].second);
                if (st != kOk) return st;
            }
        }
        for (size_t fi = 0; fi < extras->fields.size(); ++fi) {
            const PackField& pf = extras->fields[fi];
            st = add_one(pf.name, pf.assoc, pf.values);
            if (st != kOk) return st;
        }

        // ---- 单元质量场（可选，MVW_QUALITY=0 关闭）----
        // 两条路径都写同一组名字，数值口径共用 quality.cpp 的单单元公式：
        //   - 结构化索引空间（sgrid）：按本次打包调用的局部单元尺寸 snx/sny/snz
        //     与节点坐标取 8 个角点，角点顺序与查看器结构化分支一致。多 Zone 在
        //     CGNS 读取层已 materialize 成显式单元表，不会走到这里；分块（sbase）
        //     只影响拓扑记录，不影响单元的全局编号。
        //   - 显式 cell_offsets / cell_nodes：CGNS 非结构 / 多面体。
        //   - 从面表反推（derive_cell_faces）：只建了「单元 → 面」的 CSR，
        //     一个单元的节点是按它所含面的数量拼起来的，没有固定顺序，不算。
        // 名字带 __ 前缀是约定：这些是查看器派生出来的量，不是求解器输出的
        // 物理场，但会出现在变量下拉框里，属于预期行为。
        bool want_quality = true;
        if (const char* e = std::getenv("MVW_QUALITY")) {
            if (e[0] == '0') want_quality = false;
        }
        if (want_quality) {
            const u32 qmax = quality_max_cells();
            if ((u64)ncell > (u64)qmax) {
                log_warn("单元数 %llu 超过质量场上限 %u（MVW_QUALITY_MAX_CELLS 可调），"
                         "跳过 __volume/__aspect/__skew/__jacobian",
                         (unsigned long long)ncell, qmax);
            } else if (sgrid) {
                CellQualityFlags qflags;
                CellQuality q;
                const Status qs = compute_structured_quality(snx, sny, snz, spoints, 3,
                                                             qflags, q);
                if (qs != kOk) {
                    log_warn("结构化单元质量计算失败(%s)，跳过 "
                             "__volume/__aspect/__skew/__jacobian",
                             status_name(qs));
                } else {
                    st = add_one("__volume", kAssocCell, q.volume);
                    if (st != kOk) return st;
                    st = add_one("__aspect", kAssocCell, q.aspect);
                    if (st != kOk) return st;
                    st = add_one("__skew", kAssocCell, q.skew);
                    if (st != kOk) return st;
                    st = add_one("__jacobian", kAssocCell, q.jacobian);
                    if (st != kOk) return st;
                }
            } else if (extras->cell_offsets && extras->cell_nodes &&
                       extras->cell_offsets->size() == (size_t)ncell + 1 &&
                       (u64)extras->cell_nodes->size() >=
                           (u64)(*extras->cell_offsets)[ncell]) {
                CellQualityFlags qflags;
                CellQuality q;
                const Status qs = compute_cell_quality(*extras->cell_offsets,
                                                       *extras->cell_nodes,
                                                       mesh.points, qflags,
                                                       extras->poly, q);
                if (qs != kOk) {
                    log_warn("单元质量计算失败(%s)，跳过 "
                             "__volume/__aspect/__skew/__jacobian",
                             status_name(qs));
                } else {
                    st = add_one("__volume", kAssocCell, q.volume);
                    if (st != kOk) return st;
                    st = add_one("__aspect", kAssocCell, q.aspect);
                    if (st != kOk) return st;
                    st = add_one("__skew", kAssocCell, q.skew);
                    if (st != kOk) return st;
                    st = add_one("__jacobian", kAssocCell, q.jacobian);
                    if (st != kOk) return st;
                    // R2：多面体的节点数不是 4/5/6/8，长宽比/畸变/雅可比没有定义，
                    // 只有 __volume 是有效值。数量按节点数统计（= NFACE 出来的真多面体）。
                    if (extras->poly) {
                        const std::vector<u32>& co = *extras->cell_offsets;
                        u64 npoly = 0;
                        for (size_t c = 0; c + 1 < co.size(); ++c) {
                            const u32 npe = co[c + 1] - co[c];
                            if (npe != 4 && npe != 5 && npe != 6 && npe != 8) ++npoly;
                        }
                        if (npoly > 0)
                            log_info("[quality] 多面体单元 %llu 个：仅 __volume 有效"
                                     "（长宽比/畸变/雅可比不适用）",
                                     (unsigned long long)npoly);
                    }
                }
            } else if (extras->partial_cell_offsets && extras->partial_cell_nodes &&
                       extras->partial_cell_ids &&
                       extras->partial_cell_offsets->size() >= 2 &&
                       extras->partial_cell_ids->size() + 1 ==
                           extras->partial_cell_offsets->size()) {
                // R6：OpenFOAM 的 hex 反推表只覆盖部分单元（非 hex 没节点表）。
                // 先按这份紧凑表算，再按 cell_ids 散写回全局单元号，其余位置写 0。
                CellQualityFlags qflags;
                CellQuality q;
                const Status qs = compute_cell_quality(*extras->partial_cell_offsets,
                                                       *extras->partial_cell_nodes,
                                                       mesh.points, qflags, q);
                if (qs != kOk) {
                    log_warn("单元质量计算失败(%s)，跳过 "
                             "__volume/__aspect/__skew/__jacobian",
                             status_name(qs));
                } else {
                    const std::vector<u32>& ids = *extras->partial_cell_ids;
                    std::vector<f32> vol((size_t)ncell, 0.0f);
                    std::vector<f32> asp((size_t)ncell, 0.0f);
                    std::vector<f32> skw((size_t)ncell, 0.0f);
                    std::vector<f32> jac((size_t)ncell, 0.0f);
                    const size_t n = q.volume.size();
                    size_t written = 0;
                    for (size_t k = 0; k < ids.size() && k < n; ++k) {
                        const u32 id = ids[k];
                        if ((u64)id >= ncell) continue;
                        vol[(size_t)id] = q.volume[k];
                        if (k < q.aspect.size())   asp[(size_t)id] = q.aspect[k];
                        if (k < q.skew.size())     skw[(size_t)id] = q.skew[k];
                        if (k < q.jacobian.size()) jac[(size_t)id] = q.jacobian[k];
                        ++written;
                    }
                    st = add_one("__volume", kAssocCell, vol);
                    if (st != kOk) return st;
                    st = add_one("__aspect", kAssocCell, asp);
                    if (st != kOk) return st;
                    st = add_one("__skew", kAssocCell, skw);
                    if (st != kOk) return st;
                    st = add_one("__jacobian", kAssocCell, jac);
                    if (st != kOk) return st;
                    if (written > 0)
                        log_info("质量场: %llu 个六面体单元有值，其余 %llu 个单元写 0",
                                 (unsigned long long)written,
                                 (unsigned long long)(ncell - (u64)written));
                }
            }
        }
    }

    st = w.write(outPath);
    if (st != kOk) {
        log_error("写包失败: %s", status_name(st));
        return st;
    }

    if (opt.verbose) {
        log_info("写出 %s：块 %llu / 记录 %u，顶点 %.1f MB 索引 %.1f MB，单元拓扑 %llu 单元 %.1f MB",
                 outPath, (unsigned long long)built, w.block_count(),
                 (double)total_vb / 1048576.0, (double)total_ib / 1048576.0,
                 (unsigned long long)topo_cells, (double)topo_bytes / 1048576.0);
    }
    return kOk;
}

} // namespace mvw
