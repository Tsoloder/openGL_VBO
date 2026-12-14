// OpenFOAM polyMesh → .mvpack
//
// 只做 ASCII 格式。边界面的归属靠 owner 单元决定：
// 一个三角形分到其所属单元所在的块里。
#include "meshview/import_openfoam.h"
#include "meshview/pack_io.h"
#include "meshview/octree.h"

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
// v10：从面表反推「单元 → 节点」。OpenFOAM 只给面，没给单元连通性；
// 每个单元的所有节点就是它所有面的节点并集。上限 500 万单元，再大直接放弃，
// 不拿几百 MB 换一个可选的拓扑。
// ---------------------------------------------------------------------------
static Status derive_cell_topology_from_faces(const OpenFoamMesh& mesh, u64 ncell,
                                              std::vector<u32>& out_off,
                                              std::vector<u32>& out_nodes) {
    const size_t n = (size_t)ncell;
    if (n == 0) return kOk;
    std::vector<std::vector<u32> > per(n);
    const u64 nf = mesh.face_count();
    for (u64 f = 0; f < nf; ++f) {
        const u32 b = mesh.face_offsets[(size_t)f];
        const u32 e = mesh.face_offsets[(size_t)f + 1];
        const u32 owner = (f < mesh.face_owner.size())
                          ? mesh.face_owner[(size_t)f] : 0xFFFFFFFFu;
        const u32 nb = (f < mesh.face_neighbour.size())
                       ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu;
        if (owner < ncell) {
            std::vector<u32>& v = per[(size_t)owner];
            for (u32 k = b; k < e; ++k) v.push_back(mesh.face_verts[(size_t)k]);
        }
        if (nb != 0xFFFFFFFFu && nb < ncell) {
            std::vector<u32>& v = per[(size_t)nb];
            for (u32 k = b; k < e; ++k) v.push_back(mesh.face_verts[(size_t)k]);
        }
    }
    out_off.clear();
    out_nodes.clear();
    out_off.push_back(0);
    for (size_t c = 0; c < n; ++c) {
        std::vector<u32>& v = per[c];
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
        out_nodes.insert(out_nodes.end(), v.begin(), v.end());
        out_off.push_back((u32)out_nodes.size());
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
                                    const std::vector<u64>& cell_order,
                                    const BlockSplit& blk,
                                    std::vector<u32>& stamp,
                                    std::vector<u32>& local,
                                    u32 stamp_id,
                                    std::vector<u16>& verts,
                                    std::vector<u8>& aux,
                                    BlockRecord& rec) {
    const u64 npt = mesh.point_count();
    const u32 ncell = (u32)blk.cell_count;
    verts.clear();
    aux.clear();
    if (ncell == 0) return kOk;
    if (cell_off.size() < 2) return kOk;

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
        if (ci + 1 >= (u64)cell_off.size()) return kCorrupt;
        const u32 b = cell_off[(size_t)ci];
        const u32 e = cell_off[(size_t)ci + 1];
        u32 npe = 0;
        for (u32 j = b; j < e; ++j) {
            if ((size_t)j >= cell_nodes.size()) break;
            const u32 g = cell_nodes[(size_t)j];
            if (g >= npt) continue;
            if (stamp[(size_t)g] != stamp_id) {
                stamp[(size_t)g] = stamp_id;
                local[(size_t)g] = (u32)nodes.size();
                nodes.push_back(g);
                bb.expand(Vec3d(mesh.points[(size_t)g * 3 + 0],
                                mesh.points[(size_t)g * 3 + 1],
                                mesh.points[(size_t)g * 3 + 2]));
            }
            cell_node_local.push_back(local[(size_t)g]);
            ++npe;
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
    const u32 off_nglob = off_cglob + (u32)(cell_global.size() * 4);
    aux.assign((size_t)off_nglob + (size_t)nodes.size() * 4, 0);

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
    u32* nglob = (u32*)(aux.data() + off_nglob);
    for (size_t i = 0; i < nodes.size(); ++i) nglob[i] = nodes[i];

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
    return pack_faces_to_mvpack(mesh, outPath, opt);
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

    std::vector<f64> centers;
    if (extras && extras->cell_centers &&
        extras->cell_centers->size() >= (size_t)mesh.cell_count() * 3) {
        // 调用方已经算好了（CGNS 按单元节点平均比按边界推准）
        centers = *extras->cell_centers;
    } else {
        st = openfoam_cell_centers(mesh, centers);
        if (st != kOk) return st;
    }

    const u64 ncell = mesh.cell_count();
    if (ncell == 0) return kCorrupt;

    // ---- 分块 ----
    CellCenters cc;
    cc.xyz = centers.data();
    cc.count = ncell;

    OctreeParams op;
    op.max_cells_per_block = opt.max_cells_per_block;

    OctreeResult ot;
    st = build_octree(cc, op, ot);
    if (st != kOk) return st;
    if (opt.verbose)
        log_info("分块完成: %zu 块", ot.blocks.size());

    // 块号：按重排后的新下标 → 块
    std::vector<u32> block_of_cell((size_t)ncell, 0);
    for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
        const BlockSplit& b = ot.blocks[bi];
        for (u64 k = b.cell_begin; k < b.cell_begin + b.cell_count; ++k)
            block_of_cell[(size_t)ot.cell_order[(size_t)k]] = (u32)bi;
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
        const u32 bi = block_of_cell[(size_t)cell];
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

    // ---- v10：块内单元拓扑（可选）。调用方给了就用；没给就从面表反推。----
    // 代价约 46 字节/单元，亿级真实非结构算例会明显吃亏，留 MVW_NO_CELL_TOPO=1 关掉。
    const bool want_topo = (std::getenv("MVW_NO_CELL_TOPO") == 0);
    const std::vector<u32>* topo_off = (extras && want_topo) ? extras->cell_offsets : 0;
    const std::vector<u32>* topo_nodes = (extras && want_topo) ? extras->cell_nodes : 0;
    std::vector<u32> derived_off;
    std::vector<u32> derived_nodes;
    if ((!topo_off || !topo_nodes || topo_off->empty()) && ncell > 0 && want_topo) {
        if (ncell <= 5000000ull) {
            if (derive_cell_topology_from_faces(mesh, ncell, derived_off, derived_nodes) == kOk &&
                !derived_off.empty()) {
                topo_off = &derived_off;
                topo_nodes = &derived_nodes;
            }
        } else if (opt.verbose) {
            log_warn("单元数 %llu 超过 500 万，跳过块内单元拓扑（任意方向切片不可用）",
                     (unsigned long long)ncell);
        }
    }
    const u32 topo_stamp_base = (u32)ot.blocks.size() + 1;
    u64 topo_cells = 0;
    u64 topo_bytes = 0;

    u64 total_vb = 0, total_ib = 0, built = 0;

    // 每个块写一条 kGeomCellTopo 记录。没有边界面的内部块也要写，
    // 否则它只能被拾取到却永远看不见，也切不出切片。
    auto write_cell_topo = [&](size_t bi) -> Status {
        if (!topo_off || !topo_nodes || topo_off->empty()) return kOk;
        BlockRecord rec;
        std::memset(&rec, 0, sizeof(rec));
        std::vector<u16> tv;
        std::vector<u8> ta;
        Status ts = build_cell_topo_block(mesh, *topo_off, *topo_nodes, ot.cell_order,
                                          ot.blocks[bi], stamp, local,
                                          topo_stamp_base + (u32)bi, tv, ta, rec);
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

    for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
        const std::vector<u32>& tris = block_tris[bi];
        if (tris.empty()) {
            st = write_cell_topo(bi);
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

        st = write_cell_topo(bi);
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
