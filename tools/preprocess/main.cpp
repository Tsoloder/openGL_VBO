// 离线预处理工具：生成合成网格 → 分块 → 打包成 .mvpack
//
// 用法：
//   preprocess --nx 128 --ny 128 --nz 128 --cell 0.1 --out demo.mvpack
//   preprocess --nx 464 --ny 464 --nz 464 --max-cells 500000 --out big.mvpack --verify
//
// 说明：M0 只做合成六面体网格，真实 CFD 解析器（CGNS / cas.h5 / OpenFOAM）是下一步。

#include "meshview/types.h"
#include "meshview/pack_io.h"
#include "meshview/octree.h"
#include "meshview/lod.h"
#include "meshview/gen_grid.h"
#include "meshview/edge_lines.h"
#include "meshview/import_openfoam.h"
#include "meshview/import_cgns.h"
#include "meshview/quality.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <string>
#include <map>
#include <new>

#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  include <windows.h>
#endif

using namespace mvw;

#if defined(_WIN32)
// 日志是 UTF-8，Windows 控制台默认 936（GBK）会显示成乱码。
// 切到 UTF-8，退出时恢复原值。
static UINT g_saved_cp = 0;
static void restore_console_cp() {
    if (g_saved_cp) ::SetConsoleOutputCP(g_saved_cp);
}
#endif

static void usage(const char* exe) {
    std::printf(
        "用法: %s [选项]\n"
        "  --nx N --ny N --nz N    单元数（默认 128）\n"
        "  --cell F                单元边长，米（默认 0.1）\n"
        "  --max-cells N           每块单元上限（默认 40000）\n"
        "                          每块顶点 < 65536 时自动用 u16 索引（索引体积减半）\n"
        "  --field MODE            场函数 0/1/2（默认 0）\n"
        "  --out PATH              输出包路径（默认 demo.mvpack）\n"
        "  --verify                写完立刻重开校验\n"
        "  --force                 允许生成超大网格（内存风险自负）\n"
        "  --interior              同时导出单元内部面（体网格全部面展开，亿级图元靠它）\n",
        exe);
}

// 三条入口（合成网格 / CGNS / OpenFOAM）共用的写后校验。
// expect_cells == 0 表示不校验覆盖单元数（非结构包的单元数以包头为准）。
// 返回 0 = 通过，1 = 失败；最后一行固定 [verify] OK 或 [verify] FAIL: 原因。
static int verify_pack(const char* path, u64 expect_cells) {
    PackReader rd;
    Status st = rd.open(path);
    if (st != kOk) {
        std::printf("[verify] FAIL: 无法打开 %s: %s\n", path, status_name(st));
        return 1;
    }
    std::printf("[verify] version=%u blocks=%u fields=%u cells=%llu\n",
                rd.header().version, rd.block_count(), rd.field_count(),
                (unsigned long long)rd.header().cell_count);

    u64 sum_cells = 0, sum_verts = 0, sum_idx = 0;
    u32 face_l0 = 0, edge_l0 = 0, point_rec = 0;
    // 一个逻辑块可能按 BC 拆成多条面 L0 记录，它们覆盖的是同一批单元：
    // 按块号取最大值再求和，避免重复计数（结构化包一方向一条记录，6 倍虚高）。
    std::map<u32, u64> cells_by_block;
    for (u32 i = 0; i < rd.block_count(); ++i) {
        const BlockRecord* br = rd.block(i);
        if (!br) { std::printf("[verify] FAIL: 第 %u 条记录缺失\n", i); return 1; }
        sum_verts += br->vertex_bytes;
        sum_idx   += br->index_bytes;
        if (rd.block_vertex(i) == 0) {
            std::printf("[verify] FAIL: 第 %u 条记录顶点指针为空\n", i);
            return 1;
        }
        if (br->kind == kGeomFace && br->lod == 0) {
            u64& bcov = cells_by_block[br->id];
            if (br->cell_count > bcov) bcov = br->cell_count;
            ++face_l0;
        }
        if (br->kind == kGeomEdge && br->lod == 0) ++edge_l0;
        if (br->kind == kGeomPoint) ++point_rec;
    }
    for (std::map<u32, u64>::const_iterator it = cells_by_block.begin();
         it != cells_by_block.end(); ++it)
        sum_cells += it->second;

    // 场检查：不绑死具体名字（OpenFOAM/CGNS 可能没有场，名字也各不相同）。
    if (rd.field_count() > 0) {
        const FieldRecord* fr = rd.field(0);
        if (!fr || rd.field_data(0) == 0 || fr->bytes == 0) {
            std::printf("[verify] FAIL: 第一条场记录不可用\n");
            return 1;
        }
        std::printf("[verify] field[0] name=%s bytes=%llu\n",
                    fr->name, (unsigned long long)fr->bytes);
    } else {
        std::printf("[verify] 无场数据（跳过场检查）\n");
    }

    std::printf("[verify] 记录 %u 条（面L0 %u / 边L0 %u / 点 %u）逻辑块 %u\n",
                rd.block_count(), face_l0, edge_l0, point_rec,
                rd.header().max_block_id);
    if (expect_cells != 0) {
        const u32 nblock = rd.header().max_block_id;
        // 合成结构化包的面 L0 只按“贴着外表面的块”方向各写一条记录，
        // 内部块没有面组。所以只有每块都带面组时才要求全量覆盖。
        const bool full_cover = (cells_by_block.size() == (size_t)nblock);
        if (full_cover) {
            std::printf("[verify] 覆盖单元=%llu（应为 %llu）  顶点 %.1f MB  索引 %.1f MB\n",
                        (unsigned long long)sum_cells,
                        (unsigned long long)expect_cells,
                        (double)sum_verts / 1048576.0,
                        (double)sum_idx / 1048576.0);
        } else {
            std::printf("[verify] 覆盖单元=%llu（面 L0 覆盖 %llu/%u 块，不比对全量 %llu）"
                        "  顶点 %.1f MB  索引 %.1f MB\n",
                        (unsigned long long)sum_cells,
                        (unsigned long long)cells_by_block.size(), nblock,
                        (unsigned long long)expect_cells,
                        (double)sum_verts / 1048576.0,
                        (double)sum_idx / 1048576.0);
        }
        if (rd.header().cell_count != expect_cells) {
            std::printf("[verify] FAIL: 包头单元数 %llu 与网格单元数 %llu 不一致\n",
                        (unsigned long long)rd.header().cell_count,
                        (unsigned long long)expect_cells);
            return 1;
        }
        if (cells_by_block.size() > (size_t)nblock) {
            std::printf("[verify] FAIL: 面 L0 覆盖的逻辑块数(%llu)多于逻辑块数(%u)\n",
                        (unsigned long long)cells_by_block.size(), nblock);
            return 1;
        }
        if (full_cover) {
            if (sum_cells != expect_cells) {
                std::printf("[verify] FAIL: 单元覆盖不完整，存在空洞\n");
                return 1;
            }
        } else if (sum_cells == 0 || sum_cells > expect_cells) {
            std::printf("[verify] FAIL: 面 L0 覆盖单元数(%llu)超出包头总数(%llu)\n",
                        (unsigned long long)sum_cells,
                        (unsigned long long)rd.header().cell_count);
            return 1;
        }
    } else {
        std::printf("[verify] 覆盖单元=%llu（不校验覆盖数）  顶点 %.1f MB  索引 %.1f MB\n",
                    (unsigned long long)sum_cells,
                    (double)sum_verts / 1048576.0,
                    (double)sum_idx / 1048576.0);
    }
    std::printf("[verify] OK\n");
    return 0;
}

int main(int argc, char** argv) {
#if defined(_WIN32)
    g_saved_cp = ::GetConsoleOutputCP();
    ::SetConsoleOutputCP(CP_UTF8);
    std::atexit(restore_console_cp);
#endif
    u32 nx = 128, ny = 128, nz = 128;
    f64 cell = 0.1;
    u64 max_cells = 40000;
    u32 field_mode = 0;
    const char* out_path = "demo.mvpack";
    bool verify = false;
    bool force = false;
    bool face_lod = false;
    bool interior = false;
    const char* openfoam_dir = 0;
    const char* cgns_file = 0;

    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (!std::strcmp(a, "--help") || !std::strcmp(a, "-h")) { usage(argv[0]); return 0; }
        else if (!std::strcmp(a, "--nx") && i + 1 < argc) nx = (u32)std::atoi(argv[++i]);
        else if (!std::strcmp(a, "--ny") && i + 1 < argc) ny = (u32)std::atoi(argv[++i]);
        else if (!std::strcmp(a, "--nz") && i + 1 < argc) nz = (u32)std::atoi(argv[++i]);
        else if (!std::strcmp(a, "--cell") && i + 1 < argc) cell = std::atof(argv[++i]);
        else if (!std::strcmp(a, "--max-cells") && i + 1 < argc) max_cells = (u64)std::strtoull(argv[++i], 0, 10);
        else if (!std::strcmp(a, "--field") && i + 1 < argc) field_mode = (u32)std::atoi(argv[++i]);
        else if (!std::strcmp(a, "--out") && i + 1 < argc) out_path = argv[++i];
        else if (!std::strcmp(a, "--verify")) verify = true;
        else if (!std::strcmp(a, "--force")) force = true;
        else if (!std::strcmp(a, "--face-lod")) face_lod = true;
        else if (!std::strcmp(a, "--interior")) interior = true;
        else if (!std::strcmp(a, "--openfoam") && i + 1 < argc) openfoam_dir = argv[++i];
        else if (!std::strcmp(a, "--cgns") && i + 1 < argc) cgns_file = argv[++i];
        else { std::printf("未知参数: %s\n", a); usage(argv[0]); return 2; }
    }

    std::printf("=== preprocess (M0) ===\n");

    // CGNS 入口：HDF5 容器 → 边界面表 → 打包
    if (cgns_file) {
        OpenFoamPackOptions opt;
        opt.max_cells_per_block = max_cells;
        opt.verbose = true;
        const Status s = pack_cgns_to_mvpack(cgns_file, out_path, opt);
        if (s != kOk) {
            std::printf("CGNS 打包失败: %s\n", status_name(s));
            return 1;
        }
        std::printf("完成: %s\n", out_path);
        if (verify) {
            if (verify_pack(out_path, 0) != 0) return 1;
        }
        return 0;
    }

    // OpenFOAM 入口：读完直接打包，不走合成网格那条路
    if (openfoam_dir) {
        OpenFoamPackOptions opt;
        opt.max_cells_per_block = max_cells;
        opt.verbose = true;
        const Status s = pack_openfoam_to_mvpack(openfoam_dir, out_path, opt);
        if (s != kOk) {
            std::printf("polyMesh 打包失败: %s\n", status_name(s));
            return 1;
        }
        std::printf("完成: %s\n", out_path);
        if (verify) {
            if (verify_pack(out_path, 0) != 0) return 1;
        }
        return 0;
    }
    HexGridSpec spec;
    spec.nx = nx; spec.ny = ny; spec.nz = nz;
    spec.cell_size = cell;
    spec.interior = interior;

    const u64 ncell = spec.cell_count();
    const u64 nnode = spec.node_count();
    const u64 nintq = spec.interior_quad_count();
    std::printf("grid %ux%ux%u  cells=%llu  nodes=%llu  cell=%.4f m  interior_quads=%llu\n",
                nx, ny, nz, (unsigned long long)ncell,
                (unsigned long long)nnode, cell, (unsigned long long)nintq);

    if (!force && (ncell > 120000000ull || nnode > 150000000ull)) {
        std::printf("规模过大（>1.2e8 单元或 >1.5e8 节点），需要 --force 才继续\n");
        return 1;
    }

    f64 t0 = now_seconds();

    HexGridData grid;
    Status st = generate_hex_grid(spec, grid);
    if (st != kOk) {
        std::printf("生成网格失败: %s\n", status_name(st));
        return 1;
    }
    std::printf("生成网格完成 %.2fs\n", now_seconds() - t0);

    // ---- 八叉树分块 ----
    f64 t1 = now_seconds();
    CellCenters cc;
    cc.xyz = grid.cell_centers.data();
    cc.count = grid.cell_count();

    OctreeParams op;
    op.max_cells_per_block = max_cells;

    OctreeResult ot;
    st = build_octree(cc, op, ot);
    if (st != kOk) {
        std::printf("分块失败: %s\n", status_name(st));
        return 1;
    }
    std::printf("分块完成 %.2fs  块数=%zu\n", now_seconds() - t1, ot.blocks.size());

    // ---- 打包 ----
    f64 t2 = now_seconds();

    FileHeader h;
    std::memset(&h, 0, sizeof(h));
    std::memcpy(h.magic, kPackMagic, 8);
    h.version    = kPackVersion;
    h.grid_type  = kGridStructured;
    h.cell_count = grid.cell_count();
    h.node_count = grid.node_count();
    h.face_count = grid.boundary_quad_count() + grid.interior_quad_count();
    h.unit_scale = 1.0;
    h.max_block_id = (u32)ot.blocks.size();

    BBox3d gb;
    for (u64 i = 0; i + 2 < grid.node_xyz.size(); i += 3)
        gb.expand(Vec3d(grid.node_xyz[(size_t)i], grid.node_xyz[(size_t)i + 1], grid.node_xyz[(size_t)i + 2]));
    h.bbox[0] = gb.mn.x; h.bbox[1] = gb.mn.y; h.bbox[2] = gb.mn.z;
    h.bbox[3] = gb.mx.x; h.bbox[4] = gb.mx.y; h.bbox[5] = gb.mx.z;

    // v6：结构化网格参数，切片几何靠它们直接生成
    h.dim[0] = spec.nx;
    h.dim[1] = spec.ny;
    h.dim[2] = spec.nz;
    h.grid_origin[0] = spec.origin.x;
    h.grid_origin[1] = spec.origin.y;
    h.grid_origin[2] = spec.origin.z;
    h.grid_cell = spec.cell_size;

    PackWriter w;
    w.set_header(h);

    // ---- 实体表：根 → 每块 → 该块的网格面/网格线/网格点 ----
    // 之前只建到块，实体树里就看不到“网格面/网格线”这类对象，也就不能单独显隐。
    // 现在每个块下挂三个子实体，几何记录按 kind 挂到对应子实体上。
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
        if (st != kOk) { std::printf("实体写入失败: %s\n", status_name(st)); return 1; }

        for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
            const BlockSplit& b = ot.blocks[bi];
            // 每块 1 个块实体 + 9 个子实体
            // （x- x+ y- y+ z- z+ / interior / edges / nodes）
            const u32 block_id = (u32)(1 + bi * 10);

            EntityRecord be;
            std::memset(&be, 0, sizeof(be));
            be.id = block_id;
            be.type = kEntityBlock;
            be.parent = 0;
            std::snprintf(be.name, sizeof(be.name), "Block %04llu",
                          (unsigned long long)(bi + 1));
            be.bbox[0] = b.bbox.mn.x; be.bbox[1] = b.bbox.mn.y; be.bbox[2] = b.bbox.mn.z;
            be.bbox[3] = b.bbox.mx.x; be.bbox[4] = b.bbox.mx.y; be.bbox[5] = b.bbox.mx.z;
            st = w.add_entity(be);
            if (st != kOk) { std::printf("实体写入失败: %s\n", status_name(st)); return 1; }

            struct ChildDef { u32 type; const char* name; };
            // 六个方向面各自一个子实体，面几何按方向切开挂上去，
            // 实体树里才能单独显隐“这个块的 x+ 面”。
            // 其余三个：interior（单元内部面）、edges（网格线）、nodes（网格点）。
            const ChildDef kids[9] = {
                { kEntityMeshSurface, "x-" },
                { kEntityMeshSurface, "x+" },
                { kEntityMeshSurface, "y-" },
                { kEntityMeshSurface, "y+" },
                { kEntityMeshSurface, "z-" },
                { kEntityMeshSurface, "z+" },
                { kEntityMeshSurface, "interior" },
                { kEntityCadLine,     "edges" },
                { kEntityCadPoint,    "nodes" }
            };
            for (int ci = 0; ci < 9; ++ci) {
                EntityRecord ce;
                std::memset(&ce, 0, sizeof(ce));
                ce.id = block_id + 1u + (u32)ci;
                ce.type = kids[ci].type;
                ce.parent = block_id;
                std::snprintf(ce.name, sizeof(ce.name), "%s", kids[ci].name);
                // 六个方向面的 bbox 贴到块包围盒的对应侧面上。
                // 全填块范围的话，选中一个面画出来的高亮框是整块，看不出选的是哪个面。
                f64 bmn[3] = { b.bbox.mn.x, b.bbox.mn.y, b.bbox.mn.z };
                f64 bmx[3] = { b.bbox.mx.x, b.bbox.mx.y, b.bbox.mx.z };
                if (ci < 6) {
                    const int axis = ci / 2;                    // 0=x 1=y 2=z
                    if ((ci % 2) == 1) bmn[axis] = bmx[axis];   // x+ / y+ / z+
                    else               bmx[axis] = bmn[axis];   // x- / y- / z-
                }
                ce.bbox[0] = bmn[0]; ce.bbox[1] = bmn[1]; ce.bbox[2] = bmn[2];
                ce.bbox[3] = bmx[0]; ce.bbox[4] = bmx[1]; ce.bbox[5] = bmx[2];
                st = w.add_entity(ce);
                if (st != kOk) { std::printf("实体写入失败: %s\n", status_name(st)); return 1; }
            }
        }
    }

    // 节点归属标记：stamp 用块序号+1，避免每块清零整张表
    const u64 total_nodes = grid.node_count();
    std::vector<u32> stamp;
    std::vector<u32> local;
    try {
        stamp.assign((size_t)total_nodes, 0);
        local.resize((size_t)total_nodes);
    } catch (const std::bad_alloc&) {
        std::printf("节点标记表分配失败\n");
        return 1;
    }

    const u64 sx = (u64)spec.nx + 1;
    const u64 sy = (u64)spec.ny + 1;
    const u64 cx = (u64)spec.nx;
    const u64 cy = (u64)spec.ny;

    std::vector<u16> verts;
    std::vector<u32> indices;
    std::vector<u16> idx16;          // u16 索引转换缓冲（每块复用）
    std::vector<u32> sub;            // 内部面 LOD 抽稀缓冲
    std::vector<f64> lpos;          // 块内节点的 f64 坐标，简化时用
    std::vector<u32> quad_local;    // 本块边界四边形的局部节点号，生成边用
    std::vector<u32> quad_cell;     // 与 quad_local 一一对应：所属单元的全局号
    std::vector<u64> block_nodes;    // 当前块用到的节点全局 id，按局部序号顺序

    u64 total_vertex_bytes = 0;
    u64 total_index_bytes  = 0;
    u64 packed_nodes = 0;
    u64 packed_quads = 0;
    u64 packed_inner = 0;   // 内部面三角形数

    // 场数据先算：云图把单元值摊到顶点上（顶点第 4 个 u16 分量），
    // 打包时直接写进顶点，不额外存一份标量缓冲。
    std::vector<f32> field_vals;
    f64 field_min = 0.0, field_max = 1.0;
    {
        std::vector<f64> field;
        st = generate_scalar_field(grid, spec, field_mode, field);
        if (st != kOk) {
            std::printf("生成场失败: %s\n", status_name(st));
            return 1;
        }
        if (!field.empty()) {
            field_min = field[0];
            field_max = field[0];
            for (size_t i = 1; i < field.size(); ++i) {
                if (field[i] < field_min) field_min = field[i];
                if (field[i] > field_max) field_max = field[i];
            }
        }
        field_vals.resize(field.size());
        for (size_t i = 0; i < field.size(); ++i) field_vals[i] = (f32)field[i];
    }

    for (size_t bi = 0; bi < ot.blocks.size(); ++bi) {
        const BlockSplit& b = ot.blocks[bi];
        const u32 stamp_id = (u32)(bi + 1);

        // 1. 收集本块用到的节点
        block_nodes.clear();
        u32 nlocal = 0;
        for (u64 k = b.cell_begin; k < b.cell_begin + b.cell_count; ++k) {
            const u64 orig = ot.cell_order[(size_t)k];
            const u32 ci = (u32)(orig % cx);
            const u32 cj = (u32)((orig / cx) % cy);
            const u32 ck = (u32)(orig / (cx * cy));
            for (int dz = 0; dz < 2; ++dz)
                for (int dy = 0; dy < 2; ++dy)
                    for (int dx = 0; dx < 2; ++dx) {
                        const u64 nid = (u64)(ck + dz) * sx * sy + (u64)(cj + dy) * sx + (u64)(ci + dx);
                        if (stamp[(size_t)nid] != stamp_id) {
                            stamp[(size_t)nid] = stamp_id;
                            local[(size_t)nid] = nlocal++;
                            block_nodes.push_back(nid);
                        }
                    }
        }

        // 2. 块包围盒（用真实节点坐标，不是单元中心）
        BBox3d bb;
        for (u64 k = b.cell_begin; k < b.cell_begin + b.cell_count; ++k) {
            const u64 orig = ot.cell_order[(size_t)k];
            const u32 ci = (u32)(orig % cx);
            const u32 cj = (u32)((orig / cx) % cy);
            const u32 ck = (u32)(orig / (cx * cy));
            for (int dz = 0; dz < 2; ++dz)
                for (int dy = 0; dy < 2; ++dy)
                    for (int dx = 0; dx < 2; ++dx) {
                        const u64 nid = (u64)(ck + dz) * sx * sy + (u64)(cj + dy) * sx + (u64)(ci + dx);
                        bb.expand(Vec3d(grid.node_xyz[(size_t)nid * 3 + 0],
                                         grid.node_xyz[(size_t)nid * 3 + 1],
                                         grid.node_xyz[(size_t)nid * 3 + 2]));
                    }
        }

        // 3. 量化顶点：u16 xyz + u16 法线占位 = 8 字节
        const Vec3d ex = bb.extent();
        const f64 sxq = ex.x > 0 ? ex.x / 65535.0 : 1.0;
        const f64 syq = ex.y > 0 ? ex.y / 65535.0 : 1.0;
        const f64 szq = ex.z > 0 ? ex.z / 65535.0 : 1.0;

        verts.clear();
        verts.resize((size_t)nlocal * 4);
        lpos.clear();
        lpos.resize((size_t)nlocal * 3);
        for (size_t ni = 0; ni < block_nodes.size(); ++ni) {
            const u64 nid = block_nodes[ni];
            const u32 li = local[(size_t)nid];
            const f64 px = grid.node_xyz[(size_t)nid * 3 + 0];
            const f64 py = grid.node_xyz[(size_t)nid * 3 + 1];
            const f64 pz = grid.node_xyz[(size_t)nid * 3 + 2];
            u16 qx = (u16)((px - bb.mn.x) / sxq + 0.5);
            u16 qy = (u16)((py - bb.mn.y) / syq + 0.5);
            u16 qz = (u16)((pz - bb.mn.z) / szq + 0.5);
            verts[(size_t)li * 4 + 0] = qx;
            verts[(size_t)li * 4 + 1] = qy;
            verts[(size_t)li * 4 + 2] = qz;
            verts[(size_t)li * 4 + 3] = 0;
            lpos[(size_t)li * 3 + 0] = px;
            lpos[(size_t)li * 3 + 1] = py;
            lpos[(size_t)li * 3 + 2] = pz;
        }

        // 4. 索引：按六个方向分开收。每个方向一条面记录，共享同一份顶点。
        //    quad_local / quad_cell 同时累积成块级合并版（生成线、算云图用），
        //    indices 也存一份合并版给面 LOD 和统计用。
        std::vector<u32> face_idx[6];
        std::vector<u32> face_cell[6];
        indices.clear();
        quad_local.clear();
        quad_cell.clear();
        for (u32 dir = 0; dir < 6; ++dir) {
            const u32 q0 = grid.face_quad_begin[dir];
            const u32 q1 = q0 + grid.face_quad_count[dir];
            for (u32 qi = q0; qi < q1; ++qi) {
                const u32* q = &grid.boundary_quads[(size_t)qi * 4];
                if (stamp[q[0]] != stamp_id || stamp[q[1]] != stamp_id ||
                    stamp[q[2]] != stamp_id || stamp[q[3]] != stamp_id) continue;
                const u32 l0 = local[q[0]], l1 = local[q[1]], l2 = local[q[2]], l3 = local[q[3]];
                const u32 code = (grid.boundary_quad_cell.empty()
                                  ? 0u : grid.boundary_quad_cell[(size_t)qi]) | (4u << 28);
                face_idx[dir].push_back(l0); face_idx[dir].push_back(l1); face_idx[dir].push_back(l2);
                face_idx[dir].push_back(l0); face_idx[dir].push_back(l2); face_idx[dir].push_back(l3);
                face_cell[dir].push_back(code);
                indices.push_back(l0); indices.push_back(l1); indices.push_back(l2);
                indices.push_back(l0); indices.push_back(l2); indices.push_back(l3);
                quad_local.push_back(l0); quad_local.push_back(l1);
                quad_local.push_back(l2); quad_local.push_back(l3);
                quad_cell.push_back(code);
            }
        }
        packed_quads += indices.size() / 6;

        // 云图：把四边形所属单元的场值摊到四个顶点上，取平均后归一化到 u16。
        // 顶点是共享的（一个节点连着多个单元），取平均正好是节点场的近似。
        if (!field_vals.empty() && !quad_cell.empty()) {
            std::vector<f64> acc((size_t)nlocal, 0.0);
            std::vector<u32> cnt((size_t)nlocal, 0);
            const size_t nqc = quad_cell.size();
            for (size_t qi = 0; qi < nqc; ++qi) {
                const u32 c = quad_cell[qi] & 0x0FFFFFFFu;   // 高位是顶点数，查场要掩掉
                if (c >= field_vals.size()) continue;
                const f64 v = (f64)field_vals[(size_t)c];
                for (int e = 0; e < 4; ++e) {
                    const u32 li = quad_local[qi * 4 + (size_t)e];
                    if (li < nlocal) { acc[(size_t)li] += v; cnt[(size_t)li] += 1; }
                }
            }
            const f64 span = (field_max > field_min) ? (field_max - field_min) : 1.0;
            for (u32 li = 0; li < nlocal; ++li) {
                if (!cnt[(size_t)li]) continue;
                f64 nv = (acc[(size_t)li] / (f64)cnt[(size_t)li] - field_min) / span;
                if (nv < 0.0) nv = 0.0;
                if (nv > 1.0) nv = 1.0;
                verts[(size_t)li * 4 + 3] = (u16)(nv * 65535.0 + 0.5);
            }
        }

        BlockRecord base;
        std::memset(&base, 0, sizeof(base));
        base.ref_record = 0;   // 默认自带顶点（0 = 自带）
        base.entity_id = (u32)(bi + 1);   // 挂在对应的块实体下
        base.id = (u32)bi;
        base.grid_type = kGridStructured;
        base.cell_begin = b.cell_begin;
        base.cell_count = b.cell_count;
        base.index_type = (nlocal < 65536u) ? kIndexU16 : kIndexU32;
        base.vertex_stride = 8;
        base.origin[0] = bb.mn.x; base.origin[1] = bb.mn.y; base.origin[2] = bb.mn.z;
        base.scale[0] = (f32)sxq;  base.scale[1] = (f32)syq;  base.scale[2] = (f32)szq;
        base.bbox[0] = bb.mn.x; base.bbox[1] = bb.mn.y; base.bbox[2] = bb.mn.z;
        base.bbox[3] = bb.mx.x; base.bbox[4] = bb.mx.y; base.bbox[5] = bb.mx.z;

        // 写一条几何记录，累加字节统计
        struct Emitter {
            PackWriter* w; BlockRecord base;
            u64* vb_total; u64* ib_total;
            u32 ent_face, ent_interior, ent_edge, ent_point;
            u32 ent_override;   // 非 0 时强制用这个实体（内部面走这条）
            Status operator()(u32 kind, u32 lod, const u16* vb, u64 vbytes,
                              const void* ib, u64 ibytes,
                              const void* aux = 0, u64 aux_bytes = 0) const {
                BlockRecord rec = base;
                rec.kind = kind;
                rec.lod = lod;
                // 几何挂到“网格面/网格线/网格点”子实体上，实体树才能单独显隐
                rec.entity_id = ent_override ? ent_override
                              : ((kind == kGeomFace) ? ent_face
                              : ((kind == kGeomEdge) ? ent_edge : ent_point));
                Status s = w->add_block(rec, vb, vbytes, ib, ibytes, aux, aux_bytes);
                if (s == kOk) { *vb_total += vbytes; *ib_total += ibytes; }
                return s;
            }
        } em;
        em.w = &w; em.base = base;
        em.vb_total = &total_vertex_bytes; em.ib_total = &total_index_bytes;
        em.ent_override = 0;
        {
            const u32 ebase = (u32)(1 + bi * 10);
            em.ent_face     = ebase + 1;   // 兼容位置：第一个方向面（x-）
            em.ent_interior = ebase + 7;   // 六个方向面之后
            em.ent_edge     = ebase + 8;
            em.ent_point    = ebase + 9;
        }

        // 按本块的索引宽度决定 2 字节还是 4 字节：
        // 每块顶点 < 65536 时用 u16，1 亿三角形的索引从 1.2 GB 降到 600 MB。
        // 代价是块变多（draw call 变多），所以 max-cells 要跟着调小。
        auto emit_idx = [&](u32 kind, u32 lod,
                            const u16* vb, u64 vbytes,
                            const std::vector<u32>& src,
                            const void* aux, u64 auxb) -> Status {
            if (base.index_type == kIndexU16) {
                idx16.resize(src.size());
                for (size_t q = 0; q < src.size(); ++q) idx16[q] = (u16)src[q];
                return em(kind, lod, vb, vbytes, idx16.data(),
                          (u64)idx16.size() * 2, aux, auxb);
            }
            return em(kind, lod, vb, vbytes, src.data(),
                      (u64)src.size() * 4, aux, auxb);
        };

        // 面 L0：六个方向各一条记录，共享同一份顶点缓冲。
        // 每条记录带一张拓扑表（面→边→点），实体树里每个面是独立对象。
        u32 face_src = 0;     // 第一条面记录的 ref 值（记录下标 + 1）
        std::map<u64, u32> edge_map;
        std::vector<u32> edge_verts, edge_faces, face_edge;
        std::vector<u8>  aux_buf;
        for (u32 dir = 0; dir < 6; ++dir) {
            if (face_idx[dir].empty()) continue;
            const u32 ent_dir = (u32)(1 + bi * 10) + 1u + dir;

            // ---- 拓扑：面 → 边 → 点 ----
            // 四个顶点围成一个四边形，四条边按 (min,max) 去重；同一条边被两个
            // 四边形共用时，第二个面号记进 slot 2，剩下 0xFFFF 就是边界边。
            const size_t nq = face_idx[dir].size() / 6;
            const std::vector<u32>& fc = face_cell[dir];
            edge_map.clear();
            edge_verts.clear(); edge_faces.clear(); face_edge.clear();
            face_edge.resize(nq * 4);
            edge_verts.reserve(nq * 6);
            edge_faces.reserve(nq * 6);
            for (size_t q = 0; q < nq; ++q) {
                const u32 qv[4] = { face_idx[dir][q * 6 + 0], face_idx[dir][q * 6 + 1],
                                    face_idx[dir][q * 6 + 2], face_idx[dir][q * 6 + 5] };
                for (int k = 0; k < 4; ++k) {
                    u32 a = qv[k], b2 = qv[(k + 1) & 3];
                    if (a > b2) { u32 t = a; a = b2; b2 = t; }
                    const u64 key = ((u64)a << 32) | (u64)b2;
                    u32 e;
                    std::map<u64, u32>::iterator it = edge_map.find(key);
                    if (it == edge_map.end()) {
                        e = (u32)(edge_verts.size() / 2);
                        edge_map[key] = e;
                        edge_verts.push_back(a); edge_verts.push_back(b2);
                        edge_faces.push_back((u32)q); edge_faces.push_back(0xFFFFFFFFu);
                    } else {
                        e = it->second;
                        if (edge_faces[(size_t)e * 2 + 1] == 0xFFFFFFFFu)
                            edge_faces[(size_t)e * 2 + 1] = (u32)q;
                    }
                    face_edge[q * 4 + (size_t)k] = e;
                }
            }
            const u32 nedge = (u32)(edge_verts.size() / 2);

            // 表面单元的 8 个全局节点号：从四边形所属单元反推 (i,j,k)，
            // 再按 node_index 算八个角点。用全局号，因为表面单元有一半的点
            // 落在相邻块的顶点范围里，块内局部号表达不了。
            std::vector<u32> cell_nodes((size_t)nq * 8, 0xFFFFFFFFu);
            {
                const u32 cnx = spec.nx;
                const u32 cny = spec.ny;
                const u64 nyz = (u64)spec.nx * (u64)spec.ny;
                const u64 ncells = spec.cell_count();
                for (size_t q = 0; q < nq; ++q) {
                    const u32 cell = fc[q] & 0x0FFFFFFFu;
                    if ((u64)cell >= ncells) continue;
                    const u32 ci = cell % cnx;
                    const u32 cj = (u32)(((u64)cell / cnx) % cny);
                    const u32 ck = (u32)((u64)cell / nyz);
                    for (int d = 0; d < 8; ++d) {
                        const u32 ii = ci + ((d & 1) ? 1u : 0u);
                        const u32 jj = cj + ((d & 2) ? 1u : 0u);
                        const u32 kk = ck + ((d & 4) ? 1u : 0u);
                        cell_nodes[(size_t)q * 8 + (size_t)d] =
                            (u32)((u64)kk * sx * sy + (u64)jj * sx + (u64)ii);
                    }
                }
            }

            // ---- 组装附加区 ----
            aux_buf.assign((size_t)sizeof(TopoAux)
                           + (size_t)nq * 4              // quad_cell (u32)
                           + (size_t)nq * 4 * 2          // face_edge (u16)
                           + (size_t)nedge * 2 * 2       // edge_node (u16)
                           + (size_t)nedge * 2 * 2       // edge_face (u16)
                           + (size_t)nq * 8 * 4, 0);    // cell_nodes (u32×8)
            TopoAux* th = (TopoAux*)aux_buf.data();
            th->nquad = (u32)nq;
            th->nedge = nedge;
            th->off_quad_cell = (u32)sizeof(TopoAux);
            th->off_face_edge = th->off_quad_cell + (u32)nq * 4;
            th->off_edge_node = th->off_face_edge + (u32)nq * 4 * 2;
            th->off_edge_face = th->off_edge_node + nedge * 2 * 2;
            th->off_cell_nodes = th->off_edge_face + nedge * 2 * 2;
            th->face_edges_per = 4;   // 结构网格的面是四边形
            {
                u32* qc = (u32*)(aux_buf.data() + th->off_quad_cell);
                for (size_t q = 0; q < nq; ++q) qc[q] = fc[q];
                u16* fe = (u16*)(aux_buf.data() + th->off_face_edge);
                for (size_t k = 0; k < face_edge.size(); ++k) fe[k] = (u16)face_edge[k];
                u16* en = (u16*)(aux_buf.data() + th->off_edge_node);
                for (size_t k = 0; k < edge_verts.size(); ++k) en[k] = (u16)edge_verts[k];
                u16* ef = (u16*)(aux_buf.data() + th->off_edge_face);
                for (size_t k = 0; k < edge_faces.size(); ++k)
                    ef[k] = (edge_faces[k] == 0xFFFFFFFFu) ? kTopoNoFace : (u16)edge_faces[k];
                u32* cn = (u32*)(aux_buf.data() + th->off_cell_nodes);
                for (size_t k = 0; k < cell_nodes.size(); ++k) cn[k] = cell_nodes[k];
            }

            em.ent_override = ent_dir;
            if (face_src == 0) {
                st = emit_idx(kGeomFace, 0, verts.data(), (u64)verts.size() * 2,
                              face_idx[dir], aux_buf.data(), (u64)aux_buf.size());
                if (st == kOk) face_src = w.block_count();
            } else {
                em.base.ref_record = face_src;
                st = emit_idx(kGeomFace, 0, 0, 0, face_idx[dir],
                              aux_buf.data(), (u64)aux_buf.size());
                em.base.ref_record = 0;
            }
            if (st != kOk) {
                em.ent_override = 0;
                std::printf("第 %zu 块方向面 %u 写入失败: %s\n", bi, dir, status_name(st));
                return 1;
            }
        }
        em.ent_override = 0;

        // 内部面：单元之间的共用面。边界面个数随 N² 涨，内部面随 N³ 涨，
        // 千万量级单元全部展开就是亿级图元。
        // 共享面 L0 的顶点缓冲，不重复存顶点；也不写 quad->cell 附加表，
        // 5000 万个面 × 4 字节就是 200 MB，内部面的单元反查不走这张表。
        if (grid.interior_quad_count()) {
            indices.clear();
            const u64 nq_int = grid.interior_quad_count();
            for (u64 qi = 0; qi < nq_int; ++qi) {
                const u32* q = &grid.interior_quads[(size_t)qi * 4];
                if (stamp[q[0]] != stamp_id || stamp[q[1]] != stamp_id ||
                    stamp[q[2]] != stamp_id || stamp[q[3]] != stamp_id) continue;
                const u32 a = local[q[0]], b1 = local[q[1]],
                          c1 = local[q[2]], d1 = local[q[3]];
                indices.push_back(a); indices.push_back(b1); indices.push_back(c1);
                indices.push_back(a); indices.push_back(c1); indices.push_back(d1);
            }
            if (!indices.empty()) {
                em.ent_override = em.ent_interior;
                // 内部块没有边界面时，内部面自带顶点；否则共享第一条面记录的顶点
                const u16* ivb = 0;
                u64 ivb_bytes = 0;
                if (face_src) {
                    em.base.ref_record = face_src;
                } else {
                    ivb = verts.data();
                    ivb_bytes = (u64)verts.size() * 2;
                }
                st = emit_idx(kGeomFaceInner, 0, ivb, ivb_bytes, indices, 0, 0);
                if (st != kOk) {
                    em.ent_override = 0;
                    em.base.ref_record = 0;
                    std::printf("第 %zu 块内部面写入失败: %s\n", bi, status_name(st));
                    return 1;
                }
                packed_inner += indices.size() / 6;

                // 内部面的 L1 / L2：每 2 / 4 个四边形取 1。
                // 内部面在远景本来就是一层灰雾，规则抽稀不会损失可读性，
                // 三角形数按 1/2、1/4 降，远景帧率靠这一层回来。
                // 不抽稀就会让“亿级图元”在远景也要全量光栅化。
                const size_t nquad_i = indices.size() / 6;
                for (u32 lv = 1; lv <= 2; ++lv) {
                    const size_t step = (lv == 1) ? 2u : 4u;
                    if (nquad_i / step < 8) break;
                    sub.clear();
                    sub.reserve((nquad_i / step + 1) * 6);
                    for (size_t q = 0; q < nquad_i; q += step) {
                        for (int t = 0; t < 6; ++t) sub.push_back(indices[q * 6 + (size_t)t]);
                    }
                    st = emit_idx(kGeomFaceInner, lv, ivb, ivb_bytes, sub, 0, 0);
                    if (st != kOk) {
                        em.ent_override = 0;
                        em.base.ref_record = 0;
                        std::printf("第 %zu 块内部面 L%u 写入失败: %s\n", bi, lv, status_name(st));
                        return 1;
                    }
                }
                em.ent_override = 0;
                em.base.ref_record = 0;
            }
        }

        // 面 L1(1/4) / L2(1/16)，用二次误差简化
        // 默认关闭：当前简化器对“打开的块表面”（边界不闭合）会收出大三角形，
        // 失真明显。等换成带拓扑约束的简化器再开。开时靠 --face-lod。
        if (face_lod && indices.size() >= 36) {
            std::vector<u8> pinned((size_t)nlocal, 0);
            {
                const f64 exmax = ex.x > ex.y ? (ex.x > ex.z ? ex.x : ex.z)
                                              : (ex.y > ex.z ? ex.y : ex.z);
                const f64 eps = 1e-9 + 0.001 * exmax;
                for (u32 vi = 0; vi < nlocal; ++vi) {
                    const f64 px = lpos[(size_t)vi * 3 + 0];
                    const f64 py = lpos[(size_t)vi * 3 + 1];
                    const f64 pz = lpos[(size_t)vi * 3 + 2];
                    if (std::fabs(px - bb.mn.x) < eps || std::fabs(px - bb.mx.x) < eps ||
                        std::fabs(py - bb.mn.y) < eps || std::fabs(py - bb.mx.y) < eps ||
                        std::fabs(pz - bb.mn.z) < eps || std::fabs(pz - bb.mx.z) < eps)
                        pinned[(size_t)vi] = 1;
                }
            }

            FaceSimplifier fs;
            const u64 tri0 = indices.size() / 3;
            for (u32 lv = 1; lv <= 2; ++lv) {
                const u32 target = (u32)(tri0 / (lv == 1 ? 4 : 16));
                if (target < 4) continue;
                std::vector<u32> t2;
                std::vector<f64> p2;
                if (fs.simplify_compact(indices.data(), tri0, lpos.data(), nlocal,
                                        target, pinned.data(), t2, p2) != kOk) continue;
                if (t2.empty() || p2.size() < 9) continue;
                const size_t nv2 = p2.size() / 3;
                std::vector<u16> v2(nv2 * 4);
                for (size_t vi = 0; vi < nv2; ++vi) {
                    const f64 px = p2[vi * 3 + 0];
                    const f64 py = p2[vi * 3 + 1];
                    const f64 pz = p2[vi * 3 + 2];
                    v2[vi * 4 + 0] = (u16)((px - bb.mn.x) / sxq + 0.5);
                    v2[vi * 4 + 1] = (u16)((py - bb.mn.y) / syq + 0.5);
                    v2[vi * 4 + 2] = (u16)((pz - bb.mn.z) / szq + 0.5);
                    v2[vi * 4 + 3] = 0;
                }
                st = emit_idx(kGeomFace, lv, v2.data(), (u64)v2.size() * 2, t2, 0, 0);
                if (st != kOk) { std::printf("第 %zu 块面 L%u 写入失败: %s\n", bi, lv, status_name(st)); return 1; }
            }
        }

        // 边：从四边形面恢复网格线（polyline），再按线间步长烤 5 级。
        // 为什么不按四边形存：相邻四边形共享的边会重复，且抽稀只能整块四边形跳，
        // 跳掉那段就是缺口，远景看是点线。按折线存后抽稀是整条抽，线始终连续。
        {
            const size_t nquad = quad_local.size() / 4;
            std::vector<u32> pool;
            std::vector<EdgePolyline> lines;
            const Status ps = build_edge_polylines(quad_local.data(), (u64)nquad,
                                                   lpos.data(), (u64)nlocal,
                                                   (f64)spec.cell_size,
                                                   pool, lines);
            if (ps != kOk) {
                std::printf("第 %zu 块网格线恢复失败: %s\n", bi, status_name(ps));
                return 1;
            }
            for (u32 k = 0; k <= 4; ++k) {
                std::vector<u32> e;
                if (bake_edge_lod(pool, lines, k, e) != kOk || e.empty()) break;
                if (bi < 2) {
                    std::printf("    [edge] block=%zu L%u lines=%zu pool=%zu -> %zu indices\n",
                                bi, k, lines.size(), pool.size(), e.size());
                }
                em.base.ref_record = face_src;
                st = emit_idx(kGeomEdge, k, 0, 0, e, 0, 0);
                em.base.ref_record = 0;
                if (st != kOk) { std::printf("第 %zu 块边 L%u 写入失败: %s\n", bi, k, status_name(st)); return 1; }
            }
            if (bi == 0) {
                std::printf("  [边] 第 1 块：四边形 %zu -> 网格线 %zu 条，顶点 %zu\n",
                            nquad, lines.size(), pool.size());
            }
        }

        // 点：节点位置，无索引（DrawArrays），顶点与面 L0 共享
        if (!verts.empty()) {
            em.base.ref_record = face_src;
            st = em(kGeomPoint, 1, 0, 0, 0, 0);
            em.base.ref_record = 0;
            if (st != kOk) { std::printf("第 %zu 块点写入失败: %s\n", bi, status_name(st)); return 1; }
        }
        packed_nodes += nlocal;

        if ((bi + 1) % 20 == 0 || bi + 1 == ot.blocks.size())
            std::printf("  ... 已打包 %zu/%zu 块\n", bi + 1, ot.blocks.size());
    }

    // ---- 场数据（f32，单元中心） ----
    {
        std::vector<f32>& f32v = field_vals;
        if (f32v.empty()) {
            std::printf("场数据为空\n");
            return 1;
        }

        FieldRecord fr;
        std::memset(&fr, 0, sizeof(fr));
        std::strncpy(fr.name, "pressure", sizeof(fr.name) - 1);
        fr.assoc = kAssocCell;
        fr.type  = kFieldScalar;
        fr.comps = 1;
        fr.count = (u64)f32v.size();
        st = w.add_field(fr, f32v.data(), (u64)f32v.size() * sizeof(f32));
        if (st != kOk) {
            std::printf("场写入失败: %s\n", status_name(st));
            return 1;
        }

        // 第二条场：把压力按单元序反向。用途是变量切换的 A/B 基准，
        // 有了两个变量才能量出“换纹理”与“重烘顶点”的差距。
        {
            std::vector<f32> temp(f32v.size());
            const float lo = 300.0f, hi = 900.0f;
            for (size_t k = 0; k < f32v.size(); ++k) {
                const float t = f32v.size() > 1
                    ? (float)((double)k / (double)(f32v.size() - 1)) : 0.0f;
                temp[k] = lo + (hi - lo) * t;
            }
            FieldRecord tr2;
            std::memset(&tr2, 0, sizeof(tr2));
            std::strncpy(tr2.name, "temperature", sizeof(tr2.name) - 1);
            tr2.assoc = kAssocCell;
            tr2.type  = kFieldScalar;
            tr2.comps = 1;
            tr2.count = (u64)temp.size();
            st = w.add_field(tr2, temp.data(), (u64)temp.size() * sizeof(f32));
            if (st != kOk) {
                std::printf("温度场写入失败: %s\n", status_name(st));
                return 1;
            }
        }
    }

    // ---- 单元质量场（结构化合成网格同样生成，命名与 CGNS/非结构路径一致）----
    // 和物理场（pressure/temperature）互不影响：--field 只选物理场函数，
    // 质量场是独立追加的派生量。MVW_QUALITY=0 关闭，MVW_QUALITY_MAX_CELLS 调上限。
    {
        bool want_quality = true;
        if (const char* e = std::getenv("MVW_QUALITY")) {
            if (e[0] == '0') want_quality = false;
        }
        const u32 qmax = quality_max_cells();
        if (want_quality && ncell > (u64)qmax) {
            std::printf("[warn] 单元数 %llu 超过质量场上限 %u（MVW_QUALITY_MAX_CELLS 可调），"
                        "跳过 __volume/__aspect/__skew/__jacobian\n",
                        (unsigned long long)ncell, qmax);
        } else if (want_quality) {
            CellQualityFlags qflags;
            CellQuality q;
            const Status qs = compute_structured_quality(spec.nx, spec.ny, spec.nz,
                                                         grid.node_xyz.data(), 3,
                                                         qflags, q);
            if (qs != kOk) {
                std::printf("[warn] 单元质量计算失败(%s)，跳过质量场\n", status_name(qs));
            } else {
                const char* qname[4] = { "__volume", "__aspect", "__skew", "__jacobian" };
                const std::vector<f32>* qvals[4] = { &q.volume, &q.aspect,
                                                     &q.skew, &q.jacobian };
                for (int qi = 0; qi < 4; ++qi) {
                    if (qvals[qi]->empty()) continue;
                    FieldRecord qr;
                    std::memset(&qr, 0, sizeof(qr));
                    std::strncpy(qr.name, qname[qi], sizeof(qr.name) - 1);
                    qr.assoc = kAssocCell;
                    qr.type  = kFieldScalar;
                    qr.comps = 1;
                    qr.count = (u64)qvals[qi]->size();
                    st = w.add_field(qr, qvals[qi]->data(),
                                     (u64)qvals[qi]->size() * sizeof(f32));
                    if (st != kOk) {
                        std::printf("质量场 %s 写入失败: %s\n", qname[qi], status_name(st));
                        return 1;
                    }
                }
            }
        }
    }

    // ---- 落盘 ----
    st = w.write(out_path);
    if (st != kOk) {
        std::printf("写包失败: %s\n", status_name(st));
        return 1;
    }
    std::printf("打包完成 %.2fs\n", now_seconds() - t2);
    std::printf("块=%u  包内节点=%llu  包内四边形=%llu  内部面三角形=%llu\n",
                w.block_count(),
                (unsigned long long)packed_nodes,
                (unsigned long long)packed_quads,
                (unsigned long long)packed_inner);
    std::printf("顶点数据 %.1f MB  索引数据 %.1f MB\n",
                (double)total_vertex_bytes / 1048576.0,
                (double)total_index_bytes / 1048576.0);

    // ---- 校验 ----
    if (verify) {
        if (verify_pack(out_path, grid.cell_count()) != 0) return 1;
    }

    std::printf("总耗时 %.2fs\n", now_seconds() - t0);
    return 0;
}
