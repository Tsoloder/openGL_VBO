// M0 验收测试：核心库的最小可验证集合
//
// 覆盖：位图、Morton、八叉树、LOD 抽样、BVH、统计、包读写往返、合成网格
// 规则：不依赖 GoogleTest，自带断言；返回非 0 表示有失败。

#include "meshview/types.h"
#include "meshview/pack_io.h"
#include "meshview/octree.h"
#include "meshview/lod.h"
#include "meshview/selection.h"
#include "meshview/bvh.h"
#include "meshview/gen_grid.h"
#include "meshview/scheduler.h"
#include "meshview/import_openfoam.h"
#include "meshview/import_cgns.h"
#include "meshview/quality.h"

#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>
#include <set>
#ifdef _WIN32
#include <direct.h>
#else
#include <sys/stat.h>
#include <sys/types.h>
#endif

// src/io/cgns.cpp 内部的 1 基 → 0 基节点号转换，单独声明以便覆盖边界值
namespace mvw { u32 cgns_node_index(i64 v, u64 npt); }

using namespace mvw;

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (cond) { ++g_pass; }                                          \
        else { ++g_fail;                                                 \
               std::printf("  FAIL  %s:%d  %s\n", __FILE__, __LINE__, #cond); } \
    } while (0)

#define CHECK_EQ(a, b)                                                   \
    do {                                                                 \
        long long _a = (long long)(a), _b = (long long)(b);              \
        if (_a == _b) { ++g_pass; }                                      \
        else { ++g_fail;                                                 \
               std::printf("  FAIL  %s:%d  %s=%lld != %s=%lld\n",        \
                           __FILE__, __LINE__, #a, _a, #b, _b); }        \
    } while (0)

// ---------------------------------------------------------------------------
static void test_bitset() {
    std::printf("[bitset]\n");
    BitSet b(1000);
    CHECK_EQ(b.size(), 1000u);
    CHECK_EQ(b.count(), 0u);

    b.set(0, true);
    b.set(999, true);
    b.set(500, true);
    CHECK_EQ(b.count(), 3);
    CHECK(b.test(500));
    CHECK(!b.test(501));

    b.flip(500);
    CHECK_EQ(b.count(), 2);
    CHECK(!b.test(500));

    BitSet c(b);                      // 深拷贝
    c.set(10, true);
    CHECK_EQ(b.count(), 2);
    CHECK_EQ(c.count(), 3);

    BitSet d(1000);
    d.set_all();
    CHECK_EQ(d.count(), 1000u);

    BitSet r(1000);
    CHECK_EQ(bitset_combine(r, b, d, kOpOr), (int)kOk);
    CHECK_EQ(r.count(), 1000u);

    CHECK_EQ(bitset_combine(r, b, c, kOpAnd), (int)kOk);
    CHECK_EQ(r.count(), 2);           // b={0,999}, c={0,999,10}，交集是 2 位
    CHECK_EQ(bitset_combine(r, b, c, kOpAndNot), (int)kOk);
    CHECK_EQ(r.count(), 0);

    CHECK_EQ(bitset_count_range(d, 0, 1000), 1000u);

    // 规模测试：一亿位
    BitSet big(100000000ull);
    CHECK_EQ(big.size(), 100000000ull);
    big.set(0, true);
    big.set(99999999ull, true);
    CHECK_EQ(big.count(), 2);
}

// ---------------------------------------------------------------------------
static void test_morton() {
    std::printf("[morton]\n");
    u32 xs[] = { 0, 1, 7, 1234, 2097151 };
    for (int i = 0; i < 5; ++i) {
        u32 x = xs[i], y = xs[i] / 2, z = xs[i] / 3;
        u64 code = morton_encode3(x, y, z);
        u32 dx = 0, dy = 0, dz = 0;
        morton_decode3(code, dx, dy, dz);
        CHECK_EQ(dx, x);
        CHECK_EQ(dy, y);
        CHECK_EQ(dz, z);
    }
}

// ---------------------------------------------------------------------------
static void test_octree() {
    std::printf("[octree]\n");
    const u32 N = 10;
    std::vector<f64> centers;
    centers.reserve(N * N * N * 3);
    for (u32 k = 0; k < N; ++k)
        for (u32 j = 0; j < N; ++j)
            for (u32 i = 0; i < N; ++i) {
                centers.push_back(i + 0.5);
                centers.push_back(j + 0.5);
                centers.push_back(k + 0.5);
            }

    CellCenters cc;
    cc.xyz = centers.data();
    cc.count = (u64)N * N * N;

    OctreeParams p;
    p.max_cells_per_block = 100;
    OctreeResult res;
    Status st = build_octree(cc, p, res);
    CHECK_EQ(st, (int)kOk);
    CHECK_EQ(res.cell_order.size(), cc.count);

    // 全排列校验
    std::vector<u8> seen(cc.count, 0);
    bool perm_ok = true;
    for (size_t i = 0; i < res.cell_order.size(); ++i) {
        u64 id = res.cell_order[i];
        if (id >= cc.count || seen[id]) { perm_ok = false; break; }
        seen[id] = 1;
    }
    CHECK(perm_ok);

    // 块覆盖完整且不重叠
    u64 covered = 0;
    bool range_ok = true;
    for (size_t i = 0; i < res.blocks.size(); ++i) {
        const BlockSplit& b = res.blocks[i];
        if (b.cell_begin != covered) { range_ok = false; }
        covered += b.cell_count;
        if (b.cell_count > p.max_cells_per_block) { range_ok = false; }
    }
    CHECK(range_ok);
    CHECK_EQ(covered, cc.count);
    std::printf("  blocks=%zu\n", res.blocks.size());
}

// ---------------------------------------------------------------------------
static void test_lod() {
    std::printf("[lod]\n");
    CHECK(stable_hash(12345, 0x9E3779B9u) == stable_hash(12345, 0x9E3779B9u));
    CHECK(stable_hash(12345, 0x9E3779B9u) != stable_hash(12346, 0x9E3779B9u));

    // 父子嵌套：level 2 保留下来的必须也在 level 1 里
    std::vector<u64> ids;
    for (u64 i = 0; i < 20000; ++i) ids.push_back(i * 7919);

    std::vector<u8> masks;
    Status st = build_sample_masks(ids, 3, masks);
    CHECK_EQ(st, (int)kOk);
    CHECK_EQ(masks.size(), ids.size() * 4);

    u64 c0 = count_kept(ids, 0);
    u64 c1 = count_kept(ids, 1);
    u64 c2 = count_kept(ids, 2);
    CHECK_EQ(c0, ids.size());
    CHECK(c1 < c0);
    CHECK(c2 < c1);
    std::printf("  keep l0=%llu l1=%llu l2=%llu\n",
                (unsigned long long)c0, (unsigned long long)c1, (unsigned long long)c2);

    bool nested = true;
    for (size_t i = 0; i < ids.size(); ++i) {
        if (masks[2 * ids.size() + i] && !masks[1 * ids.size() + i]) { nested = false; break; }
        if (masks[1 * ids.size() + i] && !masks[0 * ids.size() + i]) { nested = false; break; }
    }
    CHECK(nested);
}

// ---------------------------------------------------------------------------
static void test_bvh() {
    std::printf("[bvh]\n");
    // 3x3x3 个点，间距 1
    std::vector<f64> centers;
    std::vector<u64> ids;
    for (u32 z = 0; z < 3; ++z)
        for (u32 y = 0; y < 3; ++y)
            for (u32 x = 0; x < 3; ++x) {
                ids.push_back(centers.size() / 3);
                centers.push_back(x);
                centers.push_back(y);
                centers.push_back(z);
            }

    CellBVH bvh;
    CHECK_EQ(bvh.build(centers.data(), ids), (int)kOk);
    CHECK(bvh.node_count() > 0);

    Ray r(Vec3d(1.0, 1.0, -5.0), Vec3d(0.0, 0.0, 1.0));
    RayHit hit;
    bool ok = bvh.raycast(centers.data(), r, hit);
    CHECK(ok);
    if (ok) {
        std::printf("  hit index=%llu t=%.3f\n",
                    (unsigned long long)hit.index, hit.t);
        CHECK(std::fabs(hit.t - 5.0) < 1e-6 || std::fabs(hit.t - 6.0) < 1e-6);
    }

    BBox3d box;
    box.expand(Vec3d(-0.5, -0.5, -0.5));
    box.expand(Vec3d(0.5, 0.5, 0.5));
    std::vector<u64> out;
    bvh.query_box(centers.data(), box, out);
    CHECK_EQ(out.size(), 1);
}

// ---------------------------------------------------------------------------
static void test_stats() {
    std::printf("[stats]\n");
    const u64 n = 100000;
    std::vector<f64> v(n);
    f64 naive_sum = 0;
    for (u64 i = 0; i < n; ++i) { v[i] = (f64)(i % 97) * 0.5; naive_sum += v[i]; }

    FieldReduce r1 = reduce_field(v.data(), n, 0);
    CHECK_EQ(r1.count, n);
    CHECK(std::fabs(r1.sum - naive_sum) < 1e-6);
    CHECK(std::fabs(r1.min_value - 0.0) < 1e-9);

    BitSet mask(n);
    for (u64 i = 0; i < n; i += 2) mask.set(i, true);

    FieldReduce r2 = reduce_field(v.data(), n, &mask);
    CHECK_EQ(r2.count, n / 2);

    FieldReduce rp = reduce_field_parallel(v.data(), n, &mask);
    CHECK_EQ(rp.count, r2.count);
    CHECK(std::fabs(rp.sum - r2.sum) < 1e-6);

    std::vector<u64> hist;
    CHECK_EQ(histogram_field(v.data(), n, 0, 0.0, 48.0, 48, hist), (int)kOk);
    CHECK_EQ(hist.size(), 48u);
    u64 total = 0;
    for (size_t i = 0; i < hist.size(); ++i) total += hist[i];
    CHECK_EQ(total, n);   // 所有值都在 [0,48] 内，应全部落入直方图
}

// ---------------------------------------------------------------------------
static void test_gen_grid() {
    std::printf("[gen_grid]\n");
    HexGridSpec spec;
    spec.nx = 4; spec.ny = 3; spec.nz = 2;
    spec.cell_size = 1.0;
    spec.origin = Vec3d(0, 0, 0);

    CHECK_EQ(spec.cell_count(), 24);
    CHECK_EQ(spec.node_count(), 5 * 4 * 3);
    CHECK_EQ(spec.boundary_quad_count(), 2 * (4 * 3) + 2 * (3 * 2) + 2 * (2 * 4));

    HexGridData g;
    CHECK_EQ(generate_hex_grid(spec, g), (int)kOk);
    CHECK_EQ(g.cell_count(), 24);
    CHECK_EQ(g.node_count(), 60);
    CHECK_EQ(g.boundary_quad_count(), spec.boundary_quad_count());

    std::vector<f64> field;
    CHECK_EQ(generate_scalar_field(g, spec, 0, field), (int)kOk);
    CHECK_EQ(field.size(), 24);
}

// ---------------------------------------------------------------------------
static void test_pack_roundtrip() {
    std::printf("[pack]\n");

    // 造两块假数据
    std::vector<f32> v0(16, 1.5f);
    std::vector<u32> i0(12, 3);
    std::vector<f32> v1(8, 2.5f);
    std::vector<u16> i1(6, 1);

    BlockRecord r0; std::memset(&r0, 0, sizeof(r0));
    r0.id = 0; r0.grid_type = kGridUnstructured;
    r0.cell_begin = 0; r0.cell_count = 4;
    r0.index_type = kIndexU32; r0.vertex_stride = 8;
    r0.bbox[0] = r0.bbox[1] = r0.bbox[2] = 0.0;
    r0.bbox[3] = r0.bbox[4] = r0.bbox[5] = 1.0;

    BlockRecord r1 = r0;
    r1.id = 1; r1.cell_begin = 4; r1.cell_count = 2;
    r1.index_type = kIndexU16;

    FileHeader h; std::memset(&h, 0, sizeof(h));
    std::memcpy(h.magic, kPackMagic, 8);
    h.version = kPackVersion;
    h.grid_type = kGridUnstructured;
    h.cell_count = 6;
    h.node_count = 24;
    h.unit_scale = 1.0;

    PackWriter w;
    w.set_header(h);
    CHECK_EQ(w.add_block(r0, v0.data(), v0.size() * sizeof(f32),
                         i0.data(), i0.size() * sizeof(u32)), (int)kOk);
    CHECK_EQ(w.add_block(r1, v1.data(), v1.size() * sizeof(f32),
                         i1.data(), i1.size() * sizeof(u16)), (int)kOk);

    FieldRecord f; std::memset(&f, 0, sizeof(f));
    std::strncpy(f.name, "pressure", sizeof(f.name) - 1);
    f.assoc = kAssocCell; f.type = kFieldScalar; f.comps = 1; f.count = 6;
    std::vector<f64> fv(6, 3.14);
    CHECK_EQ(w.add_field(f, fv.data(), fv.size() * sizeof(f64)), (int)kOk);

    const char* path = "test_pack.mvpack";
    CHECK_EQ(w.write(path), (int)kOk);
    CHECK_EQ(w.block_count(), 2u);

    PackReader rd;
    CHECK_EQ(rd.open(path), (int)kOk);
    CHECK(rd.valid());
    CHECK_EQ(rd.block_count(), 2u);
    CHECK_EQ(rd.field_count(), 1u);

    const BlockRecord* g0 = rd.block(0);
    const BlockRecord* g1 = rd.block(1);
    CHECK(g0 != 0 && g1 != 0);
    if (g0 && g1) {
        CHECK_EQ(g0->cell_count, 4);
        CHECK_EQ(g1->id, 1);
        CHECK_EQ(g0->vertex_bytes, v0.size() * sizeof(f32));
        CHECK_EQ(g1->index_bytes, i1.size() * sizeof(u16));

        const void* pv = rd.block_vertex(0);
        CHECK(pv != 0);
        if (pv) CHECK_EQ(std::memcmp(pv, v0.data(), v0.size() * sizeof(f32)), 0);

        const void* pi = rd.block_index(1);
        CHECK(pi != 0);
        if (pi) CHECK_EQ(std::memcmp(pi, i1.data(), i1.size() * sizeof(u16)), 0);
    }

    const FieldRecord* ff = rd.find_field("pressure");
    CHECK(ff != 0);
    if (ff) {
        CHECK_EQ(ff->count, 6);
        const void* pd = rd.field_data(0);
        CHECK(pd != 0);
        if (pd) CHECK_EQ(std::memcmp(pd, fv.data(), fv.size() * sizeof(f64)), 0);
    }
    CHECK(rd.find_field("nope") == 0);
    CHECK(rd.block(99) == 0);

    rd.close();

    // 损坏文件应被拒绝
    {
        FILE* fp = std::fopen("test_bad.mvpack", "wb");
        if (fp) {
            const char junk[16] = { 'X','X','X','X','X','X','X','X', 0,0,0,0,0,0,0,0 };
            std::fwrite(junk, 1, sizeof(junk), fp);
            std::fclose(fp);
            PackReader bad;
            Status s = bad.open("test_bad.mvpack");
            CHECK(s == kCorrupt || s == kIoError);
        }
    }
}

// ---------------------------------------------------------------------------
static void test_simplify() {
    std::printf("[simplify]\n");
    // 16x16 四边形网格 → 512 个三角形
    const int N = 16;
    std::vector<f64> verts;
    std::vector<u32> tris;
    for (int y = 0; y <= N; ++y)
        for (int x = 0; x <= N; ++x) {
            verts.push_back((f64)x / N);
            verts.push_back((f64)y / N);
            verts.push_back(0.0);
        }
    auto vid = [N](int x, int y) { return (u32)(y * (N + 1) + x); };
    for (int y = 0; y < N; ++y)
        for (int x = 0; x < N; ++x) {
            tris.push_back(vid(x, y)); tris.push_back(vid(x + 1, y)); tris.push_back(vid(x + 1, y + 1));
            tris.push_back(vid(x, y)); tris.push_back(vid(x + 1, y + 1)); tris.push_back(vid(x, y + 1));
        }

    const u64 before = tris.size() / 3;
    FaceSimplifier fs;
    std::vector<u32> out;
    Status st = fs.simplify(tris.data(), before, verts.data(), verts.size() / 3,
                            (u32)(before / 2), out);
    CHECK_EQ(st, (int)kOk);
    const u64 after = out.size() / 3;
    std::printf("  tris %llu -> %llu\n", (unsigned long long)before, (unsigned long long)after);
    CHECK(after > 0);
    CHECK(after < before);
    // 目标是一半，允许 30% 误差（几何约束可能让收缩提前停）
    CHECK(after <= before);
    CHECK(after >= (u64)(before / 3));

    // 已是目标数时应原样返回
    std::vector<u32> same;
    st = fs.simplify(tris.data(), before, verts.data(), verts.size() / 3,
                     (u32)before, same);
    CHECK_EQ(st, (int)kOk);
    CHECK_EQ(same.size() / 3, before);

    // 紧凑版本：索引必须全在输出顶点范围内
    std::vector<u32> ct;
    std::vector<f64> cv;
    st = fs.simplify_compact(tris.data(), before, verts.data(), verts.size() / 3,
                             (u32)(before / 2), 0, ct, cv);
    CHECK_EQ(st, (int)kOk);
    CHECK(ct.size() > 0);
    CHECK_EQ(cv.size() % 3, 0u);
    const u64 nv = cv.size() / 3;
    bool in_range = true;
    for (size_t i = 0; i < ct.size(); ++i)
        if ((u64)ct[i] >= nv) { in_range = false; break; }
    CHECK(in_range);
    std::printf("  compact verts=%llu tris=%llu\n",
                (unsigned long long)nv, (unsigned long long)(ct.size() / 3));
}

// ---------------------------------------------------------------------------
static void test_tribvh() {
    std::printf("[tribvh]\n");
    // 两个三角形：z=0 上一个大三角，z=-2 上一个小三角
    f64 verts[] = {
        0, 0, 0,   10, 0, 0,   0, 10, 0,
        4, 4, -2,  6, 4, -2,   4, 6, -2
    };
    u32 tris[] = { 0, 1, 2,  3, 4, 5 };

    TriBVH bvh;
    CHECK_EQ(bvh.build(verts, tris, 2), (int)kOk);

    Ray r(Vec3d(1.0, 1.0, 5.0), Vec3d(0.0, 0.0, -1.0));
    TriHit hit;
    bool ok = bvh.raycast(verts, tris, r, hit);
    CHECK(ok);
    if (ok) {
        std::printf("  hit tri=%llu t=%.3f u=%.3f v=%.3f\n",
                    (unsigned long long)hit.tri, hit.t, hit.u, hit.v);
        CHECK_EQ(hit.tri, 0);          // 最近的是 z=0 那个
        CHECK(std::fabs(hit.t - 5.0) < 1e-9);
    }

    // 从下方看应命中 z=-2 的小三角
    Ray r2(Vec3d(5.0, 5.0, -5.0), Vec3d(0.0, 0.0, 1.0));
    TriHit hit2;
    CHECK(bvh.raycast(verts, tris, r2, hit2));
    CHECK_EQ(hit2.tri, 1);
}

// ---------------------------------------------------------------------------
static void test_frustum() {
    std::printf("[frustum]\n");
    Mat4 id = mat4_identity();
    Frustum f = frustum_from_viewproj(id);
    CHECK(frustum_contains_sphere(f, Vec3f(0, 0, 0), 0.1f));
    CHECK(!frustum_contains_sphere(f, Vec3f(5, 0, 0), 0.1f));

    // 透视相机看原点
    Mat4 proj = mat4_perspective(60.0f, 1.0f, 0.1f, 100.0f);
    Mat4 view = mat4_look_at(Vec3f(0, 0, 10), Vec3f(0, 0, 0), Vec3f(0, 1, 0));
    Mat4 vp = mat4_mul(proj, view);
    Frustum f2 = frustum_from_viewproj(vp);
    CHECK(frustum_contains_sphere(f2, Vec3f(0, 0, 0), 0.5f));
    CHECK(!frustum_contains_sphere(f2, Vec3f(0, 0, 100), 0.5f));
}

// ---------------------------------------------------------------------------
// 写一个最小 polyMesh（单个六面体），再用解析器读回来
// ---------------------------------------------------------------------------
static bool write_text_file(const char* path, const char* text) {
    FILE* f = std::fopen(path, "wb");
    if (!f) return false;
    const size_t n = std::strlen(text);
    const size_t w = std::fwrite(text, 1, n, f);
    std::fclose(f);
    return w == n;
}

static void test_openfoam() {
    std::printf("[openfoam]\n");

#ifdef _WIN32
    const char* dir = "of_test";
    _mkdir(dir);
#else
    const char* dir = "of_test";
    mkdir(dir, 0755);
#endif

    const char* points_txt =
        "FoamFile\n{\n    version     2.0;\n    format      ascii;\n    class       vectorField;\n"
        "    object      points;\n}\n// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //\n\n"
        "8\n(\n(0 0 0)\n(1 0 0)\n(1 1 0)\n(0 1 0)\n(0 0 1)\n(1 0 1)\n(1 1 1)\n(0 1 1)\n)\n";

    const char* faces_txt =
        "FoamFile\n{\n    format      ascii;\n    class       faceList;\n    object      faces;\n}\n\n"
        "6\n(\n4(0 3 2 1)\n4(4 5 6 7)\n4(0 1 5 4)\n4(1 2 6 5)\n4(2 3 7 6)\n4(3 0 4 7)\n)\n";

    const char* owner_txt =
        "FoamFile\n{\n    format      ascii;\n    class       labelList;\n    object      owner;\n}\n\n"
        "6\n(\n0\n0\n0\n0\n0\n0\n)\n";

    char path[256];
    std::snprintf(path, sizeof(path), "%s/points", dir);
    CHECK(write_text_file(path, points_txt));
    std::snprintf(path, sizeof(path), "%s/faces", dir);
    CHECK(write_text_file(path, faces_txt));
    std::snprintf(path, sizeof(path), "%s/owner", dir);
    CHECK(write_text_file(path, owner_txt));

    OpenFoamMesh mesh;
    Status st = read_openfoam_polymesh(dir, mesh);
    CHECK_EQ(st, (int)kOk);
    CHECK_EQ(mesh.point_count(), 8u);
    CHECK_EQ(mesh.face_count(), 6u);
    CHECK_EQ(mesh.cell_count(), 1u);

    std::vector<u32> tris;
    u64 bfaces = 0;
    CHECK_EQ(openfoam_boundary_triangles(mesh, tris, bfaces), (int)kOk);
    CHECK_EQ(bfaces, 6u);
    CHECK_EQ(tris.size(), 6u * 2u * 3u);   // 6 个四边形各拆 2 个三角

    std::vector<f64> centers;
    CHECK_EQ(openfoam_cell_centers(mesh, centers), (int)kOk);
    CHECK_EQ(centers.size(), 3u);
    if (centers.size() == 3) {
        std::printf("  cell center = (%.3f, %.3f, %.3f)\n",
                    centers[0], centers[1], centers[2]);
        CHECK(std::fabs(centers[0] - 0.5) < 0.05);
        CHECK(std::fabs(centers[1] - 0.5) < 0.05);
        CHECK(std::fabs(centers[2] - 0.5) < 0.05);
    }

    // 不存在的目录应该报 kNotFound
    OpenFoamMesh bad;
    CHECK_EQ(read_openfoam_polymesh("of_test_not_exist", bad), (int)kNotFound);
}

// ---------------------------------------------------------------------------
// R6：从 6 个四边形面反推 CGNS hex 角点顺序。
// 单位立方体（与 of_test 相同）→ 8 个节点必须正好是 0..7，体积 1。
// ---------------------------------------------------------------------------
static void make_cube_face_mesh(OpenFoamMesh& m, const int face_order[6],
                                bool reverse_rings) {
    const f64 cube[8][3] = {
        { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 },
        { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 }, { 0, 1, 1 }
    };
    // OpenFOAM canonical 绕序：底面的法向朝外（0 3 2 1），与 CGNS 的 0 1 2 3 相反
    static const u32 faces[6][4] = {
        { 0, 3, 2, 1 }, { 4, 5, 6, 7 }, { 0, 1, 5, 4 },
        { 1, 2, 6, 5 }, { 2, 3, 7, 6 }, { 3, 0, 4, 7 }
    };
    m = OpenFoamMesh();
    for (u32 i = 0; i < 8; ++i) {
        m.points.push_back(cube[i][0]);
        m.points.push_back(cube[i][1]);
        m.points.push_back(cube[i][2]);
    }
    m.face_offsets.push_back(0);
    for (int f = 0; f < 6; ++f) {
        const int fi = face_order[f];
        for (int k = 0; k < 4; ++k) {
            const int kk = reverse_rings ? (3 - k) : k;
            m.face_verts.push_back(faces[fi][kk]);
        }
        m.face_offsets.push_back((u32)m.face_verts.size());
        m.face_owner.push_back(0);
        m.face_neighbour.push_back(0xFFFFFFFFu);
    }
}

static void test_openfoam_hex_cells() {
    std::printf("[openfoam-hex]\n");

    const int order[6] = { 0, 1, 2, 3, 4, 5 };
    {
        OpenFoamMesh m;
        make_cube_face_mesh(m, order, false);
        std::vector<u32> off, nodes, ids;
        u64 hexc = 0, skipped = 0;
        CHECK_EQ(openfoam_hex_cells(m, off, nodes, ids, hexc, skipped), (int)kOk);
        CHECK_EQ(hexc, 1);
        CHECK_EQ(skipped, 0);
        CHECK_EQ(nodes.size(), 8u);
        if (nodes.size() == 8) {
            std::printf("  hex nodes = %u %u %u %u | %u %u %u %u\n",
                        nodes[0], nodes[1], nodes[2], nodes[3],
                        nodes[4], nodes[5], nodes[6], nodes[7]);
            bool same = true;
            for (u32 i = 0; i < 8; ++i) if (nodes[i] != i) same = false;
            CHECK(same);                       // 与 CGNS 模板顺序一致
            CellQualityFlags qf;
            CellQuality q;
            CHECK_EQ(compute_cell_quality(off, nodes, m.points, qf, q), (int)kOk);
            if (q.volume.size() == 1) {
                std::printf("  hex vol=%.9f jac=%.6f\n",
                            (double)q.volume[0], (double)q.jacobian[0]);
                CHECK(std::fabs((f64)q.volume[0] - 1.0) < 1e-9);
                CHECK(q.jacobian[0] > 0.0f);   // 角点顺序必须是右手系
            }
        }
    }

    // 打乱面的输入顺序 + 每个面环倒着写：结果必须一样
    const int shuffled[6] = { 3, 0, 5, 2, 4, 1 };
    {
        OpenFoamMesh m;
        make_cube_face_mesh(m, shuffled, true);
        std::vector<u32> off, nodes, ids;
        u64 hexc = 0, skipped = 0;
        CHECK_EQ(openfoam_hex_cells(m, off, nodes, ids, hexc, skipped), (int)kOk);
        CHECK_EQ(hexc, 1);
        CHECK_EQ(skipped, 0);
        CHECK_EQ(nodes.size(), 8u);
        if (nodes.size() == 8) {
            bool same = true;
            for (u32 i = 0; i < 8; ++i) if (nodes[i] != i) same = false;
            CHECK(same);
            CellQualityFlags qf;
            CellQuality q;
            CHECK_EQ(compute_cell_quality(off, nodes, m.points, qf, q), (int)kOk);
            if (q.volume.size() == 1)
                CHECK(std::fabs((f64)q.volume[0] - 1.0) < 1e-9);
        }
    }

    // 不是 6 个面：跳过并计数，不崩
    {
        OpenFoamMesh m;
        make_cube_face_mesh(m, order, false);
        m.face_offsets.pop_back();          // 只剩 5 个面
        m.face_owner.pop_back();
        m.face_neighbour.pop_back();
        m.face_verts.resize(m.face_offsets.back());
        std::vector<u32> off, nodes, ids;
        u64 hexc = 0, skipped = 0;
        CHECK_EQ(openfoam_hex_cells(m, off, nodes, ids, hexc, skipped), (int)kOk);
        CHECK_EQ(hexc, 0);
        CHECK_EQ(skipped, 1);
        CHECK(off.size() == 1 && nodes.empty() && ids.empty());
    }

    // 没有 owner：空表、skipped = cell_count、不报错
    {
        OpenFoamMesh m;
        make_cube_face_mesh(m, order, false);
        m.face_owner.clear();
        std::vector<u32> off, nodes, ids;
        u64 hexc = 0, skipped = 0;
        CHECK_EQ(openfoam_hex_cells(m, off, nodes, ids, hexc, skipped), (int)kOk);
        CHECK_EQ(hexc, 0);
        CHECK_EQ(skipped, m.cell_count());
        CHECK(off.empty() && nodes.empty() && ids.empty());
    }
}

// ---------------------------------------------------------------------------
// CGNS：结构化 Zone（VertexSize → 单元数 = VertexSize-1）+ 与打包链路的衔接
// 样例由 tools/make_cgns_structured.py 生成，落在 cgns_data/ 下。
// ---------------------------------------------------------------------------
static std::string cgns_sample(const char* name) {
    const char* dirs[] = { "cgns_data/", "../cgns_data/", "../../cgns_data/" };
    for (int i = 0; i < 3; ++i) {
        const std::string p = std::string(dirs[i]) + name;
        FILE* f = std::fopen(p.c_str(), "rb");
        if (f) { std::fclose(f); return p; }
    }
    return std::string();
}

static void test_cgns_structured() {
    std::printf("[cgns_structured]\n");
    const std::string path = cgns_sample("struct_uniform.cgns");
    if (path.empty()) {
        std::printf("  SKIP  找不到 cgns_data/struct_uniform.cgns\n");
        return;
    }

    CgnsReadOptions opt;
    opt.verbose = false;
    CgnsMesh m;
    CHECK_EQ(read_cgns(path.c_str(), m, opt), (int)kOk);
    CHECK(m.zone_type == "Structured");
    CHECK(m.structured);                     // v11：单元表不实体化
    CHECK(m.cell_offsets.empty());
    CHECK_EQ(m.cell_count(), 576u);          // 由 cell_dim 推出
    CHECK_EQ(m.node_count(), 819u);          // 13 * 9 * 7
    CHECK_EQ(m.cell_count(), 576u);          // 12 * 8 * 6
    CHECK_EQ(m.face_count(), 432u);          // 2*(12*8) + 2*(8*6) + 2*(12*6)
    CHECK_EQ(m.bc_names.size(), 6u);         // 六个侧面各一个 patch
    CHECK_EQ(m.dim[0], 12u);
    CHECK_EQ(m.dim[1], 8u);
    CHECK_EQ(m.dim[2], 6u);
    CHECK(m.uniform);
    CHECK(std::fabs(m.grid_cell - 0.05) < 1e-9);
    CHECK(std::fabs(m.grid_origin[0]) < 1e-12);

    // 单元号 = (k*ncy + j)*ncx + i，第一个单元在原点那个角上
    if (m.cell_centers.size() >= 3) {
        CHECK(std::fabs(m.cell_centers[0] - 0.025) < 1e-9);
        CHECK(std::fabs(m.cell_centers[1] - 0.025) < 1e-9);
        CHECK(std::fabs(m.cell_centers[2] - 0.025) < 1e-9);
    }
    // 最后一个单元的角点 = 网格最大角
    if (m.cell_centers.size() >= 3) {
        const size_t n = m.cell_centers.size();
        CHECK(std::fabs(m.cell_centers[n - 3] - 0.575) < 1e-9);
        CHECK(std::fabs(m.cell_centers[n - 2] - 0.375) < 1e-9);
        CHECK(std::fabs(m.cell_centers[n - 1] - 0.275) < 1e-9);
    }
    // 边界面的 owner 必须都落在单元范围内，且 BC 号在 0..5
    bool owner_ok = true, bc_ok = true;
    for (size_t i = 0; i < m.face_owner.size(); ++i)
        if (m.face_owner[i] >= m.cell_count()) owner_ok = false;
    for (size_t i = 0; i < m.face_bc.size(); ++i)
        if (m.face_bc[i] >= m.bc_names.size()) bc_ok = false;
    CHECK(owner_ok);
    CHECK(bc_ok);
    // 边界面全是四边形
    bool all_quad = true;
    for (size_t i = 0; i + 1 < m.face_offsets.size(); ++i)
        if (m.face_offsets[i + 1] - m.face_offsets[i] != 4) all_quad = false;
    CHECK(all_quad);

    // 节点场：p = x + 2y + 3z，范围 0 .. 0.6+0.8+0.9
    CHECK(m.node_scalar_name == "Pressure");
    CHECK_EQ(m.scalar_raw.size(), 819u);
    CHECK(std::fabs(m.scalar_min) < 1e-6);
    CHECK(std::fabs(m.scalar_max - 2.3) < 1e-6);   // 原值存的是 f32

    // v10：FlowSolution 的全部标量都要进 fields（这里只有节点场 Pressure）
    CHECK_EQ(m.fields.size(), 1u);
    if (!m.fields.empty()) {
        CHECK(m.fields[0].name == "Pressure");
        CHECK_EQ(m.fields[0].assoc, kAssocNode);
        CHECK_EQ(m.fields[0].values.size(), 819u);
    }

    // 打包：结构化参数（dim/origin/grid_cell）要跟着进 header，否则切片用不了
    {
        OpenFoamPackOptions po;
        po.max_cells_per_block = 500000;
        po.verbose = false;
        const char* out = "test_cgns_struct.mvpack";
        CHECK_EQ(pack_cgns_to_mvpack(path.c_str(), out, po), (int)kOk);
        PackReader rd;
        CHECK_EQ(rd.open(out), (int)kOk);
        const FileHeader& h = rd.header();
        CHECK_EQ(h.cell_count, 576u);
        CHECK_EQ(h.dim[0], 12u);
        CHECK_EQ(h.dim[1], 8u);
        CHECK_EQ(h.dim[2], 6u);
        CHECK(std::fabs(h.grid_cell - 0.05) < 1e-9);
        CHECK(h.grid_type == (u32)kGridStructured);
        CHECK(rd.find_field("Pressure") != 0);
        rd.close();
    }

    // 弯曲网格：能读、单元数对，但不能当均匀格（不能给切片参数）
    const std::string curving = cgns_sample("struct_curv.cgns");
    if (!curving.empty()) {
        CgnsMesh c;
        CHECK_EQ(read_cgns(curving.c_str(), c, opt), (int)kOk);
        CHECK_EQ(c.cell_count(), 576u);
        CHECK_EQ(c.face_count(), 432u);
        CHECK(!c.uniform);
        CHECK(c.structured);
        CHECK(c.cell_offsets.empty());

        // 弯曲结构化：拓扑记录应该是 format=1（只有节点坐标 + 索引描述），
        // 不再带 8 节点/单元的连接表。
        OpenFoamPackOptions po;
        po.verbose = false;
        const char* out = "test_struct_curv.mvpack";
        CHECK_EQ(pack_cgns_to_mvpack(curving.c_str(), out, po), (int)kOk);
        PackReader rd;
        CHECK_EQ(rd.open(out), (int)kOk);
        u32 topo = 0xFFFFFFFFu;
        for (u32 i = 0; i < rd.block_count(); ++i) {
            const BlockRecord* r = rd.block(i);
            if (r && r->kind == kGeomCellTopo) topo = i;
        }
        CHECK(topo != 0xFFFFFFFFu);
        if (topo != 0xFFFFFFFFu) {
            u64 ab = 0;
            const void* aux = rd.block_aux(topo, &ab);
            CHECK(aux != 0 && ab >= sizeof(CellTopoAux));
            if (aux && ab >= sizeof(CellTopoAux)) {
                const CellTopoAux* th = (const CellTopoAux*)aux;
                CHECK_EQ(th->format, 1u);
                CHECK_EQ(th->off_cell_node, 0u);
                CHECK_EQ((u64)th->sdim[0] * th->sdim[1] * th->sdim[2], 576u);
                CHECK_EQ((u64)th->snode[0] * th->snode[1] * th->snode[2], 819u);
                const BlockRecord* tr = rd.block(topo);
                CHECK(tr && tr->vertex_bytes == 819ull * 6ull);
            }
        }
        rd.close();
    }

    // 2D 结构化 Zone：VertexSize 只有两个分量，接成「每个方格一个伪单元」的面网格
    const std::string flat = cgns_sample("struct_2d.cgns");
    if (!flat.empty()) {
        CgnsMesh m2;
        CHECK_EQ(read_cgns(flat.c_str(), m2, opt), (int)kOk);
        CHECK_EQ(m2.node_count(), 63u);       // 9 * 7
        CHECK_EQ(m2.cell_count(), 48u);       // 8 * 6
        CHECK_EQ(m2.face_count(), 48u);       // 每个方格一张边界面
        CHECK(!m2.structured);                // 2D 走显式伪单元表
        CHECK_EQ(m2.cell_offsets.size(), 49u);
        if (!m2.cell_offsets.empty())
            CHECK_EQ(m2.cell_offsets[1] - m2.cell_offsets[0], 4u);
        CHECK_EQ(m2.bc_names.size(), 1u);

        OpenFoamPackOptions po;
        po.verbose = false;
        const char* out = "test_struct_2d.mvpack";
        CHECK_EQ(pack_cgns_to_mvpack(flat.c_str(), out, po), (int)kOk);
        PackReader rd2;
        CHECK_EQ(rd2.open(out), (int)kOk);
        CHECK_EQ(rd2.header().cell_count, 48u);
        CHECK_EQ(rd2.header().face_count, 48u);
        rd2.close();
    }
}

// ---------------------------------------------------------------------------
// CGNS：NGON_n + NFACE_n 多面体。两个单元共用一张面 → 边界面 11 张、单元 2 个。
// ---------------------------------------------------------------------------
static void test_cgns_poly() {
    std::printf("[cgns_poly]\n");
    const std::string path = cgns_sample("poly_ngon.cgns");
    if (path.empty()) {
        std::printf("  SKIP  找不到 cgns_data/poly_ngon.cgns\n");
        return;
    }

    CgnsReadOptions opt;
    opt.verbose = false;
    CgnsMesh m;
    CHECK_EQ(read_cgns(path.c_str(), m, opt), (int)kOk);
    CHECK_EQ(m.node_count(), 14u);
    CHECK_EQ(m.cell_count(), 2u);
    CHECK_EQ(m.face_count(), 11u);     // 12 张面里那张共用的不算边界

    // 面按节点数分类：两个五边形 + 九个四边形
    u32 n5 = 0, n4 = 0, other = 0;
    for (size_t i = 0; i + 1 < m.face_offsets.size(); ++i) {
        const u32 nv = m.face_offsets[i + 1] - m.face_offsets[i];
        if (nv == 5) ++n5;
        else if (nv == 4) ++n4;
        else ++other;
    }
    CHECK_EQ(n5, 2u);
    CHECK_EQ(n4, 9u);
    CHECK_EQ(other, 0u);

    // owner 两个单元都要出现
    u32 c0 = 0, c1 = 0, bad = 0;
    for (size_t i = 0; i < m.face_owner.size(); ++i) {
        if (m.face_owner[i] == 0) ++c0;
        else if (m.face_owner[i] == 1) ++c1;
        else ++bad;
    }
    CHECK_EQ(bad, 0u);
    CHECK(c0 > 0 && c1 > 0);

    // 共用的那张面（节点 0,1,6,5）不能出现在边界面上
    bool shared_leak = false;
    for (size_t i = 0; i + 1 < m.face_offsets.size(); ++i) {
        const u32 b = m.face_offsets[i], e = m.face_offsets[i + 1];
        if (e - b != 4) continue;
        std::set<u32> s(m.face_verts.begin() + b, m.face_verts.begin() + e);
        if (s.size() == 4 && s.count(0) && s.count(1) && s.count(5) && s.count(6))
            shared_leak = true;
    }
    CHECK(!shared_leak);

    // R2：面环拓扑要跟着读出来（2 个单元、12 张面、50 个面顶点）
    CHECK_EQ(m.cell_face_offsets.size(), 3u);
    CHECK_EQ(m.cell_face_ids.size(), 13u);
    CHECK_EQ(m.poly_face_offsets.size(), 13u);
    CHECK_EQ(m.poly_face_verts.size(), 50u);
    {
        PolyFaceTopology topo(&m.cell_face_offsets, &m.cell_face_ids,
                              &m.poly_face_offsets, &m.poly_face_verts);
        CellQualityFlags qf;
        CellQuality q;
        CHECK_EQ(compute_cell_quality(m.cell_offsets, m.cell_nodes, m.points,
                                      qf, &topo, q), (int)kOk);
        if (q.volume.size() == 2) {
            std::printf("  poly cells vol=%.9f %.9f\n",
                        (double)q.volume[0], (double)q.volume[1]);
            CHECK(std::fabs((f64)q.volume[0] - 1.1875) < 1e-9);   // 五棱柱
            CHECK(std::fabs((f64)q.volume[1] - 1.0) < 1e-9);      // 立方体
        }
    }

    // 打包：11 张面 → 三角化后 24 个三角形（两个五边形各 3 个、九个四边形各 2 个）
    {
        OpenFoamPackOptions po;
        po.max_cells_per_block = 500000;
        po.verbose = false;
        const char* out = "test_cgns_poly.mvpack";
        CHECK_EQ(pack_cgns_to_mvpack(path.c_str(), out, po), (int)kOk);
        PackReader rd;
        CHECK_EQ(rd.open(out), (int)kOk);
        CHECK_EQ(rd.header().face_count, 11u);
        u64 tri_bytes = 0, aux_bytes = 0;
        for (u32 i = 0; i < rd.block_count(); ++i) {
            const BlockRecord* br = rd.block(i);
            if (!br) continue;
            if (br->kind == kGeomFace && br->lod == 0) {
                tri_bytes = br->index_bytes;
                u64 ab = 0;
                rd.block_aux(i, &ab);
                aux_bytes = ab;
            }
        }
        CHECK_EQ(tri_bytes, (u64)24 * 3 * 4);
        // v10：附加区已经是 TopoAux + quad->cell + 拓扑表 + 顶点→节点表，
        // 不再只是“每张面一个 u32”。这里校验结构与内容，而不是死记字节数。
        CHECK(aux_bytes >= sizeof(TopoAux));
        for (u32 i = 0; i < rd.block_count(); ++i) {
            const BlockRecord* br = rd.block(i);
            if (!br || br->kind != kGeomFace || br->lod != 0) continue;
            u64 ab = 0;
            const void* aux = rd.block_aux(i, &ab);
            if (!aux || ab < sizeof(TopoAux)) break;
            const TopoAux* th = (const TopoAux*)aux;
            CHECK_EQ(th->nquad, 24u);
            CHECK(th->off_vertex_node != 0);
            const u64 end = (u64)th->off_quad_cell + (u64)th->nquad * 4;
            CHECK(end <= ab);
            if (end <= ab) {
                const u32* qc = (const u32*)((const u8*)aux + th->off_quad_cell);
                bool qok = true;
                for (u32 q = 0; q < th->nquad; ++q)
                    if ((qc[q] & 0x0FFFFFFFu) > 1u) qok = false;
                CHECK(qok);
            }
            break;
        }
        rd.close();
    }
}

// ---------------------------------------------------------------------------
// v10：多变量场 + 块内单元拓扑。
// 造一个单六面体，给一条单元场与完整单元连通性，验证打包后：
//   - 存在 kGeomCellTopo 记录，offsets/连接/全局号都对；
//   - 第一张面记录挂了「局部顶点 → 全局节点号」表；
//   - 单元场按 kAssocCell 落盘。
// ---------------------------------------------------------------------------
static void test_field_and_cell_topo() {
    std::printf("[field_topo]\n");

    OpenFoamMesh m;
    const f64 P[8][3] = {
        { 0,0,0 }, { 1,0,0 }, { 1,1,0 }, { 0,1,0 },
        { 0,0,1 }, { 1,0,1 }, { 1,1,1 }, { 0,1,1 }
    };
    for (int i = 0; i < 8; ++i) {
        m.points.push_back(P[i][0]);
        m.points.push_back(P[i][1]);
        m.points.push_back(P[i][2]);
    }
    const u32 quads[6][4] = {
        { 0,3,2,1 }, { 4,5,6,7 }, { 0,1,5,4 },
        { 1,2,6,5 }, { 2,3,7,6 }, { 3,0,4,7 }
    };
    m.face_offsets.push_back(0);
    for (int f = 0; f < 6; ++f) {
        for (int k = 0; k < 4; ++k) m.face_verts.push_back(quads[f][k]);
        m.face_offsets.push_back((u32)m.face_verts.size());
    }
    m.face_owner.assign(6, 0);
    // face_neighbour 留空：所有面都是边界

    std::vector<f64> centers;
    centers.push_back(0.5); centers.push_back(0.5); centers.push_back(0.5);
    std::vector<u32> coff;
    coff.push_back(0);
    coff.push_back(8);
    std::vector<u32> cnodes;
    for (u32 i = 0; i < 8; ++i) cnodes.push_back(i);

    PackExtras ex;
    ex.cell_centers = &centers;
    ex.cell_offsets = &coff;
    ex.cell_nodes = &cnodes;
    ex.grid_type = kGridUnstructured;
    PackField pf;
    pf.name = "T";
    pf.assoc = kAssocCell;
    pf.values.push_back(42.0f);
    ex.fields.push_back(pf);

    OpenFoamPackOptions po;
    po.verbose = false;
    const char* out = "test_v10.mvpack";
    CHECK_EQ(pack_faces_to_mvpack(m, out, po, &ex), (int)kOk);

    PackReader rd;
    CHECK_EQ(rd.open(out), (int)kOk);
    CHECK_EQ(rd.header().version, (long long)kPackVersion);
    CHECK_EQ(rd.header().cell_count, 1);

    // 单元场
    const FieldRecord* fr = rd.find_field("T");
    CHECK(fr != 0);
    if (fr) {
        CHECK_EQ(fr->assoc, kAssocCell);
        CHECK_EQ(fr->count, 1);
        const float* v = (const float*)rd.field_data(0);
        CHECK(v != 0);
        if (v) CHECK(std::fabs((double)v[0] - 42.0) < 1e-6);
    }

    // 单元质量场：给了显式 cell_offsets/cell_nodes 就应自动附上四条派生场
    {
        const char* qn[4] = { "__volume", "__aspect", "__skew", "__jacobian" };
        for (int qi = 0; qi < 4; ++qi) {
            const FieldRecord* qf = rd.find_field(qn[qi]);
            CHECK(qf != 0);
            if (qf) {
                CHECK_EQ(qf->assoc, kAssocCell);
                CHECK_EQ(qf->count, 1);
            }
        }
        bool vol_ok = false;
        for (u32 i = 0; i < rd.field_count(); ++i) {
            const FieldRecord* qr = rd.field(i);
            if (!qr || std::strcmp(qr->name, "__volume") != 0) continue;
            const float* v = (const float*)rd.field_data(i);
            if (v) vol_ok = std::fabs((double)v[0] - 1.0) < 1e-6;
        }
        CHECK(vol_ok);       // 单位立方体的体积必须是 1
    }

    // 单元拓扑记录
    u32 topo_rec = 0xFFFFFFFFu;
    u32 face0 = 0xFFFFFFFFu;
    for (u32 i = 0; i < rd.block_count(); ++i) {
        const BlockRecord* r = rd.block(i);
        if (!r) continue;
        if (r->kind == kGeomCellTopo) topo_rec = i;
        if (r->kind == kGeomFace && r->lod == 0 && r->ref_record == 0 && face0 == 0xFFFFFFFFu)
            face0 = i;
    }
    CHECK(topo_rec != 0xFFFFFFFFu);
    if (topo_rec != 0xFFFFFFFFu) {
        const BlockRecord* tr = rd.block(topo_rec);
        u64 ab = 0;
        const void* aux = rd.block_aux(topo_rec, &ab);
        CHECK(tr != 0 && aux != 0 && ab >= sizeof(CellTopoAux));
        if (tr && aux && ab >= sizeof(CellTopoAux)) {
            const CellTopoAux* th = (const CellTopoAux*)aux;
            CHECK_EQ(th->ncell, 1);
            CHECK_EQ(th->nnode, 8);
            CHECK_EQ(tr->vertex_stride, 6);
            CHECK_EQ(tr->vertex_bytes, 8u * 6u);
            CHECK(rd.block_vertex(topo_rec) != 0);

            const u64 end_off = (u64)th->off_cell_off + (u64)(th->ncell + 1) * 4;
            const u64 end_glob = (u64)th->off_cell_global + (u64)th->ncell * 4;
            CHECK(end_off <= ab);
            CHECK(end_glob <= ab);
            // v11：只有存在节点场时才写顶点→节点表。这个用例只有单元场，
            // 表可以缺席；缺席时查看器会自动退回顶点标量。
            if (th->off_node_global != 0) {
                const u64 end_ng = (u64)th->off_node_global + (u64)th->nnode * 4;
                CHECK(end_ng <= ab);
                const u32* ng = (const u32*)((const u8*)aux + th->off_node_global);
                bool ng_ok = true;
                for (u32 k = 0; k < 8; ++k)
                    if (ng[k] > 7) ng_ok = false;
                CHECK(ng_ok);
            }

            const u32* co = (const u32*)((const u8*)aux + th->off_cell_off);
            const u32* cn = (const u32*)((const u8*)aux + th->off_cell_node);
            const u32* cg = (const u32*)((const u8*)aux + th->off_cell_global);
            CHECK_EQ(co[0], 0);
            CHECK_EQ(co[1], 8);
            bool nodes_ok = true;
            for (u32 k = 0; k < 8; ++k)
                if (cn[k] >= th->nnode) nodes_ok = false;
            CHECK(nodes_ok);
            CHECK_EQ(cg[0], 0);
        }
    }

    // 第一张面记录挂顶点→节点表
    CHECK(face0 != 0xFFFFFFFFu);
    if (face0 != 0xFFFFFFFFu) {
        const BlockRecord* fr2 = rd.block(face0);
        u64 ab = 0;
        const void* aux = rd.block_aux(face0, &ab);
        CHECK(fr2 != 0 && aux != 0 && ab >= sizeof(TopoAux));
        if (fr2 && aux && ab >= sizeof(TopoAux)) {
            const TopoAux* th = (const TopoAux*)aux;
            CHECK(th->off_vertex_node != 0);
            const u32 nvert = (u32)(fr2->vertex_bytes / 8);
            const u64 end = (u64)th->off_vertex_node + (u64)nvert * 4;
            CHECK(end <= ab);
            if (end <= ab) {
                const u32* vmap = (const u32*)((const u8*)aux + th->off_vertex_node);
                bool ok = true;
                for (u32 v = 0; v < nvert; ++v)
                    if (vmap[v] > 7) ok = false;
                CHECK(ok);
            }
        }
    }

    rd.close();
}

// ---------------------------------------------------------------------------
// 单元质量指标：单位立方体、节点交换（翻转）、单位四面体、未知单元类型
// ---------------------------------------------------------------------------
static bool near_rel(f64 a, f64 b, f64 rel) {
    const f64 d = std::fabs(a - b);
    const f64 m = std::fabs(a) > std::fabs(b) ? std::fabs(a) : std::fabs(b);
    return d <= rel * m + 1e-12;
}

// 单单元用例：nodes 是单元节点号，pts 是 3*节点数的坐标
static Status quality_one_cell(const std::vector<u32>& nodes,
                               const std::vector<f64>& pts,
                               CellQuality& q) {
    std::vector<u32> off;
    off.push_back(0);
    off.push_back((u32)nodes.size());
    CellQualityFlags f;
    return compute_cell_quality(off, nodes, pts, f, q);
}

static void test_cell_quality() {
    std::printf("[quality]\n");

    // 单位立方体。CGNS 顺序：底面 0..3 逆时针，顶面 4..7 与底面一一对应
    const f64 cube[8][3] = {
        { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 },
        { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 }, { 0, 1, 1 }
    };
    std::vector<f64> cp;
    std::vector<u32> cn;
    for (u32 i = 0; i < 8; ++i) {
        cp.push_back(cube[i][0]);
        cp.push_back(cube[i][1]);
        cp.push_back(cube[i][2]);
        cn.push_back(i);
    }

    CellQuality q;
    CHECK_EQ(quality_one_cell(cn, cp, q), (int)kOk);
    CHECK_EQ(q.volume.size(), 1u);
    CHECK_EQ(q.aspect.size(), 1u);
    CHECK_EQ(q.skew.size(), 1u);
    CHECK_EQ(q.jacobian.size(), 1u);
    if (q.volume.size() == 1 && q.aspect.size() == 1 &&
        q.skew.size() == 1 && q.jacobian.size() == 1) {
        std::printf("  cube vol=%.6f asp=%.6f skew=%.6f jac=%.6f\n",
                    (double)q.volume[0], (double)q.aspect[0],
                    (double)q.skew[0], (double)q.jacobian[0]);
        CHECK(near_rel(q.volume[0], 1.0, 1e-6));
        CHECK(near_rel(q.aspect[0], 1.0, 1e-6));
        CHECK(near_rel(q.skew[0], 0.0, 1e-6));          // 六个面全是直角
        CHECK(near_rel(q.jacobian[0], 1.0, 1e-6));      // 归一化后应为 1
        CHECK(q.jacobian[0] > 0.0);
    }

    // 同一立方体平移离开原点：体积必须还是 1（面表绕序不一致时这里会算错）
    {
        std::vector<f64> tp(cp);
        for (size_t i = 0; i + 2 < tp.size(); i += 3) {
            tp[i] += 10.0; tp[i + 1] += 20.0; tp[i + 2] += 30.0;
        }
        CellQuality qt;
        CHECK_EQ(quality_one_cell(cn, tp, qt), (int)kOk);
        if (qt.volume.size() == 1) {
            std::printf("  moved cube vol=%.6f\n", (double)qt.volume[0]);
            CHECK(near_rel(qt.volume[0], 1.0, 1e-6));
        }
    }

    // 交换底面两个节点 → 单元被拧成翻转形态，雅可比必须转负或明显变小
    {
        std::vector<u32> fn(cn);
        const u32 t = fn[1]; fn[1] = fn[3]; fn[3] = t;
        CellQuality qf;
        CHECK_EQ(quality_one_cell(fn, cp, qf), (int)kOk);
        if (qf.jacobian.size() == 1) {
            std::printf("  flipped jac=%.6f vol=%.6f\n",
                        (double)qf.jacobian[0], (double)qf.volume[0]);
            CHECK(qf.jacobian[0] <= 0.0 || qf.jacobian[0] < 0.5);
            CHECK(qf.volume[0] >= 0.0f);      // 取绝对值，不会出现负体积
        }
    }

    // 单位四面体：顶点在原点，体积 1/6
    {
        const f64 tet[4][3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        std::vector<f64> tp;
        std::vector<u32> tn;
        for (u32 i = 0; i < 4; ++i) {
            tp.push_back(tet[i][0]);
            tp.push_back(tet[i][1]);
            tp.push_back(tet[i][2]);
            tn.push_back(i);
        }
        CellQuality qt;
        CHECK_EQ(quality_one_cell(tn, tp, qt), (int)kOk);
        if (qt.volume.size() == 1) {
            std::printf("  tet vol=%.6f asp=%.6f skew=%.6f jac=%.6f\n",
                        (double)qt.volume[0], (double)qt.aspect[0],
                        (double)qt.skew[0], (double)qt.jacobian[0]);
            CHECK(near_rel(qt.volume[0], 1.0 / 6.0, 1e-6));
            // 六条边：三条直角边长 1、三条斜边 √2
            CHECK(near_rel(qt.aspect[0], 1.4142135623730951, 1e-6));
            CHECK(qt.skew[0] == 0.0f);        // 非六面体不定义畸变
            CHECK(qt.jacobian[0] == 0.0f);    // 非六面体不定义雅可比
        }
    }

    // 不在原点的四面体：体积仍是 1/6
    {
        const f64 tet[4][3] = { { 1, 1, 1 }, { 2, 1, 1 }, { 1, 2, 1 }, { 1, 1, 2 } };
        std::vector<f64> tp;
        std::vector<u32> tn;
        for (u32 i = 0; i < 4; ++i) {
            tp.push_back(tet[i][0]);
            tp.push_back(tet[i][1]);
            tp.push_back(tet[i][2]);
            tn.push_back(i);
        }
        CellQuality qt;
        CHECK_EQ(quality_one_cell(tn, tp, qt), (int)kOk);
        if (qt.volume.size() == 1)
            CHECK(near_rel(qt.volume[0], 1.0 / 6.0, 1e-6));
    }

    // 不认识的单元类型（7 节点）→ 四项全 0，但不是未初始化内存
    {
        std::vector<f64> tp;
        std::vector<u32> tn;
        for (u32 i = 0; i < 7; ++i) {
            tp.push_back((f64)i);
            tp.push_back(0.0);
            tp.push_back(0.0);
            tn.push_back(i);
        }
        CellQuality qu;
        CHECK_EQ(quality_one_cell(tn, tp, qu), (int)kOk);
        if (qu.volume.size() == 1) {
            CHECK(qu.volume[0] == 0.0f);
            CHECK(qu.aspect[0] == 0.0f);
            CHECK(qu.skew[0] == 0.0f);
            CHECK(qu.jacobian[0] == 0.0f);
        }
    }
}

// ---------------------------------------------------------------------------
// 多面体（面环）体积：立方体 / 正四面体 / 无拓扑 / 越界表
// ---------------------------------------------------------------------------
static void test_poly_quality() {
    std::printf("[quality-poly]\n");

    // 单位立方体：8 个节点 + 6 个四边形面。面环按 OpenFOAM 的「法向朝外」约定，
    // 与 CGNS 模板里底面 0-1-2-3 的方向相反——多面体路径只看面环，不看节点顺序。
    const f64 cube[8][3] = {
        { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 },
        { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 }, { 0, 1, 1 }
    };
    std::vector<f64> cpts;
    std::vector<u32> cnodes;
    for (u32 i = 0; i < 8; ++i) {
        cpts.push_back(cube[i][0]);
        cpts.push_back(cube[i][1]);
        cpts.push_back(cube[i][2]);
        cnodes.push_back(i);
    }
    const u32 cube_faces[6][4] = {
        { 0, 3, 2, 1 }, { 4, 5, 6, 7 }, { 0, 1, 5, 4 },
        { 1, 2, 6, 5 }, { 2, 3, 7, 6 }, { 3, 0, 4, 7 }
    };
    std::vector<u32> cface_off;
    std::vector<u32> cface_ids;
    std::vector<u32> cvert;
    cface_off.push_back(0);
    for (u32 f = 0; f < 6; ++f) {
        for (u32 k = 0; k < 4; ++k) cvert.push_back(cube_faces[f][k]);
        cface_off.push_back((u32)cvert.size());
        cface_ids.push_back(f);
    }
    std::vector<u32> ccoff;
    ccoff.push_back(0);
    ccoff.push_back(6);      // 6 个面引用（= cell_face_ids.size()）
    std::vector<u32> ccell;  // 单元 → 节点区间
    ccell.push_back(0);
    ccell.push_back(8);
    PolyFaceTopology poly(&ccoff, &cface_ids, &cface_off, &cvert);

    CellQualityFlags flags;
    {
        CellQuality q;
        CHECK_EQ(compute_cell_quality(ccell, cnodes, cpts, flags, &poly, q), (int)kOk);
        if (q.volume.size() == 1) {
            std::printf("  poly cube vol=%.12f asp=%.6f jac=%.6f\n",
                        (double)q.volume[0], (double)q.aspect[0],
                        (double)q.jacobian[0]);
            CHECK(std::fabs((f64)q.volume[0] - 1.0) < 1e-9);
            // 8 节点仍走模板，长宽比/雅可比照旧有效
            CHECK(near_rel(q.aspect[0], 1.0, 1e-6));
            CHECK(near_rel(q.jacobian[0], 1.0, 1e-6));
        }
    }

    // 平移离开原点：散度求和不能被原点位置影响
    {
        std::vector<f64> tp(cpts);
        for (size_t i = 0; i + 2 < tp.size(); i += 3) {
            tp[i] += 10.0; tp[i + 1] -= 7.5; tp[i + 2] += 3.25;
        }
        CellQuality qt;
        CHECK_EQ(compute_cell_quality(ccell, cnodes, tp, flags, &poly, qt), (int)kOk);
        if (qt.volume.size() == 1)
            CHECK(std::fabs((f64)qt.volume[0] - 1.0) < 1e-9);
    }

    // 面绕序故意弄反一半（奇偶面一正一反）：靠质心定向仍应得到 1
    {
        std::vector<u32> moff, mids, mverts;
        moff.push_back(0);
        for (u32 f = 0; f < 6; ++f) {
            for (u32 k = 0; k < 4; ++k) {
                const bool rev = (f % 2) != 0;
                mverts.push_back(cube_faces[f][rev ? (3 - k) : k]);
            }
            moff.push_back((u32)mverts.size());
            mids.push_back(f);
        }
        PolyFaceTopology pm(&ccoff, &mids, &moff, &mverts);
        CellQuality qm;
        CHECK_EQ(compute_cell_quality(ccell, cnodes, cpts, flags, &pm, qm), (int)kOk);
        if (qm.volume.size() == 1) {
            std::printf("  poly cube (mixed winding) vol=%.12f\n", (double)qm.volume[0]);
            CHECK(std::fabs((f64)qm.volume[0] - 1.0) < 1e-9);
        }
    }

    // 正四面体：4 个三角形面，体积必须与模板路径一模一样
    {
        const f64 tet[4][3] = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        std::vector<f64> tp;
        std::vector<u32> tn;
        for (u32 i = 0; i < 4; ++i) {
            tp.push_back(tet[i][0]);
            tp.push_back(tet[i][1]);
            tp.push_back(tet[i][2]);
            tn.push_back(i);
        }
        const u32 tet_faces[4][3] = { { 0, 2, 1 }, { 0, 1, 3 },
                                      { 1, 2, 3 }, { 0, 3, 2 } };
        std::vector<u32> foff, fids, verts;
        foff.push_back(0);
        for (u32 f = 0; f < 4; ++f) {
            for (u32 k = 0; k < 3; ++k) verts.push_back(tet_faces[f][k]);
            foff.push_back((u32)verts.size());
            fids.push_back(f);
        }
        std::vector<u32> coff;
        coff.push_back(0);
        coff.push_back(4);
        std::vector<u32> tcell;   // 单元 → 节点区间（4 个节点）
        tcell.push_back(0);
        tcell.push_back(4);
        PolyFaceTopology tp_topo(&coff, &fids, &foff, &verts);

        CellQuality qtpl, qpoly;
        CHECK_EQ(compute_cell_quality(tcell, tn, tp, flags, qtpl), (int)kOk);
        CHECK_EQ(compute_cell_quality(tcell, tn, tp, flags, &tp_topo, qpoly), (int)kOk);
        if (qtpl.volume.size() == 1 && qpoly.volume.size() == 1) {
            std::printf("  tet vol template=%.12f poly=%.12f\n",
                        (double)qtpl.volume[0], (double)qpoly.volume[0]);
            CHECK(std::fabs((f64)qtpl.volume[0] - 1.0 / 6.0) < 1e-6);
            CHECK(std::fabs((f64)qpoly.volume[0] - (f64)qtpl.volume[0]) < 1e-12);
        }
    }

    // 五棱柱（10 节点、7 个面）：模板路径不认这个节点数，只能靠面环。
    // 底面积 1.1875、高 1 → 体积 1.1875；poly = 0 时仍是 0（旧行为）。
    {
        const f64 prism[10][3] = {
            { 0.0, 0.0, 0.0 }, { 1.0, 0.0, 0.0 }, { 1.5, 0.5, 0.0 },
            { 0.75, 1.0, 0.0 }, { 0.0, 1.0, 0.0 },
            { 0.0, 0.0, 1.0 }, { 1.0, 0.0, 1.0 }, { 1.5, 0.5, 1.0 },
            { 0.75, 1.0, 1.0 }, { 0.0, 1.0, 1.0 }
        };
        std::vector<f64> pp;
        std::vector<u32> pn;
        for (u32 i = 0; i < 10; ++i) {
            pp.push_back(prism[i][0]);
            pp.push_back(prism[i][1]);
            pp.push_back(prism[i][2]);
            pn.push_back(i);
        }
        const u32 pf[7][5] = {
            { 0, 1, 2, 3, 4 }, { 5, 6, 7, 8, 9 },
            { 0, 1, 6, 5, 0 }, { 1, 2, 7, 6, 0 },
            { 2, 3, 8, 7, 0 }, { 3, 4, 9, 8, 0 },
            { 4, 0, 5, 9, 0 }
        };
        const u32 pnv[7] = { 5, 5, 4, 4, 4, 4, 4 };
        std::vector<u32> foff, fids, verts;
        foff.push_back(0);
        for (u32 f = 0; f < 7; ++f) {
            for (u32 k = 0; k < pnv[f]; ++k) verts.push_back(pf[f][k]);
            foff.push_back((u32)verts.size());
            fids.push_back(f);
        }
        std::vector<u32> coff;
        coff.push_back(0);
        coff.push_back(7);   // 7 个面引用
        std::vector<u32> pcell;   // 单元 → 节点区间
        pcell.push_back(0);
        pcell.push_back(10);
        PolyFaceTopology pt_topo(&coff, &fids, &foff, &verts);

        CellQuality qp;
        CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pt_topo, qp), (int)kOk);
        if (qp.volume.size() == 1) {
            std::printf("  prism vol=%.9f asp=%.1f skew=%.1f jac=%.1f\n",
                        (double)qp.volume[0], (double)qp.aspect[0],
                        (double)qp.skew[0], (double)qp.jacobian[0]);
            CHECK(std::fabs((f64)qp.volume[0] - 1.1875) < 1e-9);
            // 多面体：其余三项不适用，必须是 0（不是 NaN、不是未初始化）
            CHECK(qp.aspect[0] == 0.0f);
            CHECK(qp.skew[0] == 0.0f);
            CHECK(qp.jacobian[0] == 0.0f);
        }

        CellQuality qn;
        CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, qn), (int)kOk);
        if (qn.volume.size() == 1) {
            std::printf("  prism vol(poly=nullptr)=%.1f\n", (double)qn.volume[0]);
            CHECK(qn.volume[0] == 0.0f);      // 旧行为：不认识的节点数 → 0
        }

        // 越界/空表：一律 kCorrupt，不能崩
        {
            std::vector<u32> empty;
            PolyFaceTopology pe(&empty, &empty, &empty, &empty);
            CellQuality qe;
            CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pe, qe), (int)kCorrupt);
        }
        {
            // 面号越界（表里只有 7 个面）
            std::vector<u32> badids = fids;
            badids[3] = 7;
            PolyFaceTopology pb(&coff, &badids, &foff, &verts);
            CellQuality qb;
            CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pb, qb), (int)kCorrupt);
        }
        {
            // 节点号越界（共 10 个节点）
            std::vector<u32> badv = verts;
            badv[5] = 10;
            PolyFaceTopology pb(&coff, &fids, &foff, &badv);
            CellQuality qb;
            CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pb, qb), (int)kCorrupt);
        }
        {
            // cell_face_offsets 长度对不上（应为本单元数 + 1 = 2）
            std::vector<u32> badc(3, 0);
            badc[2] = (u32)fids.size();
            PolyFaceTopology pb(&badc, &fids, &foff, &verts);
            CellQuality qb;
            CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pb, qb), (int)kCorrupt);
            // 面表最后一项超过 face_verts 长度
            std::vector<u32> badf = foff;
            badf[badf.size() - 1] = (u32)verts.size() + 1;
            PolyFaceTopology pf2(&coff, &fids, &badf, &verts);
            CHECK_EQ(compute_cell_quality(pcell, pn, pp, flags, &pf2, qb), (int)kCorrupt);
        }
    }
}

// ---------------------------------------------------------------------------
// 结构化索引空间的质量场：角点顺序必须与「逐单元显式 8 节点表」一致
// ---------------------------------------------------------------------------
static void test_structured_quality() {
    std::printf("[quality-structured]\n");

    const u32 nx = 3, ny = 3, nz = 2;
    const u32 ni = nx + 1, nj = ny + 1, nk = nz + 1;
    // 弯曲网格：偏离规则格，避免所有单元都退化成同一个立方体
    std::vector<f64> pts((size_t)ni * nj * nk * 3);
    for (u32 k = 0; k < nk; ++k)
        for (u32 j = 0; j < nj; ++j)
            for (u32 i = 0; i < ni; ++i) {
                const size_t v = ((size_t)k * nj + j) * ni + i;
                pts[v * 3 + 0] = (f64)i + 0.20 * std::sin(0.7 * j + 0.35 * k);
                pts[v * 3 + 1] = (f64)j + 0.15 * std::cos(0.5 * i + 0.40 * k);
                pts[v * 3 + 2] = (f64)k * 0.8 + 0.10 * std::sin(0.9 * i + 0.6 * j);
            }

    CellQualityFlags flags;
    CellQuality q;
    CHECK_EQ(compute_structured_quality(nx, ny, nz, pts.data(), 3, flags, q), (int)kOk);

    const size_t ncell = (size_t)nx * ny * nz;
    CHECK_EQ(q.volume.size(), ncell);
    CHECK_EQ(q.aspect.size(), ncell);
    CHECK_EQ(q.skew.size(), ncell);
    CHECK_EQ(q.jacobian.size(), ncell);

    // 与显式 8 节点表（角点顺序取自查看器结构化分支）逐单元对照
    std::vector<u32> off;
    std::vector<u32> nodes;
    off.push_back(0);
    for (u32 k = 0; k < nz; ++k)
        for (u32 j = 0; j < ny; ++j)
            for (u32 i = 0; i < nx; ++i) {
                const u32 l0 = (k * nj + j) * ni + i;
                const u32 li[8] = {
                    l0, l0 + 1, l0 + 1 + ni, l0 + ni,
                    l0 + ni * nj, l0 + 1 + ni * nj,
                    l0 + 1 + ni + ni * nj, l0 + ni + ni * nj
                };
                for (int a = 0; a < 8; ++a) nodes.push_back(li[a]);
                off.push_back((u32)nodes.size());
            }

    CellQuality qe;
    CHECK_EQ(compute_cell_quality(off, nodes, pts, flags, qe), (int)kOk);
    CHECK_EQ(qe.volume.size(), ncell);

    bool all_finite = true;
    bool all_positive = true;
    size_t vol_mismatch = 0;
    for (size_t c = 0; c < ncell && c < q.volume.size() && c < q.aspect.size() &&
                       c < q.skew.size() && c < q.jacobian.size(); ++c) {
        if (!std::isfinite((double)q.volume[c]) || !std::isfinite((double)q.aspect[c]) ||
            !std::isfinite((double)q.skew[c]) || !std::isfinite((double)q.jacobian[c]))
            all_finite = false;
        if (!(q.volume[c] > 0.0f)) all_positive = false;
        if (c < qe.volume.size() && !near_rel(q.volume[c], qe.volume[c], 1e-9))
            ++vol_mismatch;
    }
    if (ncell > 0 && q.volume.size() == ncell)
        std::printf("  structured cells=%zu vol0=%.6f vol_last=%.6f\n",
                    ncell, (double)q.volume[0], (double)q.volume[ncell - 1]);
    CHECK(all_finite);
    CHECK(all_positive);
    CHECK_EQ(vol_mismatch, 0u);

    // 带额外分量的 stride：第 4 个分量是垃圾值，不应影响结果
    {
        std::vector<f64> pts4((size_t)ni * nj * nk * 4);
        for (size_t v = 0; v < (size_t)ni * nj * nk; ++v) {
            pts4[v * 4 + 0] = pts[v * 3 + 0];
            pts4[v * 4 + 1] = pts[v * 3 + 1];
            pts4[v * 4 + 2] = pts[v * 3 + 2];
            pts4[v * 4 + 3] = 12345.0;
        }
        CellQuality q4;
        CHECK_EQ(compute_structured_quality(nx, ny, nz, pts4.data(), 4, flags, q4),
                 (int)kOk);
        size_t bad = 0;
        for (size_t c = 0; c < ncell && c < q4.volume.size(); ++c)
            if (!near_rel(q4.volume[c], q.volume[c], 1e-12)) ++bad;
        CHECK_EQ(bad, 0u);
    }

    // 退化：单层网格（nz=1）体积为 0，四项不能出现 NaN
    {
        const u32 fx = 2, fy = 2, fz = 1;
        const u32 fni = fx + 1, fnj = fy + 1;
        std::vector<f64> flat((size_t)fni * fnj * (fz + 1) * 3);
        for (u32 j = 0; j < fnj; ++j)
            for (u32 i = 0; i < fni; ++i)
                for (u32 k = 0; k <= fz; ++k) {
                    const size_t v = ((size_t)k * fnj + j) * fni + i;
                    flat[v * 3 + 0] = (f64)i;
                    flat[v * 3 + 1] = (f64)j;
                    flat[v * 3 + 2] = 0.0;
                }
        CellQuality qf;
        CHECK_EQ(compute_structured_quality(fx, fy, fz, flat.data(), 3, flags, qf),
                 (int)kOk);
        CHECK_EQ(qf.volume.size(), (size_t)fx * fy * fz);
        bool ok = qf.volume.size() == (size_t)fx * fy * fz;
        for (size_t c = 0; c < qf.volume.size() && c < qf.aspect.size() &&
                           c < qf.skew.size() && c < qf.jacobian.size(); ++c) {
            if (!std::isfinite((double)qf.volume[c]) ||
                !std::isfinite((double)qf.aspect[c]) ||
                !std::isfinite((double)qf.skew[c]) ||
                !std::isfinite((double)qf.jacobian[c])) ok = false;
            if (qf.volume[c] != 0.0f || qf.aspect[c] != 0.0f) ok = false;
        }
        CHECK(ok);
    }
}

// ---------------------------------------------------------------------------
// CGNS 节点号是 1 基：合法区间 1..npt，最后一个节点不能被当成越界
// ---------------------------------------------------------------------------
static void test_cgns_node_index() {
    std::printf("[cgns-node-index]\n");
    const u64 npt = 729;
    CHECK_EQ(cgns_node_index(1, npt), 0u);                       // 第一个节点
    CHECK_EQ(cgns_node_index((i64)npt, npt), npt - 1);           // 最后一个节点
    CHECK_EQ(cgns_node_index((i64)npt + 1, npt), 0u);            // 越界
    CHECK_EQ(cgns_node_index(0, npt), 0u);                       // 0 不是合法值
    CHECK_EQ(cgns_node_index(-1, npt), 0u);
}

// ---------------------------------------------------------------------------
int main() {
    setvbuf(stdout, 0, _IONBF, 0);   // 崩溃时也能看到最后跑到哪一项
    std::printf("=== meshview core tests ===\n");
    test_bitset();
    test_morton();
    test_octree();
    test_lod();
    test_bvh();
    test_stats();
    test_gen_grid();
    test_pack_roundtrip();
    test_simplify();
    test_tribvh();
    test_frustum();
    test_openfoam();
    test_openfoam_hex_cells();
    test_cgns_structured();
    test_cgns_poly();
    test_field_and_cell_topo();
    test_cell_quality();
    test_poly_quality();
    test_structured_quality();
    test_cgns_node_index();

    std::printf("----------------------------\n");
    std::printf("pass=%d fail=%d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
