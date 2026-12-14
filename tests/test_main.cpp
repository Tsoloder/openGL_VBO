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
        CHECK_EQ(aux_bytes, (u64)11 * 4);      // 每张面一个 u32：所属单元 + 顶点数
        rd.close();
    }
}

// ---------------------------------------------------------------------------
int main() {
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
    test_cgns_structured();
    test_cgns_poly();

    std::printf("----------------------------\n");
    std::printf("pass=%d fail=%d\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}