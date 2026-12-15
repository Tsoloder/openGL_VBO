// OpenFOAM polyMesh ASCII 读取
#include "meshview/import_openfoam.h"

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>
#include <vector>
#include <new>

namespace mvw {

OpenFoamMesh::OpenFoamMesh() {}

u64 OpenFoamMesh::cell_count() const {
    u64 n = 0;
    for (size_t i = 0; i < face_owner.size(); ++i)
        if ((u64)face_owner[i] + 1 > n) n = (u64)face_owner[i] + 1;
    for (size_t i = 0; i < face_neighbour.size(); ++i) {
        const u32 nb = face_neighbour[i];
        if (nb != 0xFFFFFFFFu && (u64)nb + 1 > n) n = (u64)nb + 1;
    }
    return n;
}

namespace {

// 极简 tokenizer：跳过 // 与 /* */ 注释、跳过 FoamFile 字典块
struct Lexer {
    const char* p;
    const char* end;

    Lexer() : p(0), end(0) {}

    void skip_ws() {
        while (p < end) {
            if (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') { ++p; continue; }
            if (*p == '/' && p + 1 < end && p[1] == '/') {
                while (p < end && *p != '\n') ++p;
                continue;
            }
            if (*p == '/' && p + 1 < end && p[1] == '*') {
                p += 2;
                while (p + 1 < end && !(p[0] == '*' && p[1] == '/')) ++p;
                if (p + 1 < end) p += 2;
                continue;
            }
            break;
        }
    }

    // 跳过顶部的 FoamFile { ... } 字典
    void skip_dictionary() {
        skip_ws();
        if (end - p >= 8 && std::strncmp(p, "FoamFile", 8) == 0) {
            p += 8;
            skip_ws();
            if (p < end && *p == '{') {
                int depth = 0;
                while (p < end) {
                    if (*p == '{') ++depth;
                    else if (*p == '}') { --depth; if (depth == 0) { ++p; break; } }
                    ++p;
                }
            }
        }
        skip_ws();
    }

    bool read_int(long long& v) {
        skip_ws();
        if (p >= end) return false;
        char buf[64];
        size_t n = 0;
        if (*p == '-' || *p == '+') buf[n++] = *p++;
        while (p < end && *p >= '0' && *p <= '9' && n < sizeof(buf) - 1) buf[n++] = *p++;
        if (n == 0) return false;
        buf[n] = 0;
        v = std::strtoll(buf, 0, 10);
        return true;
    }

    bool read_double(f64& v) {
        skip_ws();
        if (p >= end) return false;
        char buf[64];
        size_t n = 0;
        while (p < end && n < sizeof(buf) - 1) {
            const char c = *p;
            if ((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+' ||
                c == 'e' || c == 'E') {
                buf[n++] = c;
                ++p;
            } else {
                break;
            }
        }
        if (n == 0) return false;
        buf[n] = 0;
        v = std::strtod(buf, 0);
        return true;
    }

    bool expect(char c) {
        skip_ws();
        if (p < end && *p == c) { ++p; return true; }
        return false;
    }
};

bool read_whole_file(const std::string& path, std::vector<char>& buf) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    const long sz = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (sz < 0) { std::fclose(f); return false; }
    try {
        buf.resize((size_t)sz + 1);
    } catch (const std::bad_alloc&) {
        std::fclose(f);
        return false;
    }
    const size_t got = std::fread(&buf[0], 1, (size_t)sz, f);
    std::fclose(f);
    buf[got] = 0;
    return true;
}

// 检查是不是二进制格式
bool is_binary_format(const std::vector<char>& buf) {
    const char* p = buf.empty() ? 0 : &buf[0];
    return p && std::strstr(p, "format      binary") != 0;
}

} // namespace

Status read_openfoam_polymesh(const char* dir, OpenFoamMesh& out) {
    if (!dir || !*dir) return kInvalidArg;
    out = OpenFoamMesh();

    const std::string base(dir);
    std::vector<char> buf;

    // ---- points ----
    {
        const std::string path = base + "/points";
        if (!read_whole_file(path, buf)) {
            log_error("openfoam: 打不开 %s", path.c_str());
            return kNotFound;
        }
        if (is_binary_format(buf)) return kUnsupported;

        Lexer lx;
        lx.p = &buf[0];
        lx.end = lx.p + std::strlen(lx.p);
        lx.skip_dictionary();

        long long n = 0;
        if (!lx.read_int(n) || n < 0) return kCorrupt;
        if (!lx.expect('(')) return kCorrupt;

        try {
            out.points.resize((size_t)n * 3);
        } catch (const std::bad_alloc&) {
            return kOutOfMemory;
        }
        for (long long i = 0; i < n; ++i) {
            if (!lx.expect('(')) return kCorrupt;
            f64 x, y, z;
            if (!lx.read_double(x) || !lx.read_double(y) || !lx.read_double(z)) return kCorrupt;
            if (!lx.expect(')')) return kCorrupt;
            out.points[(size_t)i * 3 + 0] = x;
            out.points[(size_t)i * 3 + 1] = y;
            out.points[(size_t)i * 3 + 2] = z;
        }
    }

    // ---- faces ----
    {
        const std::string path = base + "/faces";
        if (!read_whole_file(path, buf)) {
            log_error("openfoam: 打不开 %s", path.c_str());
            return kNotFound;
        }
        if (is_binary_format(buf)) return kUnsupported;

        Lexer lx;
        lx.p = &buf[0];
        lx.end = lx.p + std::strlen(lx.p);
        lx.skip_dictionary();

        long long n = 0;
        if (!lx.read_int(n) || n < 0) return kCorrupt;
        if (!lx.expect('(')) return kCorrupt;

        try {
            out.face_offsets.resize((size_t)n + 1);
        } catch (const std::bad_alloc&) {
            return kOutOfMemory;
        }
        out.face_offsets[0] = 0;
        out.face_verts.clear();

        for (long long i = 0; i < n; ++i) {
            long long nv = 0;
            if (!lx.read_int(nv) || nv < 3) return kCorrupt;
            if (!lx.expect('(')) return kCorrupt;
            for (long long k = 0; k < nv; ++k) {
                long long v = 0;
                if (!lx.read_int(v) || v < 0) return kCorrupt;
                out.face_verts.push_back((u32)v);
            }
            if (!lx.expect(')')) return kCorrupt;
            out.face_offsets[(size_t)i + 1] = (u32)out.face_verts.size();
        }
    }

    // ---- owner（可选）----
    {
        const std::string path = base + "/owner";
        if (read_whole_file(path, buf) && !is_binary_format(buf)) {
            Lexer lx;
            lx.p = &buf[0];
            lx.end = lx.p + std::strlen(lx.p);
            lx.skip_dictionary();
            long long n = 0;
            if (lx.read_int(n) && n >= 0 && lx.expect('(')) {
                try {
                    out.face_owner.resize((size_t)n);
                } catch (const std::bad_alloc&) {
                    return kOutOfMemory;
                }
                for (long long i = 0; i < n; ++i) {
                    long long v = 0;
                    if (!lx.read_int(v)) return kCorrupt;
                    out.face_owner[(size_t)i] = (u32)v;
                }
            }
        }
    }

    // ---- neighbour（可选）----
    {
        out.face_neighbour.assign((size_t)out.face_count(), 0xFFFFFFFFu);
        const std::string path = base + "/neighbour";
        if (read_whole_file(path, buf) && !is_binary_format(buf)) {
            Lexer lx;
            lx.p = &buf[0];
            lx.end = lx.p + std::strlen(lx.p);
            lx.skip_dictionary();
            long long n = 0;
            if (lx.read_int(n) && n >= 0 && lx.expect('(')) {
                for (long long i = 0; i < n; ++i) {
                    long long v = 0;
                    if (!lx.read_int(v)) return kCorrupt;
                    if ((u64)i < out.face_count())
                        out.face_neighbour[(size_t)i] = (u32)v;
                }
            }
        }
    }

    return kOk;
}

Status openfoam_boundary_triangles(const OpenFoamMesh& mesh,
                                   std::vector<u32>& out_tris,
                                   u64& out_boundary_faces) {
    out_tris.clear();
    out_boundary_faces = 0;
    const u64 nf = mesh.face_count();
    if (nf == 0) return kInvalidArg;

    try {
        out_tris.reserve((size_t)nf * 3);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    for (u64 f = 0; f < nf; ++f) {
        const bool boundary = (f >= mesh.face_neighbour.size()) ||
                              (mesh.face_neighbour[(size_t)f] == 0xFFFFFFFFu);
        if (!boundary) continue;
        const u32 b = mesh.face_offsets[(size_t)f];
        const u32 e = mesh.face_offsets[(size_t)f + 1];
        if (e < b + 3) continue;
        // 扇形三角化：以首顶点为扇心
        for (u32 k = b + 1; k + 1 < e; ++k) {
            out_tris.push_back(mesh.face_verts[b]);
            out_tris.push_back(mesh.face_verts[k]);
            out_tris.push_back(mesh.face_verts[k + 1]);
        }
        ++out_boundary_faces;
    }
    return kOk;
}

Status openfoam_cell_centers(const OpenFoamMesh& mesh, std::vector<f64>& out_xyz) {
    out_xyz.clear();
    if (mesh.face_owner.empty()) return kInvalidArg;
    const u64 ncell = mesh.cell_count();
    if (ncell == 0) return kInvalidArg;

    try {
        out_xyz.assign((size_t)ncell * 3, 0.0);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    std::vector<u32> cnt;
    try {
        cnt.assign((size_t)ncell, 0);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    const u64 nf = mesh.face_count();
    for (u64 f = 0; f < nf && f < mesh.face_owner.size(); ++f) {
        const u32 b = mesh.face_offsets[(size_t)f];
        const u32 e = mesh.face_offsets[(size_t)f + 1];
        if (e <= b) continue;
        // 面中心
        f64 fx = 0, fy = 0, fz = 0;
        for (u32 k = b; k < e; ++k) {
            const u32 v = mesh.face_verts[k];
            fx += mesh.points[(size_t)v * 3 + 0];
            fy += mesh.points[(size_t)v * 3 + 1];
            fz += mesh.points[(size_t)v * 3 + 2];
        }
        const f64 inv = 1.0 / (f64)(e - b);
        fx *= inv; fy *= inv; fz *= inv;

        const u32 cells[2] = {
            mesh.face_owner[(size_t)f],
            (f < mesh.face_neighbour.size()) ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu
        };
        for (int s = 0; s < 2; ++s) {
            const u32 c = cells[s];
            if (c == 0xFFFFFFFFu || (u64)c >= ncell) continue;
            out_xyz[(size_t)c * 3 + 0] += fx;
            out_xyz[(size_t)c * 3 + 1] += fy;
            out_xyz[(size_t)c * 3 + 2] += fz;
            ++cnt[(size_t)c];
        }
    }

    for (u64 c = 0; c < ncell; ++c) {
        if (cnt[(size_t)c] == 0) continue;
        const f64 inv = 1.0 / (f64)cnt[(size_t)c];
        out_xyz[(size_t)c * 3 + 0] *= inv;
        out_xyz[(size_t)c * 3 + 1] *= inv;
        out_xyz[(size_t)c * 3 + 2] *= inv;
    }
    return kOk;
}

// ---------------------------------------------------------------------------
// 六面体角点反推
// ---------------------------------------------------------------------------
namespace {

// Newell 法向 + 面质心。用 Newell 而不是 (p1-p0)×(p2-p0)：非平面四边形上
// 后者会随第一个顶点漂移，定向判据就不稳定了。
void face_normal_centroid(const OpenFoamMesh& mesh, u32 f, f64 n[3], f64 c[3]) {
    const u32 b = mesh.face_offsets[(size_t)f];
    const u32 e = mesh.face_offsets[(size_t)f + 1];
    n[0] = n[1] = n[2] = 0.0;
    c[0] = c[1] = c[2] = 0.0;
    const u32 nv = e - b;
    if (nv == 0) return;
    for (u32 i = 0; i < nv; ++i) {
        const f64* p = &mesh.points[(size_t)mesh.face_verts[(size_t)b + i] * 3];
        const f64* q = &mesh.points[(size_t)mesh.face_verts[(size_t)b + (i + 1) % nv] * 3];
        n[0] += (p[1] - q[1]) * (p[2] + q[2]);
        n[1] += (p[2] - q[2]) * (p[0] + q[0]);
        n[2] += (p[0] - q[0]) * (p[1] + q[1]);
        c[0] += p[0]; c[1] += p[1]; c[2] += p[2];
    }
    const f64 inv = 1.0 / (f64)nv;
    c[0] *= inv; c[1] *= inv; c[2] *= inv;
}

// 把面环整理成「法向朝单元外侧」的 4 个节点号。
void outward_ring(const OpenFoamMesh& mesh, u32 f, const f64* cell_center, u32 ring[4]) {
    const u32 b = mesh.face_offsets[(size_t)f];
    for (u32 i = 0; i < 4; ++i) ring[i] = mesh.face_verts[(size_t)b + i];
    f64 n[3], c[3];
    face_normal_centroid(mesh, f, n, c);
    const f64 d = n[0] * (c[0] - cell_center[0])
                + n[1] * (c[1] - cell_center[1])
                + n[2] * (c[2] - cell_center[2]);
    if (d < 0.0) {
        const u32 t0 = ring[0], t1 = ring[1];
        ring[0] = ring[3]; ring[1] = ring[2];
        ring[2] = t1; ring[3] = t0;
    }
}

// 4 个节点的排序副本，用来做「字典序最小的面」这个确定性选择。
void sorted4(const u32 ring[4], u32 out[4]) {
    out[0] = ring[0]; out[1] = ring[1]; out[2] = ring[2]; out[3] = ring[3];
    for (int i = 1; i < 4; ++i)
        for (int j = i; j > 0 && out[j] < out[j - 1]; --j) {
            const u32 t = out[j]; out[j] = out[j - 1]; out[j - 1] = t;
        }
}

bool ring_less(const u32 a[4], const u32 b[4]) {
    for (int i = 0; i < 4; ++i) {
        if (a[i] < b[i]) return true;
        if (a[i] > b[i]) return false;
    }
    return false;
}

bool share_node(const u32 a[4], const u32 b[4]) {
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            if (a[i] == b[j]) return true;
    return false;
}

f64 sq_dist(const OpenFoamMesh& mesh, u32 a, u32 b) {
    const f64* p = &mesh.points[(size_t)a * 3];
    const f64* q = &mesh.points[(size_t)b * 3];
    const f64 dx = p[0] - q[0], dy = p[1] - q[1], dz = p[2] - q[2];
    return dx * dx + dy * dy + dz * dz;
}

} // namespace

Status openfoam_hex_cells(const OpenFoamMesh& mesh,
                          std::vector<u32>& cell_offsets,
                          std::vector<u32>& cell_nodes,
                          std::vector<u32>& cell_ids,
                          u64& hex_count, u64& skipped) {
    cell_offsets.clear();
    cell_nodes.clear();
    cell_ids.clear();
    hex_count = 0;
    skipped = 0;

    const u64 ncell = mesh.cell_count();
    // owner 缺失时无法判断面属于谁：直接给空表，让调用方按「没有质量场」处理。
    if (mesh.face_owner.empty()) {
        skipped = ncell;
        return kOk;
    }
    if (ncell == 0) return kOk;

    // 单元 → 面（CSR）。和打包器的 derive_cell_faces 同一套填法，
    // 但这里不需要输出给别处，就地用完。
    std::vector<u32> cf_off, cf_face;
    try {
        cf_off.assign((size_t)ncell + 1, 0);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    const u64 nf = mesh.face_count();
    for (u64 f = 0; f < nf; ++f) {
        const u32 owner = (f < mesh.face_owner.size())
                          ? mesh.face_owner[(size_t)f] : 0xFFFFFFFFu;
        const u32 nb = (f < mesh.face_neighbour.size())
                       ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu;
        if ((u64)owner < ncell) cf_off[(size_t)owner + 1]++;
        if (nb != 0xFFFFFFFFu && (u64)nb < ncell) cf_off[(size_t)nb + 1]++;
    }
    for (u64 c = 0; c < ncell; ++c) cf_off[(size_t)c + 1] += cf_off[(size_t)c];
    try {
        cf_face.resize(cf_off[(size_t)ncell]);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    {
        std::vector<u32> cur(cf_off.begin(), cf_off.end() - 1);
        for (u64 f = 0; f < nf; ++f) {
            const u32 owner = (f < mesh.face_owner.size())
                              ? mesh.face_owner[(size_t)f] : 0xFFFFFFFFu;
            const u32 nb = (f < mesh.face_neighbour.size())
                           ? mesh.face_neighbour[(size_t)f] : 0xFFFFFFFFu;
            if ((u64)owner < ncell) cf_face[cur[(size_t)owner]++] = (u32)f;
            if (nb != 0xFFFFFFFFu && (u64)nb < ncell) cf_face[cur[(size_t)nb]++] = (u32)f;
        }
    }

    const u64 npt = mesh.point_count();
    try {
        cell_offsets.reserve((size_t)ncell + 1);
        cell_nodes.reserve((size_t)ncell * 8);
        cell_ids.reserve((size_t)ncell);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }
    cell_offsets.push_back(0);

    u32 rings[6][4];
    u32 sorted[6][4];
    for (u64 c = 0; c < ncell; ++c) {
        const u32 fb = cf_off[(size_t)c];
        const u32 fe = cf_off[(size_t)c + 1];
        if (fe - fb != 6) { ++skipped; continue; }

        bool usable = true;
        for (u32 i = 0; i < 6 && usable; ++i) {
            const u32 f = cf_face[(size_t)fb + i];
            if ((size_t)f + 1 >= mesh.face_offsets.size()) { usable = false; break; }
            if (mesh.face_offsets[(size_t)f + 1] - mesh.face_offsets[(size_t)f] != 4) {
                usable = false;
                break;
            }
            const u32 b = mesh.face_offsets[(size_t)f];
            for (u32 k = 0; k < 4; ++k)
                if ((u64)mesh.face_verts[(size_t)b + k] >= npt) { usable = false; break; }
        }
        if (!usable) { ++skipped; continue; }

        // 单元中心：6 个面去重后所有节点的平均（与质量计算的质心口径一致）
        f64 center[3] = { 0.0, 0.0, 0.0 };
        u32 uniq[24];
        u32 nu = 0;
        for (u32 i = 0; i < 6; ++i) {
            const u32 f = cf_face[(size_t)fb + i];
            const u32 b = mesh.face_offsets[(size_t)f];
            for (u32 k = 0; k < 4; ++k) {
                const u32 v = mesh.face_verts[(size_t)b + k];
                bool seen = false;
                for (u32 q = 0; q < nu; ++q) if (uniq[q] == v) { seen = true; break; }
                if (seen) continue;
                uniq[nu++] = v;
                const f64* p = &mesh.points[(size_t)v * 3];
                center[0] += p[0]; center[1] += p[1]; center[2] += p[2];
            }
        }
        if (nu != 8) { ++skipped; continue; }
        center[0] /= 8.0; center[1] /= 8.0; center[2] /= 8.0;

        // 每个面先统一成朝外的环序，再按字典序挑第一面（与面的输入顺序无关）
        for (u32 i = 0; i < 6; ++i) {
            outward_ring(mesh, cf_face[(size_t)fb + i], center, rings[i]);
            sorted4(rings[i], sorted[i]);
        }
        u32 first = 0;
        for (u32 i = 1; i < 6; ++i)
            if (ring_less(sorted[i], sorted[first])) first = i;

        // 对面：与第一面节点集合不相交的那一个（六面体里唯一）
        u32 opposite = 0xFFFFFFFFu;
        for (u32 i = 0; i < 6; ++i) {
            if (i == first) continue;
            if (share_node(rings[first], rings[i])) continue;
            if (opposite != 0xFFFFFFFFu) { opposite = 0xFFFFFFFFu; break; }  // 不唯一
            opposite = i;
        }
        if (opposite == 0xFFFFFFFFu) { ++skipped; continue; }

        // CGNS 的底面环序法向指向单元内部（顶面朝外），所以第一面的朝外环反过来写；
        // 再旋转到最小节点开头，打乱面的输入顺序也能得到同一份 8 节点。
        u32 bottom[4];
        bottom[0] = rings[first][0];
        bottom[1] = rings[first][3];
        bottom[2] = rings[first][2];
        bottom[3] = rings[first][1];
        u32 minpos = 0;
        for (u32 i = 1; i < 4; ++i)
            if (bottom[i] < bottom[minpos]) minpos = i;
        if (minpos != 0) {
            u32 rot[4];
            for (u32 i = 0; i < 4; ++i) rot[i] = bottom[(i + minpos) % 4];
            for (u32 i = 0; i < 4; ++i) bottom[i] = rot[i];
        }

        // 顶面：8 种环序（4 旋转 × 2 方向）里取与底面对应点距离平方和最小的，
        // 就是 CGNS 要求的「底 0-3 与顶 4-7 一一对应」。
        const u32* top0 = rings[opposite];
        u32 best[4];
        f64 best_cost = -1.0;
        for (u32 dir = 0; dir < 2; ++dir) {
            for (u32 rot = 0; rot < 4; ++rot) {
                u32 cand[4];
                for (u32 i = 0; i < 4; ++i)
                    cand[i] = top0[(dir == 0) ? (rot + i) % 4 : (rot + 4 - i) % 4];
                f64 cost = 0.0;
                for (u32 i = 0; i < 4; ++i)
                    cost += sq_dist(mesh, bottom[i], cand[i]);
                if (best_cost < 0.0 || cost < best_cost) {
                    best_cost = cost;
                    for (u32 i = 0; i < 4; ++i) best[i] = cand[i];
                }
            }
        }

        for (u32 i = 0; i < 4; ++i) cell_nodes.push_back(bottom[i]);
        for (u32 i = 0; i < 4; ++i) cell_nodes.push_back(best[i]);
        cell_offsets.push_back((u32)cell_nodes.size());
        cell_ids.push_back((u32)c);
        ++hex_count;
    }
    return kOk;
}

} // namespace mvw
