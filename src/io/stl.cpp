// STL 读入实现。二进制与 ASCII 都支持，自动识别。
#include "meshview/import_stl.h"

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <algorithm>

namespace mvw {

// 二进制 STL：80 字节头 + u32 面数 + 每面 50 字节
// （3 法线 float + 9 顶点 float + 2 字节属性）
static bool looks_binary(const unsigned char* head, u64 size) {
    if (size < 84) return false;
    u32 n = 0;
    std::memcpy(&n, head + 80, 4);
    if (n == 0) return false;
    const u64 need = 84ull + (u64)n * 50ull;
    if (need == size) return true;
    // 有些文件尾部带附加信息，容一点余量
    if (need <= size && size - need < 1024) return true;
    // 头部出现 "solid" 但面数对不上，多半仍是二进制
    return n < 50000000u && std::memcmp(head, "solid", 5) != 0;
}

static Status load_ascii(const char* buf, u64 size, StlMesh& out) {
    const char* p = buf;
    const char* end = buf + size;
    int nread = 0;
    while (p < end) {
        // 找到 "vertex"
        while (p < end && *p != 'v' && *p != 's') ++p;
        if (p >= end) break;
        if (end - p > 6 && std::strncmp(p, "solid", 5) == 0) {
            p += 5;
            while (p < end && (*p == ' ' || *p == '\t')) ++p;
            size_t k = 0;
            while (p < end && *p != '\n' && *p != '\r' && k + 1 < sizeof(out.solid_name)) {
                out.solid_name[k++] = *p++;
            }
            out.solid_name[k] = 0;
            continue;
        }
        if (end - p > 6 && std::strncmp(p, "vertex", 6) == 0) {
            p += 6;
            f32 x = 0, y = 0, z = 0;
            char* q = 0;
            x = (f32)std::strtod(p, &q); if (q == p) { ++p; continue; } p = q;
            y = (f32)std::strtod(p, &q); if (q == p) { ++p; continue; } p = q;
            z = (f32)std::strtod(p, &q); if (q == p) { ++p; continue; } p = q;
            out.verts.push_back(x);
            out.verts.push_back(y);
            out.verts.push_back(z);
            ++nread;
            continue;
        }
        ++p;
    }
    if (nread == 0) return kCorrupt;
    if (nread % 3 != 0) return kCorrupt;

    out.tris.clear();
    const u32 nt = (u32)(nread / 3);
    out.tris.reserve((size_t)nt * 3);
    for (u32 i = 0; i < nt; ++i) {
        out.tris.push_back(i * 3 + 0);
        out.tris.push_back(i * 3 + 1);
        out.tris.push_back(i * 3 + 2);
    }
    out.ascii = true;
    return kOk;
}

static Status load_binary(const unsigned char* buf, u64 size, StlMesh& out) {
    u32 n = 0;
    std::memcpy(&n, buf + 80, 4);
    const u64 need = 84ull + (u64)n * 50ull;
    if (need > size) return kCorrupt;   // 面数虚高，文件被截断

    out.verts.clear();
    out.tris.clear();
    out.verts.reserve((size_t)n * 9);
    out.tris.reserve((size_t)n * 3);

    const unsigned char* p = buf + 84;
    for (u32 i = 0; i < n; ++i) {
        p += 12;                        // 跳过法线，法线由几何重算
        for (int k = 0; k < 3; ++k) {
            f32 v[3];
            std::memcpy(v, p, 12);
            p += 12;
            out.verts.push_back(v[0]);
            out.verts.push_back(v[1]);
            out.verts.push_back(v[2]);
        }
        p += 2;                         // 属性字节
        out.tris.push_back(i * 3 + 0);
        out.tris.push_back(i * 3 + 1);
        out.tris.push_back(i * 3 + 2);
    }
    out.ascii = false;
    return kOk;
}

Status load_stl(const char* path, StlMesh& out) {
    out = StlMesh();
    if (!path) return kInvalidArg;

    std::FILE* f = std::fopen(path, "rb");
    if (!f) return kIoError;
    std::fseek(f, 0, SEEK_END);
    const long len = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (len <= 0) { std::fclose(f); return kIoError; }

    std::vector<unsigned char> buf;
    try {
        buf.resize((size_t)len);
    } catch (...) {
        std::fclose(f);
        return kOutOfMemory;
    }
    const size_t got = std::fread(&buf[0], 1, (size_t)len, f);
    std::fclose(f);
    if (got != (size_t)len) return kIoError;

    Status st;
    if (looks_binary(&buf[0], (u64)len)) {
        st = load_binary(&buf[0], (u64)len, out);
    } else {
        st = load_ascii((const char*)&buf[0], (u64)len, out);
    }
    if (st != kOk) return st;

    // 包围盒
    out.box.reset();
    const size_t nv = out.verts.size() / 3;
    for (size_t i = 0; i < nv; ++i) {
        out.box.expand(Vec3d(out.verts[i * 3 + 0], out.verts[i * 3 + 1], out.verts[i * 3 + 2]));
    }
    if (out.box.empty()) return kCorrupt;
    return kOk;
}

// 顶点去重。用排序 + 容差比较，O(n log n)。
// 网格哈希在容差语义下容易漏合并，排序做法更稳。
void stl_weld(StlMesh& m, f64 tol) {
    const size_t nv = m.verts.size() / 3;
    if (nv == 0) return;
    if (tol <= 0.0) tol = 1e-9;

    struct VRef { f32 x, y, z; u32 idx; };
    std::vector<VRef> vs(nv);
    for (size_t i = 0; i < nv; ++i) {
        vs[i].x = m.verts[i * 3 + 0];
        vs[i].y = m.verts[i * 3 + 1];
        vs[i].z = m.verts[i * 3 + 2];
        vs[i].idx = (u32)i;
    }
    std::sort(vs.begin(), vs.end(), [](const VRef& a, const VRef& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.z < b.z;
    });

    std::vector<u32> remap(nv, 0);
    std::vector<f32> out;
    out.reserve(m.verts.size());
    u32 next = 0;
    const f64 t2 = tol * tol;
    for (size_t i = 0; i < vs.size(); ++i) {
        bool merged = false;
        // 只看前一个：排序后同一点必然相邻。容差跨多个点时靠回看一小段。
        for (size_t k = (i > 8 ? i - 8 : 0); k < i; ++k) {
            const f64 dx = (f64)vs[i].x - (f64)vs[k].x;
            const f64 dy = (f64)vs[i].y - (f64)vs[k].y;
            const f64 dz = (f64)vs[i].z - (f64)vs[k].z;
            if (dx * dx + dy * dy + dz * dz <= t2) {
                remap[vs[i].idx] = remap[vs[k].idx];
                merged = true;
                break;
            }
        }
        if (!merged) {
            remap[vs[i].idx] = next;
            out.push_back(vs[i].x);
            out.push_back(vs[i].y);
            out.push_back(vs[i].z);
            ++next;
        }
    }

    for (size_t i = 0; i < m.tris.size(); ++i) m.tris[i] = remap[m.tris[i]];
    m.verts.swap(out);
}

} // namespace mvw
