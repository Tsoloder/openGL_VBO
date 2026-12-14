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

} // namespace mvw