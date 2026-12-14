// 合成六面体网格生成器（M0 测试数据源）
#include "meshview/gen_grid.h"

#include <cmath>
#include <new>

namespace mvw {

HexGridSpec::HexGridSpec()
    : nx(0), ny(0), nz(0), cell_size(1.0), origin(), interior(false) {}

u64 HexGridSpec::interior_quad_count() const {
    if (!interior) return 0;
    u64 n = 0;
    if (nx > 1) n += (u64)(nx - 1) * (u64)ny * (u64)nz;
    if (ny > 1) n += (u64)nx * (u64)(ny - 1) * (u64)nz;
    if (nz > 1) n += (u64)nx * (u64)ny * (u64)(nz - 1);
    return n;
}

u64 HexGridSpec::cell_count() const {
    return (u64)nx * (u64)ny * (u64)nz;
}

u64 HexGridSpec::node_count() const {
    return (u64)(nx + 1) * (u64)(ny + 1) * (u64)(nz + 1);
}

u64 HexGridSpec::boundary_quad_count() const {
    // 六个面：两个 xy 面、两个 yz 面、两个 zx 面
    u64 a = (u64)nx * (u64)ny;   // z 方向的两个面
    u64 b = (u64)ny * (u64)nz;   // x 方向的两个面
    u64 c = (u64)nz * (u64)nx;   // y 方向的两个面
    return 2 * (a + b + c);
}

// 节点索引约定：idx = k*(nx+1)*(ny+1) + j*(nx+1) + i
static inline u64 node_index(const HexGridSpec& s, u32 i, u32 j, u32 k) {
    const u64 sx = (u64)s.nx + 1;
    const u64 sy = (u64)s.ny + 1;
    return (u64)k * sx * sy + (u64)j * sx + (u64)i;
}

Status generate_hex_grid(const HexGridSpec& spec, HexGridData& out) {
    if (spec.nx == 0 || spec.ny == 0 || spec.nz == 0) return kInvalidArg;
    if (spec.cell_size <= 0.0) return kInvalidArg;

    const u64 ncell = spec.cell_count();
    const u64 nnode = spec.node_count();
    const u64 nquad = spec.boundary_quad_count();

    // 1e8 单元时内存压力很大，先做一次上限检查（约 8 GB）
    if (nnode > 300000000ull) {
        log_error("generate_hex_grid: 网格过大 nnode=%llu，拒绝生成",
                  (unsigned long long)nnode);
        return kOutOfMemory;
    }

    try {
        out.cell_centers.clear();
        out.node_xyz.clear();
        out.boundary_quads.clear();
        out.interior_quads.clear();
        out.interior_quad_cell.clear();

        out.node_xyz.resize((size_t)(nnode * 3));
        out.cell_centers.resize((size_t)(ncell * 3));
        out.boundary_quads.resize((size_t)(nquad * 4));
        out.boundary_quad_cell.resize((size_t)nquad);
        const u64 nint = spec.interior_quad_count();
        if (nint) {
            out.interior_quads.resize((size_t)(nint * 4));
            out.interior_quad_cell.resize((size_t)nint);
        }

        // 六个方向面的区间。生成顺序是 z-、z+、y-、y+、x-、x+，
        // 下标按方向排（0=x- 1=x+ 2=y- 3=y+ 4=z- 5=z+），配 count 查。
        {
            const u64 a_xy = (u64)spec.nx * (u64)spec.ny;
            const u64 a_xz = (u64)spec.nx * (u64)spec.nz;
            const u64 a_yz = (u64)spec.ny * (u64)spec.nz;
            out.face_quad_begin[4] = 0;                                  // z-
            out.face_quad_begin[5] = (u32)a_xy;                          // z+
            out.face_quad_begin[2] = (u32)(2 * a_xy);                    // y-
            out.face_quad_begin[3] = (u32)(2 * a_xy + a_xz);             // y+
            out.face_quad_begin[0] = (u32)(2 * a_xy + 2 * a_xz);         // x-
            out.face_quad_begin[1] = (u32)(2 * a_xy + 2 * a_xz + a_yz);  // x+
            out.face_quad_count[4] = (u32)a_xy;
            out.face_quad_count[5] = (u32)a_xy;
            out.face_quad_count[2] = (u32)a_xz;
            out.face_quad_count[3] = (u32)a_xz;
            out.face_quad_count[0] = (u32)a_yz;
            out.face_quad_count[1] = (u32)a_yz;
        }

        const f64 cs = spec.cell_size;
        const u64 sx = (u64)spec.nx + 1;
        const u64 sy = (u64)spec.ny + 1;

        // 节点
        {
            f64* p = out.node_xyz.data();
            for (u32 k = 0; k <= spec.nz; ++k) {
                const f64 z = spec.origin.z + (f64)k * cs;
                for (u32 j = 0; j <= spec.ny; ++j) {
                    const f64 y = spec.origin.y + (f64)j * cs;
                    for (u32 i = 0; i <= spec.nx; ++i) {
                        *p++ = spec.origin.x + (f64)i * cs;
                        *p++ = y;
                        *p++ = z;
                    }
                }
            }
            (void)sx; (void)sy;
        }

        // 单元中心（索引约定：idx = (k*ny + j)*nx + i）
        {
            f64* c = out.cell_centers.data();
            const f64 half = cs * 0.5;
            for (u32 k = 0; k < spec.nz; ++k) {
                const f64 z = spec.origin.z + (f64)k * cs + half;
                for (u32 j = 0; j < spec.ny; ++j) {
                    const f64 y = spec.origin.y + (f64)j * cs + half;
                    for (u32 i = 0; i < spec.nx; ++i) {
                        *c++ = spec.origin.x + (f64)i * cs + half;
                        *c++ = y;
                        *c++ = z;
                    }
                }
            }
        }

        // 边界面四边形。朝向约定：从流体域内部向外看为顺时针，
        // 即从外部看为逆时针（右手法向朝外）。
        // 同时记下每个四边形所属的单元（边界面只属于一个单元），
        // 这是单元级拾取与云图的基础。
        {
            u32* q = out.boundary_quads.data();
            u32* qc = out.boundary_quad_cell.data();
            const u32 cnx = spec.nx;
            const u32 cny = spec.ny;

            // k = 0 面，法向 -z
            for (u32 j = 0; j < spec.ny; ++j)
                for (u32 i = 0; i < spec.nx; ++i) {
                    *q++ = (u32)node_index(spec, i,     j,     0);
                    *q++ = (u32)node_index(spec, i,     j + 1, 0);
                    *q++ = (u32)node_index(spec, i + 1, j + 1, 0);
                    *q++ = (u32)node_index(spec, i + 1, j,     0);
                    *qc++ = (j * cnx + i);
                }
            // k = nz 面，法向 +z
            for (u32 j = 0; j < spec.ny; ++j)
                for (u32 i = 0; i < spec.nx; ++i) {
                    u32 k = spec.nz;
                    *q++ = (u32)node_index(spec, i,     j,     k);
                    *q++ = (u32)node_index(spec, i + 1, j,     k);
                    *q++ = (u32)node_index(spec, i + 1, j + 1, k);
                    *q++ = (u32)node_index(spec, i,     j + 1, k);
                    *qc++ = ((spec.nz - 1) * cny + j) * cnx + i;
                }
            // j = 0 面，法向 -y
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 i = 0; i < spec.nx; ++i) {
                    *q++ = (u32)node_index(spec, i,     0, k);
                    *q++ = (u32)node_index(spec, i + 1, 0, k);
                    *q++ = (u32)node_index(spec, i + 1, 0, k + 1);
                    *q++ = (u32)node_index(spec, i,     0, k + 1);
                    *qc++ = (k * cny + 0) * cnx + i;
                }
            // j = ny 面，法向 +y
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 i = 0; i < spec.nx; ++i) {
                    u32 j = spec.ny;
                    *q++ = (u32)node_index(spec, i,     j, k);
                    *q++ = (u32)node_index(spec, i,     j, k + 1);
                    *q++ = (u32)node_index(spec, i + 1, j, k + 1);
                    *q++ = (u32)node_index(spec, i + 1, j, k);
                    *qc++ = (k * cny + (spec.ny - 1)) * cnx + i;
                }
            // i = 0 面，法向 -x
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 j = 0; j < spec.ny; ++j) {
                    *q++ = (u32)node_index(spec, 0, j,     k);
                    *q++ = (u32)node_index(spec, 0, j,     k + 1);
                    *q++ = (u32)node_index(spec, 0, j + 1, k + 1);
                    *q++ = (u32)node_index(spec, 0, j + 1, k);
                    *qc++ = (k * cny + j) * cnx + 0;
                }
            // i = nx 面，法向 +x
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 j = 0; j < spec.ny; ++j) {
                    u32 i = spec.nx;
                    *q++ = (u32)node_index(spec, i, j,     k);
                    *q++ = (u32)node_index(spec, i, j + 1, k);
                    *q++ = (u32)node_index(spec, i, j + 1, k + 1);
                    *q++ = (u32)node_index(spec, i, j,     k + 1);
                    *qc++ = (k * cny + j) * cnx + (spec.nx - 1);
                }
        }

        // 内部面：单元之间的共用面。按三个方向直接枚举，不需要建哈希去重表。
        // 每个内部面只存一次，归属记 i/j/k 较小一侧的那个单元。
        if (nint) {
            u32* q = out.interior_quads.data();
            u32* qc = out.interior_quad_cell.data();
            const u32 cnx = spec.nx;
            const u32 cny = spec.ny;

            // 垂直于 x，位于 i = 1..nx-1
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 j = 0; j < spec.ny; ++j)
                    for (u32 i = 1; i < spec.nx; ++i) {
                        *q++ = (u32)node_index(spec, i, j,     k);
                        *q++ = (u32)node_index(spec, i, j,     k + 1);
                        *q++ = (u32)node_index(spec, i, j + 1, k + 1);
                        *q++ = (u32)node_index(spec, i, j + 1, k);
                        *qc++ = (k * cny + j) * cnx + (i - 1);
                    }
            // 垂直于 y，位于 j = 1..ny-1
            for (u32 k = 0; k < spec.nz; ++k)
                for (u32 j = 1; j < spec.ny; ++j)
                    for (u32 i = 0; i < spec.nx; ++i) {
                        *q++ = (u32)node_index(spec, i,     j, k);
                        *q++ = (u32)node_index(spec, i + 1, j, k);
                        *q++ = (u32)node_index(spec, i + 1, j, k + 1);
                        *q++ = (u32)node_index(spec, i,     j, k + 1);
                        *qc++ = (k * cny + (j - 1)) * cnx + i;
                    }
            // 垂直于 z，位于 k = 1..nz-1
            for (u32 k = 1; k < spec.nz; ++k)
                for (u32 j = 0; j < spec.ny; ++j)
                    for (u32 i = 0; i < spec.nx; ++i) {
                        *q++ = (u32)node_index(spec, i,     j,     k);
                        *q++ = (u32)node_index(spec, i + 1, j,     k);
                        *q++ = (u32)node_index(spec, i + 1, j + 1, k);
                        *q++ = (u32)node_index(spec, i,     j + 1, k);
                        *qc++ = ((k - 1) * cny + j) * cnx + i;
                    }
        }
    } catch (const std::bad_alloc&) {
        out.cell_centers.clear();
        out.node_xyz.clear();
        out.boundary_quads.clear();
        out.boundary_quad_cell.clear();
        out.interior_quads.clear();
        out.interior_quad_cell.clear();
        return kOutOfMemory;
    }

    return kOk;
}

Status generate_scalar_field(const HexGridData& grid, const HexGridSpec& spec,
                             u32 mode, std::vector<f64>& out) {
    if (mode > 2) return kInvalidArg;
    const u64 n = grid.cell_count();
    if (n == 0) return kInvalidArg;

    try {
        out.resize((size_t)n);
    } catch (const std::bad_alloc&) {
        return kOutOfMemory;
    }

    // 全局包围盒
    BBox3d box;
    for (u64 i = 0; i + 2 < grid.node_xyz.size(); i += 3) {
        box.expand(Vec3d(grid.node_xyz[(size_t)i],
                         grid.node_xyz[(size_t)i + 1],
                         grid.node_xyz[(size_t)i + 2]));
    }
    const Vec3d mn = box.mn;
    const Vec3d ex = box.extent();
    const f64 Lx = ex.x > 1e-12 ? ex.x : 1.0;
    const f64 Ly = ex.y > 1e-12 ? ex.y : 1.0;
    const f64 Lz = ex.z > 1e-12 ? ex.z : 1.0;
    const f64 Lmax = std::fmax(Lx, std::fmax(Ly, Lz));
    const Vec3d ctr = box.center();
    const f64 rad = box.radius() > 1e-12 ? box.radius() : 1.0;

    const f64* c = grid.cell_centers.data();
    for (u64 i = 0; i < n; ++i) {
        const f64 x = c[i * 3 + 0];
        const f64 y = c[i * 3 + 1];
        const f64 z = c[i * 3 + 2];
        f64 v = 0.0;
        if (mode == 0) {
            const f64 u = (x - mn.x) / Lx;
            const f64 w = (y - mn.y) / Ly;
            const f64 t = (z - mn.z) / Lz;
            v = (u + 2.0 * w + 3.0 * t) / 6.0 * 100.0;
        } else if (mode == 1) {
            const f64 k = 2.0 * 3.14159265358979323846 / Lmax;
            v = std::sin(k * (x - ctr.x)) * std::cos(k * (y - ctr.y)) * 50.0 + 50.0;
        } else {
            const f64 dx = x - ctr.x, dy = y - ctr.y, dz = z - ctr.z;
            const f64 d2 = dx * dx + dy * dy + dz * dz;
            v = 1.0 / (1.0 + d2 / (rad * rad));
        }
        out[(size_t)i] = v;
    }

    (void)spec;
    return kOk;
}

} // namespace mvw