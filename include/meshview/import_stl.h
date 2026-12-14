// STL 读入（数模面）
//
// 数模层最常用的交换格式就是 STL：二进制每面 50 字节，ASCII 也不难。
// 这里只做读入，输出三角面表，坐标系与网格一致（不做单位换算，单位由调用方保证）。
//
// 为什么先支持 STL 而不是 STEP：STEP 要完整的 B-rep 内核，工业上通常由 CAD 系统
// 导出 STL 再进网格流程；STL 能最快把“数模与网格同屏”这条路打通。
#pragma once

#include "meshview/types.h"

#include <vector>

namespace mvw {

struct StlMesh {
    std::vector<f32> verts;   // 每顶点 3 个 float，未去重（STL 本身不共享顶点）
    std::vector<u32> tris;    // 每三角形 3 个索引
    BBox3d box;
    char   solid_name[64];    // ASCII 里的 solid 名；二进制留空
    bool   ascii;

    StlMesh() : ascii(false) { solid_name[0] = 0; }
};

// 自动识别二进制与 ASCII。坐标按文件里原样保留。
Status load_stl(const char* path, StlMesh& out);

// 顶点去重：STL 每个三角形独立存三个顶点，一个曲面会有大量重复点。
// 去重后点记录才有意义（数模点实体用）。
// tol 是判定同一顶点的坐标容差。
void stl_weld(StlMesh& m, f64 tol);

} // namespace mvw
