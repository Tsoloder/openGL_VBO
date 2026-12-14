// 契约头文件：.mvpack 包格式（磁盘布局）v5
//
// v4 变更：引入实体表。几何记录不再是孤立的一堆三角形，而是挂在一棵实体树上。
//
//   EntityRecord: {id, type, parent, name, bbox}
//     root(0)
//      ├─ group            (分组，可空壳)
//      ├─ cad_point/line/surface   (数模实体)
//      └─ mesh_surface / block     (网格实体)
//
//   BlockRecord.entity_id 指向它所属的实体。
//
// v5 变更：BlockRecord 尾部加 aux_offset/aux_bytes，给面 L0 挂一张
//   “四边形 → 所属单元”映射（u32 每 quad 一个）。它的用途是单元级拾取：
//   拾到面片之后反查单元号；后面的云图也要靠它把单元场的值挂到面上。
//
// 几何记录仍按 (kind, lod) 多条：
//   kind: 0=面片  1=边  2=点
//   lod : 0=全量  1=1/4  2=1/16（边是 stride 1/2/4/8/16）
#pragma once

#include "types.h"

namespace mvw {

static const char kPackMagic[8] = { 'M','V','B','O','P','A','C','K' };
static const u32  kPackVersion  = 11;

static const u32 kAlignBytes    = 4096;
static const u32 kNoEntity      = 0xFFFFFFFFu;

// 索引宽度
enum IndexType {
    kIndexU16 = 2,
    kIndexU32 = 4
};

// 几何种类
enum GeomKind {
    kGeomFace      = 0,
    kGeomEdge      = 1,
    kGeomPoint     = 2,
    // 内部面：单元之间的共用面（体网格内部）。与 kGeomFace 的区别只在语义：
    // 边界面用于看外形，内部面用于“体网格全部面展开”这种亿级图元场景。
    // 两者在包里的结构完全一样（顶点 + 三角形索引）。
    kGeomFaceInner = 3,
    // v10：块内单元拓扑。不参与绘制，只给切片/体内查询用。
    // 顶点区是块内全部节点坐标（u16 x3，6 字节一个，靠 origin/scale 还原），
    // 附加区是 CellTopoAux（单元 → 局部节点号 + 全局单元号）。
    kGeomCellTopo = 4
};

// 实体类型
enum EntityType {
    kEntityRoot        = 0,
    kEntityGroup       = 1,
    kEntityCadPoint    = 2,
    kEntityCadLine     = 3,
    kEntityCadSurface  = 4,
    kEntityMeshSurface = 5,   // 网格面 / domain / patch
    kEntityBlock       = 6    // 网格块
};

const char* entity_type_name(u32 type);

// 网格类型
enum GridType {
    kGridUnstructured = 0,
    kGridStructured   = 1,
    kGridHybrid       = 2
};

enum FieldAssoc { kAssocCell = 0, kAssocNode = 1 };
enum FieldType  { kFieldScalar = 0, kFieldVec3 = 1 };

// 128 字节 + 实体表偏移，固定
struct FileHeader {
    char  magic[8];
    u32   version;
    u32   grid_type;
    u64   cell_count;
    u64   node_count;
    u64   face_count;
    u32   block_count;       // 几何记录条数
    u32   field_count;
    f64   bbox[6];
    f64   unit_scale;
    u64   blocks_offset;
    u64   fields_offset;
    u64   data_offset;
    u32   max_block_id;      // 逻辑块数
    u32   entity_count;
    u64   entities_offset;
    u32   root_entity;
    u32   reserved0;
    // v6：结构化网格参数。切片几何完全靠这三个值就能生成，
    // 不需要再读一遍几何；内部单元号也能从这里推。非结构网格 dim 全 0。
    u32   dim[3];            // nx, ny, nz（单元数）
    u32   reserved1;
    f64   grid_origin[3];    // 网格起点
    f64   grid_cell;         // 均匀单元边长
    u8    reserved[8];
};

// 实体表一条，固定 96 字节
struct EntityRecord {
    u32   id;
    u32   type;              // EntityType
    u32   parent;            // 父实体 id，根为 kNoEntity
    u32   reserved0;
    char  name[32];          // UTF-8，零填充
    f64   bbox[6];
};

// 几何记录
struct BlockRecord {
    u32   id;                // 逻辑块号
    u32   kind;              // GeomKind
    u32   lod;
    u32   grid_type;
    u64   cell_begin;
    u64   cell_count;
    u64   vertex_offset;     // 相对 data_offset
    u64   vertex_bytes;
    u64   index_offset;
    u64   index_bytes;       // 0 表示用 DrawArrays
    u32   index_type;
    u32   vertex_stride;
    u32   ref_record;        // 0 = 自带顶点；N>0 = 共享第 (N-1) 条记录的顶点缓冲
    u32   entity_id;         // 属于哪个实体
    f64   origin[3];
    f32   scale[3];
    f64   bbox[6];
    u64   aux_offset;        // v5：附加区（相对 data_offset），面 L0 存 quad->cell
    u64   aux_bytes;         //     0 表示没有
};

// 48 字节，固定
struct FieldRecord {
    char  name[32];
    u32   assoc;
    u32   type;
    u32   comps;
    u64   count;
    u64   offset;
    u64   bytes;
};

inline f32 dequantize_pos(u16 q, f64 origin, f32 scale) {
    return (f32)(origin + (f64)q * (f64)scale);
}

// ---------------------------------------------------------------------------
// v7：面记录的附加区变成拓扑表。一个面由若干四边形组成，每个四边形由四条边
// 围成，每条边由两个顶点确定——这三层关系就存在这里。
//
// 布局（全部相对 aux_offset，头是 sizeof(TopoAux)）：
//   [TopoAux][u32 quad_cell[nquad]][u16 face_edge[nquad*pe]]
//            [u16 edge_node[nedge*2]][u16 edge_face[nedge*2]]
//            [u32 cell_nodes[nquad*8]][u32 vertex_node[nvert]]
//
// face_edge[i*4+k] 是第 i 个四边形第 k 条边的边号
// edge_node[e*2+0..1] 是该边的两个局部顶点号
// edge_face[e*2+0..1] 是共用该边的两个面号，0xFFFF 表示只有一个面（边界）
//
// 边号与面号都是面内局部编号，配合块的顶点表就能还原整个局部拓扑。
struct TopoAux {
    u32 nquad;            // 面数：结构网格是四边形数，非结构网格是三角形数
    u32 nedge;
    u32 off_face_edge;
    u32 off_edge_node;
    u32 off_edge_face;
    u32 off_quad_cell;
    // v8：每个面对应的表面单元的 8 个全局节点号（u32 × nquad × 8）。
    // 只对结构网格的六面体单元有意义，非结构网格留 0。
    u32 off_cell_nodes;
    // v9：每个面有几条边。结构网格四边形是 4，非结构三角形是 3。
    // 两种网格的拓扑表用同一套布局，读端靠这个值切表。
    u32 face_edges_per;
    // v10：块内局部顶点 → 全局节点号（u32 × 顶点数），0 表示没有。
    // 变量切换要用它把任意节点场铺回顶点；只写在块的第一条面记录上。
    u32 off_vertex_node;
};

static const u16 kTopoNoFace = 0xFFFFu;

// ---------------------------------------------------------------------------
// v10：块内单元拓扑。切片、体内线框、单元级查询都靠它，和显示几何分开存。
//
// 布局（全部相对 aux_offset，头是 sizeof(CellTopoAux)）：
//   [CellTopoAux][u32 cell_off[ncell+1]][u32 cell_node[total]]
//                [u32 cell_global[ncell]][u32 node_global[nnode]]
//
// 顶点区（vertex_offset）是 nnode 个 u16 x3 量化坐标，stride 6，
// 用记录头的 origin/scale 还原。局部节点号是 0..nnode-1。
// cell_global 是全局单元号，用来查 FieldRecord 里按单元排的值。
// ---------------------------------------------------------------------------
struct CellTopoAux {
    u32 ncell;            // 本块单元数
    u32 nnode;            // 本块节点数（顶点区条数）
    u32 off_cell_off;     // u32 × (ncell+1)
    u32 off_cell_node;    // u32 × total（局部节点号）
    u32 off_cell_global;  // u32 × ncell
    u32 off_node_global;  // u32 × nnode（局部节点号 → 全局节点号）
    u32 max_npe;          // 本块单元最大节点数（切片预筛用）
    // v11：0 = 显式（上面的数组都在）；1 = 结构化索引空间。
    // 结构化时不存连接与全局号，全部由 sdim/sbase/snode/nbase/gcell/gnode 推出：
    //   局部单元号 c  → (ii,jj,kk) = (c%sdim[0], (c/sdim[0])%sdim[1], ...)
    //   全局单元号 = ((sbase[2]+kk)*gcell[1] + sbase[1]+jj)*gcell[0] + sbase[0]+ii
    //   局部节点号 = (kk*snode[1] + jj)*snode[0] + ii
    //   全局节点号 = ((nbase[2]+kk)*gnode[1] + nbase[1]+jj)*gnode[0] + nbase[0]+ii
    // 顶点区是 snode 三向的节点坐标（u16 × 3，stride 6）。
    u32 format;
    u32 sdim[3];          // 本块单元数
    u32 sbase[3];         // 本块单元在全局索引空间的起点
    u32 snode[3];         // 本块节点数（= sdim + 1）
    u32 nbase[3];         // 本块节点在全局索引空间的起点
    u32 gcell[3];         // 全局单元数
    u32 gnode[3];         // 全局节点数（= gcell + 1）
};

} // namespace mvw