// Qt 5.12 宿主：网格浏览器 + 显示控制 + 对象拾取
//
// 对照需求文档：
//   §一 显示需求  1-21 条：本文件负责 2/3/4/5/6/7/12/14/15/18/19/20 的落地
//   §二 选择需求  1-9 条：本文件负责 1/2/3/5/7/8/9（几何级精确拾取留到下一轮）
#pragma once

#include <QOpenGLWidget>
#include <QOpenGLContext>
#include <QPoint>
#include <QRect>
#include <QString>
#include <QSet>
#include <QTimer>
#include <map>
#include <vector>

#include "meshview/render_device.h"
#include "meshview/pack_io.h"
#include "meshview/scheduler.h"
#include "meshview/picker.h"
#include "meshview/selection.h"

// 可拾取对象类别（需求 §二 1、2：可单独启动，也可同时启动）
enum PickClass {
    kPickBlock     = 1 << 0,   // 网格块
    kPickEdge      = 1 << 1,   // 网格线
    kPickFace      = 1 << 2,   // 网格面
    kPickPoint     = 1 << 3,   // 网格点
    kPickCell      = 1 << 4,   // 网格内的小单元
    kPickCellEdge  = 1 << 5,   // 小单元的边
    kPickCellPoint = 1 << 6    // 小单元的点
};

// 面显示模式（需求 §一 4）
enum FaceMode {
    kFaceLit        = 0,   // 光照
    kFaceFlat       = 1,   // 非光照
    kFaceWire       = 2,   // 线框
    kFaceSolidWire  = 3    // 实体线框
};

struct DisplayOptions {
    bool  show_faces;
    bool  show_edges;
    bool  show_points;
    bool  show_blocks;      // 块边界框
    int   face_mode;        // FaceMode
    int   point_shape;      // mvw::PointShape
    float point_size;
    float face_alpha;       // 1 = 实体状态，<1 = 透明状态（需求 §一 15）
    int   grad_face;        // 面渐变轴，mvw::GradientAxis
    int   grad_edge;        // 线渐变轴
    bool  show_axes;        // 屏幕坐标系（需求 §一 12）
    bool  color_by_entity;  // 按实体自动配色（需求 §一 20）
    bool  colormap;         // 云图：按顶点场值上色（需求 §一 17）
    bool  slice_cell_edges; // 切片上画单元棱（看截面里的网格结构）
    bool  show_poles;       // 极性点：短边端点用小圆圈标出（需求 §一 13）
    bool  show_normals;     // 面法向量（需求 §一 19，缩放后长度不变）
    // 云图值域过滤（需求 §二 6）：只突出 [filter_lo, filter_hi] 区间
    bool  filter_on;
    float filter_lo;
    float filter_hi;
    int   pick_mask;        // PickClass 位掩码
    // 网格线离散点（需求 §一 7）：线以等间距点列显示，不碰面与点。
    // 默认关，保证既有截图基线不变。
    bool  line_dotted;
    int   line_dot_px;      // 点阵周期（像素），最小按 2 处理

    DisplayOptions();
};

struct PickResult {
    bool  hit;
    int   kind;          // PickClass 的一位
    mvw::u32 entity_id;  // 实体 id
    mvw::u32 block_id;   // 块 id（kind 为 kPickBlock 时有效）
    mvw::u32 prim;       // 块内图元号（面=三角形，线=线段，点=顶点）
    mvw::u32 cell_id;    // 命中面所属的单元全局号（需要包里有 quad->cell 表）
    mvw::u32 face_nv;    // 命中面的原始顶点数（3=三角形 4=四边形 0=未知）
    mvw::f64 t;          // 射线参数
    mvw::f64 point[3];   // 命中点世界坐标

    PickResult();
};

// 单个实体的显示属性覆盖（需求 §一 14、§一 20）。
// 三个属性各自独立：没设置的属性沿实体树向上找最近一层有覆盖的实体，
// 到根还没有就用全局 DisplayOptions。face_mode == -1 表示“继承”。
struct EntityStyle {
    bool  color_on;
    float rgb[3];
    bool  alpha_on;
    float alpha;
    int   face_mode;   // -1 = 继承；否则 FaceMode
    EntityStyle();
};

class ViewerWidget : public QOpenGLWidget {
    Q_OBJECT

public:
    explicit ViewerWidget(QWidget* parent = 0);
    ~ViewerWidget();

    bool load_pack(const QString& path, QString* error);

    // ---- 显示 ----
    const DisplayOptions& options() const { return opt_; }
    void set_options(const DisplayOptions& o);
    void set_show_edges(bool on);
    void set_show_points(bool on);
    void set_show_faces(bool on);
    void set_show_blocks(bool on);

    // ---- 实体树 ----
    unsigned entity_count() const;
    const mvw::EntityRecord* entity(unsigned i) const;
    void     set_entity_visible(mvw::u32 id, bool on);
    bool     entity_visible(mvw::u32 id) const;
    // ---- 按实体 ID 的显示属性（需求 §一 14、§一 20）----
    // 只记录“覆盖”；沿 parent 的继承在绘制/拾取时由 effective_entity_style 展开。
    void set_entity_color(mvw::u32 id, bool on, float r, float g, float b);
    void set_entity_alpha(mvw::u32 id, bool on, float a);
    void set_entity_face_mode(mvw::u32 id, int mode);   // -1 清除覆盖
    void clear_entity_style(mvw::u32 id);
    void clear_all_entity_styles();
    EntityStyle entity_style(mvw::u32 id) const;        // 原始覆盖，不展开继承

    // ---- 显示预设（需求 §一 20）----
    // 把 DisplayOptions + 实体样式 + 当前变量 + 相机（可选）写成纯文本 .mvpreset。
    // 没有第三方库：逐行 key=value，std::map 遍历保证 style 行按 id 升序，
    // 所以同一状态两次 dump 逐字节一致。
    bool    save_preset(const QString& path, bool with_camera, QString* err) const;
    // 逐行解析；坏行累计到 err 并继续，不打乱其余项。返回 false 仅表示文件打不开。
    // 结束时重建切片 / 采样源 / 法向量（需要 GL 的部分在 makeCurrent 里做）。
    bool    load_preset(const QString& path, QString* err);
    // 当前状态按 save_preset 的同一格式输出，供验收做字节级 diff。
    QString preset_dump(bool with_camera) const;
    // 体网格内部面（实体名 "interior"）的显隐。默认关：全展开就是亿级图元。
    void     set_show_interior(bool on);
    // 把一个块的几何从显存里撤掉：段归还池，绘制与拾取都看不到它。
    // 包本身是只读 mmap，不受影响，所以可以随时 reload 回来。
    bool     drop_block(mvw::u32 b);
    // 从包里把某个块的几何重新上传。这是增删能力的回程验证。
    bool     reload_block(mvw::u32 b);
    // 把场景用到的所有几何段还给池。重载包、整理碎片前都要先走这一步，
    // 否则 geoms_.clear() 只是把句柄丢掉，段还挂在池里。
    void     release_all_geometry();
    // 静态池碎片整理：全释放后按包重传。低频操作，代价是一次全量上传。
    bool     defrag();
    // 静态池段级紧凑：不重传，直接把活段搬到新 buffer，空洞彻底还回去。
    bool     compact_pool();

    // ---- 数模层（CAD）----
    // 数模不存包，运行时从 STL 读入，作为独立实体挂到实体树上。
    // 实体 id 从包内实体数往后接，所以树里网格与数模能共存、各自显隐。
    bool     load_cad_stl(const QString& path, QString* error);
    bool     clear_cad();
    bool     has_cad() const { return !cad_entities_.empty(); }
    // 数模面与网格的关联：按三角形到块包围盒的贴近程度统计，
    // 给出“这个数模面主要贴着哪些块”。选中数模面时用亮框标出来。
    void     compute_cad_links();
    void     update_cad_highlight();
    void     print_cad_links() const;

    // ---- 拾取与选择（需求 §二） ----
    void set_pick_mask(int mask);
    bool pick_at(int px, int py, PickResult* out);       // 屏幕坐标拾取
    int  box_select(int x0, int y0, int x1, int y1);     // 框选，返回命中数
    // 拾取自测（需求 §二 5）：块框与面/线落在同一像素时，块必须优先。
    // 投影是 private，--picktest 只调这个入口，不直接碰内部状态。
    // covered 非空时回传“是否真的找到块框与几何同像素的样本”：
    // 没覆盖到重叠场景时返回 false，调用方据此打印 SKIP 而不是假 PASS。
    bool self_test_block_priority(bool* covered = 0);
    void select_all();
    void clear_selection();
    // 按实体 id 选中/取消（命令行与脚本验证用，也供面板调用）
    void select_entity(mvw::u32 id, bool on);
    // 缩放到指定实体（树右键菜单）：把相机搬到它的包围盒，并选中高亮
    void zoom_to_entity(mvw::u32 id);
    // 每个实体的图元统计（树里显示），一次遍历包内记录
    void entity_summaries(std::vector<QString>& out) const;
    // 选中一个表面单元，高亮它的 12 条边（命令行与面板都可用）
    void set_link_cell(mvw::u32 cell);
    const QSet<unsigned>& selection() const { return selected_; }

    // ---- 视图 ----
    void reset_view();                       // 全景复位
    // 标准视角（相机放在指定轴的某一侧看回来）：
    // 0=+X 1=-X 2=+Y 3=-Y 4=+Z 5=-Z 6=等轴测
    void set_standard_view(int v);
    void zoom_to_selection();                // 缩放到选中对象
    // 缩放到选中单元的包围盒；没有单元选择时用 link_cell_（--cell / 点选），
    // 两者都没有则全景复位（需求 §二 8）
    void zoom_to_selected_cells();
    void set_pivot(double x, double y, double z);  // 旋转中心定位（需求 §一 12）
    // 把坐标原点搬到屏幕像素命中的位置（Alt + 左键单击）；返回是否命中
    bool pivot_at_screen(int px, int py);
    void get_scene_center(double* xyz) const;      // 场景包围盒中心
    void get_pivot(double* xyz) const;
    void get_selected_center(double* xyz) const;
    void set_camera_distance_scale(float s);   // 验收截图用：调相机远近
    void render_once();                        // 同步渲染一帧并等 GPU 完成（基准测试用）
    // 诊断：在屏幕点周围读回一块 ID 缓冲，数里面面/线/点各占多少像素。
    // 1 像素宽的线很难精确点中，这个用来分辨“线没提交”和“点没落在线上”。
    void pick_scan(int px, int py, int r);
    // 显存池快照：slab 数、活段数、已用与墓碑字节。
    // 反复拖切片/改相机距离之后看这个，能看出空洞有没有被复用。
    void print_pool_report();

    // 状态文本（供状态栏）
    QString hover_text() const { return hover_text_; }
    QString scene_text() const;
    // ---- 切片 ----
    // 轴对齐切片：均匀结构网格用 header 参数直接生成；其它网格靠块内单元拓扑。
    bool slice_available() const;
    void set_slice(int axis, float pos01, bool on);
    // ---- 场数据（需求 §一 16/17、§二 6）----
    // 包里每个标量一条，cell / node 关联都认。切换变量不重打包，
    // 只把顶点标量重烘一遍（单元场靠 quad->cell 映射）。
    int     field_count() const { return (int)fields_.size(); }
    QString field_name(int i) const;
    int     active_field() const { return active_field_; }
    bool    set_active_field(int i);
    // 运行时改某个标量场的值（需求 §一 16），云图立即更新，不用重载包。
    // cells 按场自身的索引空间给出：单元场=单元号；节点场=单元号（写它的角点
    // 节点，验收样例包里的 Pressure 就是节点场）。首次写会整条复制一份可写副本，
    // 非法输入返回 false 并打印原因，不崩溃。
    bool    update_cell_field(const char* name,
                              const std::vector<mvw::u32>& cells,
                              const std::vector<float>& values);
    // 关掉 TBO 采样，强制退回“重烘顶点标量”，用来做 A/B 对照
    void    set_tbo_enabled(bool on) { tbo_enabled_ = on; }
    bool    tbo_enabled() const { return tbo_enabled_; }
    bool    has_cell_topology() const;
    void set_show_poles(bool on);
    void set_show_normals(bool on);
    // 需求 §二 6：把云图值域范围内的单元选成集合，返回个数
    int  select_cells_in_filter();
    // 任意方向切片：平面 n·p = d（世界坐标，n 不必归一化）
    void set_slice_plane(float nx, float ny, float nz, float d, bool on);
    void clear_cell_selection();
    mvw::u64 cell_selection_count() const { return cell_sel_.count(); }
    int  slice_axis() const { return slice_axis_; }
    float slice_pos() const { return slice_pos_; }
    bool slice_enabled() const { return slice_on_; }
    float   fps() const { return fps_; }
    float   last_frame_ms() const { return last_frame_ms_; }
    const char* gl_renderer() const { return dev_.gl_renderer(); }
    const mvw::SchedulerStats& last_stats() const { return last_stats_; }

signals:
    void hover_changed(const QString& text);
    void selection_changed(int count);
    void scene_loaded();
    // 坐标原点（旋转中心）变了：面板要把三个输入框刷成新值
    void pivot_changed(double x, double y, double z);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;
    void paintEvent(QPaintEvent* e) override;

    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;

private:
    struct GeomSet;      // 定义在成员区，这里先声明一下

    bool build_scene();
    void build_block_boxes();
    void build_one_block_box(mvw::u32 b);   // 单块边界框，build_block_boxes 与 reload 共用
    void build_axes();
    void draw_frame(const mvw::Mat4& vp);
    bool project_to_screen(const double p[3], const mvw::Mat4& vp,
                           int vw, int vh, float* sx, float* sy, float* depth) const;
    // 屏幕点 → 世界射线（与 pick_box 同一套约定，逻辑像素坐标）
    void camera_ray(int px, int py, double eye[3], double dir[3]) const;
    void update_hover(int px, int py);
    mvw::Mat4 current_vp();        // 同时记下 near/far，拾取要用它把深度换成长度
    void scan_field_range();       // 兼容入口：建立变量列表并选默认变量
    void build_field_list();       // 扫包内场记录，建变量列表
    void ensure_field_range(size_t i);   // 按需算某变量的 min/max（一次）
    void apply_field_to_vertices();      // 把当前变量重烘到顶点第 4 个 u16
    // TBO 场采样：单元场走三角形→单元表，节点场走顶点→节点表。
    // 建表失败或表不完整时自动退回顶点标量（field_source_ = 0）。
    void build_field_tbos();
    void release_field_tbos();
    bool ensure_field_tbo(size_t i);
    void choose_field_source();
    // 活跃变量在某单元上的归一化值（0..1），没有就返回 -1
    float field_t_for_cell(mvw::u64 cell) const;
    float field_t_for_node(mvw::u64 node) const;
    // 块内单元拓扑：找到记录并按需取出各表（指向 mmap，不拷贝）
    bool cell_topology(mvw::u32 block, const mvw::CellTopoAux** th,
                       const mvw::BlockRecord** rec,
                       const mvw::u16** pos, const mvw::u32** cell_off,
                       const mvw::u32** cell_node, const mvw::u32** cell_global,
                       const mvw::u32** node_global) const;

    // GPU 拾取：把当前可见几何渲染成 ID 缓冲，读回鼠标处那个像素。
    // 只渲染「拾取类别里勾选且当前可见」的对象，所以只勾线时拾取自然穿透到线。
    bool pick_gpu(int px, int py, PickResult* out);
    // 纯包围盒射线拾取（块级与实体级，便宜且不依赖像素）
    bool pick_box(int px, int py, PickResult* out);
    // 块边框拾取：块不参与 ID 渲染，把每个可见块包围盒的 12 条棱投影到屏幕，
    // 光标阈值内（默认 3 px，MVW_BLOCK_PICK_PX 可覆盖）最近的一条算命中。
    // 比当前几何命中更远的棱视为被遮挡，不返回。
    bool pick_block_edge(int px, int py, PickResult* out);
    // 旧包围盒框选，像素级没命中时兼底（块没有像素）
    int  box_select_box(int x0, int y0, int x1, int y1);
    // 抽稀级别（绘制与拾取必须用同一级，否则拾到的不是屏幕上画的那批图元）
    int  compute_edge_lod() const;
    // 把一条几何交给拾取器，按当前显示状态与拾取掩码过滤
    // pass 0 只画面，pass 1 只画线/点（与主渲染同序，避开共面互抢）
    void submit_for_pick(mvw::u32 b, const GeomSet& g, int face_lod, int edge_lod, int pass);
    void rebuild_slice();          // 按当前轴向与位置重建切片几何（需 GL 上下文当前）
    void rebuild_slice_any();      // 任意方向：平面与每个六面体单元求交
    // 靠块内单元拓扑切（弯曲结构 / 非结构网格的唯一通路）：逐单元求截面多边形
    void rebuild_slice_topo(bool any_plane);
    // 切片辅助几何：单元棱 + 选中单元高亮。三条切片路径共用同一套截面表。
    void rebuild_slice_aux_geometry();
    // 把切片的某个三角形反查成全局单元号，查不到返回 0xFFFFFFFF
    mvw::u32 slice_cell_of_tri(mvw::u32 prim) const;
    void build_poles();            // 扫一遍边索引，找出短边端点，做成极性点几何
    void print_memory_report() const;   // 按项拆开统计包内内存（需求 §四）
    // 面拓扑：给定记录下标，取出头与三张表（指向映射区，不拷贝）
    bool face_topology(mvw::u32 rec, const mvw::TopoAux** th,
                       const mvw::u16** face_edge, const mvw::u16** edge_node,
                       const mvw::u16** edge_face) const;
    void print_topology_report() const;  // 加载时打一行拓扑统计，证明表可用
    // 选择联动：选中的面用拓扑表把它的边取出来画线，选中边则标出两端点。
    // 没有这张表就只能画整块包围盒，看不出选的是哪个面。
    void rebuild_link_geometry();
    // 找某个单元的节点坐标（全局），返回节点数；0 表示查不到。
    // 覆盖显式拓扑（format 0）与结构化索引空间（format 1）。
    mvw::u32 cell_node_positions(mvw::u32 cell, std::vector<double>& xyz) const;
    // 三个属性各自沿 parent 找最近的覆盖；没有覆盖时 face_mode=-1、*_on=false
    EntityStyle effective_entity_style(mvw::u32 ent) const;
    // 渲一遍 ID 缓冲（与拾取共用）。调用方随后用 end / read_region 收尾。
    // px/py 非负时先做射线-块筛选：只画光标射线能穿过的块。
    // 1 亿三角形全画一遍要 22 ms，射线通常只穿过 2~4 块，能降到 1~2 ms。
    bool begin_id_pass(int px = -1, int py = -1);
    void rebuild_normals();        // 按当前相机距离重建法向量线段（长度屏幕恒定）
    // 数模的 CPU 射线拾取（ID 缓冲的 block 字段装不下 CAD 序号）
    bool pick_cad(const double eye[3], const double dir[3], PickResult* out) const;

    mvw::RenderDevice    dev_;
    mvw::PackReader      pack_;
    mvw::BlockScheduler  sched_;

    // 每块一套几何。面按 BC 分组：非结构网格一个块可能有好几个 patch，
    // 每个 patch 一条面记录，实体树里才能按边界条件分显隐。
    struct FaceGroup {
        mvw::u32 ent;                 // 这组面挂的实体（BC）
        mvw::GeometryHandle h[3];     // lod 0/1/2
        mvw::u32 rec[3];              // 对应的包内记录下标（变量重烘要用）
        FaceGroup() : ent(0xFFFFFFFFu) {
            rec[0] = rec[1] = rec[2] = 0xFFFFFFFFu;
        }
    };
    struct GeomSet {
        std::vector<FaceGroup> faces;
        mvw::GeometryHandle edge[5];
        mvw::GeometryHandle point;
        mvw::u32 ent_face;   // 只有一组时用它（兼容旧包）
        mvw::u32 ent_edge;
        mvw::u32 ent_point;
    };
    // 找（或新建）某实体对应的面组
    FaceGroup* face_group(GeomSet& g, mvw::u32 ent);
    // 该块的 face lod 级有没有几何
    bool face_lod_available(mvw::u32 b, int lod) const;
    std::vector<GeomSet>  geoms_;         // 下标 = 块号
    // 数模层的几何与实体。数模不进包，运行时从 STL 读。
    // CPU 副本只给射线拾取用：ID 缓冲的 block 字段被网格块号和切片占满了，
    // 再塞 CAD 序号会撞车；数模面数不多，几千个三角形直接暴力求交就够。
    struct CadGeom {
        mvw::u32 ent;                    // 挂的实体 id
        mvw::GeometryHandle face;        // 三角面
        mvw::GeometryHandle line;        // 边界线（只出现一次的边）
        mvw::GeometryHandle point;       // 去重后的顶点
        std::vector<mvw::f32> cpu_verts; // 世界坐标 xyz
        std::vector<mvw::u32> cpu_tris;
        CadGeom() : ent(0xFFFFFFFFu) {}
    };
    std::vector<CadGeom>            cad_geom_;
    std::vector<mvw::EntityRecord>  cad_entities_;
    struct CadLink {
        mvw::u32 cad_ent;
        std::vector<mvw::u32> blocks;      // 按贴近三角形数降序
        std::vector<mvw::u32> mesh_ents;   // 这些块对应的网格面实体
        std::vector<mvw::u32> counts;      // 每个块的贴近三角形数
    };
    std::vector<CadLink>  cad_links_;
    std::vector<mvw::u32> cad_highlight_blocks_;
    std::vector<float>    block_radius_;  // 块的包围球半径，线抽稀要用
    std::vector<int>      quads_;         // 每块的边界四边形数（估网格密度）
    std::vector<mvw::u32> block_entity_;  // 块 -> 实体 id
    std::vector<mvw::u8>  entity_visible_;
    // 按实体 ID 的显示属性覆盖（颜色 / 透明度 / 面模式）。加载新包成功时清空，
    // 避免旧包的 ID 串到新包上。
    std::map<mvw::u32, EntityStyle> entity_styles_;
    std::vector<mvw::BBox3d> block_box_;  // 块包围盒（拾取用）
    // v5：每块的 quad->cell 表（直接指向 mmap，不拷贝）
    std::vector<const mvw::u32*> block_quad_cell_;
    std::vector<mvw::u32>        block_quad_cell_count_;
    // v10：每块的单元拓扑记录下标（kGeomCellTopo），0xFFFFFFFF 表示没有
    std::vector<mvw::u32>        block_topo_rec_;
    bool edge_geom_missing_;              // 包里没有边记录时退化
    // 面是否做背面剔除。默认关：CFD 边界面的绕序来自求解器与 CGNS 文件，
    // 不保证统一朝外（实测 OpenFOAM 导出的整块外壳朝内，CGNS 混合块有 4% 反绕）。
    // 开着剔除时，视角一转就整块消失，这正是“翻转后对象不显示”的直接原因。
    bool cull_faces_;

    // 块边界框（一个几何装所有块，按块用统一 buffer 不现实，逐块一份）
    std::vector<mvw::GeometryHandle> block_box_geom_;
    // 屏幕坐标系三轴
    mvw::GeometryHandle axis_geom_[3];

    DisplayOptions opt_;
    bool show_edges_;
    bool show_points_;

    // 相机（轨道式，绕 pivot 旋转，pivot 可任意定位）
    float yaw_;
    float pitch_;
    float dist_;
    float target_[3];
    QPoint last_pos_;
    QPoint press_pos_;
    QPoint box_cur_;
    bool   dragging_;
    bool   box_selecting_;
    bool   box_visible_;
    bool   loaded_;
    bool   show_interior_;   // 内部面是否默认展开

    // 拾取
    PickResult hover_;
    // pick_at 在调 pick_block_edge 之前写入当前像素的几何命中深度（<0 = 没命中），
    // 用来判断块框棱是否被更近的几何挡住。
    double pick_geom_t_;
    QSet<unsigned> selected_;
    QString   hover_text_;

    bool   gl_ok_;
    QString last_error_;
    float  fps_;
    float  last_frame_ms_;
    mvw::SchedulerStats last_stats_;
    mvw::Picker picker_;
    std::vector<mvw::LodRequest> last_reqs_;   // 上一帧的调度结果，拾取按它走
    int    last_edge_lod_;
    float  znear_, zfar_;                      // 当前近远平面，深度反算用
    QTimer hover_timer_;                        // 悬停拾取节流
    QPoint hover_pending_;
    // 云图色标：场值范围在加载时扫一遍
    float  field_min_, field_max_;
    bool   field_valid_;
    // field_min_ == field_max_：常量场。色标只画单色条 + 单值文本，
    // 计算归一化值时用 1e-30 的 span 防除零，不再伪造上限。
    bool   field_constant_;
    QString field_name_;
    // 变量列表：包里每个标量一条，可按 cell/node 关联
    struct FieldInfo {
        QString name;
        mvw::u32 rec;
        mvw::u32 assoc;
        float lo, hi;
        bool  range_ok;
        // 非空 = 已经复制出一份可写数据（局部更新的镜像）；空 = 直接读 mmap。
        // 1 亿单元的场约 400 MB，所以只在第一次写时整条复制。
        std::vector<float> edit;
        FieldInfo() : rec(0xFFFFFFFFu), assoc(0), lo(0.0f), hi(1.0f), range_ok(false) {}
    };
    std::vector<FieldInfo> fields_;
    // 场值的唯一读入口：有编辑副本用副本，否则读只读映射。
    // 所有读场的地方（范围、拾取、切片、悬停、TBO 上传、重烘）都走它，
    // 否则会出现“云图变了、悬停数值没变”。
    const float* field_values(const FieldInfo& fi) const;
    // 节点场按单元写入用：取一个单元的全局节点号；返回个数，0 = 查不到。
    mvw::u32 cell_node_ids(mvw::u32 cell, std::vector<mvw::u32>& ids) const;
    int    active_field_;
    // ---- 场数据 TBO ----
    struct FieldTboSlot {
        mvw::Tbo tbo;
        bool ready;
        FieldTboSlot() : ready(false) {}
    };
    std::vector<FieldTboSlot> field_tbo_;   // 与 fields_ 对齐，按需创建
    mvw::Tbo cell_tri_tbo_;                 // 全表：三角形 → 单元
    mvw::Tbo node_map_tbo_;                 // 全表：顶点 → 节点
    mvw::Tbo dummy_tbo_;                    // 采样器占位，避免未绑定
    std::vector<mvw::u32> cell_tri_base_;   // 包内记录下标 → 三角形表起点
    std::vector<mvw::u32> cell_tri_count_;
    std::vector<mvw::u32> node_map_base_;   // 块号 → 顶点表起点
    std::vector<mvw::u32> node_map_count_;
    bool   cell_tbo_ok_;
    bool   node_tbo_ok_;
    bool   tbo_enabled_;                    // MVW_NO_TBO=1 时强制走顶点标量
    int    field_source_;                   // 0 顶点属性 / 1 单元场 / 2 节点场
    mvw::u64 field_tbo_bytes_;
    // 切片
    bool   slice_on_;
    int    slice_axis_;      // 0=x 1=y 2=z
    float  slice_pos_;       // 0..1
    mvw::GeometryHandle slice_geom_;
    // 切片上的单元棱（与切片共用顶点缓冲）
    mvw::GeometryHandle slice_edge_geom_;
    // 切片上“被选中的单元”单独一份几何，用高亮色盖在上面
    mvw::GeometryHandle slice_sel_geom_;
    // 切片截面表：每个三角形属于哪个单元、每个多边形的顶点范围与单元号
    std::vector<mvw::u32> slice_tri_cell_;
    std::vector<mvw::u32> slice_poly_begin_;
    std::vector<mvw::u32> slice_poly_count_;
    std::vector<mvw::u32> slice_poly_cell_;
    bool   slice_cell_edges_prev_;   // 上一次的单元棱开关，用来判断要不要重建
    mvw::BitSet        cell_sel_;      // 单元选择集（1 亿单元 = 12.5 MB）
    // 任意方向切片
    bool   slice_any_;
    float  plane_n_[3];
    float  plane_d_;
    // 切片的三维网格参数，拾取时靠它把面序号反推成单元号
    mvw::u32 slice_n1_, slice_n2_, slice_layer_;
    // 拾取时把 BC 编号编进块号字段（块号 * 16 + BC），供 BC 分组定位
    bool   pick_bc_encode_;
    // 极性点（需求 §一 13）：长度小于阈值的边的端点
    mvw::GeometryHandle pole_geom_;
    mvw::u32 pole_count_;
    mvw::GeometryHandle link_geom_;   // 选择联动：选中面的边 / 选中单元的棱
    mvw::GeometryHandle link_point_geom_;  // 选中单元的角点
    bool   link_dirty_;
    mvw::u32 link_cell_;              // 选中的表面单元号，0xFFFFFFFF 表示没选
    // 面法向量（需求 §一 19）：相机距离变了就重建，长度取下 dist 的比例
    mvw::GeometryHandle normal_geom_;
    float  normals_dist_;
    mvw::u32 normal_count_;
    double last_t_;
    mvw::BBox3d scene_box_;
};