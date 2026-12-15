#include "viewer_widget.h"

#include <QMouseEvent>
#include <QWheelEvent>
#include <QKeyEvent>
#include <QOpenGLContext>
#include <QPainter>
#include <QLinearGradient>
#include <QFont>
#include <QStringList>
#include <QFileInfo>
#include <QFile>

#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <limits>
#include <map>

#include "meshview/import_stl.h"

using namespace mvw;

// QOpenGLContext 的取址回调，必须是无捕获函数
static QOpenGLContext* g_ctx = 0;
static void* qt_proc_resolver(const char* name) {
    if (!g_ctx) return 0;
    return (void*)g_ctx->getProcAddress(name);
}

static const float kFovY = 50.0f;
static const float kTanHalf = 0.46630766f;   // tan(50/2)
// 拾取 ID 是 64 位（RG32UI 两个 u32）：低半字是 kind(2) + 图元号(30)，
// 高半字是块号(32)。块号字段不再受 12 位限制，所以「块号 × 8 + BC 组号」
// 这套编码可以一直开着，多大规模都不用退化成块级拾取。
static const mvw::u32 kPickGroupsPerBlock = 8;
static const mvw::u32 kPickSliceBlock = 0xFFFFFFFFu;   // 切片面的保留块号

// ---------------------------------------------------------------------------
DisplayOptions::DisplayOptions()
    : show_faces(true), show_edges(true), show_points(false), show_blocks(false),
      face_mode(kFaceSolidWire), point_shape(kPointDot), point_size(4.0f),
      face_alpha(1.0f), grad_face(kGradientOff), grad_edge(kGradientOff),
      show_axes(true), color_by_entity(false), colormap(false),
      slice_cell_edges(true), show_poles(false),
      show_normals(false), filter_on(false), filter_lo(0.0f), filter_hi(1.0f),
      pick_mask(kPickBlock | kPickFace | kPickEdge),
      line_dotted(false), line_dot_px(4) {}

PickResult::PickResult()
    : hit(false), kind(0), entity_id(0), block_id(0), prim(0), cell_id(0), face_nv(0),
      t(std::numeric_limits<double>::infinity()) {
    point[0] = point[1] = point[2] = 0.0;
}

EntityStyle::EntityStyle()
    : color_on(false), alpha_on(false), face_mode(-1) {
    rgb[0] = rgb[1] = rgb[2] = 1.0f;
    alpha = 1.0f;
}

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------
static void v3_sub(const double a[3], const double b[3], double o[3]) {
    o[0] = a[0] - b[0]; o[1] = a[1] - b[1]; o[2] = a[2] - b[2];
}
static double v3_dot(const double a[3], const double b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static void v3_cross(const double a[3], const double b[3], double o[3]) {
    o[0] = a[1] * b[2] - a[2] * b[1];
    o[1] = a[2] * b[0] - a[0] * b[2];
    o[2] = a[0] * b[1] - a[1] * b[0];
}
static void v3_norm(double a[3]) {
    const double l = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (l > 1e-12) { a[0] /= l; a[1] /= l; a[2] /= l; }
}

// 从包里的索引区取第 k 个索引。包里有 u16 与 u32 两种宽度，
// 一律按 u32 解释（老代码就是这么写的）会在 u16 包上读越界，
// 表现为加载阶段直接段错。
static inline u32 pack_index_at(const void* base, u32 itype, u64 k) {
    if (itype == kIndexU16) return (u32)((const u16*)base)[(size_t)k];
    return ((const u32*)base)[(size_t)k];
}

// 射线与轴对齐包围盒求交（slab 法）。命中返回 true，t0 为进入参数。
static bool ray_box(const double ro[3], const double rd[3],
                    const double mn[3], const double mx[3], double& t0) {
    double tmin = -std::numeric_limits<double>::infinity();
    double tmax =  std::numeric_limits<double>::infinity();
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(rd[i]) < 1e-18) {
            if (ro[i] < mn[i] || ro[i] > mx[i]) return false;
        } else {
            const double inv = 1.0 / rd[i];
            double t1 = (mn[i] - ro[i]) * inv;
            double t2 = (mx[i] - ro[i]) * inv;
            if (t1 > t2) { const double tmp = t1; t1 = t2; t2 = tmp; }
            if (t1 > tmin) tmin = t1;
            if (t2 < tmax) tmax = t2;
            if (tmin > tmax) return false;
        }
    }
    if (tmax < 0.0) return false;
    t0 = (tmin >= 0.0) ? tmin : tmax;
    return true;
}

// 同深度判定容差：相对距离的 2%
static bool same_depth(double a, double b) {
    const double s = std::fabs(a) > std::fabs(b) ? std::fabs(a) : std::fabs(b);
    return std::fabs(a - b) <= s * 0.02 + 1e-9;
}

// 块框拾取阈值（逻辑像素）：默认 3 px，MVW_BLOCK_PICK_PX 可覆盖
static float block_pick_px() {
    const char* s = std::getenv("MVW_BLOCK_PICK_PX");
    if (!s || !*s) return 3.0f;
    const double v = std::atof(s);
    return (v > 0.0) ? (float)v : 3.0f;
}

// 光标到线段的 2D 最近点参数，钳到 [0,1]
static float seg_nearest_t(float ax, float ay, float bx, float by,
                           float px, float py) {
    const float vx = bx - ax, vy = by - ay;
    const float d2 = vx * vx + vy * vy;
    if (d2 < 1e-12f) return 0.0f;
    float t = ((px - ax) * vx + (py - ay) * vy) / d2;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return t;
}

// 拾取优先级：块 > 线 > 面 > 点 > 单元 > 单元的边 > 单元的点（需求 §二 5）
static int pick_priority(int kind) {
    switch (kind) {
    case kPickBlock:     return 0;
    case kPickEdge:      return 1;
    case kPickFace:      return 2;
    case kPickPoint:     return 3;
    case kPickCell:      return 4;
    case kPickCellEdge:  return 5;
    case kPickCellPoint: return 6;
    default:             return 9;
    }
}

static const char* pick_kind_name(int kind) {
    switch (kind) {
    case kPickBlock:     return "网格块";
    case kPickEdge:      return "网格线";
    case kPickFace:      return "网格面";
    case kPickPoint:     return "网格点";
    case kPickCell:      return "单元";
    case kPickCellEdge:  return "单元的边";
    case kPickCellPoint: return "单元的点";
    default:             return "无";
    }
}

// 需求 §一 20：按实体自动配色，色相由 id 散列
static void entity_color(u32 id, float rgb[3]) {
    static const float kPalette[8][3] = {
        { 0.36f, 0.55f, 0.82f }, { 0.44f, 0.72f, 0.58f }, { 0.80f, 0.62f, 0.38f },
        { 0.72f, 0.46f, 0.62f }, { 0.45f, 0.68f, 0.78f }, { 0.78f, 0.72f, 0.42f },
        { 0.60f, 0.52f, 0.80f }, { 0.52f, 0.76f, 0.44f }
    };
    const unsigned k = (unsigned)(id % 8u);
    rgb[0] = kPalette[k][0];
    rgb[1] = kPalette[k][1];
    rgb[2] = kPalette[k][2];
}

// ---------------------------------------------------------------------------
ViewerWidget::ViewerWidget(QWidget* parent)
    : QOpenGLWidget(parent),
      edge_geom_missing_(false), cull_faces_(std::getenv("MVW_FACE_CULL") != 0),
      show_edges_(true), show_points_(false),
      yaw_(0.7f), pitch_(0.5f), dist_(1.6f),
      dragging_(false), box_selecting_(false), box_visible_(false), loaded_(false),
      show_interior_(false),
      gl_ok_(false), fps_(0.0f), last_frame_ms_(0.0f), last_edge_lod_(0),
      znear_(1e-4f), zfar_(1e6f),
      field_min_(0.0f), field_max_(1.0f), field_valid_(false), field_constant_(false),
      active_field_(-1),
      cell_tbo_ok_(false), node_tbo_ok_(false),
      tbo_enabled_(std::getenv("MVW_NO_TBO") == 0),
      field_source_(0), field_tbo_bytes_(0),
      slice_on_(false), slice_axis_(2), slice_pos_(0.5f),
      slice_any_(false), plane_d_(0.0f),
      slice_n1_(0), slice_n2_(0), slice_layer_(0), pole_count_(0),
      slice_cell_edges_prev_(true),
      link_dirty_(true), link_cell_(0xFFFFFFFFu),
      normals_dist_(-1.0f), normal_count_(0), last_t_(0.0) {
    target_[0] = target_[1] = target_[2] = 0.0f;
    pick_geom_t_ = -1.0;
    plane_n_[0] = 0.0f; plane_n_[1] = 0.0f; plane_n_[2] = 1.0f;
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);

    // 悬停拾取节流：一次 GPU 拾取要重渲一遍 ID 缓冲，鼠标快速移动时不能每个事件都做
    hover_timer_.setSingleShot(true);
    hover_timer_.setInterval(50);
    connect(&hover_timer_, &QTimer::timeout, this, [this]() {
        update_hover(hover_pending_.x(), hover_pending_.y());
    });
}

ViewerWidget::~ViewerWidget() {}

// ---------------------------------------------------------------------------
bool ViewerWidget::load_pack(const QString& path, QString* error) {
    const Status st = pack_.open(path.toUtf8().constData());
    if (st != kOk) {
        if (error) {
            // 版本不匹配是最常见的一种失败（旧包），得说人话，
            // 否则只显示一个 Unsupported 等于没说。
            if (st == kUnsupported)
                *error = QString::fromUtf8("%1\n\n这个包不是当前格式（v%2），用 preprocess 重新生成。")
                             .arg(path).arg((uint)kPackVersion);
            else
                *error = QString::fromUtf8("打开包失败: %1 (%2)")
                             .arg(path).arg(QString::fromLatin1(status_name(st)));
        }
        return false;
    }
    entity_visible_.assign(pack_.entity_count(), 1);
    // 换包后旧的实体 ID 可能指向完全不同的东西，按 ID 的显示属性一律作废
    entity_styles_.clear();
    // 内部面默认不显示。体网格的全部面一旦展开就是亿级图元，一开就糊成实心一团；
    // 默认看外形，需要时在实体树里勾上“interior”。
    // MVW_SHOW_INTERIOR=1 可让命令行截图/基准测试直接带上内部面。
    const bool show_inner = show_interior_ || std::getenv("MVW_SHOW_INTERIOR") != 0;
    for (u32 i = 0; i < pack_.entity_count(); ++i) {
        const EntityRecord* e = pack_.entity(i);
        if (e && std::strcmp(e->name, "interior") == 0)
            entity_visible_[(size_t)e->id] = show_inner ? 1 : 0;
    }
    loaded_ = true;
    selected_.clear();
    hover_ = PickResult();
    scan_field_range();
    print_memory_report();
    print_topology_report();
    // 包比 GL 上下文晚到时（命令行或菜单打开），这里自己把几何建起来
    if (gl_ok_) {
        makeCurrent();
        // 重载另一个包时，旧几何必须显式归还，否则段永远挂在池里
        release_all_geometry();
        build_scene();
        doneCurrent();
        update();
    }
    emit scene_loaded();
    link_dirty_ = true; emit selection_changed(0);
    return true;
}

void ViewerWidget::initializeGL() {
    g_ctx = context();
    const Status st = dev_.init(&qt_proc_resolver);
    if (st != kOk) {
        last_error_ = QString::fromUtf8("GL 初始化失败（需要 3.3 Core）");
        std::fprintf(stderr, "[cfdviewer] GL init failed: %s\n", status_name(st));
        return;
    }
    gl_ok_ = true;

    const Status ps = picker_.init(dev_.api());
    std::fprintf(stderr, "[cfdviewer] picker init: %s\n",
                 ps == kOk ? "ok" : picker_.last_error());

    build_axes();
    if (pack_.valid()) build_scene();
}

unsigned ViewerWidget::entity_count() const {
    return (unsigned)(pack_.entity_count() + cad_entities_.size());
}

const mvw::EntityRecord* ViewerWidget::entity(unsigned i) const {
    const unsigned np = (unsigned)pack_.entity_count();
    if (i < np) return pack_.entity(i);
    const size_t k = (size_t)i - np;
    if (k < cad_entities_.size()) return &cad_entities_[k];
    return 0;
}

void ViewerWidget::set_entity_visible(mvw::u32 id, bool on) {
    if (id < entity_visible_.size()) entity_visible_[(size_t)id] = on ? 1 : 0;
    update();
}

bool ViewerWidget::entity_visible(mvw::u32 id) const {
    if (id >= entity_visible_.size()) return true;
    return entity_visible_[(size_t)id] != 0;
}

// ---- 按实体 ID 的显示属性 -------------------------------------------------
// 设置只写“这一项的覆盖”，不动同一实体的其它属性；清除也只去掉一项。
// 三项都清空时把节点从表里删掉，查找路径上不留空壳。
static inline float clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

void ViewerWidget::set_entity_color(mvw::u32 id, bool on, float r, float g, float b) {
    if (id == 0xFFFFFFFFu) return;
    if (on) {
        EntityStyle& s = entity_styles_[id];
        s.color_on = true;
        s.rgb[0] = clamp01(r);
        s.rgb[1] = clamp01(g);
        s.rgb[2] = clamp01(b);
    } else {
        std::map<mvw::u32, EntityStyle>::iterator it = entity_styles_.find(id);
        if (it != entity_styles_.end()) {
            it->second.color_on = false;
            if (!it->second.alpha_on && it->second.face_mode < 0) entity_styles_.erase(it);
        }
    }
    update();
}

void ViewerWidget::set_entity_alpha(mvw::u32 id, bool on, float a) {
    if (id == 0xFFFFFFFFu) return;
    if (on) {
        EntityStyle& s = entity_styles_[id];
        s.alpha_on = true;
        s.alpha = clamp01(a);
    } else {
        std::map<mvw::u32, EntityStyle>::iterator it = entity_styles_.find(id);
        if (it != entity_styles_.end()) {
            it->second.alpha_on = false;
            if (!it->second.color_on && it->second.face_mode < 0) entity_styles_.erase(it);
        }
    }
    update();
}

void ViewerWidget::set_entity_face_mode(mvw::u32 id, int mode) {
    if (id == 0xFFFFFFFFu) return;
    if (mode < -1 || mode > kFaceSolidWire) return;
    if (mode >= 0) {
        EntityStyle& s = entity_styles_[id];
        s.face_mode = mode;
    } else {
        std::map<mvw::u32, EntityStyle>::iterator it = entity_styles_.find(id);
        if (it != entity_styles_.end()) {
            it->second.face_mode = -1;
            if (!it->second.color_on && !it->second.alpha_on) entity_styles_.erase(it);
        }
    }
    update();
}

void ViewerWidget::clear_entity_style(mvw::u32 id) {
    entity_styles_.erase(id);
    update();
}

void ViewerWidget::clear_all_entity_styles() {
    entity_styles_.clear();
    update();
}

EntityStyle ViewerWidget::entity_style(mvw::u32 id) const {
    std::map<mvw::u32, EntityStyle>::const_iterator it = entity_styles_.find(id);
    if (it == entity_styles_.end()) return EntityStyle();
    return it->second;
}

// 三个属性各自沿 parent 向上走，遇到第一个设了该属性的实体就停。
// 到根都没有覆盖的项保持 *_on=false / face_mode=-1，调用方回落到全局设置。
EntityStyle ViewerWidget::effective_entity_style(mvw::u32 ent) const {
    EntityStyle eff;
    if (entity_styles_.empty()) return eff;

    bool need_color = true, need_alpha = true, need_mode = true;
    mvw::u32 id = ent;
    // 实体树不应有环；这里仍限深，坏包不会把渲染卡死
    for (int depth = 0; depth < 4096; ++depth) {
        std::map<mvw::u32, EntityStyle>::const_iterator it = entity_styles_.find(id);
        if (it != entity_styles_.end()) {
            const EntityStyle& s = it->second;
            if (need_color && s.color_on) {
                eff.color_on = true;
                eff.rgb[0] = s.rgb[0]; eff.rgb[1] = s.rgb[1]; eff.rgb[2] = s.rgb[2];
                need_color = false;
            }
            if (need_alpha && s.alpha_on) {
                eff.alpha_on = true;
                eff.alpha = s.alpha;
                need_alpha = false;
            }
            if (need_mode && s.face_mode >= 0) {
                eff.face_mode = s.face_mode;
                need_mode = false;
            }
            if (!need_color && !need_alpha && !need_mode) break;
        }
        if (id == 0xFFFFFFFFu) break;
        const mvw::EntityRecord* e = (id < entity_count()) ? entity((unsigned)id) : 0;
        if (!e) break;
        const mvw::u32 p = e->parent;
        if (p == 0xFFFFFFFFu || p == id) break;
        id = p;
    }
    return eff;
}

// ---------------------------------------------------------------------------
// 显示预设（需求 §一 20）
// ---------------------------------------------------------------------------
// 纯文本 .mvpreset，逐行 key=value：
//   version=1
//   opt.<字段>=<值>                 DisplayOptions 的全部字段
//   field=<变量名>
//   cam.yaw / cam.pitch / cam.dist / cam.target=x,y,z
//   style.id=<id> color=r,g,b alpha=a mode=m
// 浮点用 9 位有效数字（float 精确往返位数），保证 save → load → dump
// 逐字节一致；输出顺序写死，style 行走 std::map 天然按 id 升序。
static QString preset_num(float v) {
    if (!(v == v)) return QStringLiteral("0");     // NaN 不落盘
    return QString::number((double)v, 'g', 9);
}

static QString preset_line(const char* key, const QString& val) {
    return QString::fromLatin1(key) + QLatin1Char('=') + val + QLatin1Char('\n');
}

// 唯一的文本生成入口：save_preset 落盘与 preset_dump 输出必须走同一条路，
// 否则两边格式一漂移，往返 diff 就永远对不上。
static QString preset_build_text(const DisplayOptions& o,
                                 const std::map<mvw::u32, EntityStyle>& styles,
                                 const QString& field,
                                 bool with_camera, float yaw, float pitch, float dist,
                                 const float target[3]) {
    QString s = preset_line("version", QStringLiteral("1"));
    s += preset_line("opt.show_faces",       o.show_faces ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.show_edges",       o.show_edges ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.show_points",      o.show_points ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.show_blocks",      o.show_blocks ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.face_mode",        QString::number(o.face_mode));
    s += preset_line("opt.point_shape",      QString::number(o.point_shape));
    s += preset_line("opt.point_size",       preset_num(o.point_size));
    s += preset_line("opt.face_alpha",       preset_num(o.face_alpha));
    s += preset_line("opt.grad_face",        QString::number(o.grad_face));
    s += preset_line("opt.grad_edge",        QString::number(o.grad_edge));
    s += preset_line("opt.show_axes",        o.show_axes ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.color_by_entity",  o.color_by_entity ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.colormap",         o.colormap ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.slice_cell_edges", o.slice_cell_edges ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.show_poles",       o.show_poles ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.show_normals",     o.show_normals ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.filter_on",        o.filter_on ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.filter_lo",        preset_num(o.filter_lo));
    s += preset_line("opt.filter_hi",        preset_num(o.filter_hi));
    s += preset_line("opt.pick_mask",        QString::number(o.pick_mask));
    s += preset_line("opt.line_dotted",      o.line_dotted ? QStringLiteral("1") : QStringLiteral("0"));
    s += preset_line("opt.line_dot_px",      QString::number(o.line_dot_px));
    s += preset_line("field", field);
    if (with_camera) {
        s += preset_line("cam.yaw",   preset_num(yaw));
        s += preset_line("cam.pitch", preset_num(pitch));
        s += preset_line("cam.dist",  preset_num(dist));
        s += preset_line("cam.target",
                         preset_num(target[0]) + QLatin1Char(',') +
                         preset_num(target[1]) + QLatin1Char(',') +
                         preset_num(target[2]));
    }
    for (std::map<mvw::u32, EntityStyle>::const_iterator it = styles.begin();
         it != styles.end(); ++it) {
        QString line = QStringLiteral("style.id=%1").arg((uint)it->first);
        const EntityStyle& st = it->second;
        if (st.color_on) {
            line += QStringLiteral(" color=%1,%2,%3")
                        .arg(preset_num(st.rgb[0]), preset_num(st.rgb[1]),
                             preset_num(st.rgb[2]));
        }
        if (st.alpha_on) line += QStringLiteral(" alpha=") + preset_num(st.alpha);
        if (st.face_mode >= 0) line += QStringLiteral(" mode=") + QString::number(st.face_mode);
        s += line + QLatin1Char('\n');
    }
    return s;
}

static bool preset_parse_bool(const QString& v, bool* out) {
    const QString t = v.trimmed().toLower();
    if (t == QStringLiteral("1") || t == QStringLiteral("true") ||
        t == QStringLiteral("on") || t == QStringLiteral("yes")) {
        *out = true;
        return true;
    }
    if (t == QStringLiteral("0") || t == QStringLiteral("false") ||
        t == QStringLiteral("off") || t == QStringLiteral("no")) {
        *out = false;
        return true;
    }
    return false;
}

static bool preset_parse_int(const QString& v, int* out) {
    bool ok = false;
    const int x = v.trimmed().toInt(&ok);
    if (!ok) return false;
    *out = x;
    return true;
}

static bool preset_parse_float(const QString& v, float* out) {
    bool ok = false;
    const float x = v.trimmed().toFloat(&ok);
    if (!ok) return false;
    *out = x;
    return true;
}

// 单个 opt.* 键的赋值。返回 false 表示键名不认识或值非法，
// 由调用方累计到 err 后继续解析下一行。
static bool preset_apply_opt(DisplayOptions& o, const QString& key, const QString& val) {
    bool b = false;
    int i = 0;
    float f = 0.0f;
    if (key == QStringLiteral("show_faces")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_faces = b;
    } else if (key == QStringLiteral("show_edges")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_edges = b;
    } else if (key == QStringLiteral("show_points")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_points = b;
    } else if (key == QStringLiteral("show_blocks")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_blocks = b;
    } else if (key == QStringLiteral("face_mode")) {
        if (!preset_parse_int(val, &i) || i < 0 || i > kFaceSolidWire) return false;
        o.face_mode = i;
    } else if (key == QStringLiteral("point_shape")) {
        if (!preset_parse_int(val, &i) || i < 0 || i > kPointDiamond) return false;
        o.point_shape = i;
    } else if (key == QStringLiteral("point_size")) {
        if (!preset_parse_float(val, &f) || !(f > 0.0f) || f > 512.0f) return false;
        o.point_size = f;
    } else if (key == QStringLiteral("face_alpha")) {
        if (!preset_parse_float(val, &f)) return false;
        o.face_alpha = clamp01(f);
    } else if (key == QStringLiteral("grad_face")) {
        if (!preset_parse_int(val, &i) || i < 0 || i > kGradientZ) return false;
        o.grad_face = i;
    } else if (key == QStringLiteral("grad_edge")) {
        if (!preset_parse_int(val, &i) || i < 0 || i > kGradientZ) return false;
        o.grad_edge = i;
    } else if (key == QStringLiteral("show_axes")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_axes = b;
    } else if (key == QStringLiteral("color_by_entity")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.color_by_entity = b;
    } else if (key == QStringLiteral("colormap")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.colormap = b;
    } else if (key == QStringLiteral("slice_cell_edges")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.slice_cell_edges = b;
    } else if (key == QStringLiteral("show_poles")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_poles = b;
    } else if (key == QStringLiteral("show_normals")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.show_normals = b;
    } else if (key == QStringLiteral("filter_on")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.filter_on = b;
    } else if (key == QStringLiteral("filter_lo")) {
        if (!preset_parse_float(val, &f)) return false;
        o.filter_lo = clamp01(f);
    } else if (key == QStringLiteral("filter_hi")) {
        if (!preset_parse_float(val, &f)) return false;
        o.filter_hi = clamp01(f);
    } else if (key == QStringLiteral("pick_mask")) {
        if (!preset_parse_int(val, &i) || i < 0) return false;
        o.pick_mask = i;
    } else if (key == QStringLiteral("line_dotted")) {
        if (!preset_parse_bool(val, &b)) return false;
        o.line_dotted = b;
    } else if (key == QStringLiteral("line_dot_px")) {
        if (!preset_parse_int(val, &i)) return false;
        if (i < 2) i = 2;
        if (i > 64) i = 64;
        o.line_dot_px = i;
    } else {
        return false;
    }
    return true;
}

bool ViewerWidget::save_preset(const QString& path, bool with_camera, QString* err) const {
    const QString text = preset_dump(with_camera);
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (err) {
            *err = QString::fromUtf8("无法写入预设: %1 (%2)")
                       .arg(path, f.errorString());
        }
        std::fprintf(stderr, "[preset] save skip: 打不开 %s（%s）\n",
                     path.toUtf8().constData(), f.errorString().toUtf8().constData());
        return false;
    }
    const QByteArray bytes = text.toUtf8();
    const qint64 n = f.write(bytes);
    f.close();
    if (n != (qint64)bytes.size()) {
        if (err) *err = QString::fromUtf8("写预设不完整: %1").arg(path);
        std::fprintf(stderr, "[preset] save skip: 写入不完整 %s\n",
                     path.toUtf8().constData());
        return false;
    }
    std::fprintf(stderr, "[preset] save %s (%d 字节%s)\n",
                 path.toUtf8().constData(), (int)bytes.size(),
                 with_camera ? "，含相机" : "");
    return true;
}

QString ViewerWidget::preset_dump(bool with_camera) const {
    return preset_build_text(opt_, entity_styles_, field_name_, with_camera,
                             yaw_, pitch_, dist_, target_);
}

bool ViewerWidget::load_preset(const QString& path, QString* err) {
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        const QString why = QString::fromUtf8("无法打开预设: %1 (%2)")
                                .arg(path, f.errorString());
        if (err) *err = why;
        std::fprintf(stderr, "[preset] load skip: %s\n", why.toUtf8().constData());
        return false;
    }
    QByteArray raw = f.readAll();
    f.close();
    if (raw.startsWith("\xEF\xBB\xBF")) raw.remove(0, 3);   // 记事本写的 UTF-8 BOM

    // 从默认值起解析：预设里缺项时行为可预测，不会把上一份状态混进来。
    DisplayOptions o = DisplayOptions();
    std::map<mvw::u32, EntityStyle> styles;
    QString fieldName;
    bool haveYaw = false, havePitch = false, haveDist = false, haveTarget = false;
    float camYaw = 0.0f, camPitch = 0.0f, camDist = 0.0f;
    float camTarget[3] = { 0.0f, 0.0f, 0.0f };
    QStringList problems;
    int known = 0;

    const QList<QByteArray> lines = raw.split('\n');
    for (int ln = 0; ln < lines.size(); ++ln) {
        const QString line = QString::fromUtf8(lines[ln]).trimmed();
        if (line.isEmpty() || line.startsWith(QLatin1Char('#'))) continue;
        const int eq = line.indexOf(QLatin1Char('='));
        if (eq <= 0) {
            problems << QString::fromUtf8("第 %1 行不是 key=value: %2").arg(ln + 1).arg(line);
            continue;
        }
        const QString key = line.left(eq).trimmed();
        const QString val = line.mid(eq + 1).trimmed();

        if (key == QStringLiteral("version")) {
            int v = 0;
            if (!preset_parse_int(val, &v)) {
                problems << QString::fromUtf8("第 %1 行版本号非法: %2").arg(ln + 1).arg(line);
            } else if (v != 1) {
                // 版本不认识也继续：认识多少项就恢复多少项
                problems << QString::fromUtf8("第 %1 行版本=%2（本程序只认 version=1），"
                                              "按已知字段尽量恢复").arg(ln + 1).arg(v);
            } else {
                ++known;
            }
            continue;
        }
        if (key.startsWith(QStringLiteral("opt."))) {
            if (preset_apply_opt(o, key.mid(4), val)) ++known;
            else problems << QString::fromUtf8("第 %1 行字段非法，已跳过: %2")
                                 .arg(ln + 1).arg(line);
            continue;
        }
        if (key == QStringLiteral("field")) {
            fieldName = val;
            ++known;
            continue;
        }
        if (key == QStringLiteral("cam.yaw")) {
            if (preset_parse_float(val, &camYaw)) haveYaw = true;
            else problems << QString::fromUtf8("第 %1 行相机偏航角非法: %2").arg(ln + 1).arg(line);
            continue;
        }
        if (key == QStringLiteral("cam.pitch")) {
            if (preset_parse_float(val, &camPitch)) havePitch = true;
            else problems << QString::fromUtf8("第 %1 行相机俯仰角非法: %2").arg(ln + 1).arg(line);
            continue;
        }
        if (key == QStringLiteral("cam.dist")) {
            if (preset_parse_float(val, &camDist) && camDist > 0.0f) haveDist = true;
            else problems << QString::fromUtf8("第 %1 行相机距离非法: %2").arg(ln + 1).arg(line);
            continue;
        }
        if (key == QStringLiteral("cam.target")) {
            const QStringList xyz = val.split(QLatin1Char(','));
            float t[3];
            bool ok = (xyz.size() == 3);
            for (int k = 0; ok && k < 3; ++k) ok = preset_parse_float(xyz[k], &t[k]);
            if (ok) {
                for (int k = 0; k < 3; ++k) camTarget[k] = t[k];
                haveTarget = true;
            } else {
                problems << QString::fromUtf8("第 %1 行相机原点非法: %2").arg(ln + 1).arg(line);
            }
            continue;
        }
        if (key == QStringLiteral("style.id")) {
            // 值形如 "5 color=1,0,0 alpha=0.35 mode=3"
            const QStringList toks = val.split(QLatin1Char(' '), QString::SkipEmptyParts);
            bool okId = false;
            const uint id = toks.isEmpty() ? 0u : toks[0].toUInt(&okId);
            if (toks.isEmpty() || !okId) {
                problems << QString::fromUtf8("第 %1 行实体 id 非法: %2").arg(ln + 1).arg(line);
                continue;
            }
            EntityStyle st;      // 默认三项都不覆盖
            bool bad = false;
            for (int t = 1; t < toks.size() && !bad; ++t) {
                const int e2 = toks[t].indexOf(QLatin1Char('='));
                if (e2 <= 0) { bad = true; break; }
                const QString k = toks[t].left(e2);
                const QString v = toks[t].mid(e2 + 1);
                if (k == QStringLiteral("color")) {
                    const QStringList rgb = v.split(QLatin1Char(','));
                    float c[3];
                    bool cok = (rgb.size() == 3);
                    for (int q = 0; cok && q < 3; ++q) cok = preset_parse_float(rgb[q], &c[q]);
                    if (!cok) { bad = true; break; }
                    st.color_on = true;
                    st.rgb[0] = clamp01(c[0]);
                    st.rgb[1] = clamp01(c[1]);
                    st.rgb[2] = clamp01(c[2]);
                } else if (k == QStringLiteral("alpha")) {
                    float a = 0.0f;
                    if (!preset_parse_float(v, &a)) { bad = true; break; }
                    st.alpha_on = true;
                    st.alpha = clamp01(a);
                } else if (k == QStringLiteral("mode")) {
                    int m = -1;
                    const QString mt = v.trimmed().toLower();
                    if (mt == QStringLiteral("lit"))        m = kFaceLit;
                    else if (mt == QStringLiteral("flat"))  m = kFaceFlat;
                    else if (mt == QStringLiteral("wire"))  m = kFaceWire;
                    else if (mt == QStringLiteral("solid")) m = kFaceSolidWire;
                    else if (!preset_parse_int(v, &m) || m < 0 || m > kFaceSolidWire) m = -1;
                    if (m < 0) { bad = true; break; }
                    st.face_mode = m;
                } else {
                    bad = true;
                    break;
                }
            }
            if (bad) {
                problems << QString::fromUtf8("第 %1 行实体样式非法，已跳过: %2")
                                .arg(ln + 1).arg(line);
                continue;
            }
            styles[(mvw::u32)id] = st;
            ++known;
            continue;
        }
        problems << QString::fromUtf8("第 %1 行未知键，已跳过: %2").arg(ln + 1).arg(line);
    }

    // 相机四项要么齐全、要么不动：半套相机参数比不恢复更让人困惑
    bool apply_camera = haveYaw && havePitch && haveDist && haveTarget;
    if ((haveYaw || havePitch || haveDist || haveTarget) && !apply_camera) {
        problems << QString::fromUtf8("相机参数不完整（需要 yaw/pitch/dist/target 四项），保持当前视角");
    }

    // 变量按名字找：先精确、再子串（与 --field 同一规则）
    int fieldIdx = -1;
    if (!fieldName.isEmpty() && !fields_.empty()) {
        for (size_t i = 0; i < fields_.size(); ++i) {
            if (fields_[i].name == fieldName) { fieldIdx = (int)i; break; }
        }
        if (fieldIdx < 0) {
            for (size_t i = 0; i < fields_.size(); ++i) {
                if (fields_[i].name.contains(fieldName)) { fieldIdx = (int)i; break; }
            }
        }
        if (fieldIdx < 0) {
            problems << QString::fromUtf8("变量 \"%1\" 不在当前包里，保持当前变量").arg(fieldName);
        }
    }

    opt_ = o;
    show_edges_ = opt_.show_edges;
    show_points_ = opt_.show_points;
    entity_styles_ = styles;
    slice_cell_edges_prev_ = opt_.slice_cell_edges;
    if (apply_camera) {
        yaw_ = camYaw;
        pitch_ = camPitch;
        dist_ = camDist;
        target_[0] = camTarget[0];
        target_[1] = camTarget[1];
        target_[2] = camTarget[2];
        emit pivot_changed(target_[0], target_[1], target_[2]);
    }

    // 变量元数据是纯 CPU 状态，先落定；GL 相关的采样源/切片重建放到下一个块。
    if (fieldIdx >= 0) {
        ensure_field_range((size_t)fieldIdx);
        active_field_ = fieldIdx;
        field_name_ = fields_[(size_t)fieldIdx].name;
        field_min_ = fields_[(size_t)fieldIdx].lo;
        field_max_ = fields_[(size_t)fieldIdx].hi;
        field_constant_ = !(field_max_ > field_min_);
        field_valid_ = true;
        std::fprintf(stderr, "[field] 预设切到 %s（%s）范围 %.4g .. %.4g\n",
                     field_name_.toUtf8().constData(),
                     fields_[(size_t)fieldIdx].assoc == kAssocCell ? "单元" : "节点",
                     (double)field_min_, (double)field_max_);
    }

    // GL 相关部分统一在一个上下文里做：切片几何、场采样源、法向量
    if (gl_ok_ && pack_.valid()) {
        makeCurrent();
        choose_field_source();
        if (fieldIdx >= 0 && field_source_ == 0) apply_field_to_vertices();
        rebuild_slice();
        if (opt_.show_normals) rebuild_normals();
        doneCurrent();
    }

    for (int i = 0; i < problems.size(); ++i)
        std::fprintf(stderr, "[preset] load warn: %s\n", problems[i].toUtf8().constData());
    std::fprintf(stderr, "[preset] load %s: %d 项生效，%d 条跳过\n",
                 path.toUtf8().constData(), known, problems.size());
    if (err) *err = problems.join(QStringLiteral("\n"));
    update();
    return true;
}

void ViewerWidget::set_show_interior(bool on) {
    show_interior_ = on;
    // 包可能还没加载，也可能已经加载：两边都要覆盖到。
    // 没加载时只记标志，load_pack 会拿它初始化可见性。
    if (pack_.valid()) {
        for (u32 i = 0; i < pack_.entity_count(); ++i) {
            const EntityRecord* e = pack_.entity(i);
            if (e && std::strcmp(e->name, "interior") == 0)
                entity_visible_[(size_t)e->id] = on ? 1 : 0;
        }
    }
    update();
}

void ViewerWidget::set_options(const DisplayOptions& o) {
    opt_ = o;
    show_edges_ = o.show_edges;
    show_points_ = o.show_points;
    // 切片单元棱是切片几何的一部分，开关变化要在当前上下文里重建一次
    const bool edges_changed = (o.slice_cell_edges != slice_cell_edges_prev_);
    slice_cell_edges_prev_ = o.slice_cell_edges;
    if (gl_ok_ && slice_on_ && edges_changed) {
        makeCurrent();
        rebuild_slice_aux_geometry();
        doneCurrent();
    }
    update();
}

void ViewerWidget::set_show_edges(bool on)  { opt_.show_edges = on; update(); }
void ViewerWidget::set_show_points(bool on) { opt_.show_points = on; update(); }
void ViewerWidget::set_show_faces(bool on)  { opt_.show_faces = on; update(); }
void ViewerWidget::set_show_blocks(bool on) { opt_.show_blocks = on; update(); }
void ViewerWidget::set_pick_mask(int mask)  { opt_.pick_mask = mask; }

// ---------------------------------------------------------------------------
// 场景构建
// ---------------------------------------------------------------------------
void ViewerWidget::build_axes() {
    // 三个 2 顶点的单位轴向线，绘制时用 origin/extent 定长。
    // 顶点格式固定 8 字节（u16 x3 位置 + u16 法线占位），所以每个顶点写 4 个 u16。
    const u16 verts[6][4] = {
        { 0, 0, 0, 0 }, { 65535, 0, 0, 0 },
        { 0, 0, 0, 0 }, { 0, 65535, 0, 0 },
        { 0, 0, 0, 0 }, { 0, 0, 65535, 0 }
    };
    const u32 idx[2] = { 0, 1 };
    for (int a = 0; a < 3; ++a) {
        GeometryHandle& h = axis_geom_[a];
        if (dev_.create_geometry(&verts[a * 2][0], 2 * 8,
                                 idx, 2 * sizeof(u32),
                                 GL_UNSIGNED_INT, h) != kOk) {
            std::fprintf(stderr, "[cfdviewer] 坐标轴几何创建失败\n");
            continue;
        }
        h.origin = Vec3f(0, 0, 0);
        h.extent = Vec3f(1, 1, 1);
    }
}

void ViewerWidget::build_block_boxes() {
    for (size_t i = 0; i < block_box_geom_.size(); ++i) dev_.destroy_geometry(block_box_geom_[i]);
    block_box_geom_.clear();
    block_box_geom_.resize(block_box_.size());
    for (size_t b = 0; b < block_box_.size(); ++b) build_one_block_box((u32)b);
}

// 单块的边界框几何。build_block_boxes 与 reload_block 共用这一份。
void ViewerWidget::build_one_block_box(u32 b) {
    if (b >= block_box_geom_.size()) return;
    GeometryHandle& h = block_box_geom_[b];
    dev_.destroy_geometry(h);

    const BBox3d& bb = block_box_[b];
    if (bb.empty()) return;

    static const int kEdges[12][2] = {
        {0,1},{1,3},{3,2},{2,0},
        {4,5},{5,7},{7,6},{6,4},
        {0,4},{1,5},{2,6},{3,7}
    };
    const Vec3d mn = bb.mn, mx = bb.mx;
    double ext[3] = { mx.x - mn.x, mx.y - mn.y, mx.z - mn.z };
    for (int k = 0; k < 3; ++k) if (ext[k] < 1e-9) ext[k] = 1e-9;

    u16 verts[8][4];
    for (int c = 0; c < 8; ++c) {
        const double px = (c & 1) ? mx.x : mn.x;
        const double py = (c & 2) ? mx.y : mn.y;
        const double pz = (c & 4) ? mx.z : mn.z;
        verts[c][0] = (u16)((px - mn.x) / ext[0] * 65535.0);
        verts[c][1] = (u16)((py - mn.y) / ext[1] * 65535.0);
        verts[c][2] = (u16)((pz - mn.z) / ext[2] * 65535.0);
        verts[c][3] = 0;
    }
    u32 idx[24];
    for (int e = 0; e < 12; ++e) {
        idx[e * 2 + 0] = (u32)kEdges[e][0];
        idx[e * 2 + 1] = (u32)kEdges[e][1];
    }
    if (dev_.create_geometry(verts, sizeof(verts), idx, sizeof(idx),
                             GL_UNSIGNED_INT, h) != kOk)
        return;
    h.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
    h.extent = Vec3f((f32)ext[0], (f32)ext[1], (f32)ext[2]);
}

ViewerWidget::FaceGroup* ViewerWidget::face_group(GeomSet& g, u32 ent) {
    for (size_t i = 0; i < g.faces.size(); ++i)
        if (g.faces[i].ent == ent) return &g.faces[i];
    FaceGroup fg;
    fg.ent = ent;
    g.faces.push_back(fg);
    return &g.faces.back();
}

bool ViewerWidget::face_lod_available(u32 b, int lod) const {
    if (b >= geoms_.size()) return false;
    const GeomSet& g = geoms_[b];
    for (size_t i = 0; i < g.faces.size(); ++i)
        if (g.faces[i].h[lod].vao) return true;
    return false;
}

bool ViewerWidget::build_scene() {
    if (!pack_.valid()) return false;

    const u32 nb = pack_.header().max_block_id ? pack_.header().max_block_id : 1;
    block_box_.assign(nb, BBox3d());
    // 注意：块记录是 (kind, lod) 多条，不能拿记录下标当块号。
    // 这里按 r->id 归位，优先用面 L0 的 bbox（单元范围），缺失时用任意一条兜底。
    std::vector<char> box_filled(nb, 0);
    for (u32 pass = 0; pass < 2; ++pass) {
        for (u32 i = 0; i < pack_.block_count(); ++i) {
            const BlockRecord* r = pack_.block(i);
            if (!r || r->id >= nb) continue;
            if (box_filled[r->id]) continue;
            if (pass == 0 && !(r->kind == kGeomFace && r->lod == 0)) continue;
            BBox3d b;
            b.expand(Vec3d(r->bbox[0], r->bbox[1], r->bbox[2]));
            b.expand(Vec3d(r->bbox[3], r->bbox[4], r->bbox[5]));
            if (b.empty()) continue;
            block_box_[r->id] = b;
            box_filled[r->id] = 1;
        }
    }

    // 块包围盒优先用实体表兜底（有些包的块记录 bbox 为空）
    for (u32 i = 0; i < pack_.entity_count(); ++i) {
        const EntityRecord* e = pack_.entity(i);
        if (!e || e->type != kEntityBlock) continue;
        if (e->id < nb && block_box_[e->id].empty()) {
            BBox3d b;
            b.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
            b.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
            if (!b.empty()) block_box_[e->id] = b;
        }
    }

    std::vector<BBox3d> boxes;
    boxes.reserve(nb);
    for (u32 i = 0; i < nb; ++i) boxes.push_back(block_box_[i]);

    sched_.set_blocks(boxes);

    scene_box_.reset();
    for (size_t i = 0; i < boxes.size(); ++i) scene_box_.expand(boxes[i]);
    for (u32 i = 0; i < pack_.entity_count(); ++i) {
        const EntityRecord* e = pack_.entity(i);
        if (!e) continue;
        BBox3d b;
        b.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
        b.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
        scene_box_.expand(b);
    }
    if (!scene_box_.empty()) {
        const Vec3d c = scene_box_.center();
        target_[0] = (float)c.x;
        target_[1] = (float)c.y;
        target_[2] = (float)c.z;
        dist_ = (float)(scene_box_.radius() * 3.2);
        if (dist_ < 1e-3f) dist_ = 1.0f;
    }

    geoms_.clear();
    geoms_.resize(nb);
    for (u32 i = 0; i < nb; ++i) {
        geoms_[i].ent_face = 0xFFFFFFFFu;
        geoms_[i].ent_edge = 0xFFFFFFFFu;
        geoms_[i].ent_point = 0xFFFFFFFFu;
    }
    block_radius_.assign(nb, 1.0f);
    quads_.assign(nb, 0);
    block_entity_.assign(nb, 0);
    block_quad_cell_.assign(nb, (const u32*)0);
    block_quad_cell_count_.assign(nb, 0);
    block_topo_rec_.assign(nb, 0xFFFFFFFFu);
    for (u32 i = 0; i < nb; ++i) {
        if (i < boxes.size()) block_radius_[i] = (f32)boxes[i].radius();
        if (block_radius_[i] < 1e-6f) block_radius_[i] = 1e-6f;
    }
    u32 built = 0;
    edge_geom_missing_ = true;
    const u32 nrec = pack_.block_count();
    std::vector<GeometryHandle*> rec_handle((size_t)nrec, (GeometryHandle*)0);
    for (u32 i = 0; i < nrec; ++i) {
        const BlockRecord* r = pack_.block(i);
        if (!r || r->id >= nb) continue;
        const void* vb = pack_.block_vertex(i);
        const void* ib = pack_.block_index(i);
        if (!vb || r->vertex_bytes == 0) continue;
        // v10：单元拓扑记录不建 VAO，只登记下标给切片用
        if (r->kind == kGeomCellTopo && r->id < nb) block_topo_rec_[r->id] = i;
        const GLenum it = (r->index_type == kIndexU16) ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;

        GeometryHandle* dst = 0;
        if ((r->kind == kGeomFace || r->kind == kGeomFaceInner) && r->lod < 3) {
            FaceGroup* fg = face_group(geoms_[r->id], r->entity_id);
            dst = &fg->h[r->lod];
            fg->rec[r->lod] = i;
        }
        else if (r->kind == kGeomEdge && r->lod < 5)   dst = &geoms_[r->id].edge[r->lod];
        else if (r->kind == kGeomPoint)                dst = &geoms_[r->id].point;
        if (!dst) continue;

        if (r->ref_record != 0) {
            // 包里的边/点共享面的顶点缓冲，显存里也共享同一份 VBO
            const u32 srcIdx = r->ref_record - 1;
            if (srcIdx >= nrec || !rec_handle[srcIdx]) continue;
            if (dev_.create_geometry_shared(*rec_handle[srcIdx], ib, r->index_bytes, it, *dst) != kOk)
                continue;
            if (!ib) dst->index_count = (gl::GLuint)(r->vertex_bytes / 8);   // 点云：按顶点数画
        } else {
            if (dev_.create_geometry(vb, r->vertex_bytes, ib, r->index_bytes, it, *dst) != kOk)
                continue;
        }
        rec_handle[i] = dst;
        if (r->id < nb) {
            // 块实体：几何记录挂的是子实体（BC / edges / nodes），
            // 块的实体 id 就是它们的父节点。
            const EntityRecord* ce = (r->entity_id < pack_.entity_count())
                                     ? pack_.entity(r->entity_id) : 0;
            if (ce && ce->parent != kNoEntity) block_entity_[r->id] = ce->parent;
            else                               block_entity_[r->id] = r->entity_id;

            if (r->kind == kGeomFace) {
                if (geoms_[r->id].ent_face == 0xFFFFFFFFu)
                    geoms_[r->id].ent_face = r->entity_id;
            } else if (r->kind == kGeomFaceInner) {
                // 内部面在实体树里是独立节点，不占 face/edge/point 这三个槽位
            } else if (r->kind == kGeomEdge) {
                geoms_[r->id].ent_edge = r->entity_id;
            } else if (r->kind == kGeomPoint) {
                geoms_[r->id].ent_point = r->entity_id;
            }
        }
        // v7：面 L0 的附加区是拓扑表。头里带 nquad/nedge 与三张表的字节偏移，
        // quad->cell 也在里面（与 quad_cell_count_ 成对）。
        if (r->kind == kGeomFace && r->lod == 0 && r->id < nb) {
            u64 aux_bytes = 0;
            const void* aux = pack_.block_aux(i, &aux_bytes);
            if (aux && aux_bytes >= sizeof(TopoAux)) {
                const TopoAux* th = (const TopoAux*)aux;
                const u64 end = (u64)th->off_quad_cell + (u64)th->nquad * 4;
                if (th->nquad > 0 && end <= aux_bytes) {
                    block_quad_cell_[r->id] = (const u32*)((const u8*)aux + th->off_quad_cell);
                    block_quad_cell_count_[r->id] = th->nquad;
                }
            }
        }
        dst->origin = Vec3f((f32)r->origin[0], (f32)r->origin[1], (f32)r->origin[2]);
        dst->extent = Vec3f((f32)r->scale[0] * 65535.0f,
                            (f32)r->scale[1] * 65535.0f,
                            (f32)r->scale[2] * 65535.0f);
        // 边 L0 的索引是 GL_LINES 成对索引，线段数 = index_count / 2，
        // 正方形边界面上“一边多少格”约等于 sqrt(线段数)。
        if (r->kind == kGeomEdge) {
            edge_geom_missing_ = false;
            if (r->lod == 0) quads_[r->id] = (int)(dst->index_count / 2);
        }
        ++built;
    }

    build_block_boxes();
    if (slice_on_) rebuild_slice();   // 包晚到时切片要补建
    build_poles();                    // 极性点也在这里算一次
    // BC 编码：块号 × 8 + 面组号。64 位拾取里块号占满 32 位，不再需要
    // 「块数 / 面组数超了就把编码关掉」这种降级，恒开。
    pick_bc_encode_ = true;
    {
        // 诊断：哪些块没有边几何（会表现为画面上成片缺线）
        int no_edge = 0, no_face = 0;
        for (u32 i = 0; i < nb; ++i) {
            if (i < geoms_.size()) {
                if (geoms_[i].edge[0].vao == 0) ++no_edge;
                if (geoms_[i].faces.empty()) ++no_face;
            }
        }
        std::fprintf(stderr, "[cfdviewer] blocks_without_edge=%d without_face=%d\n",
                     no_edge, no_face);
    }
    std::fprintf(stderr, "[cfdviewer] records=%u geom_built=%u blocks=%u edge_geom=%s\n",
                 nrec, built, nb, edge_geom_missing_ ? "missing" : "ok");
    // 变量列表在 build_scene 之前就建好了。先建 TBO 表，能走 GPU 采样就不重烘顶点。
    build_field_tbos();
    if (active_field_ >= 0) {
        choose_field_source();
        if (field_source_ != 0) {
            std::fprintf(stderr, "[field] 采样源=TBO(%s)，切换变量不重烘顶点\n",
                         field_source_ == 1 ? "单元场" : "节点场");
        } else {
            apply_field_to_vertices();
        }
    }
    return built > 0;
}

// ---------------------------------------------------------------------------
// 增删几何：池化后删一个块只是把它的段归还，不再有 buffer 生命周期开销。
// 包是只读 mmap，所以删了随时能从同一份数据里重建。
// ---------------------------------------------------------------------------
bool ViewerWidget::drop_block(u32 b) {
    if (!gl_ok_ || b >= geoms_.size()) return false;
    makeCurrent();

    GeomSet& g = geoms_[b];
    for (size_t i = 0; i < g.faces.size(); ++i)
        for (int l = 0; l < 3; ++l) dev_.destroy_geometry(g.faces[i].h[l]);
    g.faces.clear();
    for (int l = 0; l < 5; ++l) dev_.destroy_geometry(g.edge[l]);
    dev_.destroy_geometry(g.point);
    if (b < block_box_geom_.size()) dev_.destroy_geometry(block_box_geom_[b]);

    g.ent_face = g.ent_edge = g.ent_point = 0xFFFFFFFFu;
    quads_[b] = 0;

    // 批量删完才扫一次，而不是每删一段扫一次
    const mvw::u32 reclaimed = dev_.pool_static().sweep();
    if (reclaimed) std::fprintf(stderr, "[pool] slab 回收 %u 块\n", reclaimed);

    doneCurrent();
    update();
    return true;
}

bool ViewerWidget::reload_block(u32 b) {
    if (!gl_ok_ || !pack_.valid() || b >= geoms_.size()) return false;
    makeCurrent();

    const u32 nrec = pack_.block_count();
    if (nrec == 0) { doneCurrent(); return false; }

    // 边的顶点借的是面 L0 的段，所以先建面再建边。
    // rec_handle 只在本块内解析，跨块的引用不认。
    std::vector<GeometryHandle*> rec_handle((size_t)nrec, (GeometryHandle*)0);
    GeomSet& g = geoms_[b];
    for (size_t i = 0; i < g.faces.size(); ++i)
        for (int l = 0; l < 3; ++l) dev_.destroy_geometry(g.faces[i].h[l]);
    g.faces.clear();
    for (int l = 0; l < 5; ++l) dev_.destroy_geometry(g.edge[l]);
    dev_.destroy_geometry(g.point);
    g.ent_face = g.ent_edge = g.ent_point = 0xFFFFFFFFu;
    quads_[b] = 0;

    // 两趟：面一趟，边与点一趟
    for (int pass = 0; pass < 2; ++pass) {
        for (u32 i = 0; i < nrec; ++i) {
            const BlockRecord* r = pack_.block(i);
            if (!r || r->id != b) continue;
            const bool is_face = (r->kind == kGeomFace || r->kind == kGeomFaceInner);
            if (pass == 0 && !is_face) continue;
            if (pass == 1 && is_face) continue;
            const void* vb = pack_.block_vertex(i);
            if (!vb || r->vertex_bytes == 0) continue;
            const void* ib = pack_.block_index(i);
            const gl::GLenum it = (r->index_type == kIndexU16)
                                  ? GL_UNSIGNED_SHORT : GL_UNSIGNED_INT;

            GeometryHandle* dst = 0;
            if (is_face && r->lod < 3) {
                FaceGroup* fg = face_group(g, r->entity_id);
                dst = &fg->h[r->lod];
                fg->rec[r->lod] = i;
            } else if (r->kind == kGeomEdge && r->lod < 5) {
                dst = &g.edge[r->lod];
            } else if (r->kind == kGeomPoint) {
                dst = &g.point;
            }
            if (!dst) continue;

            if (r->ref_record != 0) {
                const u32 srcIdx = r->ref_record - 1;
                if (srcIdx >= nrec || !rec_handle[srcIdx]) continue;
                if (dev_.create_geometry_shared(*rec_handle[srcIdx], ib, r->index_bytes,
                                                it, *dst) != kOk)
                    continue;
                if (!ib) dst->index_count = (gl::GLuint)(r->vertex_bytes / 8);
            } else {
                if (dev_.create_geometry(vb, r->vertex_bytes, ib, r->index_bytes,
                                         it, *dst) != kOk)
                    continue;
            }
            dst->origin = Vec3f((f32)r->origin[0], (f32)r->origin[1], (f32)r->origin[2]);
            dst->extent = Vec3f((f32)r->scale[0] * 65535.0f,
                                (f32)r->scale[1] * 65535.0f,
                                (f32)r->scale[2] * 65535.0f);
            rec_handle[i] = dst;

            if (is_face) {
                if (g.ent_face == 0xFFFFFFFFu) g.ent_face = r->entity_id;
            } else if (r->kind == kGeomEdge) {
                g.ent_edge = r->entity_id;
                if (r->lod == 0) quads_[b] = (int)(dst->index_count / 2);
            } else if (r->kind == kGeomPoint) {
                g.ent_point = r->entity_id;
            }
        }
    }

    // 块边界框：只补这一块，不惊动其他块
    build_one_block_box(b);

    // 重传回来的几何带的是打包时烘好的标量，不是当前变量，这里补一次。
    // 走 TBO 采样时着色器不看顶点标量，不需要重烘。
    if (active_field_ >= 0 && field_source_ == 0) apply_field_to_vertices();

    doneCurrent();
    update();
    return true;
}

void ViewerWidget::release_all_geometry() {
    if (!gl_ok_) return;
    release_field_tbos();
    for (size_t b = 0; b < geoms_.size(); ++b) {
        GeomSet& g = geoms_[b];
        for (size_t i = 0; i < g.faces.size(); ++i)
            for (int l = 0; l < 3; ++l) dev_.destroy_geometry(g.faces[i].h[l]);
        for (int l = 0; l < 5; ++l) dev_.destroy_geometry(g.edge[l]);
        dev_.destroy_geometry(g.point);
    }
    geoms_.clear();

    for (size_t i = 0; i < block_box_geom_.size(); ++i) dev_.destroy_geometry(block_box_geom_[i]);
    block_box_geom_.clear();
    for (int a = 0; a < 3; ++a) dev_.destroy_geometry(axis_geom_[a]);

    // 临时几何也一起清：VAO 先删，再让池把段表整体作废
    dev_.destroy_geometry(slice_geom_);
    dev_.destroy_geometry(slice_edge_geom_);
    dev_.destroy_geometry(slice_sel_geom_);
    dev_.destroy_geometry(link_geom_);
    dev_.destroy_geometry(link_point_geom_);
    dev_.destroy_geometry(normal_geom_);
    dev_.destroy_geometry(pole_geom_);
    dev_.pool_scratch().reset();
}

bool ViewerWidget::compact_pool() {
    if (!gl_ok_) return false;
    makeCurrent();
    const mvw::u64 before = dev_.pool_static().bytes_wasted();
    const mvw::Status st = dev_.compact_static();
    const mvw::u64 after = dev_.pool_static().bytes_wasted();
    doneCurrent();
    std::fprintf(stderr, "[compact] %s  wasted %.2fMB -> %.2fMB\n",
                 mvw::status_name(st),
                 (double)before / (1024.0 * 1024.0),
                 (double)after / (1024.0 * 1024.0));
    update();
    return st == mvw::kOk;
}

bool ViewerWidget::clear_cad() {
    if (cad_geom_.empty() && cad_entities_.empty()) return true;
    if (gl_ok_) {
        makeCurrent();
        for (size_t i = 0; i < cad_geom_.size(); ++i) {
            dev_.destroy_geometry(cad_geom_[i].face);
            dev_.destroy_geometry(cad_geom_[i].line);
            dev_.destroy_geometry(cad_geom_[i].point);
        }
        doneCurrent();
    }
    cad_geom_.clear();
    cad_entities_.clear();
    cad_links_.clear();
    cad_highlight_blocks_.clear();
    // 可见性表缩回包内实体数，前面的项保留原值
    if (entity_visible_.size() > pack_.entity_count())
        entity_visible_.resize(pack_.entity_count());
    selected_.clear();
    update();
    return true;
}

// 数模面入场景。一个 STL 文件挂成一个“数模面”实体，
// 三角面、边界线、顶点三套几何共用同一份顶点。
bool ViewerWidget::load_cad_stl(const QString& path, QString* error) {
    if (!gl_ok_) { if (error) *error = QString::fromUtf8("GL 未就绪"); return false; }

    mvw::StlMesh stl;
    const mvw::Status st = mvw::load_stl(path.toUtf8().constData(), stl);
    if (st != mvw::kOk) {
        if (error)
            *error = QString::fromUtf8("读 STL 失败: %1")
                         .arg(QString::fromLatin1(mvw::status_name(st)));
        return false;
    }
    if (stl.tris.empty() || stl.verts.empty()) {
        if (error) *error = QString::fromUtf8("STL 里没有三角形");
        return false;
    }

    // 焊点容差按包围盒对角线取，避免模型尺度差异把点焊没了或没焊上
    const mvw::Vec3d diagVec = stl.box.extent();
    const double diag = std::sqrt(diagVec.x * diagVec.x + diagVec.y * diagVec.y
                                  + diagVec.z * diagVec.z);
    mvw::stl_weld(stl, diag * 1e-6);

    makeCurrent();
    clear_cad();

    const u32 base = (u32)pack_.entity_count();
    const size_t nv = stl.verts.size() / 3;

    // 实体记录：挂到根下，名字用 solid 名或文件名
    mvw::EntityRecord rec;
    std::memset(&rec, 0, sizeof(rec));
    rec.id = base;
    rec.type = mvw::kEntityCadSurface;
    rec.parent = pack_.valid() ? pack_.header().root_entity : 0u;
    {
        QString nm = QString::fromUtf8(stl.solid_name);
        if (nm.trimmed().isEmpty())
            nm = QFileInfo(path).completeBaseName();
        if (nm.trimmed().isEmpty()) nm = QString::fromUtf8("数模面");
        const QByteArray nb = nm.toUtf8();
        std::strncpy(rec.name, nb.constData(), sizeof(rec.name) - 1);
    }
    rec.bbox[0] = stl.box.mn.x; rec.bbox[1] = stl.box.mn.y; rec.bbox[2] = stl.box.mn.z;
    rec.bbox[3] = stl.box.mx.x; rec.bbox[4] = stl.box.mx.y; rec.bbox[5] = stl.box.mx.z;
    cad_entities_.push_back(rec);

    // 量化到 u16：与网格几何同一套顶点格式（8 字节）
    const mvw::Vec3d mn = stl.box.mn;
    const mvw::Vec3d ex = stl.box.extent();
    double ext[3] = { ex.x, ex.y, ex.z };
    for (int k = 0; k < 3; ++k) if (ext[k] < 1e-9) ext[k] = 1e-9;

    std::vector<u16> verts;
    verts.reserve(nv * 4);
    for (size_t i = 0; i < nv; ++i) {
        const double px = stl.verts[i * 3 + 0];
        const double py = stl.verts[i * 3 + 1];
        const double pz = stl.verts[i * 3 + 2];
        verts.push_back((u16)((px - mn.x) / ext[0] * 65535.0 + 0.5));
        verts.push_back((u16)((py - mn.y) / ext[1] * 65535.0 + 0.5));
        verts.push_back((u16)((pz - mn.z) / ext[2] * 65535.0 + 0.5));
        verts.push_back(0);
    }

    CadGeom cg;
    cg.ent = base;
    cg.cpu_verts.assign(stl.verts.begin(), stl.verts.end());
    cg.cpu_tris.assign(stl.tris.begin(), stl.tris.end());
    const Vec3f org((f32)mn.x, (f32)mn.y, (f32)mn.z);
    const Vec3f extf((f32)ext[0], (f32)ext[1], (f32)ext[2]);

    // 面
    if (dev_.create_geometry(&verts[0], (u64)verts.size() * 2,
                             &stl.tris[0], (u64)stl.tris.size() * 4,
                             GL_UNSIGNED_INT, cg.face) == kOk) {
        cg.face.origin = org;
        cg.face.extent = extf;
    }

    // 边界线：只出现一次的边就是开放边界（STL 没有拓扑，只能这样取）
    {
        std::map<std::pair<u32, u32>, u32> ec;
        for (size_t i = 0; i + 2 < stl.tris.size(); i += 3) {
            const u32 a = stl.tris[i], b = stl.tris[i + 1], c = stl.tris[i + 2];
            const u32 e3[3][2] = { { a, b }, { b, c }, { c, a } };
            for (int k = 0; k < 3; ++k) {
                u32 lo = e3[k][0], hi = e3[k][1];
                if (lo > hi) { u32 t2 = lo; lo = hi; hi = t2; }
                ec[std::make_pair(lo, hi)] += 1u;
            }
        }
        std::vector<u32> lidx;
        for (std::map<std::pair<u32, u32>, u32>::const_iterator it = ec.begin();
             it != ec.end(); ++it) {
            if (it->second != 1u) continue;
            lidx.push_back(it->first.first);
            lidx.push_back(it->first.second);
        }
        if (!lidx.empty() &&
            dev_.create_geometry(&verts[0], (u64)verts.size() * 2,
                                 &lidx[0], (u64)lidx.size() * 4,
                                 GL_UNSIGNED_INT, cg.line) == kOk) {
            cg.line.origin = org;
            cg.line.extent = extf;
        }
    }

    // 点
    if (dev_.create_geometry(&verts[0], (u64)verts.size() * 2, 0, 0,
                             GL_UNSIGNED_INT, cg.point) == kOk) {
        cg.point.origin = org;
        cg.point.extent = extf;
    }

    cad_geom_.push_back(cg);
    entity_visible_.resize(base + cad_entities_.size(), 1);

    doneCurrent();
    std::fprintf(stderr, "[cad] %s tris=%zu verts=%zu\n",
                 path.toUtf8().constData(), stl.tris.size() / 3, nv);
    compute_cad_links();
    update();
    return true;
}

// 数模面与网格的关联。
//
// 做法：对每个数模三角形取重心，找到包围盒离它最近的块，计数；
// 最后按计数降序取排名靠前的块。直觉上就是“这个数模面主要贴在哪些块上”。
//
// 为什么不逐三角形做精确的面对匹配：数模与网格的拓扑不对应（一个是设计曲面、
// 一个是离散单元），精确匹配需要投影搜索，成本高且结果反而不如“贴哪块”直观。
// 块级关联已经足够支撑“选中数模面看它覆盖哪片网格”这个用法。
void ViewerWidget::compute_cad_links() {
    cad_links_.clear();
    cad_highlight_blocks_.clear();
    if (cad_geom_.empty() || block_box_.empty()) return;

    const size_t nb = block_box_.size();
    for (size_t ci = 0; ci < cad_geom_.size(); ++ci) {
        const CadGeom& cg = cad_geom_[ci];
        const std::vector<f32>& v = cg.cpu_verts;
        const size_t nt = cg.cpu_tris.size() / 3;
        if (nt == 0) continue;

        std::vector<u32> cnt(nb, 0);
        for (size_t k = 0; k < nt; ++k) {
            const u32 i0 = cg.cpu_tris[k * 3 + 0];
            const u32 i1 = cg.cpu_tris[k * 3 + 1];
            const u32 i2 = cg.cpu_tris[k * 3 + 2];
            if (i0 * 3 + 2 >= v.size() || i1 * 3 + 2 >= v.size() || i2 * 3 + 2 >= v.size())
                continue;
            const double p[3] = {
                ((double)v[i0 * 3 + 0] + v[i1 * 3 + 0] + v[i2 * 3 + 0]) / 3.0,
                ((double)v[i0 * 3 + 1] + v[i1 * 3 + 1] + v[i2 * 3 + 1]) / 3.0,
                ((double)v[i0 * 3 + 2] + v[i1 * 3 + 2] + v[i2 * 3 + 2]) / 3.0
            };
            double best = 1e300;
            u32 best_b = 0;
            bool any = false;
            for (size_t b = 0; b < nb; ++b) {
                const BBox3d& box = block_box_[b];
                if (box.empty()) continue;
                const double lo[3] = { box.mn.x, box.mn.y, box.mn.z };
                const double hi[3] = { box.mx.x, box.mx.y, box.mx.z };
                double d2 = 0.0;
                for (int a = 0; a < 3; ++a) {
                    if (p[a] < lo[a])      d2 += (lo[a] - p[a]) * (lo[a] - p[a]);
                    else if (p[a] > hi[a]) d2 += (p[a] - hi[a]) * (p[a] - hi[a]);
                }
                if (d2 < best) { best = d2; best_b = (u32)b; any = true; }
            }
            if (any) cnt[best_b] += 1u;
        }

        // 取计数靠前的若干个：阈值取最大计数的 5%，上限 16 块
        u32 maxc = 0;
        for (size_t b = 0; b < nb; ++b) if (cnt[b] > maxc) maxc = cnt[b];
        if (maxc == 0) continue;
        const u32 thresh = maxc / 20 > 0 ? maxc / 20 : 1u;

        std::vector<std::pair<u32, u32> > ranked;   // (count, block)
        for (size_t b = 0; b < nb; ++b) {
            if (cnt[b] < thresh) continue;
            ranked.push_back(std::make_pair(cnt[b], (u32)b));
        }
        std::sort(ranked.begin(), ranked.end(),
                  [](const std::pair<u32, u32>& a, const std::pair<u32, u32>& b) {
                      return a.first > b.first;
                  });
        if (ranked.size() > 16) ranked.resize(16);

        CadLink lk;
        lk.cad_ent = cg.ent;
        for (size_t i = 0; i < ranked.size(); ++i) {
            const u32 b = ranked[i].second;
            lk.blocks.push_back(b);
            lk.counts.push_back(ranked[i].first);
            // 块 → 面实体：优先用该块的 face 组，退到块自身的实体
            u32 me = 0xFFFFFFFFu;
            if (b < geoms_.size() && !geoms_[b].faces.empty())
                me = geoms_[b].faces[0].ent;
            else if (b < block_entity_.size())
                me = block_entity_[b];
            lk.mesh_ents.push_back(me);
        }
        cad_links_.push_back(lk);
    }

    print_cad_links();
}

void ViewerWidget::print_cad_links() const {
    for (size_t i = 0; i < cad_links_.size(); ++i) {
        const CadLink& lk = cad_links_[i];
        std::fprintf(stderr, "[cad-link] ent=%u 关联块=%u",
                     lk.cad_ent, (unsigned)lk.blocks.size());
        for (size_t k = 0; k < lk.blocks.size() && k < 8; ++k)
            std::fprintf(stderr, " %u(%u)", lk.blocks[k], lk.counts[k]);
        std::fprintf(stderr, "\n");
    }
}

void ViewerWidget::update_cad_highlight() {
    cad_highlight_blocks_.clear();
    if (cad_links_.empty()) return;
    for (QSet<unsigned>::const_iterator it = selected_.begin(); it != selected_.end(); ++it) {
        const u32 id = (u32)(*it);
        for (size_t i = 0; i < cad_links_.size(); ++i) {
            if (cad_links_[i].cad_ent != id) continue;
            for (size_t k = 0; k < cad_links_[i].blocks.size(); ++k)
                cad_highlight_blocks_.push_back(cad_links_[i].blocks[k]);
        }
    }
    std::fprintf(stderr, "[cad-hl] 选中 %d 个实体，高亮 %u 块\n",
                 (int)selected_.size(), (unsigned)cad_highlight_blocks_.size());
    update();
}

bool ViewerWidget::pick_cad(const double eye[3], const double dir[3], PickResult* out) const {
    if (cad_geom_.empty()) return false;

    // Möller–Trumbore，双面。数模面数不多，直接扫一遍就够，
    // 不值得为它建一套 BVH（网格那边已经有一套了，但那是给块级用的）。
    double best = 1e30;
    u32 best_ent = 0, best_tri = 0;
    double best_p[3] = { 0.0, 0.0, 0.0 };

    for (size_t ci = 0; ci < cad_geom_.size(); ++ci) {
        const CadGeom& cg = cad_geom_[ci];
        if (!entity_visible(cg.ent)) continue;
        const std::vector<f32>& v = cg.cpu_verts;
        for (size_t k = 0; k + 2 < cg.cpu_tris.size(); k += 3) {
            const u32 i0 = cg.cpu_tris[k], i1 = cg.cpu_tris[k + 1], i2 = cg.cpu_tris[k + 2];
            if (i0 * 3 + 2 >= v.size() || i1 * 3 + 2 >= v.size() || i2 * 3 + 2 >= v.size())
                continue;
            const double a[3] = { v[i0 * 3], v[i0 * 3 + 1], v[i0 * 3 + 2] };
            const double b[3] = { v[i1 * 3], v[i1 * 3 + 1], v[i1 * 3 + 2] };
            const double c[3] = { v[i2 * 3], v[i2 * 3 + 1], v[i2 * 3 + 2] };

            const double e1[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
            const double e2[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
            const double pv[3] = { dir[1] * e2[2] - dir[2] * e2[1],
                                   dir[2] * e2[0] - dir[0] * e2[2],
                                   dir[0] * e2[1] - dir[1] * e2[0] };
            const double det = e1[0] * pv[0] + e1[1] * pv[1] + e1[2] * pv[2];
            if (std::fabs(det) < 1e-14) continue;
            const double inv = 1.0 / det;
            const double tv[3] = { eye[0] - a[0], eye[1] - a[1], eye[2] - a[2] };
            const double u = (tv[0] * pv[0] + tv[1] * pv[1] + tv[2] * pv[2]) * inv;
            if (u < 0.0 || u > 1.0) continue;
            const double qv[3] = { tv[1] * e1[2] - tv[2] * e1[1],
                                   tv[2] * e1[0] - tv[0] * e1[2],
                                   tv[0] * e1[1] - tv[1] * e1[0] };
            const double w = (dir[0] * qv[0] + dir[1] * qv[1] + dir[2] * qv[2]) * inv;
            if (w < 0.0 || u + w > 1.0) continue;
            const double t = (e2[0] * qv[0] + e2[1] * qv[1] + e2[2] * qv[2]) * inv;
            if (t <= 1e-9 || t >= best) continue;

            best = t;
            best_ent = cg.ent;
            best_tri = (u32)(k / 3);
            best_p[0] = eye[0] + dir[0] * t;
            best_p[1] = eye[1] + dir[1] * t;
            best_p[2] = eye[2] + dir[2] * t;
        }
    }

    if (best >= 1e30) return false;
    if (!out) return true;
    out->hit = true;
    out->kind = kPickFace;
    out->entity_id = best_ent;
    out->block_id = 0xFFFFFFFFu;
    out->prim = best_tri;
    out->cell_id = 0;
    out->face_nv = 3;
    out->t = best;
    out->point[0] = best_p[0];
    out->point[1] = best_p[1];
    out->point[2] = best_p[2];
    return true;
}

bool ViewerWidget::defrag() {
    if (!gl_ok_ || !pack_.valid()) return false;

    // build_scene 会按场景重新摆相机，这里先把用户视角存下来
    const float yaw = yaw_, pitch = pitch_, dist = dist_;
    const float tx = target_[0], ty = target_[1], tz = target_[2];

    makeCurrent();
    release_all_geometry();
    dev_.pool_static().sweep();
    build_axes();
    build_scene();
    doneCurrent();

    yaw_ = yaw; pitch_ = pitch; dist_ = dist;
    target_[0] = tx; target_[1] = ty; target_[2] = tz;
    update();
    return true;
}

// ---------------------------------------------------------------------------
// 渲染
// ---------------------------------------------------------------------------
Mat4 ViewerWidget::current_vp() {
    const float cp = std::cos(pitch_), sp = std::sin(pitch_);
    const Vec3f eye(target_[0] + dist_ * cp * std::cos(yaw_),
                    target_[1] + dist_ * sp,
                    target_[2] + dist_ * cp * std::sin(yaw_));
    const Vec3f ctr(target_[0], target_[1], target_[2]);
    const Vec3f up(0.0f, 1.0f, 0.0f);
    const int w = width() * devicePixelRatio();
    const int h = height() * devicePixelRatio();
    // 近远平面按“场景实际占的空间”收紧，而不是按相机距离拉到很远。
    // 24 位深度是非线性的，近远比一大，远端相邻像素的深度差就粗到
    // 同平面的线与面比不准，画面上表现为线段一段段消失。
    const float r = (float)(scene_box_.radius() > 1e-6 ? scene_box_.radius() : 1.0);
    float zn = dist_ - r * 2.0f;
    if (zn < dist_ * 0.02f) zn = dist_ * 0.02f;
    if (zn < 1e-4f) zn = 1e-4f;
    const float zf = dist_ + r * 3.0f + 1.0f;
    znear_ = zn;
    zfar_ = zf;
    const Mat4 view = mat4_look_at(eye, ctr, up);
    const Mat4 proj = mat4_perspective(kFovY, (float)w / (float)(h ? h : 1), zn, zf);
    return mat4_mul(proj, view);
}

void ViewerWidget::resizeGL(int w, int h) {
    (void)w; (void)h;
}

void ViewerWidget::paintEvent(QPaintEvent* e) {
    QOpenGLWidget::paintEvent(e);

    // 云图色标：颜色对得上，还得能读出数值
    if (opt_.colormap && field_valid_) {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing, true);
        const int barW = 16;
        const int barH = 220;
        const int x = width() - barW - 92;
        const int y = height() - barH - 46;
        if (x > 40 && y > 40) {
            QFont f = p.font();
            f.setPointSizeF(8.0);
            p.setFont(f);
            if (field_constant_) {
                // 常量场没有梯度：单色条 + 一个值，避免 5 档刻度把同一个数
                // 反复标出来（以前还会因为伪造的上限显示成两个不同的数）。
                p.fillRect(QRect(x, y, barW, barH), QColor(26, 51, 204));
                p.setPen(QPen(QColor(230, 235, 245, 190), 1.0));
                p.drawRect(QRect(x, y, barW, barH));
                const int yy = y + barH / 2;
                p.drawLine(x + barW, yy, x + barW + 4, yy);
                p.setPen(QColor(225, 232, 245, 235));
                p.drawText(x + barW + 7, yy + 4,
                           QString::number((double)field_min_, 'g', 6));
            } else {
                QLinearGradient g(x, y + barH, x, y);
                g.setColorAt(0.00, QColor(26, 51, 204));
                g.setColorAt(0.25, QColor(26, 204, 230));
                g.setColorAt(0.50, QColor(51, 217, 64));
                g.setColorAt(0.75, QColor(250, 217, 38));
                g.setColorAt(1.00, QColor(230, 38, 26));
                p.fillRect(QRect(x, y, barW, barH), g);
                p.setPen(QPen(QColor(230, 235, 245, 190), 1.0));
                p.drawRect(QRect(x, y, barW, barH));

                const double span = (field_max_ > field_min_)
                                    ? ((double)field_max_ - (double)field_min_) : 1e-30;
                for (int i = 0; i <= 4; ++i) {
                    const double t = (double)i / 4.0;
                    const double v = (double)field_min_ + span * t;
                    const int yy = y + barH - (int)(t * barH + 0.5);
                    p.setPen(QPen(QColor(230, 235, 245, 190), 1.0));
                    p.drawLine(x + barW, yy, x + barW + 4, yy);
                    p.setPen(QColor(225, 232, 245, 235));
                    p.drawText(x + barW + 7, yy + 4, QString::number(v, 'g', 4));
                }
            }
            p.setPen(QColor(200, 210, 230, 220));
            p.drawText(x, y - 8, field_name_);
        }
    }

    if (!box_selecting_ || !box_visible_) return;

    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    QRect r(press_pos_, box_cur_);
    r = r.normalized();
    p.setPen(QPen(QColor(255, 200, 80, 220), 1.0, Qt::DashLine));
    p.setBrush(QColor(255, 200, 80, 40));
    p.drawRect(r);
}

void ViewerWidget::scan_field_range() {
    build_field_list();
}

// ---------------------------------------------------------------------------
// 场数据：包里每个标量都进列表，cell / node 关联都认。
// 默认变量优先取第一个单元场——真实 CFD 解（CellCenter）是这一类，
// 以前只认节点场，所以这类算例的云图只能拿底色糊过去。
// ---------------------------------------------------------------------------
void ViewerWidget::build_field_list() {
    fields_.clear();
    active_field_ = -1;
    field_valid_ = false;
    field_min_ = 0.0f;
    field_max_ = 1.0f;
    field_constant_ = false;
    field_name_.clear();
    if (!pack_.valid()) return;

    for (u32 i = 0; i < pack_.field_count(); ++i) {
        const FieldRecord* fr = pack_.field(i);
        if (!fr || fr->type != kFieldScalar || fr->comps != 1 || fr->count == 0) continue;
        if (fr->assoc != kAssocCell && fr->assoc != kAssocNode) continue;
        FieldInfo fi;
        fi.name = QString::fromLatin1(fr->name);
        fi.rec = i;
        fi.assoc = fr->assoc;
        fields_.push_back(fi);
    }

    int pick = -1;
    for (size_t i = 0; i < fields_.size(); ++i) {
        if (fields_[i].assoc == kAssocCell) { pick = (int)i; break; }
    }
    if (pick < 0 && !fields_.empty()) pick = 0;
    if (pick < 0) return;

    ensure_field_range((size_t)pick);
    active_field_ = pick;
    field_name_ = fields_[pick].name;
    field_min_ = fields_[pick].lo;
    field_max_ = fields_[pick].hi;
    field_constant_ = !(field_max_ > field_min_);
    field_valid_ = true;
    if (field_constant_) {
        std::fprintf(stderr, "[field] 常量场 %s = %.6g\n",
                     field_name_.toUtf8().constData(), (double)field_min_);
    } else {
        std::fprintf(stderr, "[field] 变量 %u 个，默认=%s（%s）范围 %.4g .. %.4g\n",
                     (unsigned)fields_.size(), field_name_.toUtf8().constData(),
                     fields_[pick].assoc == kAssocCell ? "单元" : "节点",
                     (double)field_min_, (double)field_max_);
    }
    // 这里不碰显存：几何还没建（或还是上一个包的）。build_scene 末尾会统一落到顶点。
}

const float* ViewerWidget::field_values(const FieldInfo& fi) const {
    if (!fi.edit.empty()) return fi.edit.data();
    return (const float*)pack_.field_data(fi.rec);
}

void ViewerWidget::ensure_field_range(size_t i) {
    if (i >= fields_.size()) return;
    FieldInfo& fi = fields_[i];
    if (fi.range_ok) return;
    const FieldRecord* fr = pack_.field(fi.rec);
    const float* v = fr ? field_values(fi) : 0;
    if (!fr || !v || fr->count == 0) {
        fi.lo = 0.0f; fi.hi = 1.0f; fi.range_ok = true;
        return;
    }
    float lo = v[0], hi = v[0];
    for (u64 k = 1; k < fr->count; ++k) {
        if (v[k] < lo) lo = v[k];
        if (v[k] > hi) hi = v[k];
    }
    // 常量场保持 hi == lo：伪造一个上限会让色标和悬停都显示错误的值域。
    fi.lo = lo;
    fi.hi = hi;
    fi.range_ok = true;
    if ((int)i == active_field_) field_constant_ = !(hi > lo);
}

QString ViewerWidget::field_name(int i) const {
    if (i < 0 || i >= (int)fields_.size()) return QString();
    const FieldInfo& fi = fields_[(size_t)i];
    return fi.assoc == kAssocCell ? QString::fromUtf8("%1（单元）").arg(fi.name)
                                  : QString::fromUtf8("%1（节点）").arg(fi.name);
}

bool ViewerWidget::has_cell_topology() const {
    if (!pack_.valid()) return false;
    for (u32 i = 0; i < pack_.block_count(); ++i) {
        const BlockRecord* r = pack_.block(i);
        if (r && r->kind == kGeomCellTopo && r->aux_bytes >= sizeof(CellTopoAux)) return true;
    }
    return false;
}

bool ViewerWidget::cell_topology(u32 block, const CellTopoAux** th, const BlockRecord** rec,
                                 const u16** pos, const u32** cell_off,
                                 const u32** cell_node, const u32** cell_global,
                                 const u32** node_global) const {
    if (!pack_.valid()) return false;
    u32 ri = 0xFFFFFFFFu;
    if (block < block_topo_rec_.size()) ri = block_topo_rec_[block];
    if (ri == 0xFFFFFFFFu) {
        for (u32 i = 0; i < pack_.block_count(); ++i) {
            const BlockRecord* r = pack_.block(i);
            if (r && r->kind == kGeomCellTopo && r->id == block) { ri = i; break; }
        }
    }
    if (ri == 0xFFFFFFFFu) return false;

    const BlockRecord* r = pack_.block(ri);
    if (!r) return false;
    u64 ab = 0;
    const void* aux = pack_.block_aux(ri, &ab);
    if (!aux || ab < sizeof(CellTopoAux)) return false;
    const CellTopoAux* h = (const CellTopoAux*)aux;
    if (h->ncell == 0 || h->nnode == 0) return false;

    // v11：结构化索引空间。没有连接数组，连接与全局号由描述字段推出。
    if (h->format == 1) {
        if (h->sdim[0] == 0 || h->sdim[1] == 0 || h->sdim[2] == 0) return false;
        if (h->snode[0] == 0 || h->snode[1] == 0 || h->snode[2] == 0) return false;
        if ((u64)h->snode[0] * h->snode[1] * h->snode[2] != (u64)h->nnode) return false;
        const void* vtx = pack_.block_vertex(ri);
        if (!vtx || r->vertex_bytes < (u64)h->nnode * 6) return false;
        if (th) *th = h;
        if (rec) *rec = r;
        if (pos) *pos = (const u16*)vtx;
        if (cell_off) *cell_off = 0;
        if (cell_node) *cell_node = 0;
        if (cell_global) *cell_global = 0;
        if (node_global) *node_global = 0;
        return true;
    }

    const u64 end_off = (u64)h->off_cell_off + (u64)(h->ncell + 1) * 4;
    const u64 end_glob = (u64)h->off_cell_global + (u64)h->ncell * 4;
    if (end_off > ab || end_glob > ab) return false;
    const u32* coff = (const u32*)((const u8*)aux + h->off_cell_off);
    const u32 total = coff[h->ncell];
    const u64 end_node = (u64)h->off_cell_node + (u64)total * 4;
    if (end_node > ab) return false;
    const u32* nglob = 0;
    if (h->off_node_global != 0) {
        const u64 end_ng = (u64)h->off_node_global + (u64)h->nnode * 4;
        if (end_ng > ab) return false;
        nglob = (const u32*)((const u8*)aux + h->off_node_global);
    }

    const void* vtx = pack_.block_vertex(ri);
    const u64 need_pos = (u64)h->nnode * 6;
    if (!vtx || r->vertex_bytes < need_pos) return false;

    if (th) *th = h;
    if (rec) *rec = r;
    if (pos) *pos = (const u16*)vtx;
    if (cell_off) *cell_off = coff;
    if (cell_node) *cell_node = (const u32*)((const u8*)aux + h->off_cell_node);
    if (cell_global) *cell_global = (const u32*)((const u8*)aux + h->off_cell_global);
    if (node_global) *node_global = nglob;
    return true;
}

float ViewerWidget::field_t_for_cell(u64 cell) const {
    if (active_field_ < 0 || active_field_ >= (int)fields_.size()) return -1.0f;
    const FieldInfo& fi = fields_[(size_t)active_field_];
    if (fi.assoc != kAssocCell) return -1.0f;
    const FieldRecord* fr = pack_.field(fi.rec);
    const float* v = fr ? field_values(fi) : 0;
    if (!fr || !v || cell >= fr->count) return -1.0f;
    const float span = (fi.hi > fi.lo) ? (fi.hi - fi.lo) : 1e-30f;
    float t = (v[cell] - fi.lo) / span;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return t;
}

float ViewerWidget::field_t_for_node(u64 node) const {
    if (active_field_ < 0 || active_field_ >= (int)fields_.size()) return -1.0f;
    const FieldInfo& fi = fields_[(size_t)active_field_];
    if (fi.assoc != kAssocNode) return -1.0f;
    const FieldRecord* fr = pack_.field(fi.rec);
    const float* v = fr ? field_values(fi) : 0;
    if (!fr || !v || node >= fr->count) return -1.0f;
    const float span = (fi.hi > fi.lo) ? (fi.hi - fi.lo) : 1e-30f;
    float t = (v[node] - fi.lo) / span;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return t;
}

bool ViewerWidget::set_active_field(int i) {
    if (i < 0 || i >= (int)fields_.size()) return false;
    ensure_field_range((size_t)i);
    active_field_ = i;
    field_name_ = fields_[(size_t)i].name;
    field_min_ = fields_[(size_t)i].lo;
    field_max_ = fields_[(size_t)i].hi;
    field_constant_ = !(field_max_ > field_min_);
    field_valid_ = true;
    if (gl_ok_) {
        makeCurrent();
        choose_field_source();
        if (field_source_ == 0) apply_field_to_vertices();
        rebuild_slice();
        doneCurrent();
    }
    if (field_constant_) {
        std::fprintf(stderr, "[field] 常量场 %s = %.6g\n",
                     field_name_.toUtf8().constData(), (double)field_min_);
        std::fprintf(stderr, "[field] 采样源=%s\n",
                     field_source_ == 1 ? "TBO单元"
                                        : (field_source_ == 2 ? "TBO节点" : "顶点属性"));
    } else {
        std::fprintf(stderr, "[field] 切到 %s（%s）范围 %.4g .. %.4g，采样源=%s\n",
                     field_name_.toUtf8().constData(),
                     fields_[(size_t)i].assoc == kAssocCell ? "单元" : "节点",
                     (double)field_min_, (double)field_max_,
                     field_source_ == 1 ? "TBO单元"
                                        : (field_source_ == 2 ? "TBO节点" : "顶点属性"));
    }
    update();
    return true;
}

// ---------------------------------------------------------------------------
// 需求 §一 16：运行时改指定单元的场值，当前云图立即变，不用重载包。
//
// 1. 第一次写时把整条场复制成可写副本（edit）；1 亿单元约 400 MB，日志写明。
// 2. 之后只改副本。TBO 已就绪时按连续区间合并成若干次 glBufferSubData，
//    不重建纹理；TBO 没建就从副本建一份（ensure_field_tbo 读 field_values）。
// 3. TBO 不可用（--notbo / 索引表缺失）时退回顶点标量：全量重烘一次，日志注明。
// 4. 切片与悬停都从 field_values() 取值，所以重建切片即可，不需要改别的路径。
//
// 节点场没有“单元值”：cells 仍按单元号给，值写到该单元的角点节点上。
// 这样验收样例包里按 Vertex 存的 Pressure 也能按单元定位更新。
// ---------------------------------------------------------------------------
bool ViewerWidget::update_cell_field(const char* name,
                                     const std::vector<u32>& cells,
                                     const std::vector<float>& values) {
    if (!pack_.valid()) {
        std::fprintf(stderr, "[field-update] skip: 还没有加载包\n");
        return false;
    }
    if (!name || !*name) {
        std::fprintf(stderr, "[field-update] skip: 变量名为空\n");
        return false;
    }
    if (cells.size() != values.size()) {
        std::fprintf(stderr, "[field-update] skip: name=%s cells=%zu values=%zu 长度不匹配\n",
                     name, cells.size(), values.size());
        return false;
    }
    if (cells.empty()) {
        std::fprintf(stderr, "[field-update] skip: name=%s 没有要更新的单元\n", name);
        return false;
    }

    // 按名字找标量场（字段名可能含空格，调用方已经从整串里切出来）
    const QString want = QString::fromLatin1(name);
    size_t idx = fields_.size();
    for (size_t i = 0; i < fields_.size(); ++i) {
        if (fields_[i].name == want) { idx = i; break; }
    }
    if (idx == fields_.size()) {
        std::fprintf(stderr, "[field-update] skip: 找不到变量 %s（共 %u 个）\n",
                     name, (unsigned)fields_.size());
        return false;
    }

    FieldInfo& fi = fields_[idx];
    const FieldRecord* fr = pack_.field(fi.rec);
    if (!fr || fr->type != kFieldScalar || fr->comps != 1 || fr->count == 0) {
        std::fprintf(stderr, "[field-update] skip: name=%s 不是单分量标量场\n", name);
        return false;
    }
    const bool cell_assoc = (fi.assoc == kAssocCell);
    const bool node_assoc = (fi.assoc == kAssocNode);
    if (!cell_assoc && !node_assoc) {
        std::fprintf(stderr, "[field-update] skip: name=%s 的关联方式不支持（assoc=%u）\n",
                     name, (unsigned)fi.assoc);
        return false;
    }
    // 单元场按场值条数校验；节点场按全局单元数校验（cells 是单元号）
    const u64 limit = cell_assoc ? fr->count : pack_.header().cell_count;

    // 先过滤非法项：越界单元、NaN/Inf 只跳过并计数，绝不让进程崩掉。
    std::vector<u32>   widx;      // 场索引空间（单元场=单元号；节点场=节点号）
    std::vector<float> wval;      // 与 widx 对齐的新值
    std::vector<u32>   cell_ok;   // 真正写进场的单元数（日志用）
    std::vector<u32>   nodes;
    size_t n_nan = 0, n_bad = 0;
    try {
        widx.reserve(cells.size());
        wval.reserve(cells.size());
        cell_ok.reserve(cells.size());
    } catch (...) {
        std::fprintf(stderr, "[field-update] skip: name=%s 内存不足\n", name);
        return false;
    }
    for (size_t k = 0; k < cells.size(); ++k) {
        const float v = values[k];
        if (!std::isfinite(v)) { ++n_nan; continue; }
        const u32 c = cells[k];
        if ((u64)c >= limit) { ++n_bad; continue; }
        if (cell_assoc) {
            widx.push_back(c);
            wval.push_back(v);
            cell_ok.push_back(c);
            continue;
        }
        nodes.clear();
        if (cell_node_ids(c, nodes) == 0) { ++n_bad; continue; }
        bool any = false;
        for (size_t q = 0; q < nodes.size(); ++q) {
            if ((u64)nodes[q] >= fr->count) continue;
            widx.push_back(nodes[q]);
            wval.push_back(v);
            any = true;
        }
        if (!any) { ++n_bad; continue; }
        cell_ok.push_back(c);
    }
    if (n_nan)
        std::fprintf(stderr, "[field-update] skip %zu 个非有限值（NaN/Inf）\n", n_nan);
    if (n_bad)
        std::fprintf(stderr, "[field-update] skip %zu 个越界或查不到节点的单元\n", n_bad);
    if (widx.empty()) {
        std::fprintf(stderr, "[field-update] skip: name=%s 没有可写入的有效值\n", name);
        return false;
    }

    ensure_field_range(idx);
    if (fi.edit.empty()) {
        const float* src = (const float*)pack_.field_data(fi.rec);
        if (!src) {
            std::fprintf(stderr, "[field-update] skip: name=%s 读不到原始场数据\n", name);
            return false;
        }
        try {
            fi.edit.assign(src, src + (size_t)fr->count);
        } catch (...) {
            fi.edit.clear();
            std::fprintf(stderr,
                         "[field-update] skip: name=%s 编辑副本分配失败（需要 %.1f MB）\n",
                         name, (double)fr->count * 4.0 / 1048576.0);
            return false;
        }
        std::fprintf(stderr,
                     "[field-update] 建立编辑副本 name=%s count=%llu %.1f MB"
                     "（首次编辑整条拷贝；1 亿单元约 400 MB）\n",
                     name, (unsigned long long)fr->count,
                     (double)fr->count * 4.0 / 1048576.0);
    }

    float lo = fi.lo, hi = fi.hi;
    for (size_t k = 0; k < widx.size(); ++k) {
        fi.edit[(size_t)widx[k]] = wval[k];
        if (wval[k] < lo) lo = wval[k];
        if (wval[k] > hi) hi = wval[k];
    }
    // 值域只与旧范围取 min/max，不重扫全表（1 亿单元扫一次要几百毫秒）
    fi.lo = lo;
    fi.hi = hi;
    fi.range_ok = true;
    const bool active = ((int)idx == active_field_);
    if (active) {
        field_min_ = fi.lo;
        field_max_ = fi.hi;
        field_constant_ = !(field_max_ > field_min_);
        field_valid_ = true;
        field_name_ = fi.name;
        if (field_constant_) {
            std::fprintf(stderr, "[field] 常量场 %s = %.6g\n",
                         fi.name.toUtf8().constData(), (double)field_min_);
        } else {
            std::fprintf(stderr, "[field] 范围 %s = %.6g .. %.6g（局部更新后）\n",
                         fi.name.toUtf8().constData(), (double)field_min_,
                         (double)field_max_);
        }
    }

    if (gl_ok_) {
        makeCurrent();
        FieldTboSlot* slot = (idx < field_tbo_.size()) ? &field_tbo_[idx] : 0;
        if (slot && slot->ready && slot->tbo.valid()) {
            // 连续区间合并：批量写连续单元只发一次 BufferSubData
            size_t cursor = 0;
            int segs = 0;
            while (cursor < widx.size()) {
                size_t end = cursor + 1;
                while (end < widx.size() && widx[end] == widx[end - 1] + 1) ++end;
                const u64 bytes = (u64)(end - cursor) * sizeof(float);
                if (!dev_.update_tbo(slot->tbo, &wval[cursor], bytes,
                                     (u64)widx[cursor] * sizeof(float))) {
                    std::fprintf(stderr,
                                 "[field-update] TBO 段更新失败 offset=%llu bytes=%llu\n",
                                 (unsigned long long)((u64)widx[cursor] * 4),
                                 (unsigned long long)bytes);
                }
                ++segs;
                cursor = end;
            }
            std::fprintf(stderr, "[field-update] TBO 局部更新 %d 段\n", segs);
        } else if (active && tbo_enabled_ && field_source_ != 0) {
            // TBO 还没建：ensure_field_tbo 从 field_values()（编辑副本）建，不读 mmap
            if (ensure_field_tbo(idx))
                std::fprintf(stderr, "[field-update] TBO 从编辑副本建立\n");
        }
        if (active) {
            if (field_source_ == 0) {
                // 顶点属性是烘死的标量，只能全量重烘（1 亿单元约 780 MB 顶点上传）
                apply_field_to_vertices();
                std::fprintf(stderr, "[field-update] 顶点标量回退：全量重烘（%s）\n",
                             tbo_enabled_ ? "TBO 表不可用" : "--notbo");
            }
            rebuild_slice();
        }
        doneCurrent();
    }
    update();
    std::fprintf(stderr, "[field-update] name=%s cells=%zu range=[%g,%g] ok\n",
                 name, cell_ok.size(), (double)fi.lo, (double)fi.hi);
    return true;
}

// ---------------------------------------------------------------------------
// 把活跃变量重烘到面几何的顶点标量（第 4 个 u16）。几何不动，只改这 2 字节。
//
// 单元场：按块遍历面 L0 记录的三角形，quad->cell 给出每个三角形所属单元，
//         把该单元的值累加到三个局部顶点上，最后取平均（等价于节点插值）。
// 节点场：用包里的「局部顶点 → 全局节点号」表直接查。
//
// 上传按 1 MB 分片，避免 1 亿单元的包一次性拷出 780 MB 临时缓冲。
// ---------------------------------------------------------------------------
void ViewerWidget::apply_field_to_vertices() {
    if (!gl_ok_ || active_field_ < 0 || active_field_ >= (int)fields_.size()) return;
    if (!pack_.valid()) return;
    const FieldInfo& fi = fields_[(size_t)active_field_];
    const FieldRecord* fr = pack_.field(fi.rec);
    const float* vals = fr ? field_values(fi) : 0;
    if (!fr || !vals || fr->count == 0) return;
    const float span = (fi.hi > fi.lo) ? (fi.hi - fi.lo) : 1e-30f;
    const bool cell_assoc = (fi.assoc == kAssocCell);
    bool warned_no_map = false;

    const u64 kChunk = 1u << 20;
    std::vector<u8> buf;
    try {
        buf.resize((size_t)kChunk);
    } catch (...) {
        return;
    }

    for (u32 b = 0; b < (u32)geoms_.size(); ++b) {
        GeomSet& g = geoms_[b];
        if (g.faces.empty()) continue;

        // 找拥有顶点缓冲的那条记录（ref_record == 0），组号更大的都共享它
        u32 owner_rec = 0xFFFFFFFFu;
        GeometryHandle owner_h;
        for (size_t gi = 0; gi < g.faces.size(); ++gi) {
            FaceGroup& fg = g.faces[gi];
            if (fg.rec[0] == 0xFFFFFFFFu || fg.h[0].vao == 0) continue;
            const BlockRecord* rr = pack_.block(fg.rec[0]);
            if (rr && rr->ref_record == 0) {
                owner_rec = fg.rec[0];
                owner_h = fg.h[0];
                break;
            }
        }
        if (owner_rec == 0xFFFFFFFFu) continue;

        SegPlace place;
        if (!dev_.pool_static().place_of(owner_h.seg, place)) continue;
        if (place.v_bytes == 0 || (place.v_bytes % 8) != 0) continue;
        const u32 nvert = (u32)(place.v_bytes / 8);

        std::vector<float> acc;
        std::vector<float> cnt;
        try {
            acc.assign((size_t)nvert, 0.0f);
            cnt.assign((size_t)nvert, 0.0f);
        } catch (...) {
            return;
        }

        if (cell_assoc) {
            for (size_t gi = 0; gi < g.faces.size(); ++gi) {
                FaceGroup& fg = g.faces[gi];
                const u32 rec = fg.rec[0];
                if (rec == 0xFFFFFFFFu) continue;
                const BlockRecord* rr = pack_.block(rec);
                if (!rr || rr->kind != kGeomFace || rr->lod != 0 || rr->index_bytes == 0) continue;
                const void* ib = pack_.block_index(rec);
                if (!ib) continue;
                // 索引宽度随块变：小包用 u16，大包用 u32。这里必须按记录头走，
                // 不能一律当 u32 读，否则整块的标量对到错顶点上。
                const bool idx16 = (rr->index_type == kIndexU16);
                const u16* idx_u16 = idx16 ? (const u16*)ib : 0;
                const u32* idx_u32 = idx16 ? 0 : (const u32*)ib;
                u64 ab = 0;
                const void* aux = pack_.block_aux(rec, &ab);
                if (!aux || ab < sizeof(TopoAux)) continue;
                const TopoAux* th = (const TopoAux*)aux;
                const u64 end = (u64)th->off_quad_cell + (u64)th->nquad * 4;
                if (th->nquad == 0 || end > ab) continue;
                const u32* qc = (const u32*)((const u8*)aux + th->off_quad_cell);
                const size_t esz = idx16 ? 2u : 4u;
                const size_t ntri = (size_t)(rr->index_bytes / esz / 3);
                // quad_cell 的粒度随网格类型变：
                //   三角形面（非结构）：一个条目对应一个三角形（1:1）
                //   四边形面（结构）：一个条目对应一个四边形 = 2 个三角形
                // 不区分就会只着色前一半三角形，表现是一块一块的暗斑。
                const u32 per = th->face_edges_per ? th->face_edges_per : 3u;
                const size_t quad_count = th->nquad;
                const size_t tris_per = (per >= 4) ? 2u : 1u;
                for (size_t q = 0; q < quad_count; ++q) {
                    const u32 cell = qc[q] & 0x0FFFFFFFu;
                    if (cell >= fr->count) continue;
                    const float v = vals[cell];
                    for (size_t sub = 0; sub < tris_per; ++sub) {
                        const size_t t = q * tris_per + sub;
                        if (t >= ntri) break;
                        for (int k = 0; k < 3; ++k) {
                            const size_t ti = t * 3 + (size_t)k;
                            const u32 vi = idx16 ? (u32)idx_u16[ti] : idx_u32[ti];
                            if (vi < nvert) { acc[vi] += v; cnt[vi] += 1.0f; }
                        }
                    }
                }
            }
        } else {
            u64 ab = 0;
            const void* aux = pack_.block_aux(owner_rec, &ab);
            const TopoAux* th = (aux && ab >= sizeof(TopoAux)) ? (const TopoAux*)aux : 0;
            const u32* vmap = 0;
            if (th && th->off_vertex_node != 0) {
                const u64 endv = (u64)th->off_vertex_node + (u64)nvert * 4;
                if (endv <= ab) vmap = (const u32*)((const u8*)aux + th->off_vertex_node);
            }
            if (!vmap) {
                if (!warned_no_map) {
                    std::fprintf(stderr, "[field] 包里没有顶点→节点映射，节点场只能显示打包时烘好的那一份\n");
                    warned_no_map = true;
                }
                continue;
            }
            for (u32 v = 0; v < nvert; ++v) {
                const u32 gn = vmap[v];
                if (gn < fr->count) { acc[v] = vals[gn]; cnt[v] = 1.0f; }
            }
        }

        const u8* srcv = (const u8*)pack_.block_vertex(owner_rec);
        if (!srcv) continue;
        const u64 vbytes = place.v_bytes;
        for (u64 off = 0; off < vbytes; off += kChunk) {
            u64 n = vbytes - off;
            if (n > kChunk) n = kChunk;
            n -= (n % 8);
            if (n == 0) break;
            std::memcpy(buf.data(), srcv + off, (size_t)n);
            for (u64 k = 0; k < n; k += 8) {
                const u32 v = (u32)((off + k) / 8);
                float t = 0.0f;
                if (v < nvert && cnt[v] > 0.0f) t = acc[v] / cnt[v];
                t = (t - fi.lo) / span;
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                const u16 q = (u16)(t * 65535.0f + 0.5f);
                buf[(size_t)k + 6] = (u8)(q & 0xFF);
                buf[(size_t)k + 7] = (u8)(q >> 8);
            }
            dev_.pool_static().write_verts(owner_h.seg, off, buf.data(), n);
        }
    }
}

// ---------------------------------------------------------------------------
// TBO 场采样。
//
// 单元场：把每个面记录的 quad→cell 展开成「每三角形一个单元号」，拼成一张
//         u32 表；片元里用 gl_PrimitiveID + 记录起点去查。
// 节点场：把每块的「局部顶点→全局节点号」拼成一张 u32 表；顶点里用
//         gl_VertexID + 块起点去查。
// 两者都只要求「一次上传」，之后切换变量只换一张 R32F 纹理。
// ---------------------------------------------------------------------------
void ViewerWidget::release_field_tbos() {
    for (size_t i = 0; i < field_tbo_.size(); ++i) dev_.destroy_tbo(field_tbo_[i].tbo);
    field_tbo_.clear();
    dev_.destroy_tbo(cell_tri_tbo_);
    dev_.destroy_tbo(node_map_tbo_);
    dev_.destroy_tbo(dummy_tbo_);
    cell_tri_base_.clear();
    cell_tri_count_.clear();
    node_map_base_.clear();
    node_map_count_.clear();
    cell_tbo_ok_ = false;
    node_tbo_ok_ = false;
    field_source_ = 0;
    field_tbo_bytes_ = 0;
}

void ViewerWidget::build_field_tbos() {
    release_field_tbos();
    if (!gl_ok_ || !pack_.valid() || !tbo_enabled_) return;

    // 采样器占位：1 个 float + 1 个 uint。
    // 着色器里两个 samplerBuffer 都声明了，没绑纹理时部分驱动会报不完整。
    {
        const float f = 0.0f;
        dev_.create_tbo(&f, sizeof(f), GL_R32F, dummy_tbo_);
    }

    bool has_cell = false, has_node = false;
    for (size_t i = 0; i < fields_.size(); ++i) {
        if (fields_[i].assoc == kAssocCell) has_cell = true;
        if (fields_[i].assoc == kAssocNode) has_node = true;
    }

    const u32 nrec = pack_.block_count();
    const u32 nb = pack_.header().max_block_id;

    // ---- 三角形 → 单元 ----
    if (has_cell) {
        cell_tri_base_.assign(nrec, 0xFFFFFFFFu);
        cell_tri_count_.assign(nrec, 0);
        std::vector<u32> tri;
        bool complete = true;
        for (u32 i = 0; i < nrec; ++i) {
            const BlockRecord* r = pack_.block(i);
            if (!r || r->kind != kGeomFace || r->lod != 0) continue;
            if (r->index_bytes == 0) { complete = false; continue; }
            u64 ab = 0;
            const void* aux = pack_.block_aux(i, &ab);
            if (!aux || ab < sizeof(TopoAux)) { complete = false; continue; }
            const TopoAux* th = (const TopoAux*)aux;
            const u64 endq = (u64)th->off_quad_cell + (u64)th->nquad * 4;
            if (th->nquad == 0 || endq > ab) { complete = false; continue; }
            const u32 per = th->face_edges_per ? th->face_edges_per : 3u;
            const u32 tris_per = (per >= 4) ? 2u : 1u;
            const u32 esz = (r->index_type == kIndexU16) ? 2u : 4u;
            const u64 ntri = r->index_bytes / esz / 3;
            if (ntri != (u64)th->nquad * tris_per) { complete = false; continue; }
            const u32* qc = (const u32*)((const u8*)aux + th->off_quad_cell);
            const u32 base = (u32)tri.size();
            for (u32 q = 0; q < th->nquad; ++q) {
                const u32 cell = qc[q] & 0x0FFFFFFFu;
                for (u32 s = 0; s < tris_per; ++s) tri.push_back(cell);
            }
            cell_tri_base_[i] = base;
            cell_tri_count_[i] = (u32)ntri;
        }
        for (u32 i = 0; i < nrec; ++i) {
            const BlockRecord* r = pack_.block(i);
            if (r && r->kind == kGeomFace && r->lod == 0 &&
                (i >= cell_tri_base_.size() || cell_tri_base_[i] == 0xFFFFFFFFu))
                complete = false;
        }
        if (complete && !tri.empty()) {
            cell_tbo_ok_ = dev_.create_tbo(tri.data(), (u64)tri.size() * 4,
                                           GL_R32UI, cell_tri_tbo_);
            if (cell_tbo_ok_) field_tbo_bytes_ += cell_tri_tbo_.bytes;
        }
    }

    // ---- 顶点 → 节点 ----
    if (has_node) {
        node_map_base_.assign(nb, 0xFFFFFFFFu);
        node_map_count_.assign(nb, 0);
        std::vector<char> has_face(nb, 0);
        std::vector<u32> maps;
        bool complete = true;
        for (u32 i = 0; i < nrec; ++i) {
            const BlockRecord* r = pack_.block(i);
            if (!r || r->kind != kGeomFace || r->lod != 0) continue;
            if (r->id < nb) has_face[r->id] = 1;
            if (r->ref_record != 0) continue;
            u64 ab = 0;
            const void* aux = pack_.block_aux(i, &ab);
            if (!aux || ab < sizeof(TopoAux)) { complete = false; continue; }
            const TopoAux* th = (const TopoAux*)aux;
            const u32 nvert = (u32)(r->vertex_bytes / 8);
            if (th->off_vertex_node == 0 || nvert == 0) { complete = false; continue; }
            const u64 endv = (u64)th->off_vertex_node + (u64)nvert * 4;
            if (endv > ab) { complete = false; continue; }
            const u32* vmap = (const u32*)((const u8*)aux + th->off_vertex_node);
            const u32 base = (u32)maps.size();
            for (u32 v = 0; v < nvert; ++v) maps.push_back(vmap[v]);
            if (r->id < nb) {
                node_map_base_[r->id] = base;
                node_map_count_[r->id] = nvert;
            }
        }
        for (u32 b = 0; b < nb; ++b)
            if (has_face[b] && node_map_base_[b] == 0xFFFFFFFFu) complete = false;
        if (complete && !maps.empty()) {
            node_tbo_ok_ = dev_.create_tbo(maps.data(), (u64)maps.size() * 4,
                                           GL_R32UI, node_map_tbo_);
            if (node_tbo_ok_) field_tbo_bytes_ += node_map_tbo_.bytes;
        }
    }

    field_tbo_.resize(fields_.size());
    std::fprintf(stderr,
                 "[field] TBO 表：三角形→单元=%s 顶点→节点=%s，共 %.1f MB\n",
                 cell_tbo_ok_ ? "ok" : "n/a", node_tbo_ok_ ? "ok" : "n/a",
                 (double)field_tbo_bytes_ / 1048576.0);
}

bool ViewerWidget::ensure_field_tbo(size_t i) {
    if (i >= fields_.size() || !gl_ok_) return false;
    if (field_tbo_.size() != fields_.size()) field_tbo_.resize(fields_.size());
    FieldTboSlot& s = field_tbo_[i];
    if (s.ready) return s.tbo.valid();
    const FieldRecord* fr = pack_.field(fields_[i].rec);
    const float* data = fr ? field_values(fields_[i]) : 0;
    if (!fr || !data || fr->count == 0) return false;
    const u64 need = (u64)fr->count * sizeof(f32);
    // 缓存上限 1.5 GB：超了就把其它变量的 TBO 放掉，只保当前这个。
    // 1 亿单元一条场约 400 MB，三四条就该开始淘汰了。
    const u64 kCap = 1536ull * 1024ull * 1024ull;
    if (field_tbo_bytes_ + need > kCap) {
        for (size_t k = 0; k < field_tbo_.size(); ++k) {
            if (k == i || !field_tbo_[k].ready) continue;
            field_tbo_bytes_ -= field_tbo_[k].tbo.bytes;
            dev_.destroy_tbo(field_tbo_[k].tbo);
            field_tbo_[k].ready = false;
        }
    }
    if (!dev_.create_tbo(data, need, GL_R32F, s.tbo)) return false;
    s.ready = true;
    field_tbo_bytes_ += s.tbo.bytes;
    return true;
}

void ViewerWidget::choose_field_source() {
    field_source_ = 0;
    if (!tbo_enabled_ || active_field_ < 0 || active_field_ >= (int)fields_.size()) return;
    const FieldInfo& fi = fields_[(size_t)active_field_];
    if (fi.assoc == kAssocCell && cell_tbo_ok_ && cell_tri_tbo_.valid()) {
        if (ensure_field_tbo((size_t)active_field_)) field_source_ = 1;
    } else if (fi.assoc == kAssocNode && node_tbo_ok_ && node_map_tbo_.valid()) {
        if (ensure_field_tbo((size_t)active_field_)) field_source_ = 2;
    }
}

// ---------------------------------------------------------------------------
// 切片
// ---------------------------------------------------------------------------
// 结构化网格的切片不用求交：沿轴取一层单元的中面，就是一张 nx×ny 的方格。
// 几何、单元号、场值全能从 header 的 dim / grid_origin / grid_cell 推出来，
// 不需要读任何已有几何。
bool ViewerWidget::slice_available() const {
    if (!pack_.valid()) return false;
    const FileHeader& h = pack_.header();
    return h.dim[0] > 0 && h.dim[1] > 0 && h.dim[2] > 0 && h.grid_cell > 0.0;
}

void ViewerWidget::set_show_poles(bool on) {
    opt_.show_poles = on;
    update();
}

// 需求 §四：内存要能按项拆，否则不知道往哪里压。
// 这里只统计包内几何（顶点/索引/附加区/表/场），进程占用另外看。
void ViewerWidget::print_pool_report() {
    if (!gl_ok_) return;
    mvw::GeomPool& sp = dev_.pool_static();
    mvw::GeomPool& cp = dev_.pool_scratch();
    std::fprintf(stderr,
                 "[pool] static  slabs=%u live=%u used=%.2fMB wasted=%.2fMB\n",
                 sp.slab_count(), sp.live_count(),
                 (double)sp.bytes_used() / (1024.0 * 1024.0),
                 (double)sp.bytes_wasted() / (1024.0 * 1024.0));
    std::fprintf(stderr,
                 "[pool] scratch slabs=%u live=%u used=%.2fMB wasted=%.2fMB\n",
                 cp.slab_count(), cp.live_count(),
                 (double)cp.bytes_used() / (1024.0 * 1024.0),
                 (double)cp.bytes_wasted() / (1024.0 * 1024.0));
}

void ViewerWidget::print_memory_report() const {
    if (!pack_.valid()) return;
    mvw::u64 v_face = 0, v_inner = 0, v_edge = 0, v_point = 0, v_topo = 0;
    mvw::u64 i_face = 0, i_inner = 0, i_edge = 0, i_point = 0, i_topo = 0;
    mvw::u64 aux = 0;
    for (mvw::u32 i = 0; i < pack_.block_count(); ++i) {
        const mvw::BlockRecord* r = pack_.block(i);
        if (!r) continue;
        // 共享顶点（ref_record 非 0）不重复计，否则边/点会把面的顶点再算一遍
        if (r->ref_record == 0) {
            if (r->kind == mvw::kGeomFace)             v_face  += r->vertex_bytes;
            else if (r->kind == mvw::kGeomFaceInner)   v_inner += r->vertex_bytes;
            else if (r->kind == mvw::kGeomEdge)        v_edge  += r->vertex_bytes;
            else if (r->kind == mvw::kGeomCellTopo)    v_topo  += r->vertex_bytes;
            else                                      v_point += r->vertex_bytes;
        }
        if (r->kind == mvw::kGeomFace)            i_face  += r->index_bytes;
        else if (r->kind == mvw::kGeomFaceInner)  i_inner += r->index_bytes;
        else if (r->kind == mvw::kGeomEdge)       i_edge  += r->index_bytes;
        else if (r->kind == mvw::kGeomCellTopo)   i_topo  += r->index_bytes;
        else                                      i_point += r->index_bytes;
        aux += r->aux_bytes;
    }
    mvw::u64 fields = 0;
    for (mvw::u32 i = 0; i < pack_.field_count(); ++i) {
        const mvw::FieldRecord* f = pack_.field(i);
        if (f) fields += f->bytes;
    }
    const mvw::u64 tbl = (mvw::u64)pack_.block_count() * sizeof(mvw::BlockRecord)
                       + (mvw::u64)pack_.field_count() * sizeof(mvw::FieldRecord)
                       + (mvw::u64)pack_.entity_count() * sizeof(mvw::EntityRecord);
    const mvw::u64 total = v_face + v_inner + v_edge + v_point + v_topo
                         + i_face + i_inner + i_edge + i_point + i_topo
                         + aux + fields + tbl;
    const mvw::u64 cells = pack_.header().cell_count;
    const double mb = 1.0 / 1048576.0;

    std::fprintf(stderr, "[mem] 顶点: 面=%.1f 内部面=%.1f 边=%.1f 点=%.1f 单元拓扑=%.1f MB\n",
                 (double)v_face * mb, (double)v_inner * mb,
                 (double)v_edge * mb, (double)v_point * mb, (double)v_topo * mb);
    std::fprintf(stderr, "[mem] 索引: 面=%.1f 内部面=%.1f 边=%.1f 点=%.1f MB\n",
                 (double)i_face * mb, (double)i_inner * mb,
                 (double)i_edge * mb, (double)i_point * mb);
    std::fprintf(stderr, "[mem] 附加区=%.1f 场=%.1f 表=%.1f MB\n",
                 (double)aux * mb, (double)fields * mb, (double)tbl * mb);
    std::fprintf(stderr, "[mem] 包内几何合计=%.1f MB\n", (double)total * mb);
    if (cells)
        std::fprintf(stderr, "[mem] %.1f 字节/单元（%llu 单元）\n",
                     (double)total / (double)cells, (unsigned long long)cells);
}

// 面拓扑查询：直接从映射区取指针，不拷贝。
// face_edge[i*4+k] 是第 i 个四边形第 k 条边的边号，
// edge_node[e*2+0..1] 是该边的两个端点，edge_face[e*2+0..1] 是共用该边的两个面。
bool ViewerWidget::face_topology(u32 rec, const TopoAux** th, const u16** face_edge,
                                 const u16** edge_node, const u16** edge_face) const {
    if (!pack_.valid() || rec >= pack_.block_count()) return false;
    const BlockRecord* r = pack_.block(rec);
    if (!r || r->kind != kGeomFace || r->aux_bytes == 0) return false;
    u64 bytes = 0;
    const void* aux = pack_.block_aux(rec, &bytes);
    if (!aux || bytes < sizeof(TopoAux)) return false;
    const TopoAux* h = (const TopoAux*)aux;
    if (h->nquad == 0) return false;
    const u32 per = h->face_edges_per ? h->face_edges_per : 4u;
    const u64 end_fe = (u64)h->off_face_edge + (u64)h->nquad * per * 2;
    const u64 end_en = (u64)h->off_edge_node + (u64)h->nedge * 2 * 2;
    const u64 end_ef = (u64)h->off_edge_face + (u64)h->nedge * 2 * 2;
    // nedge==0 是 CGNS/OpenFOAM 路径写出来的包：只有 quad->cell，没有拓扑表。
    // 那时三张表的偏移都指向同一个空位置，拿它们做越界检查会误判。
    if (h->nedge > 0) {
        if (end_fe > bytes || end_en > bytes || end_ef > bytes) return false;
    }
    if (h->off_cell_nodes != 0) {
        const u64 end_cn = (u64)h->off_cell_nodes + (u64)h->nquad * 8 * 4;
        if (end_cn > bytes) return false;
    }
    if (th) *th = h;
    if (face_edge) *face_edge = (const u16*)((const u8*)aux + h->off_face_edge);
    if (edge_node) *edge_node = (const u16*)((const u8*)aux + h->off_edge_node);
    if (edge_face) *edge_face = (const u16*)((const u8*)aux + h->off_edge_face);
    return true;
}

// 加载后打一行拓扑统计。这不只是日志：它同时校验了整张表的边界，
// 表写错在这里就会暴露成 0 面或越界。
void ViewerWidget::print_topology_report() const {
    if (!pack_.valid()) return;
    mvw::u64 nfaces = 0, nquads = 0, nedges = 0, nbounds = 0;
    for (mvw::u32 i = 0; i < pack_.block_count(); ++i) {
        const TopoAux* th = 0;
        const u16* fe = 0; const u16* en = 0; const u16* ef = 0;
        if (!face_topology(i, &th, &fe, &en, &ef)) continue;
        (void)fe; (void)en;
        ++nfaces;
        nquads += th->nquad;
        nedges += th->nedge;
        for (u32 e = 0; e < th->nedge; ++e)
            if (ef[(size_t)e * 2 + 1] == kTopoNoFace) ++nbounds;
    }
    if (nfaces == 0) {
        std::fprintf(stderr, "[topo] 包里没有面拓扑表（旧版本包）\n");
        return;
    }
    std::fprintf(stderr, "[topo] 面=%llu 四边形=%llu 边=%llu 边界边=%llu（每条边 2 端点，边界边只有 1 个相邻面）\n",
                 (unsigned long long)nfaces, (unsigned long long)nquads,
                 (unsigned long long)nedges, (unsigned long long)nbounds);
}

// 选择联动：单元不是实体，画不出“自身”，所以只给它画 12 条棱。
// 面/线/点这类实体不走这里：它们直接在 draw_frame 里换成高亮色重绘自身。
void ViewerWidget::rebuild_link_geometry() {
    dev_.destroy_geometry(link_geom_);
    dev_.destroy_geometry(link_point_geom_);
    if (!pack_.valid() || scene_box_.empty()) return;
    if (link_cell_ == 0xFFFFFFFFu) return;

    const Vec3d mn = scene_box_.mn;
    const Vec3d ex = scene_box_.extent();
    f64 ext[3] = { ex.x, ex.y, ex.z };
    for (int k = 0; k < 3; ++k) if (ext[k] < 1e-9) ext[k] = 1e-9;

    // 节点位置从包内单元拓扑取：显式（format 0）与结构化索引空间（format 1）都覆盖。
    std::vector<f64> xyz;
    const u32 npe = cell_node_positions(link_cell_, xyz);
    if (npe < 2) return;

    std::vector<u16> verts;
    std::vector<u32> idx;
    std::map<u64, u32> vmap;
    std::vector<u32> vids(npe, 0);
    for (u32 d = 0; d < npe; ++d) {
        const u16 qx = (u16)((xyz[(size_t)d * 3 + 0] - mn.x) / ext[0] * 65535.0 + 0.5);
        const u16 qy = (u16)((xyz[(size_t)d * 3 + 1] - mn.y) / ext[1] * 65535.0 + 0.5);
        const u16 qz = (u16)((xyz[(size_t)d * 3 + 2] - mn.z) / ext[2] * 65535.0 + 0.5);
        const u64 key = ((u64)qx << 32) | ((u64)qy << 16) | (u64)qz;
        std::map<u64, u32>::iterator it = vmap.find(key);
        if (it == vmap.end()) {
            vids[d] = (u32)(verts.size() / 4);
            vmap[key] = vids[d];
            verts.push_back(qx); verts.push_back(qy); verts.push_back(qz);
            verts.push_back(0);
        } else {
            vids[d] = it->second;
        }
    }

    // 单元棱按节点数取模板。多面体（npe 不在表里）只画角点。
    static const int kTetE[6][2] = { {0,1},{0,2},{0,3},{1,2},{1,3},{2,3} };
    static const int kPyraE[8][2] = { {0,1},{1,2},{2,3},{3,0},{0,4},{1,4},{2,4},{3,4} };
    static const int kPentaE[9][2] = { {0,1},{1,2},{2,0},{3,4},{4,5},{5,3},{0,3},{1,4},{2,5} };
    static const int kHexE[12][2] = {
        {0,1},{2,3},{4,5},{6,7},{0,2},{1,3},
        {4,6},{5,7},{0,4},{1,5},{2,6},{3,7}
    };
    const int (*edges)[2] = 0;
    int nedge = 0;
    if (npe == 4)       { edges = kTetE;   nedge = 6; }
    else if (npe == 5)  { edges = kPyraE;  nedge = 8; }
    else if (npe == 6)  { edges = kPentaE; nedge = 9; }
    else if (npe == 8)  { edges = kHexE;   nedge = 12; }

    // 显示开关复用拾取类别里的「单元的边 / 单元的点」：默认画棱，
    // 只勾“单元的点”时只画角点。
    const bool want_pts = (opt_.pick_mask & kPickCellPoint) != 0;
    const bool want_edges = !want_pts || (opt_.pick_mask & kPickCellEdge) != 0;

    if (edges && want_edges) {
        idx.reserve((size_t)nedge * 2);
        for (int e = 0; e < nedge; ++e) {
            idx.push_back(vids[edges[e][0]]);
            idx.push_back(vids[edges[e][1]]);
        }
    }

    if (want_pts) {
        std::vector<u32> pidx(npe);
        for (u32 d = 0; d < npe; ++d) pidx[d] = vids[d];
        if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2,
                                         pidx.data(), (u64)pidx.size() * 4,
                                         GL_UNSIGNED_INT, link_point_geom_) == kOk) {
            link_point_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
            link_point_geom_.extent = Vec3f((f32)ext[0], (f32)ext[1], (f32)ext[2]);
        }
    }

    if (!idx.empty()) {
        if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2,
                                         idx.data(), (u64)idx.size() * 4,
                                         GL_UNSIGNED_INT, link_geom_) == kOk) {
            link_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
            link_geom_.extent = Vec3f((f32)ext[0], (f32)ext[1], (f32)ext[2]);
        }
    }
    std::fprintf(stderr, "[link] 单元 %u 节点=%u 棱=%zu 点=%s\n",
                 (unsigned)link_cell_, (unsigned)npe, idx.size() / 2,
                 link_point_geom_.vao ? "on" : "off");
}

void ViewerWidget::set_link_cell(u32 cell) {
    link_cell_ = cell;
    link_dirty_ = true;
    update();
}

// ---------------------------------------------------------------------------
// 找一个单元的节点坐标。显式拓扑按 cell_global 表查，结构化索引空间按
// (i,j,k) 反推。两者都从块内量化坐标还原，覆盖弯曲网格与非结构网格。
// ---------------------------------------------------------------------------
u32 ViewerWidget::cell_node_positions(u32 cell, std::vector<double>& xyz) const {
    xyz.clear();
    if (!pack_.valid()) return 0;
    const u32 nb = pack_.header().max_block_id;
    for (u32 b = 0; b < nb; ++b) {
        const CellTopoAux* th = 0;
        const BlockRecord* rec = 0;
        const u16* pos = 0;
        const u32* coff = 0;
        const u32* cnode = 0;
        const u32* cglob = 0;
        const u32* nglob = 0;
        if (!cell_topology(b, &th, &rec, &pos, &coff, &cnode, &cglob, &nglob)) continue;
        (void)nglob;

        const f64 ox = rec->origin[0], oy = rec->origin[1], oz = rec->origin[2];
        const f64 sx = rec->scale[0], sy = rec->scale[1], sz = rec->scale[2];

        if (th->format == 1) {
            const u32 gx = th->gcell[0], gy = th->gcell[1];
            if (gx == 0 || gy == 0) continue;
            const u32 ci = cell % gx;
            const u32 cj = (cell / gx) % gy;
            const u32 ck = cell / (gx * gy);
            const u32 dx = th->sdim[0], dy = th->sdim[1], dz = th->sdim[2];
            if (ci < th->sbase[0] || ci >= th->sbase[0] + dx) continue;
            if (cj < th->sbase[1] || cj >= th->sbase[1] + dy) continue;
            if (ck < th->sbase[2] || ck >= th->sbase[2] + dz) continue;
            const u32 nx = th->snode[0], ny = th->snode[1];
            const u32 ii = ci - th->sbase[0];
            const u32 jj = cj - th->sbase[1];
            const u32 kk = ck - th->sbase[2];
            const u32 l0 = (kk * ny + jj) * nx + ii;
            const u32 li[8] = {
                l0, l0 + 1, l0 + 1 + nx, l0 + nx,
                l0 + nx * ny, l0 + 1 + nx * ny,
                l0 + 1 + nx + nx * ny, l0 + nx + nx * ny
            };
            for (int q = 0; q < 8; ++q) {
                const u32 ln = li[q];
                if (ln >= th->nnode) { xyz.clear(); return 0; }
                xyz.push_back(ox + (f64)pos[(size_t)ln * 3 + 0] * sx);
                xyz.push_back(oy + (f64)pos[(size_t)ln * 3 + 1] * sy);
                xyz.push_back(oz + (f64)pos[(size_t)ln * 3 + 2] * sz);
            }
            return 8;
        }

        if (!cglob || !coff || !cnode) continue;
        for (u32 c = 0; c < th->ncell; ++c) {
            if (cglob[c] != cell) continue;
            const u32 b0 = coff[c];
            const u32 e0 = coff[c + 1];
            u32 n = 0;
            for (u32 k = b0; k < e0; ++k) {
                const u32 ln = cnode[k];
                if (ln >= th->nnode) continue;
                xyz.push_back(ox + (f64)pos[(size_t)ln * 3 + 0] * sx);
                xyz.push_back(oy + (f64)pos[(size_t)ln * 3 + 1] * sy);
                xyz.push_back(oz + (f64)pos[(size_t)ln * 3 + 2] * sz);
                ++n;
            }
            return n;
        }
    }
    return 0;
}

// 一个单元的全局节点号。节点场没有“单元值”，按单元写的时候要把值落到角点上；
// 结构化索引空间用 (i,j,k)→全局节点号算，显式拓扑走 node_global 表。
u32 ViewerWidget::cell_node_ids(u32 cell, std::vector<u32>& ids) const {
    ids.clear();
    if (!pack_.valid()) return 0;
    const u32 nb = pack_.header().max_block_id;
    for (u32 b = 0; b < nb; ++b) {
        const CellTopoAux* th = 0;
        const BlockRecord* rec = 0;
        const u16* pos = 0;
        const u32* coff = 0;
        const u32* cnode = 0;
        const u32* cglob = 0;
        const u32* nglob = 0;
        if (!cell_topology(b, &th, &rec, &pos, &coff, &cnode, &cglob, &nglob)) continue;
        (void)rec;
        (void)pos;

        if (th->format == 1) {
            const u32 gx = th->gcell[0], gy = th->gcell[1];
            if (gx == 0 || gy == 0) continue;
            const u32 ci = cell % gx;
            const u32 cj = (cell / gx) % gy;
            const u32 ck = cell / (gx * gy);
            const u32 dx = th->sdim[0], dy = th->sdim[1], dz = th->sdim[2];
            if (ci < th->sbase[0] || ci >= th->sbase[0] + dx) continue;
            if (cj < th->sbase[1] || cj >= th->sbase[1] + dy) continue;
            if (ck < th->sbase[2] || ck >= th->sbase[2] + dz) continue;
            const u32 nx = th->snode[0], ny = th->snode[1];
            const u32 ii = ci - th->sbase[0];
            const u32 jj = cj - th->sbase[1];
            const u32 kk = ck - th->sbase[2];
            const u32 l0 = (kk * ny + jj) * nx + ii;
            const u32 li[8] = {
                l0, l0 + 1, l0 + 1 + nx, l0 + nx,
                l0 + nx * ny, l0 + 1 + nx * ny,
                l0 + 1 + nx + nx * ny, l0 + nx + nx * ny
            };
            const u32 gnx = th->gnode[0], gny = th->gnode[1];
            for (int q = 0; q < 8; ++q) {
                const u32 ln = li[q];
                if (ln >= th->nnode) { ids.clear(); return 0; }
                const u32 lx = ln % nx;
                const u32 ly = (ln / nx) % ny;
                const u32 lz = ln / (nx * ny);
                ids.push_back(((th->nbase[2] + lz) * gny + th->nbase[1] + ly)
                              * gnx + th->nbase[0] + lx);
            }
            return 8;
        }

        if (!cglob || !coff || !cnode) continue;
        for (u32 c = 0; c < th->ncell; ++c) {
            if (cglob[c] != cell) continue;
            const u32 b0 = coff[c];
            const u32 e0 = coff[c + 1];
            for (u32 k = b0; k < e0; ++k) {
                const u32 ln = cnode[k];
                if (ln >= th->nnode) continue;
                // 没有 node_global 表时局部号就是全局号（老包只有单块）
                ids.push_back(nglob ? nglob[ln] : ln);
            }
            return (u32)ids.size();
        }
    }
    return 0;
}

void ViewerWidget::clear_cell_selection() {
    cell_sel_.clear_all();
    dev_.destroy_geometry(slice_sel_geom_);
    update();
}

// 需求 §二 6 的后半句：把指标映射成颜色之后，还得能把这批单元选出来。
// 扫描单元场，值落在当前过滤区间内的就置位。
int ViewerWidget::select_cells_in_filter() {
    if (!pack_.valid()) return 0;
    const u64 n = pack_.header().cell_count;
    if (n == 0) return 0;

    const float* fv = 0;
    u64 fcount = 0;
    // 优先用当前变量；它不是单元场时再退回第一个单元场。
    // 取值统一走 field_values()，否则局部更新之后这里还在扫 mmap 原值。
    size_t pick = fields_.size();
    if (active_field_ >= 0 && active_field_ < (int)fields_.size() &&
        fields_[(size_t)active_field_].assoc == kAssocCell) {
        pick = (size_t)active_field_;
    }
    for (size_t i = 0; pick == fields_.size() && i < fields_.size(); ++i) {
        if (fields_[i].assoc == kAssocCell) pick = i;
    }
    if (pick < fields_.size()) {
        const FieldRecord* f = pack_.field(fields_[pick].rec);
        if (f && f->type == kFieldScalar && f->comps == 1) {
            fv = field_values(fields_[pick]);
            fcount = f->count;
        }
    }
    if (!fv || fcount == 0) return 0;

    if (cell_sel_.size() != n) cell_sel_.reset(n);
    cell_sel_.clear_all();

    const f64 span = (field_max_ > field_min_) ? ((f64)field_max_ - (f64)field_min_) : 1e-30;
    const f64 lo = (f64)opt_.filter_lo * span + (f64)field_min_;
    const f64 hi = (f64)opt_.filter_hi * span + (f64)field_min_;

    const u64 m = (fcount < n) ? fcount : n;
    u64 cnt = 0;
    for (u64 i = 0; i < m; ++i) {
        const f64 v = (f64)fv[i];
        if (v >= lo && v <= hi) { cell_sel_.set(i, true); ++cnt; }
    }
    cell_sel_.recount();

    // 切片开着的话重建成高亮几何
    if (slice_on_ && gl_ok_) {
        makeCurrent();
        rebuild_slice();
        doneCurrent();
    }
    update();
    std::fprintf(stderr, "[cellsel] selected=%llu of %llu (%.2f%%)\n",
                 (unsigned long long)cnt, (unsigned long long)m,
                 m ? (100.0 * (double)cnt / (double)m) : 0.0);
    return (int)cnt;
}

void ViewerWidget::set_show_normals(bool on) {
    opt_.show_normals = on;
    if (gl_ok_) {
        makeCurrent();
        rebuild_normals();
        doneCurrent();
    }
    update();
}

// 需求 §一 19：法向量缩放后尺寸不变。
// 做法不是把长度烤进顶点（那样会跟着缩放变），而是每帧距离变了就重建一次：
// 长度取当前相机距离的一个固定比例，屏幕上看起来就是等的。
// 面数太多，只从块的面几何里均匀采样一批（最多 2000 条）。
void ViewerWidget::rebuild_normals() {
    if (!gl_ok_) return;
    dev_.destroy_geometry(normal_geom_);
    normal_count_ = 0;
    normals_dist_ = dist_;
    if (!opt_.show_normals || !pack_.valid() || scene_box_.empty()) return;

    const f64 len = (f64)dist_ * 0.035;
    const Vec3d mn = scene_box_.mn;
    const Vec3d ex = scene_box_.extent();
    const f64 pad = len * 1.6;
    const f64 bx = (f64)mn.x - pad, by = (f64)mn.y - pad, bz = (f64)mn.z - pad;
    const f64 exx = ex.x + 2.0 * pad, exy = ex.y + 2.0 * pad, exz = ex.z + 2.0 * pad;

    const u32 kTarget = 2000;
    const u32 nrec = pack_.block_count();
    u32 nblocks = 0;
    for (u32 i = 0; i < nrec; ++i) {
        const BlockRecord* r = pack_.block(i);
        if (r && r->kind == kGeomFace && r->lod == 0 && r->index_bytes) ++nblocks;
    }
    if (nblocks == 0) return;
    u32 per_block = kTarget / nblocks;
    if (per_block < 8) per_block = 8;

    std::vector<u16> verts;
    verts.reserve((size_t)per_block * nblocks * 8);

    auto push_pt = [&](f64 px, f64 py, f64 pz) {
        f64 t;
        t = (px - bx) / exx; if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
        verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (py - by) / exy; if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
        verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (pz - bz) / exz; if (t < 0.0) t = 0.0; if (t > 1.0) t = 1.0;
        verts.push_back((u16)(t * 65535.0 + 0.5));
        verts.push_back(0);
    };

    for (u32 i = 0; i < nrec; ++i) {
        const BlockRecord* r = pack_.block(i);
        if (!r || r->kind != kGeomFace || r->lod != 0 || r->index_bytes == 0) continue;
        const void* vb = pack_.block_vertex(i);
        const void* ib = pack_.block_index(i);
        if (!vb || !ib) continue;
        const u16* vtx = (const u16*)vb;
        const u32 itype = r->index_type;
        const u32 iw = (itype == kIndexU16) ? 2u : 4u;
        const u32 ntris = (u32)(r->index_bytes / (3 * iw));
        if (!ntris) continue;
        const u32 step = (ntris > per_block) ? (ntris / per_block) : 1;
        for (u32 t = 0; t < ntris; t += step) {
            const u32 ia = pack_index_at(ib, itype, (u64)t * 3);
            const u32 ib2 = pack_index_at(ib, itype, (u64)t * 3 + 1);
            const u32 ic = pack_index_at(ib, itype, (u64)t * 3 + 2);
            f64 p[3][3];
            const u32 idx3[3] = { ia, ib2, ic };
            for (int k = 0; k < 3; ++k) {
                const u16* q = vtx + (size_t)idx3[k] * 4;
                for (int c = 0; c < 3; ++c)
                    p[k][c] = r->origin[c] + (f64)q[c] * (f64)r->scale[c];
            }
            const f64 ux = p[1][0] - p[0][0], uy = p[1][1] - p[0][1], uz = p[1][2] - p[0][2];
            const f64 wx = p[2][0] - p[0][0], wy = p[2][1] - p[0][1], wz = p[2][2] - p[0][2];
            f64 nx = uy * wz - uz * wy;
            f64 ny = uz * wx - ux * wz;
            f64 nz = ux * wy - uy * wx;
            const f64 nl = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (nl < 1e-20) continue;
            nx /= nl; ny /= nl; nz /= nl;
            const f64 cx = (p[0][0] + p[1][0] + p[2][0]) / 3.0;
            const f64 cy = (p[0][1] + p[1][1] + p[2][1]) / 3.0;
            const f64 cz = (p[0][2] + p[1][2] + p[2][2]) / 3.0;
            push_pt(cx, cy, cz);
            push_pt(cx + nx * len, cy + ny * len, cz + nz * len);
            ++normal_count_;
        }
    }
    if (verts.empty()) return;

    if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2, 0, 0,
                                     GL_UNSIGNED_INT, normal_geom_) != kOk)
        return;
    normal_geom_.origin = Vec3f((f32)bx, (f32)by, (f32)bz);
    normal_geom_.extent = Vec3f((f32)exx, (f32)exy, (f32)exz);
    std::fprintf(stderr, "[normals] count=%u len=%.4f\n", normal_count_, len);
}

// 需求 §一 13：网格线的两个端点距离小于阈值时用小圆圈标出（极性点）。
// 做法是扫一遍边 L0 的索引，长度低于场景尺度千分之一的边就把两个端点收进来。
void ViewerWidget::build_poles() {
    if (!gl_ok_) return;
    dev_.destroy_geometry(pole_geom_);
    pole_count_ = 0;
    if (!pack_.valid() || scene_box_.empty()) return;

    const Vec3d ex = scene_box_.extent();
    f64 k_scale = 0.0008;
    if (const char* s = std::getenv("MVW_POLE_K")) k_scale = std::atof(s);
    const f64 thresh = (ex.x + ex.y + ex.z) * k_scale;
    const f64 thresh2 = thresh * thresh;

    std::vector<std::pair<u64, Vec3f> > hits;
    for (u32 i = 0; i < pack_.block_count(); ++i) {
        const BlockRecord* e = pack_.block(i);
        if (!e || e->kind != kGeomEdge || e->lod != 0 || e->index_bytes == 0) continue;
        const u32 src_idx = (e->ref_record != 0) ? (e->ref_record - 1) : i;
        const BlockRecord* src = pack_.block(src_idx);
        const void* vb = pack_.block_vertex(src_idx);
        const void* ibraw = pack_.block_index(i);
        if (!src || !vb || !ibraw) continue;
        const u16* v = (const u16*)vb;
        const f64 ox = src->origin[0], oy = src->origin[1], oz = src->origin[2];
        const f64 sx = src->scale[0], sy = src->scale[1], sz = src->scale[2];
        const u32 itype = e->index_type;
        const u64 n = e->index_bytes / ((itype == kIndexU16) ? 2u : 4u);
        for (u64 k = 0; k + 1 < n; k += 2) {
            const u32 a = pack_index_at(ibraw, itype, k);
            const u32 b = pack_index_at(ibraw, itype, k + 1);
            const u16* pa = v + (size_t)a * 4;
            const u16* pb = v + (size_t)b * 4;
            const f64 ax = ox + (f64)pa[0] * sx, ay = oy + (f64)pa[1] * sy, az = oz + (f64)pa[2] * sz;
            const f64 bx = ox + (f64)pb[0] * sx, by = oy + (f64)pb[1] * sy, bz = oz + (f64)pb[2] * sz;
            const f64 dx = ax - bx, dy = ay - by, dz = az - bz;
            if (dx * dx + dy * dy + dz * dz >= thresh2) continue;
            const u16* pt[2] = { pa, pb };
            for (int t = 0; t < 2; ++t) {
                const f64 px = ox + (f64)pt[t][0] * sx;
                const f64 py = oy + (f64)pt[t][1] * sy;
                const f64 pz = oz + (f64)pt[t][2] * sz;
                const u64 key = (((u64)(i64)(px * 1e4)) & 0x1FFFFF) << 42
                             | (((u64)(i64)(py * 1e4)) & 0x1FFFFF) << 21
                             | (((u64)(i64)(pz * 1e4)) & 0x1FFFFF);
                hits.push_back(std::make_pair(key, Vec3f((f32)px, (f32)py, (f32)pz)));
            }
        }
    }
    if (hits.empty()) return;

    std::sort(hits.begin(), hits.end(),
              [](const std::pair<u64, Vec3f>& x, const std::pair<u64, Vec3f>& y) {
                  return x.first < y.first;
              });

    const Vec3d mn = scene_box_.mn;
    f64 exs[3] = { ex.x, ex.y, ex.z };
    for (int k = 0; k < 3; ++k) if (exs[k] < 1e-9) exs[k] = 1e-9;

    std::vector<u16> vq;
    vq.reserve(hits.size() * 4);
    u64 last_key = 0;
    bool first = true;
    for (size_t i = 0; i < hits.size(); ++i) {
        if (!first && hits[i].first == last_key) continue;
        first = false;
        last_key = hits[i].first;
        const Vec3f& p = hits[i].second;
        vq.push_back((u16)(((f64)p.x - mn.x) / exs[0] * 65535.0 + 0.5));
        vq.push_back((u16)(((f64)p.y - mn.y) / exs[1] * 65535.0 + 0.5));
        vq.push_back((u16)(((f64)p.z - mn.z) / exs[2] * 65535.0 + 0.5));
        vq.push_back(0);
    }
    if (vq.empty()) return;

    if (dev_.create_geometry_scratch(vq.data(), (u64)vq.size() * 2, 0, 0,
                                     GL_UNSIGNED_INT, pole_geom_) != kOk)
        return;
    pole_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
    pole_geom_.extent = Vec3f((f32)exs[0], (f32)exs[1], (f32)exs[2]);
    pole_count_ = (u32)(vq.size() / 4);
    std::fprintf(stderr, "[poles] thresh=%.5f count=%u\n", thresh, pole_count_);
}

void ViewerWidget::set_slice(int axis, float pos01, bool on) {
    if (axis < 0) axis = 0;
    if (axis > 2) axis = 2;
    if (pos01 < 0.0f) pos01 = 0.0f;
    if (pos01 > 1.0f) pos01 = 1.0f;
    slice_axis_ = axis;
    slice_pos_ = pos01;
    slice_on_ = on;
    if (!gl_ok_) {
        update();
        return;
    }
    makeCurrent();
    rebuild_slice();
    doneCurrent();
    update();
}

// 任意方向切片：平面 n·p = d，n 不必归一化。
void ViewerWidget::set_slice_plane(float nx, float ny, float nz, float d, bool on) {
    plane_n_[0] = nx;
    plane_n_[1] = ny;
    plane_n_[2] = nz;
    plane_d_ = d;
    slice_any_ = on;
    slice_on_ = on;
    if (!gl_ok_) {
        update();
        return;
    }
    makeCurrent();
    rebuild_slice();
    doneCurrent();
    update();
}

void ViewerWidget::rebuild_slice() {
    if (!gl_ok_) return;
    dev_.destroy_geometry(slice_geom_);
    dev_.destroy_geometry(slice_edge_geom_);
    dev_.destroy_geometry(slice_sel_geom_);
    slice_tri_cell_.clear();
    slice_poly_begin_.clear();
    slice_poly_count_.clear();
    slice_poly_cell_.clear();
    if (!slice_on_) return;
    if (slice_any_) {
        // 非均匀/非结构网格没有 header 参数，只能靠块内单元拓扑切
        if (has_cell_topology()) rebuild_slice_topo(true);
        else                     rebuild_slice_any();
        return;
    }
    if (!slice_available()) {
        if (has_cell_topology()) rebuild_slice_topo(false);
        return;
    }

    const FileHeader& h = pack_.header();
    const u32 axis = (u32)slice_axis_;
    const u32 a1 = (axis + 1) % 3;
    const u32 a2 = (axis + 2) % 3;
    const u32 n1 = h.dim[a1];
    const u32 n2 = h.dim[a2];
    const u32 nl = h.dim[axis];
    if (n1 == 0 || n2 == 0 || nl == 0) return;

    const f64 cs = h.grid_cell;
    const f64 org[3] = { h.grid_origin[0], h.grid_origin[1], h.grid_origin[2] };

    u32 layer = (u32)((f64)slice_pos_ * (f64)nl);
    if (layer >= nl) layer = nl - 1;
    slice_n1_ = n1;
    slice_n2_ = n2;
    slice_layer_ = layer;
    // 切在层中面，避免和边界面共面打架
    const f64 cut = org[axis] + ((f64)layer + 0.5) * cs;

    // 量化基准用场景包围盒
    const Vec3d mn = scene_box_.mn;
    Vec3d ext = scene_box_.extent();
    f64 ex[3] = { ext.x, ext.y, ext.z };
    for (int k = 0; k < 3; ++k) if (ex[k] < 1e-9) ex[k] = 1e-9;

    // 场值：活跃变量。单元场按单元号查，节点场按节点号查（切片顶点就是节点）。
    const bool has_field = (active_field_ >= 0 && active_field_ < (int)fields_.size());
    const bool cell_field = has_field && fields_[(size_t)active_field_].assoc == kAssocCell;
    const bool node_field = has_field && fields_[(size_t)active_field_].assoc == kAssocNode;
    const u32 nx1 = h.dim[0] + 1;
    const u32 ny1 = h.dim[1] + 1;

    const u32 nv = (n1 + 1) * (n2 + 1);
    std::vector<u16> verts((size_t)nv * 4, 0);
    for (u32 j = 0; j <= n2; ++j) {
        for (u32 i = 0; i <= n1; ++i) {
            f64 p[3];
            p[axis] = cut;
            p[a1] = org[a1] + (f64)i * cs;
            p[a2] = org[a2] + (f64)j * cs;
            f64 q[3];
            for (int k = 0; k < 3; ++k) {
                f64 t = (p[k] - (&mn.x)[k]) / ex[k];
                if (t < 0.0) t = 0.0;
                if (t > 1.0) t = 1.0;
                q[k] = t * 65535.0 + 0.5;
            }
            const size_t vi = ((size_t)j * (n1 + 1) + i) * 4;
            verts[vi + 0] = (u16)q[0];
            verts[vi + 1] = (u16)q[1];
            verts[vi + 2] = (u16)q[2];

            if (cell_field || node_field) {
                float t = -1.0f;
                u32 ci[3];
                ci[axis] = layer;
                ci[a1] = (i < n1) ? i : (n1 - 1);
                ci[a2] = (j < n2) ? j : (n2 - 1);
                if (cell_field) {
                    const u64 cell = ((u64)ci[2] * h.dim[1] + (u64)ci[1]) * h.dim[0] + (u64)ci[0];
                    t = field_t_for_cell(cell);
                } else {
                    const u32 ni = (i <= n1) ? i : n1;
                    const u32 nj = (j <= n2) ? j : n2;
                    u32 na[3], nb[3];
                    na[axis] = layer; nb[axis] = layer + 1;
                    na[a1] = nb[a1] = ni;
                    na[a2] = nb[a2] = nj;
                    const u64 ida = ((u64)na[2] * ny1 + (u64)na[1]) * nx1 + (u64)na[0];
                    const u64 idb = ((u64)nb[2] * ny1 + (u64)nb[1]) * nx1 + (u64)nb[0];
                    const float ta = field_t_for_node(ida);
                    const float tb = field_t_for_node(idb);
                    if (ta >= 0.0f && tb >= 0.0f) t = 0.5f * (ta + tb);
                    else if (ta >= 0.0f) t = ta;
                    else if (tb >= 0.0f) t = tb;
                }
                if (t >= 0.0f) verts[vi + 3] = (u16)((f64)t * 65535.0 + 0.5);
            }
        }
    }

    std::vector<u32> idx;
    idx.reserve((size_t)n1 * n2 * 6);
    slice_tri_cell_.reserve((size_t)n1 * n2 * 2);
    slice_poly_begin_.reserve((size_t)n1 * n2);
    slice_poly_count_.reserve((size_t)n1 * n2);
    slice_poly_cell_.reserve((size_t)n1 * n2);
    for (u32 j = 0; j < n2; ++j) {
        for (u32 i = 0; i < n1; ++i) {
            const u32 v00 = j * (n1 + 1) + i;
            const u32 v10 = v00 + 1;
            const u32 v01 = v00 + (n1 + 1);
            const u32 v11 = v01 + 1;
            u32 ci[3];
            ci[axis] = layer;
            ci[a1] = i;
            ci[a2] = j;
            const u64 cell = ((u64)ci[2] * h.dim[1] + (u64)ci[1]) * h.dim[0] + (u64)ci[0];
            idx.push_back(v00); idx.push_back(v10); idx.push_back(v11);
            idx.push_back(v00); idx.push_back(v11); idx.push_back(v01);
            slice_tri_cell_.push_back((u32)cell);
            slice_tri_cell_.push_back((u32)cell);
            slice_poly_begin_.push_back(v00);
            slice_poly_count_.push_back(4);
            slice_poly_cell_.push_back((u32)cell);
        }
    }
    if (idx.empty()) return;

    if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2,
                                     idx.data(), (u64)idx.size() * 4,
                                     GL_UNSIGNED_INT, slice_geom_) != kOk)
        return;
    slice_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
    slice_geom_.extent = Vec3f((f32)ex[0], (f32)ex[1], (f32)ex[2]);

    rebuild_slice_aux_geometry();
    std::fprintf(stderr, "[slice] axis=%u layer=%u quads=%u verts=%u\n",
                 axis, layer, n1 * n2, nv);
}

// 任意方向：逐单元与平面求交，得到 3~6 边形再扇形三角化。
// 用“单元中心到平面的距离 > 半对角线”先剔除，绝大多数单元不进内层。
void ViewerWidget::rebuild_slice_any() {
    dev_.destroy_geometry(slice_edge_geom_);
    dev_.destroy_geometry(slice_sel_geom_);
    slice_tri_cell_.clear();
    slice_poly_begin_.clear();
    slice_poly_count_.clear();
    slice_poly_cell_.clear();
    slice_n1_ = slice_n2_ = 0;
    if (!slice_on_ || !slice_available()) return;

    const FileHeader& h = pack_.header();
    const f64 cs = h.grid_cell;
    const f64 org[3] = { h.grid_origin[0], h.grid_origin[1], h.grid_origin[2] };
    f64 n[3] = { (f64)plane_n_[0], (f64)plane_n_[1], (f64)plane_n_[2] };
    const f64 nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (nl < 1e-9) return;
    n[0] /= nl; n[1] /= nl; n[2] /= nl;
    const f64 d = (f64)plane_d_;

    // 平面内正交基，用于把交点按极角排序
    f64 u[3];
    if (std::fabs(n[0]) < 0.9) { u[0] = 0.0; u[1] = -n[2]; u[2] = n[1]; }
    else { u[0] = n[2]; u[1] = 0.0; u[2] = -n[0]; }
    const f64 ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    if (ul < 1e-9) return;
    u[0] /= ul; u[1] /= ul; u[2] /= ul;
    const f64 w[3] = { n[1] * u[2] - n[2] * u[1],
                       n[2] * u[0] - n[0] * u[2],
                       n[0] * u[1] - n[1] * u[0] };

    const u32 nx = h.dim[0], ny = h.dim[1], nz = h.dim[2];
    const f64 half = cs * 0.8661;

    const Vec3d mn = scene_box_.mn;
    const Vec3d ex = scene_box_.extent();
    f64 exs[3] = { ex.x, ex.y, ex.z };
    for (int t = 0; t < 3; ++t) if (exs[t] < 1e-9) exs[t] = 1e-9;

    std::vector<u16> verts;
    std::vector<u32> idx;
    f64 tmp[18];

    // 场值：使用活跃变量（单元场按单元号；节点场取八个角点平均）
    const bool has_field = (active_field_ >= 0 && active_field_ < (int)fields_.size());
    const bool cell_field = has_field && fields_[(size_t)active_field_].assoc == kAssocCell;
    const bool node_field = has_field && fields_[(size_t)active_field_].assoc == kAssocNode;
    const u32 nx1 = h.dim[0] + 1;
    const u32 ny1 = h.dim[1] + 1;

    f64 cur_sv = 0.0;

    auto push_pt = [&](f64 x, f64 y, f64 z) -> u32 {
        const u32 id = (u32)(verts.size() / 4);
        f64 t;
        t = (x - mn.x) / exs[0]; t = t < 0 ? 0 : (t > 1 ? 1 : t); verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (y - mn.y) / exs[1]; t = t < 0 ? 0 : (t > 1 ? 1 : t); verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (z - mn.z) / exs[2]; t = t < 0 ? 0 : (t > 1 ? 1 : t); verts.push_back((u16)(t * 65535.0 + 0.5));
        verts.push_back((u16)(cur_sv * 65535.0 + 0.5));
        return id;
    };

    static const int E[12][2] = {{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},
                                 {4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
    u32 quads = 0;

    for (u32 k = 0; k < nz; ++k)
    for (u32 j = 0; j < ny; ++j)
    for (u32 i = 0; i < nx; ++i) {
        const f64 cx = org[0] + ((f64)i + 0.5) * cs;
        const f64 cy = org[1] + ((f64)j + 0.5) * cs;
        const f64 cz = org[2] + ((f64)k + 0.5) * cs;
        if (std::fabs(n[0] * cx + n[1] * cy + n[2] * cz - d) > half) continue;

        const u64 cell_id = ((u64)k * h.dim[1] + j) * h.dim[0] + i;
        cur_sv = 0.0;
        if (cell_field) {
            const float t = field_t_for_cell(cell_id);
            if (t >= 0.0f) cur_sv = (f64)t;
        } else if (node_field) {
            float sum = 0.0f;
            int cnt = 0;
            for (int c = 0; c < 8; ++c) {
                const u32 ii = i + (u32)(c & 1);
                const u32 jj = j + (u32)((c >> 1) & 1);
                const u32 kk = k + (u32)((c >> 2) & 1);
                const u64 node = ((u64)kk * ny1 + (u64)jj) * nx1 + (u64)ii;
                const float t = field_t_for_node(node);
                if (t >= 0.0f) { sum += t; ++cnt; }
            }
            if (cnt > 0) cur_sv = (f64)(sum / (float)cnt);
        }

        f64 dist[8];
        for (int c = 0; c < 8; ++c) {
            const f64 px = org[0] + ((f64)i + (c & 1)) * cs;
            const f64 py = org[1] + ((f64)j + ((c >> 1) & 1)) * cs;
            const f64 pz = org[2] + ((f64)k + ((c >> 2) & 1)) * cs;
            dist[c] = n[0] * px + n[1] * py + n[2] * pz - d;
        }
        u32 np = 0;
        for (int e = 0; e < 12 && np < 6; ++e) {
            const int a = E[e][0], b = E[e][1];
            if ((dist[a] < 0.0) == (dist[b] < 0.0)) continue;
            const f64 t = dist[a] / (dist[a] - dist[b]);
            const f64 ax = org[0] + ((f64)i + (a & 1)) * cs;
            const f64 ay = org[1] + ((f64)j + ((a >> 1) & 1)) * cs;
            const f64 az = org[2] + ((f64)k + ((a >> 2) & 1)) * cs;
            const f64 bx = org[0] + ((f64)i + (b & 1)) * cs;
            const f64 by = org[1] + ((f64)j + ((b >> 1) & 1)) * cs;
            const f64 bz = org[2] + ((f64)k + ((b >> 2) & 1)) * cs;
            tmp[np * 3 + 0] = ax + (bx - ax) * t;
            tmp[np * 3 + 1] = ay + (by - ay) * t;
            tmp[np * 3 + 2] = az + (bz - az) * t;
            ++np;
        }
        if (np < 3) continue;

        f64 gx = 0, gy = 0, gz = 0;
        for (u32 t2 = 0; t2 < np; ++t2) { gx += tmp[t2*3]; gy += tmp[t2*3+1]; gz += tmp[t2*3+2]; }
        gx /= (f64)np; gy /= (f64)np; gz /= (f64)np;

        f64 ang[6];
        for (u32 t2 = 0; t2 < np; ++t2) {
            const f64 px = tmp[t2*3] - gx, py = tmp[t2*3+1] - gy, pz = tmp[t2*3+2] - gz;
            ang[t2] = std::atan2(px*w[0] + py*w[1] + pz*w[2],
                                 px*u[0] + py*u[1] + pz*u[2]);
        }
        u32 ord[6];
        for (u32 t2 = 0; t2 < np; ++t2) ord[t2] = t2;
        for (u32 a2 = 0; a2 < np; ++a2)
            for (u32 b2 = a2 + 1; b2 < np; ++b2)
                if (ang[ord[b2]] < ang[ord[a2]]) { const u32 tt = ord[a2]; ord[a2] = ord[b2]; ord[b2] = tt; }

        u32 base_id = 0, prev_id = 0;
        for (u32 t2 = 0; t2 < np; ++t2) {
            const u32 o = ord[t2];
            const u32 id = push_pt(tmp[o*3], tmp[o*3+1], tmp[o*3+2]);
            if (t2 == 0) base_id = id;
            else if (t2 == 1) prev_id = id;
            else {
                idx.push_back(base_id);
                idx.push_back(prev_id);
                idx.push_back(id);
                slice_tri_cell_.push_back((u32)cell_id);
                prev_id = id;
            }
        }
        slice_poly_begin_.push_back(base_id);
        slice_poly_count_.push_back(np);
        slice_poly_cell_.push_back((u32)cell_id);
        ++quads;
    }

    if (idx.empty()) return;
    if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2,
                                     idx.data(), (u64)idx.size() * 4,
                                     GL_UNSIGNED_INT, slice_geom_) != kOk)
        return;
    slice_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
    slice_geom_.extent = Vec3f((f32)exs[0], (f32)exs[1], (f32)exs[2]);
    rebuild_slice_aux_geometry();
    std::fprintf(stderr, "[slice-any] n=(%.2f,%.2f,%.2f) d=%.3f faces=%u\n",
                 n[0], n[1], n[2], d, quads);
}

// ---------------------------------------------------------------------------
// 靠块内单元拓扑切片。均匀结构网格能靠 header 参数隐式生成，弯曲结构网格与
// 非结构网格没有这条路，只能逐单元求截面。
//
// 每个单元：把平面与「所有节点对的连线」求交，交点全落在截面凸包内，
// 投影到平面后取二维凸包再扇形三角化。这样不必知道单元是四面体、六面体
// 还是多面体，也不需要存每个单元的边表；凸包会自动丢掉内部的对角线交点。
// ---------------------------------------------------------------------------
void ViewerWidget::rebuild_slice_topo(bool any_plane) {
    dev_.destroy_geometry(slice_geom_);
    dev_.destroy_geometry(slice_edge_geom_);
    dev_.destroy_geometry(slice_sel_geom_);
    slice_tri_cell_.clear();
    slice_poly_begin_.clear();
    slice_poly_count_.clear();
    slice_poly_cell_.clear();
    slice_n1_ = slice_n2_ = 0;
    if (!slice_on_) return;

    f64 n[3] = { 0.0, 0.0, 1.0 };
    f64 d = 0.0;
    if (any_plane) {
        n[0] = plane_n_[0]; n[1] = plane_n_[1]; n[2] = plane_n_[2];
        const f64 nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (nl < 1e-9) return;
        n[0] /= nl; n[1] /= nl; n[2] /= nl;
        d = plane_d_;
    } else {
        const int axis = (slice_axis_ < 0) ? 0 : (slice_axis_ > 2 ? 2 : slice_axis_);
        n[0] = n[1] = n[2] = 0.0;
        n[axis] = 1.0;
        const f64 lo = (&scene_box_.mn.x)[axis];
        const f64 hi = (&scene_box_.mx.x)[axis];
        d = lo + (hi - lo) * (f64)slice_pos_;
    }

    const Vec3d mn = scene_box_.mn;
    const Vec3d ex = scene_box_.extent();
    f64 exs[3] = { ex.x, ex.y, ex.z };
    for (int t = 0; t < 3; ++t) if (exs[t] < 1e-9) exs[t] = 1e-9;

    // 平面内正交基
    f64 u[3];
    if (std::fabs(n[0]) < 0.9) { u[0] = 0.0; u[1] = -n[2]; u[2] = n[1]; }
    else { u[0] = n[2]; u[1] = 0.0; u[2] = -n[0]; }
    const f64 ul = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    if (ul < 1e-9) return;
    u[0] /= ul; u[1] /= ul; u[2] /= ul;
    const f64 w[3] = { n[1] * u[2] - n[2] * u[1],
                       n[2] * u[0] - n[0] * u[2],
                       n[0] * u[1] - n[1] * u[0] };

    const bool has_field = (active_field_ >= 0 && active_field_ < (int)fields_.size());
    const bool cell_field = has_field && fields_[(size_t)active_field_].assoc == kAssocCell;
    const bool node_field = has_field && fields_[(size_t)active_field_].assoc == kAssocNode;

    std::vector<u16> verts;
    std::vector<u32> idx;
    std::vector<f64> P;
    std::vector<f64> dist;
    std::vector<f64> hit;
    std::vector<u32> ord, hull;
    struct P2 { f64 x, y; };
    std::vector<P2> pts;
    f64 cur_sv = 0.0;
    u32 polys = 0;

    auto push_pt = [&](f64 x, f64 y, f64 z) -> u32 {
        const u32 id = (u32)(verts.size() / 4);
        f64 t;
        t = (x - mn.x) / exs[0]; t = t < 0 ? 0 : (t > 1 ? 1 : t);
        verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (y - mn.y) / exs[1]; t = t < 0 ? 0 : (t > 1 ? 1 : t);
        verts.push_back((u16)(t * 65535.0 + 0.5));
        t = (z - mn.z) / exs[2]; t = t < 0 ? 0 : (t > 1 ? 1 : t);
        verts.push_back((u16)(t * 65535.0 + 0.5));
        verts.push_back((u16)(cur_sv * 65535.0 + 0.5));
        return id;
    };

    const f64 eps2 = 1e-12 * (exs[0] * exs[0] + exs[1] * exs[1] + exs[2] * exs[2]);
    const u32 nb = (u32)geoms_.size();

    for (u32 b = 0; b < nb; ++b) {
        const CellTopoAux* th = 0;
        const BlockRecord* rec = 0;
        const u16* pos = 0;
        const u32* coff = 0;
        const u32* cnode = 0;
        const u32* cglob = 0;
        const u32* nglob = 0;
        if (!cell_topology(b, &th, &rec, &pos, &coff, &cnode, &cglob, &nglob)) continue;

        // v11：结构化记录的连接与全局号不存在，按索引空间在块内临时展开。
        // 展开规模就是本块单元数，用完即释放，不进包、不常驻。
        std::vector<u32> soff, snode, sglob, snglob;
        u32 ncell_b = th->ncell;
        if (th->format == 1) {
            const u32 dx = th->sdim[0], dy = th->sdim[1], dz = th->sdim[2];
            const u32 nxb = th->snode[0], nyb = th->snode[1];
            if (dx == 0 || dy == 0 || dz == 0 || nxb == 0 || nyb == 0) continue;
            ncell_b = dx * dy * dz;
            snglob.resize(th->nnode);
            for (u32 kk = 0; kk < th->snode[2]; ++kk)
                for (u32 jj = 0; jj < nyb; ++jj)
                    for (u32 ii = 0; ii < nxb; ++ii) {
                        const u32 l = (kk * nyb + jj) * nxb + ii;
                        snglob[l] = ((th->nbase[2] + kk) * th->gnode[1] + th->nbase[1] + jj)
                                    * th->gnode[0] + th->nbase[0] + ii;
                    }
            soff.resize((size_t)ncell_b + 1);
            snode.resize((size_t)ncell_b * 8);
            sglob.resize(ncell_b);
            u32 off = 0;
            for (u32 c = 0; c < ncell_b; ++c) {
                const u32 ii = c % dx;
                const u32 jj = (c / dx) % dy;
                const u32 kk = c / (dx * dy);
                const u32 l0 = (kk * nyb + jj) * nxb + ii;
                const u32 li[8] = {
                    l0, l0 + 1, l0 + 1 + nxb, l0 + nxb,
                    l0 + nxb * nyb, l0 + 1 + nxb * nyb,
                    l0 + 1 + nxb + nxb * nyb, l0 + nxb + nxb * nyb
                };
                for (int q = 0; q < 8; ++q) snode[(size_t)c * 8 + q] = li[q];
                soff[c] = off;
                off += 8;
                sglob[c] = ((th->sbase[2] + kk) * th->gcell[1] + th->sbase[1] + jj)
                           * th->gcell[0] + th->sbase[0] + ii;
            }
            soff[ncell_b] = off;
            coff = soff.data();
            cnode = snode.data();
            cglob = sglob.data();
            nglob = snglob.data();
        }

        // 块包围盒预筛：八个角点同号就不碰
        {
            f64 dmin = 1e300, dmax = -1e300;
            for (int c = 0; c < 8; ++c) {
                f64 p[3];
                p[0] = (c & 1) ? rec->bbox[3] : rec->bbox[0];
                p[1] = (c & 2) ? rec->bbox[4] : rec->bbox[1];
                p[2] = (c & 4) ? rec->bbox[5] : rec->bbox[2];
                const f64 dd = n[0] * p[0] + n[1] * p[1] + n[2] * p[2] - d;
                if (dd < dmin) dmin = dd;
                if (dd > dmax) dmax = dd;
            }
            if (dmin > 0.0 || dmax < 0.0) continue;
        }

        const f64 ox = rec->origin[0], oy = rec->origin[1], oz = rec->origin[2];
        const f64 sx = rec->scale[0], sy = rec->scale[1], sz = rec->scale[2];

        for (u32 c = 0; c < ncell_b; ++c) {
            const u32 b0 = coff[c];
            const u32 e0 = coff[c + 1];
            const u32 npe = (e0 > b0) ? (e0 - b0) : 0;
            if (npe < 3 || npe > 32) continue;

            P.resize((size_t)npe * 3);
            dist.resize(npe);
            f64 cmin = 1e300, cmax = -1e300;
            bool bad = false;
            for (u32 k = 0; k < npe; ++k) {
                const u32 ln = cnode[b0 + k];
                if (ln >= th->nnode) { bad = true; break; }
                const f64 px = ox + (f64)pos[(size_t)ln * 3 + 0] * sx;
                const f64 py = oy + (f64)pos[(size_t)ln * 3 + 1] * sy;
                const f64 pz = oz + (f64)pos[(size_t)ln * 3 + 2] * sz;
                P[(size_t)k * 3 + 0] = px;
                P[(size_t)k * 3 + 1] = py;
                P[(size_t)k * 3 + 2] = pz;
                const f64 dd = n[0] * px + n[1] * py + n[2] * pz - d;
                dist[k] = dd;
                if (dd < cmin) cmin = dd;
                if (dd > cmax) cmax = dd;
            }
            if (bad) continue;
            if (cmin > 0.0 || cmax < 0.0) continue;

            // 所有异号节点对的连线与平面的交点；去重
            hit.clear();
            for (u32 a = 0; a < npe; ++a) {
                for (u32 bb = a + 1; bb < npe; ++bb) {
                    if ((dist[a] < 0.0) == (dist[bb] < 0.0)) continue;
                    const f64 t = dist[a] / (dist[a] - dist[bb]);
                    const f64 x = P[(size_t)a * 3 + 0] + (P[(size_t)bb * 3 + 0] - P[(size_t)a * 3 + 0]) * t;
                    const f64 y = P[(size_t)a * 3 + 1] + (P[(size_t)bb * 3 + 1] - P[(size_t)a * 3 + 1]) * t;
                    const f64 z = P[(size_t)a * 3 + 2] + (P[(size_t)bb * 3 + 2] - P[(size_t)a * 3 + 2]) * t;
                    bool dup = false;
                    for (size_t q = 0; q + 2 < hit.size(); q += 3) {
                        const f64 dx = hit[q] - x, dy = hit[q + 1] - y, dz = hit[q + 2] - z;
                        if (dx * dx + dy * dy + dz * dz <= eps2) { dup = true; break; }
                    }
                    if (dup) continue;
                    hit.push_back(x); hit.push_back(y); hit.push_back(z);
                }
            }
            const size_t np = hit.size() / 3;
            if (np < 3) continue;

            // 投影到平面二维，取凸包
            pts.resize(np);
            ord.resize(np);
            for (size_t q = 0; q < np; ++q) {
                const f64 px = hit[q * 3], py = hit[q * 3 + 1], pz = hit[q * 3 + 2];
                pts[q].x = px * u[0] + py * u[1] + pz * u[2];
                pts[q].y = px * w[0] + py * w[1] + pz * w[2];
                ord[q] = (u32)q;
            }
            std::sort(ord.begin(), ord.end(), [&](u32 a, u32 bb) {
                if (pts[a].x != pts[bb].x) return pts[a].x < pts[bb].x;
                return pts[a].y < pts[bb].y;
            });
            // 共线阈值：面积量级，坐标是世界尺度（投影后），1e-12 足够滤掉数值噪声，
            // 又不至于把真实的尖角削掉。不滤的话截面边上会多出一堆冗余顶点。
            const f64 kCollinear = 1e-12;
            hull.assign(np * 2 + 2, 0);
            size_t kk = 0;
            for (size_t q = 0; q < np; ++q) {
                while (kk >= 2) {
                    const P2& o = pts[hull[kk - 2]];
                    const P2& a2 = pts[hull[kk - 1]];
                    const P2& b2 = pts[ord[q]];
                    const f64 cr = (a2.x - o.x) * (b2.y - o.y) - (a2.y - o.y) * (b2.x - o.x);
                    if (cr > kCollinear) break;
                    --kk;
                }
                hull[kk++] = ord[q];
            }
            const size_t lower_done = kk + 1;
            for (size_t q = np - 1; q-- > 0; ) {
                while (kk >= lower_done) {
                    const P2& o = pts[hull[kk - 2]];
                    const P2& a2 = pts[hull[kk - 1]];
                    const P2& b2 = pts[ord[q]];
                    const f64 cr = (a2.x - o.x) * (b2.y - o.y) - (a2.y - o.y) * (b2.x - o.x);
                    if (cr > kCollinear) break;
                    --kk;
                }
                hull[kk++] = ord[q];
            }
            if (kk < 4) continue;         // 至少 3 个不同点（末位与首位重复）
            hull.resize(kk - 1);

            // 标量：单元场直接取；节点场取单元各节点平均
            cur_sv = 0.0;
            if (cell_field) {
                const float t = field_t_for_cell(cglob[c]);
                if (t >= 0.0f) cur_sv = (f64)t;
            } else if (node_field && nglob) {
                float sum = 0.0f;
                int cnt = 0;
                for (u32 k = 0; k < npe; ++k) {
                    const u32 ln = cnode[b0 + k];
                    if (ln >= th->nnode) continue;
                    const float t = field_t_for_node(nglob[ln]);
                    if (t >= 0.0f) { sum += t; ++cnt; }
                }
                if (cnt > 0) cur_sv = (f64)(sum / (float)cnt);
            }

            const u32 base_id = push_pt(hit[hull[0] * 3], hit[hull[0] * 3 + 1], hit[hull[0] * 3 + 2]);
            u32 prev_id = 0;
            for (size_t q = 1; q < hull.size(); ++q) {
                const u32 id = push_pt(hit[hull[q] * 3], hit[hull[q] * 3 + 1], hit[hull[q] * 3 + 2]);
                if (q == 1) { prev_id = id; continue; }
                idx.push_back(base_id);
                idx.push_back(prev_id);
                idx.push_back(id);
                slice_tri_cell_.push_back(cglob[c]);
                prev_id = id;
            }
            slice_poly_begin_.push_back(base_id);
            slice_poly_count_.push_back((u32)hull.size());
            slice_poly_cell_.push_back(cglob[c]);
            ++polys;
        }
    }

    if (idx.empty()) {
        std::fprintf(stderr, "[slice-topo] 平面上没有单元\n");
        return;
    }
    if (dev_.create_geometry_scratch(verts.data(), (u64)verts.size() * 2,
                                     idx.data(), (u64)idx.size() * 4,
                                     GL_UNSIGNED_INT, slice_geom_) != kOk)
        return;
    slice_geom_.origin = Vec3f((f32)mn.x, (f32)mn.y, (f32)mn.z);
    slice_geom_.extent = Vec3f((f32)exs[0], (f32)exs[1], (f32)exs[2]);
    rebuild_slice_aux_geometry();
    std::fprintf(stderr, "[slice-topo] n=(%.2f,%.2f,%.2f) d=%.3f cells=%u verts=%u\n",
                 n[0], n[1], n[2], d, polys, (unsigned)(verts.size() / 4));
}

// ---------------------------------------------------------------------------
// 切片的辅助几何：单元棱 + 选中单元高亮。
// 三条切片路径（轴向、任意方向、单元拓扑）都会填好同一套截面表：
//   slice_tri_cell_   每个三角形属于哪个全局单元（拾取用）
//   slice_poly_*      每个截面多边形的顶点起点/点数/单元号（棱与高亮用）
// 这里只读表，不再关心截面是哪种方式生成的。
// ---------------------------------------------------------------------------
void ViewerWidget::rebuild_slice_aux_geometry() {
    if (!gl_ok_) return;
    dev_.destroy_geometry(slice_edge_geom_);
    dev_.destroy_geometry(slice_sel_geom_);
    if (slice_poly_cell_.empty() || slice_geom_.vao == 0) return;

    // 单元棱：截面多边形的边界。与切片共用顶点缓冲，显存里只有一份顶点。
    if (opt_.slice_cell_edges) {
        std::vector<u32> eidx;
        eidx.reserve(slice_poly_cell_.size() * 8);
        for (size_t i = 0; i < slice_poly_cell_.size(); ++i) {
            const u32 b = slice_poly_begin_[i];
            const u32 n = slice_poly_count_[i];
            if (n < 2) continue;
            for (u32 k = 0; k < n; ++k) {
                eidx.push_back(b + k);
                eidx.push_back(b + (k + 1) % n);
            }
        }
        if (!eidx.empty() &&
            dev_.create_geometry_shared(slice_geom_, eidx.data(), (u64)eidx.size() * 4,
                                        GL_UNSIGNED_INT, slice_edge_geom_) == kOk) {
            slice_edge_geom_.origin = slice_geom_.origin;
            slice_edge_geom_.extent = slice_geom_.extent;
        }
    }

    // 选中单元：把对应多边形重新三角化，盖上高亮色
    if (cell_sel_.size() == 0) return;
    std::vector<u32> sidx;
    sidx.reserve(slice_poly_cell_.size() * 6);
    for (size_t i = 0; i < slice_poly_cell_.size(); ++i) {
        const u32 cell = slice_poly_cell_[i];
        if (cell >= cell_sel_.size() || !cell_sel_.test(cell)) continue;
        const u32 b = slice_poly_begin_[i];
        const u32 n = slice_poly_count_[i];
        for (u32 k = 1; k + 1 < n; ++k) {
            sidx.push_back(b);
            sidx.push_back(b + k);
            sidx.push_back(b + k + 1);
        }
    }
    if (sidx.empty()) return;
    if (dev_.create_geometry_shared(slice_geom_, sidx.data(), (u64)sidx.size() * 4,
                                    GL_UNSIGNED_INT, slice_sel_geom_) == kOk) {
        slice_sel_geom_.origin = slice_geom_.origin;
        slice_sel_geom_.extent = slice_geom_.extent;
    }
}

u32 ViewerWidget::slice_cell_of_tri(u32 prim) const {
    if (prim < slice_tri_cell_.size()) return slice_tri_cell_[prim];
    return 0xFFFFFFFFu;
}

void ViewerWidget::paintGL() {
    const f32 bg[4] = { 0.08f, 0.09f, 0.11f, 1.0f };
    if (!gl_ok_) return;

    const int w = width() * devicePixelRatio();
    const int h = height() * devicePixelRatio();
    dev_.begin_frame(w, h, bg);

    const Mat4 vp = current_vp();
    dev_.set_view_proj(vp);

    const float cp = std::cos(pitch_), sp = std::sin(pitch_);
    const Vec3f eye(target_[0] + dist_ * cp * std::cos(yaw_),
                    target_[1] + dist_ * sp,
                    target_[2] + dist_ * cp * std::sin(yaw_));

    draw_frame(vp);

    // 选择联动：选中的面用拓扑表把它的边取出来画高亮线。
    // 放在 draw_frame 之后，确保不被块几何盖住。
    if (link_dirty_) {
        link_dirty_ = false;
        rebuild_link_geometry();
    }
    if (link_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;
        st.line_width = 2.0f;
        st.color[0] = 1.00f; st.color[1] = 0.55f; st.color[2] = 0.15f; st.color[3] = 1.0f;
        st.depth_test = false;   // 选中高亮不被遮挡，才能看到选到了什么
        dev_.draw_styled(link_geom_, kPrimLines, st);
    }

    // 选中单元的角点（「单元的点」勾选时才有几何）
    if (link_point_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;
        st.point_shape = kPointRing;
        st.point_size = 8.0f;
        st.color[0] = 1.00f; st.color[1] = 0.80f; st.color[2] = 0.30f; st.color[3] = 1.0f;
        st.depth_test = false;
        dev_.draw_styled(link_point_geom_, kPrimPoints, st);
    }

    // 坐标系（需求 §一 12）：三轴落在 pivot 上，长度按相机距离缩放，
    // 因此屏幕尺寸恒定（与需求 §一 19 的"缩放后尺寸不变"同一条思路）。
    if (opt_.show_axes) {
        const f32 axis_len = dist_ * 0.15f;
        const f32 ax_col[3][4] = {
            { 0.92f, 0.36f, 0.36f, 1.0f },
            { 0.42f, 0.85f, 0.42f, 1.0f },
            { 0.38f, 0.60f, 0.96f, 1.0f }
        };
        for (int a = 0; a < 3; ++a) {
            if (!axis_geom_[a].vao) continue;
            GeometryHandle gh = axis_geom_[a];
            gh.origin = Vec3f(target_[0], target_[1], target_[2]);
            gh.extent = Vec3f(a == 0 ? axis_len : 1e-6f,
                              a == 1 ? axis_len : 1e-6f,
                              a == 2 ? axis_len : 1e-6f);
            DrawStyle st;
            st.color[0] = ax_col[a][0]; st.color[1] = ax_col[a][1];
            st.color[2] = ax_col[a][2]; st.color[3] = 1.0f;
            st.alpha = 1.0f;
            st.line_width = 2.0f;
            st.shade = kShadeFlat;
            st.depth_test = false;     // gizmo 总在最前面，不被蒙住
            dev_.draw_styled(gh, kPrimLines, st);
        }
    }

    // 选中 / 悬停对象的包围盒高亮（需求 §一 14：按 ID 设置临时显示状态）
    {
        const f32 hover_col[4]  = { 1.00f, 0.78f, 0.25f, 1.0f };
        DrawStyle st;
        st.shade = kShadeFlat;
        st.line_width = 2.0f;

        if (hover_.hit && hover_.kind == kPickBlock && hover_.block_id < block_box_geom_.size()
            && block_box_geom_[hover_.block_id].vao) {
            st.color[0] = hover_col[0]; st.color[1] = hover_col[1];
            st.color[2] = hover_col[2]; st.color[3] = 1.0f;
            dev_.draw_styled(block_box_geom_[hover_.block_id], kPrimLines, st);
        }
        // 选中对象的呈现：面/线/点在 draw_frame 里换成高亮色重绘自身，
        // 单元由 link_geom_ 画 12 条棱。这里不再额外画包围盒，
        // 否则选一个面会同时出现“面变橙”和“整块一个大框”。
    }

    dev_.end_frame();
    last_frame_ms_ = (float)dev_.last_frame_ms();

    // FPS
    const double t = mvw::now_seconds();
    if (last_t_ > 0.0) {
        const double dt = t - last_t_;
        if (dt > 1e-6) fps_ = (float)(1.0 / dt);
    }
    last_t_ = t;
}

void ViewerWidget::draw_frame(const Mat4& vp) {
    // 调度结果存到成员里：拾取要用同一批块与同一级 LOD，否则 ID 与画面对不上
    sched_.update(vp, Vec3f(target_[0] + dist_ * std::cos(pitch_) * std::cos(yaw_),
                            target_[1] + dist_ * std::sin(pitch_),
                            target_[2] + dist_ * std::cos(pitch_) * std::sin(yaw_)),
                  2, last_reqs_);
    last_stats_ = sched_.stats();
    const std::vector<LodRequest>& reqs = last_reqs_;

    const bool want_faces = opt_.show_faces;
    // 全局面模式只是默认值：每个面组按“该实体的有效模式”判断（实体覆盖 > 全局）
    const bool global_wire = (opt_.face_mode == kFaceWire);
    const bool want_edges = opt_.show_edges || global_wire;
    // 非结构网格没有单独的边几何，全局线框模式直接把三角形的边画出来（旧行为）
    const bool wire_faces = global_wire && edge_geom_missing_;

    // 渐变范围取整个场景包围盒
    f32 gmin[3] = { 0, 0, 0 }, gmax[3] = { 1, 1, 1 };
    if (!scene_box_.empty()) {
        gmin[0] = (f32)scene_box_.mn.x; gmin[1] = (f32)scene_box_.mn.y; gmin[2] = (f32)scene_box_.mn.z;
        gmax[0] = (f32)scene_box_.mx.x; gmax[1] = (f32)scene_box_.mx.y; gmax[2] = (f32)scene_box_.mx.z;
    }

    DrawStyle faceSt;
    faceSt.shade = (opt_.face_mode == kFaceLit) ? kShadeLit : kShadeFlat;
    faceSt.gradient = opt_.grad_face;
    faceSt.scalar_mode = opt_.colormap ? 1 : 0;
    faceSt.filter_on = opt_.filter_on ? 1 : 0;
    faceSt.filter_lo = opt_.filter_lo;
    faceSt.filter_hi = opt_.filter_hi;
    faceSt.alpha = opt_.face_alpha;
    faceSt.depth_write = (opt_.face_alpha >= 0.999f);
    faceSt.color[3] = 1.0f;
    faceSt.grad_min[0] = gmin[0]; faceSt.grad_min[1] = gmin[1]; faceSt.grad_min[2] = gmin[2];
    faceSt.grad_max[0] = gmax[0]; faceSt.grad_max[1] = gmax[1]; faceSt.grad_max[2] = gmax[2];
    faceSt.color2[0] = 0.98f; faceSt.color2[1] = 0.55f; faceSt.color2[2] = 0.22f; faceSt.color2[3] = 1.0f;

    DrawStyle edgeSt;
    edgeSt.shade = kShadeFlat;
    // 诊断开关：MVW_NO_EDGE_DEPTH=1 时线不做深度测试，用来区分
    // “线段被面挡”还是“线数据本身缺”。
    if (std::getenv("MVW_NO_EDGE_DEPTH")) edgeSt.depth_test = false;
    edgeSt.gradient = opt_.grad_edge;
    edgeSt.grad_min[0] = gmin[0]; edgeSt.grad_min[1] = gmin[1]; edgeSt.grad_min[2] = gmin[2];
    edgeSt.grad_max[0] = gmax[0]; edgeSt.grad_max[1] = gmax[1]; edgeSt.grad_max[2] = gmax[2];
    edgeSt.color[0] = 0.30f; edgeSt.color[1] = 0.38f; edgeSt.color[2] = 0.47f; edgeSt.color[3] = 1.0f;
    edgeSt.color2[0] = 0.85f; edgeSt.color2[1] = 0.85f; edgeSt.color2[2] = 0.95f; edgeSt.color2[3] = 1.0f;
    if (std::getenv("MVW_EDGE_RED")) {
        edgeSt.color[0] = 1.0f; edgeSt.color[1] = 0.0f; edgeSt.color[2] = 0.0f;
    }
    // 离散点线（需求 §一 7）：只改线的样式，面/点用各自的 DrawStyle，默认 dotted=0。
    edgeSt.dotted = opt_.line_dotted ? 1 : 0;
    edgeSt.dot_period = (float)opt_.line_dot_px;

    DrawStyle pointSt;
    pointSt.shade = kShadeFlat;
    pointSt.point_shape = opt_.point_shape;
    pointSt.point_size = opt_.point_size;
    pointSt.color[0] = 0.92f; pointSt.color[1] = 0.62f; pointSt.color[2] = 0.28f; pointSt.color[3] = 1.0f;

    // 透明面不再看全局 face_alpha 一个开关：逐实体 alpha 之后，
    // 是否延后由每个面组自己的有效 alpha 决定（见 pass 0 与末尾的透明队列）。

    // 抽稀级别全局统一（绘制与拾取共用同一份计算）
    const int edge_lod_k = compute_edge_lod();
    last_edge_lod_ = edge_lod_k;

    // 分两遍：先所有块的面，再所有块的线/点。
    // 相邻块在交界处各有一份共面的边界面，面与线逐块交错画时，
    // 后一个块的面会在深度上抢掉前一个块的线，画面上一段段断口。
    // 面全部画完再画线，线的深度仍然正确，但不会再被同面抢掉。
    // 实体显隐：网格面/网格线/网格点各自有实体 id，实体树里可以分开勾
    auto ent_visible = [this](u32 e) -> bool {
        if (e >= entity_visible_.size()) return true;
        return entity_visible_[(size_t)e] != 0;
    };

    // ---- 点抽稀（R5）：全局抽样预算 ----
    // demo.mvpack 约 90 万节点，4px 点精灵全画会覆盖 97% 的视口（实测），
    // 看起来就是整屏橙色。这里按“本帧要画的所有点数”算一个 GPU 端步长：
    // 只保留 gl_VertexID % stride == 0 的点，CPU 数据与点大小都不动。
    //
    // 这是全局预算：近景也不再全量（Full LOD 块同样抽样），否则 demo 在
    // dist_scale=0.30 时几乎所有块都是 Full，会再次铺满整个视口。
    // 需要全量点时用 MVW_POINT_BUDGET=2000000 之类把预算调大。
    //
    // 预算 20000：demo 的 03 步实测点橙色占 11.4%、背景占 76.5%，
    // 既能看到点分布，又不糊屏；60000 时点色升到 28.9%，明显过密。
    static const size_t kPointBudget = 20000;
    size_t point_budget = kPointBudget;
    if (const char* e = std::getenv("MVW_POINT_BUDGET")) {
        const long v = std::atol(e);
        if (v > 0) point_budget = (size_t)v;
    }
    size_t point_total = 0;
    if (opt_.show_points) {
        for (size_t i = 0; i < reqs.size(); ++i) {
            const u32 b = reqs[i].block;
            if (b >= geoms_.size()) continue;
            const GeomSet& g = geoms_[b];
            if (!g.point.vao || !ent_visible(g.ent_point)) continue;
            point_total += (size_t)g.point.index_count;
        }
    }
    int point_stride = 1;
    if (point_total > point_budget) {
        point_stride = (int)((point_total + point_budget - 1) / point_budget);
    }
    if (point_stride < 1) point_stride = 1;
    // 只在显式打开调试时打印；total=0 表示没有可画的点，不打印。
    if (std::getenv("MVW_POINT_DEBUG") && point_total > 0) {
        static unsigned long long dbg_total = ~0ull;
        static int dbg_stride = -1;
        static unsigned long long dbg_budget = ~0ull;
        if (dbg_total != (unsigned long long)point_total ||
            dbg_stride != point_stride ||
            dbg_budget != (unsigned long long)point_budget) {
            std::fprintf(stderr, "[points] total=%llu stride=%d budget=%llu\n",
                         (unsigned long long)point_total, point_stride,
                         (unsigned long long)point_budget);
            dbg_total = (unsigned long long)point_total;
            dbg_stride = point_stride;
            dbg_budget = (unsigned long long)point_budget;
        }
    }

    for (int pass = 0; pass < 2; ++pass) {
        // 旧的“全局线框 + 非结构网格”回退会在面开关关闭时也画三角形线框，
        // 这里保留同一门槛，避免改变既有 --shot 行为。
        if (pass == 0 && !(want_faces || wire_faces)) continue;
        // pass 1 除了线/点，还要画“逐实体线框”的面组：面全部画完才画线，
        // 不能因为全局 show_edges=false 就把这一遍整个跳过。
        if (pass == 1 && !(want_edges || opt_.show_points || !entity_styles_.empty())) continue;

        for (size_t i = 0; i < reqs.size(); ++i) {
            const u32 b = reqs[i].block;
            if (b >= geoms_.size()) continue;
            const GeomSet& g = geoms_[b];

            int lod = 2 - (int)reqs[i].lod;
            if (lod > 2) lod = 2;
            if (lod < 0) lod = 0;

            if (pass == 0 && !g.faces.empty()) {
                // 一个块可能有多个 BC 面组，逐个画
                for (size_t fi = 0; fi < g.faces.size(); ++fi) {
                    const FaceGroup& fg = g.faces[fi];
                    if (!ent_visible(fg.ent)) continue;

                    // 颜色 / alpha / face_mode 三项各自继承：实体自己的覆盖优先，否则全局
                    const EntityStyle ceff = effective_entity_style(fg.ent);
                    const int mode = (ceff.face_mode >= 0) ? ceff.face_mode : opt_.face_mode;
                    const float eff_alpha = ceff.alpha_on ? ceff.alpha : opt_.face_alpha;
                    const bool sel = selected_.contains((unsigned)fg.ent);
                    // 旧的全局线框回退：全局线框 + 没有边几何 + 该实体没有覆盖
                    const bool legacy_wire = (mode == kFaceWire && ceff.face_mode < 0 && wire_faces);
                    if (!want_faces) {
                        // 面总开关关闭：只保留旧的线框回退，且旧代码在透明态下也不画它
                        if (!legacy_wire || opt_.face_alpha < 0.999f) continue;
                    }
                    if (mode == kFaceWire && !legacy_wire) {
                        // 显式线框放到 pass 1；其余线框情况都跳过实体面
                        continue;
                    }
                    if (!legacy_wire && !sel && eff_alpha < 0.999f) {
                        // 逐实体透明：延后到末尾的透明队列，不能只看全局 transparent
                        continue;
                    }

                    int fl = lod;
                    // 三角形→单元表只对 L0 建，开云图时锁到 L0，避免查到错的单元
                    if (opt_.colormap && field_source_ == 1 && fg.h[0].vao) fl = 0;
                    while (fl > 0 && fg.h[fl].vao == 0) --fl;
                    if (!fg.h[fl].vao) continue;

                    DrawStyle st = faceSt;
                    st.shade = (mode == kFaceLit) ? kShadeLit : kShadeFlat;
                    st.alpha = sel ? 1.0f : eff_alpha;
                    st.depth_write = (st.alpha >= 0.999f);
                    if (opt_.colormap && field_source_ != 0 &&
                        active_field_ >= 0 && active_field_ < (int)field_tbo_.size() &&
                        field_tbo_[(size_t)active_field_].tbo.valid()) {
                        st.field_source = field_source_;
                        st.field_tex = field_tbo_[(size_t)active_field_].tbo.tex;
                        st.field_lo = field_min_;
                        st.field_span = (field_max_ > field_min_) ? (field_max_ - field_min_) : 1e-30f;
                        if (field_source_ == 1) {
                            const u32 rec = (fl < 3) ? fg.rec[fl] : 0xFFFFFFFFu;
                            if (rec < cell_tri_base_.size() &&
                                cell_tri_base_[rec] != 0xFFFFFFFFu) {
                                st.cell_tex = cell_tri_tbo_.tex;
                                st.cell_base = cell_tri_base_[rec];
                            } else {
                                st.field_source = 0;   // 这条记录没表，退回顶点标量
                            }
                        } else {
                            st.node_tex = node_map_tbo_.tex;
                            st.node_base = (b < node_map_base_.size()) ? node_map_base_[b] : 0;
                        }
                    }
                    st.wire_tri = (mode == kFaceWire);   // 只会走到全局线框回退这一支
                    // 默认双面：绕序不统一时剔除会整块消失（实测见 cull_faces_ 注释）
                    st.no_cull = !cull_faces_;
                    if (sel) {
                        // 选中的对象只用高亮色重绘它自己，不展开、不画框。
                        st.color[0] = 1.00f; st.color[1] = 0.55f; st.color[2] = 0.15f;
                    } else {
                        if (ceff.color_on) {
                            st.color[0] = ceff.rgb[0];
                            st.color[1] = ceff.rgb[1];
                            st.color[2] = ceff.rgb[2];
                        } else if (opt_.color_by_entity) {
                            float rgb[3];
                            entity_color(fg.ent, rgb);
                            st.color[0] = rgb[0]; st.color[1] = rgb[1]; st.color[2] = rgb[2];
                        } else {
                            st.color[0] = 0.62f; st.color[1] = 0.72f; st.color[2] = 0.85f;
                        }
                        if (mode == kFaceWire) {
                            st.color[0] = 0.72f; st.color[1] = 0.80f; st.color[2] = 0.92f;
                        }
                    }
                    if (mode == kFaceWire) st.line_width = 1.0f;
                    dev_.draw_styled(fg.h[fl], kPrimTriangles, st);
                }
                continue;
            }

            if (pass != 1) continue;

            // 这个块有没有“显式线框”的面组？有的话先画块级网格线、后画该实体的
            // 线框，并且块级线不写深度：两者在 BC 面上完全共面，网格线默认带
            // 负偏移（比面更靠前），不关深度写会把实体指定的颜色盖成黑的。
            bool has_explicit_wire = false;
            for (size_t fi = 0; fi < g.faces.size(); ++fi) {
                const FaceGroup& fg = g.faces[fi];
                if (!ent_visible(fg.ent)) continue;
                if (effective_entity_style(fg.ent).face_mode == kFaceWire) {
                    has_explicit_wire = true;
                    break;
                }
            }

            // 线的显隐：全局 show_edges，或全局/该边实体自己的有效模式是线框
            const EntityStyle eeff = effective_entity_style(g.ent_edge);
            const bool edge_wire = (eeff.face_mode == kFaceWire);
            if ((want_edges || edge_wire) && quads_[b] > 0 && g.edge[0].vao && ent_visible(g.ent_edge)) {
                int el = edge_lod_k;
                while (el > 0 && g.edge[el].vao == 0) --el;   // 没有就退到更细一级
                if (g.edge[el].vao) {
                    DrawStyle est = edgeSt;
                    const float ea = eeff.alpha_on ? eeff.alpha : 1.0f;
                    est.alpha = ea;
                    est.depth_write = (ea >= 0.999f) && !has_explicit_wire;
                    if (selected_.contains((unsigned)g.ent_edge)) {
                        est.color[0] = 1.00f; est.color[1] = 0.55f; est.color[2] = 0.15f;
                        est.alpha = 1.0f;
                        est.depth_write = true;
                    } else if (eeff.color_on) {
                        est.color[0] = eeff.rgb[0];
                        est.color[1] = eeff.rgb[1];
                        est.color[2] = eeff.rgb[2];
                    }
                    dev_.draw_styled(g.edge[el], kPrimLines, est);
                    if (std::getenv("MVW_EDGE_DEBUG")) {
                        std::fprintf(stderr, "[cfd] draw edge b=%u k=%d idx=%u quads=%d\n",
                                     b, el, (unsigned)g.edge[el].index_count, quads_[b]);
                    }
                }
            }
            // 网格点在所有 LOD 都画：以前只在 lod==2（近距离）显示，
            // 中远景勾“网格点”什么都看不到。点几何只有一级，VAO 有效就直接用。
            if (opt_.show_points && g.point.vao && ent_visible(g.ent_point)) {
                const EntityStyle peff = effective_entity_style(g.ent_point);
                DrawStyle pst = pointSt;
                // 所有块统一使用全局抽样步长（近景也不豁免，见上面的预算注释）。
                pst.point_stride = point_stride;
                const float pa = peff.alpha_on ? peff.alpha : 1.0f;
                pst.alpha = pa;
                pst.depth_write = (pa >= 0.999f);
                if (selected_.contains((unsigned)g.ent_point)) {
                    pst.color[0] = 1.00f; pst.color[1] = 0.55f; pst.color[2] = 0.15f;
                    pst.alpha = 1.0f;
                    pst.depth_write = true;
                } else if (peff.color_on) {
                    pst.color[0] = peff.rgb[0];
                    pst.color[1] = peff.rgb[1];
                    pst.color[2] = peff.rgb[2];
                }
                dev_.draw_styled(g.point, kPrimPoints, pst);
            }

            // 逐实体线框：把该面组自己的几何按三角形线框画出来。
            // 放在线这一遍的最后（块级网格线之后），保证实体指定的颜色不被
            // 共面的默认网格线吃掉；不用块级边几何是因为结构化包的 edges 属于
            // 独立的块级实体，复用会把整块的网格线都染成这个 BC 的颜色。
            // kFaceSolidWire = 面 + 线：面在 pass 0 已经画过，这里只补线；
            // 但如果这一块本来就会画全局边（show_edges / 全局线框 / 边实体线框），
            // 就不再重复叠一遍，避免 z-fighting 把线叠黑。
            const bool block_edges_drawn = opt_.show_edges || opt_.face_mode == kFaceWire
                                           || eeff.face_mode == kFaceWire;
            for (size_t fi = 0; fi < g.faces.size(); ++fi) {
                const FaceGroup& fg = g.faces[fi];
                if (!ent_visible(fg.ent)) continue;
                const EntityStyle ceff = effective_entity_style(fg.ent);
                const bool solid_wire = (ceff.face_mode == kFaceSolidWire);
                if (ceff.face_mode != kFaceWire && !solid_wire) continue;
                if (solid_wire && block_edges_drawn) continue;
                int fl = lod;
                if (opt_.colormap && field_source_ == 1 && fg.h[0].vao) fl = 0;
                while (fl > 0 && fg.h[fl].vao == 0) --fl;
                if (!fg.h[fl].vao) continue;

                DrawStyle wst;
                wst.shade = kShadeFlat;
                wst.wire_tri = true;
                wst.line_width = 1.0f;
                wst.no_cull = !cull_faces_;
                wst.color[3] = 1.0f;   // DrawStyle 的 color 不带默认值，alpha 必须显式给
                wst.alpha = ceff.alpha_on ? ceff.alpha : opt_.face_alpha;
                const bool sel = selected_.contains((unsigned)fg.ent);
                if (sel) {
                    wst.alpha = 1.0f;
                    if (!solid_wire) {
                        wst.color[0] = 1.00f; wst.color[1] = 0.55f; wst.color[2] = 0.15f;
                    }
                }
                if (solid_wire) {
                    // 补画的线用默认边色：实体色可能和面同色（红面红线看不见）
                    wst.color[0] = edgeSt.color[0];
                    wst.color[1] = edgeSt.color[1];
                    wst.color[2] = edgeSt.color[2];
                } else if (!sel && ceff.color_on) {
                    wst.color[0] = ceff.rgb[0]; wst.color[1] = ceff.rgb[1]; wst.color[2] = ceff.rgb[2];
                } else if (!sel && opt_.color_by_entity) {
                    float rgb[3];
                    entity_color(fg.ent, rgb);
                    wst.color[0] = rgb[0]; wst.color[1] = rgb[1]; wst.color[2] = rgb[2];
                } else if (!sel) {
                    wst.color[0] = 0.72f; wst.color[1] = 0.80f; wst.color[2] = 0.92f;
                }
                wst.depth_write = (wst.alpha >= 0.999f);
                dev_.draw_styled(fg.h[fl], kPrimTriangles, wst);
            }
        }
    }

    if (std::getenv("MVW_EDGE_DEBUG")) {
        std::fprintf(stderr, "[cfd] edge_lod_k=%d\n", edge_lod_k);
    }

    // 数模层：固定橙色，与网格的青色系拉开距离。
    // 画在网格之后、切片之前：数模通常在外面，不能让网格把它遮没。
    for (size_t ci = 0; ci < cad_geom_.size(); ++ci) {
        const CadGeom& cg = cad_geom_[ci];
        if (!entity_visible(cg.ent)) continue;
        // 数模也是实体，按 ID 设的颜色/透明/面模式同样生效
        const EntityStyle ceff = effective_entity_style(cg.ent);
        const bool cad_wire = (ceff.face_mode == kFaceWire);
        if (opt_.show_faces && !cad_wire && cg.face.vao) {
            DrawStyle st;
            st.color[3] = 1.0f;
            if (ceff.color_on) {
                st.color[0] = ceff.rgb[0]; st.color[1] = ceff.rgb[1]; st.color[2] = ceff.rgb[2];
            } else {
                st.color[0] = 0.98f; st.color[1] = 0.62f; st.color[2] = 0.25f;
            }
            st.alpha = ceff.alpha_on ? ceff.alpha : 0.70f;
            st.shade = kShadeLit;
            st.no_cull = true;      // STL 的绕序不保证统一
            dev_.draw_styled(cg.face, kPrimTriangles, st);
        }
        if (cg.line.vao) {
            DrawStyle st;
            st.color[3] = 1.0f;
            if (ceff.color_on) {
                st.color[0] = ceff.rgb[0]; st.color[1] = ceff.rgb[1]; st.color[2] = ceff.rgb[2];
            } else {
                st.color[0] = 1.00f; st.color[1] = 0.80f; st.color[2] = 0.40f;
            }
            st.alpha = ceff.alpha_on ? ceff.alpha : 1.0f;
            st.depth_write = (st.alpha >= 0.999f);
            st.line_width = 2.0f;
            dev_.draw_styled(cg.line, kPrimLines, st);
        }
    }

    // 选中数模面时，把关联的网格块用亮框标出来。
    // 这是数模面与网格块之间关联关系的可视化：不用去树里逐个找哪个块。
    if (!cad_highlight_blocks_.empty()) {
        DrawStyle hs;
        hs.color[0] = 1.00f; hs.color[1] = 0.96f; hs.color[2] = 0.40f; hs.color[3] = 1.0f;
        hs.alpha = 1.0f;
        hs.line_width = 2.0f;
        // 关掉深度测试：块框的边大多在网格体内部或与网格面共面，
        // 一开深度就被面盖住，根本看不出关联了哪些块。穿透显示是有意的。
        hs.depth_test = false;
        hs.depth_write = false;
        for (size_t i = 0; i < cad_highlight_blocks_.size(); ++i) {
            const u32 hb = cad_highlight_blocks_[i];
            if (hb < block_box_geom_.size() && block_box_geom_[hb].vao)
                dev_.draw_styled(block_box_geom_[hb], kPrimLines, hs);
        }
    }

    // 切片：画在所有块的面之后，自带场值配色
    if (slice_on_ && slice_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;      // 切面是平的，光照没意义
        st.scalar_mode = 1;
        st.color[0] = 0.80f; st.color[1] = 0.80f; st.color[2] = 0.82f; st.color[3] = 1.0f;
        st.alpha = 1.0f;
        dev_.draw_styled(slice_geom_, kPrimTriangles, st);
    }

    // 切片上的单元棱：画在切片面之后，深度相等靠 lines 的 GL_LEQUAL 盖上去
    if (slice_on_ && slice_edge_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;
        st.scalar_mode = 0;
        st.color[0] = 0.10f; st.color[1] = 0.13f; st.color[2] = 0.18f; st.color[3] = 1.0f;
        st.line_width = 1.0f;
        dev_.draw_styled(slice_edge_geom_, kPrimLines, st);
    }

    // 切片上被选中的单元：高亮色盖一层
    if (slice_on_ && slice_sel_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;
        st.scalar_mode = 0;
        st.color[0] = 1.00f; st.color[1] = 0.45f; st.color[2] = 0.15f; st.color[3] = 1.0f;
        st.alpha = 0.85f;
        st.depth_write = false;
        // 高亮面与切片共面，不关深度测试会被切片的深度挡掉
        st.depth_test = false;
        dev_.draw_styled(slice_sel_geom_, kPrimTriangles, st);
    }

    // 面法向量（需求 §一 19）：长度按相机距离重建，屏幕上恒定
    if (opt_.show_normals) {
        const float d = std::fabs(dist_ - normals_dist_);
        if (normals_dist_ < 0.0f || d > dist_ * 1e-4f) rebuild_normals();
        if (normal_geom_.vao) {
            DrawStyle st;
            st.shade = kShadeFlat;
            st.line_width = 1.0f;
            st.color[0] = 0.25f; st.color[1] = 0.95f; st.color[2] = 0.55f; st.color[3] = 1.0f;
            dev_.draw_styled(normal_geom_, kPrimLines, st);
        }
    }

    // 极性点（需求 §一 13）：短边端点用小圆圈标出，尺寸固定不随缩放变
    if (opt_.show_poles && pole_geom_.vao) {
        DrawStyle st;
        st.shade = kShadeFlat;
        st.point_shape = kPointRing;
        st.point_size = 8.0f;
        st.color[0] = 1.00f; st.color[1] = 0.32f; st.color[2] = 0.28f; st.color[3] = 1.0f;
        st.alpha = 1.0f;
        dev_.draw_styled(pole_geom_, kPrimPoints, st);
    }

    // 块边界框（需求 §一 2：网格块可单独显示）
    if (opt_.show_blocks) {
        DrawStyle boxSt;
        boxSt.shade = kShadeFlat;
        boxSt.line_width = 1.0f;
        boxSt.color[0] = 0.55f; boxSt.color[1] = 0.80f; boxSt.color[2] = 0.70f; boxSt.color[3] = 1.0f;
        for (size_t b = 0; b < block_box_geom_.size(); ++b) {
            if (!block_box_geom_[b].vao) continue;
            const u32 ent = (b < block_entity_.size()) ? block_entity_[(u32)b] : 0;
            if (ent < entity_visible_.size() && entity_visible_[(size_t)ent] == 0) continue;
            dev_.draw_styled(block_box_geom_[b], kPrimLines, boxSt);
        }
    }

    // 透明面最后画：先不透明、后混合。全局 face_alpha<1 的组和“实体自己 alpha<1”
    // 的组都走这里；不透明组已经在 pass 0 画过，这里跳过。
    //
    // 透明必须按视深从远到近画，否则两个半透明实体穿插时前后关系是错的。
    // FaceGroup 没有独立包围盒，逐组求质心要扫顶点；这里用块 bbox 中心
    // 到相机的距离，同块内的组用 (block, fi) 升序做稳定 tiebreak，
    // 避免帧间抖动。排序只影响透明队列，不透明路径保持原样。
    if (opt_.show_faces) {
        struct TranspGroup {
            double dist2;
            u32    block;
            size_t fi;
            int    lod;      // 捕获时选定的那一级几何，绘制时必须用同一级
        };
        std::vector<TranspGroup> tg;
        const float cp_eye = std::cos(pitch_), sp_eye = std::sin(pitch_);
        const double eye[3] = {
            (double)target_[0] + (double)dist_ * cp_eye * std::cos(yaw_),
            (double)target_[1] + (double)dist_ * sp_eye,
            (double)target_[2] + (double)dist_ * cp_eye * std::sin(yaw_)
        };
        for (size_t i = 0; i < reqs.size(); ++i) {
            const u32 b = reqs[i].block;
            if (b >= geoms_.size()) continue;
            const GeomSet& g = geoms_[b];
            for (size_t fi = 0; fi < g.faces.size(); ++fi) {
                const FaceGroup& fg = g.faces[fi];
                if (!ent_visible(fg.ent)) continue;
                const EntityStyle ceff = effective_entity_style(fg.ent);
                const int mode = (ceff.face_mode >= 0) ? ceff.face_mode : opt_.face_mode;
                if (mode == kFaceWire) continue;   // 线框在 pass 1 画，不进透明队列
                const bool sel = selected_.contains((unsigned)fg.ent);
                const float ea = sel ? 1.0f : (ceff.alpha_on ? ceff.alpha : opt_.face_alpha);
                if (ea >= 0.999f) continue;        // 不透明组已经画过
                int fl = 2 - (int)reqs[i].lod;
                if (fl > 2) fl = 2;
                if (fl < 0) fl = 0;
                while (fl > 0 && fg.h[fl].vao == 0) --fl;
                if (!fg.h[fl].vao) continue;

                double cx = eye[0], cy = eye[1], cz = eye[2];
                if (b < block_box_.size() && !block_box_[b].empty()) {
                    const Vec3d c = block_box_[b].center();
                    cx = c.x; cy = c.y; cz = c.z;
                }
                const double dx = cx - eye[0], dy = cy - eye[1], dz = cz - eye[2];
                TranspGroup item;
                item.dist2 = dx * dx + dy * dy + dz * dz;
                item.block = b;
                item.fi = fi;
                item.lod = fl;
                tg.push_back(item);
            }
        }

        static const size_t kTranspSortMax = 20000;
        if (tg.size() > kTranspSortMax) {
            static bool warned = false;
            if (!warned) {
                std::fprintf(stderr, "[transparent] 组数过多（%zu），跳过排序\n", tg.size());
                warned = true;
            }
        } else {
            std::sort(tg.begin(), tg.end(), [](const TranspGroup& a, const TranspGroup& b) {
                if (a.dist2 != b.dist2) return a.dist2 > b.dist2;   // 远 → 近
                if (a.block != b.block) return a.block < b.block;
                return a.fi < b.fi;
            });
        }

        for (size_t i = 0; i < tg.size(); ++i) {
            const u32 b = tg[i].block;
            if (b >= geoms_.size()) continue;
            const GeomSet& g = geoms_[b];
            if (tg[i].fi >= g.faces.size()) continue;
            const FaceGroup& fg = g.faces[tg[i].fi];
            const EntityStyle ceff = effective_entity_style(fg.ent);
            const int mode = (ceff.face_mode >= 0) ? ceff.face_mode : opt_.face_mode;
            const bool sel = selected_.contains((unsigned)fg.ent);
            const float ea = sel ? 1.0f : (ceff.alpha_on ? ceff.alpha : opt_.face_alpha);
            const int fl = tg[i].lod;
            if (!fg.h[fl].vao) continue;

            DrawStyle st = faceSt;
            st.shade = (mode == kFaceLit) ? kShadeLit : kShadeFlat;
            st.alpha = ea;
            st.depth_write = false;
            st.wire_tri = false;
            st.no_cull = !cull_faces_;
            if (ceff.color_on) {
                st.color[0] = ceff.rgb[0]; st.color[1] = ceff.rgb[1]; st.color[2] = ceff.rgb[2];
            } else if (opt_.color_by_entity) {
                float rgb[3];
                entity_color(fg.ent, rgb);
                st.color[0] = rgb[0]; st.color[1] = rgb[1]; st.color[2] = rgb[2];
            } else {
                st.color[0] = 0.62f; st.color[1] = 0.72f; st.color[2] = 0.85f;
            }
            dev_.draw_styled(fg.h[fl], kPrimTriangles, st);
        }
    }
}

// ---------------------------------------------------------------------------
// 拾取
// ---------------------------------------------------------------------------
bool ViewerWidget::project_to_screen(const double p[3], const Mat4& vp,
                                     int vw, int vh, float* sx, float* sy,
                                     float* depth) const {
    const float* m = vp.m;
    const float cx = (float)(m[0] * p[0] + m[4] * p[1] + m[8]  * p[2] + m[12]);
    const float cy = (float)(m[1] * p[0] + m[5] * p[1] + m[9]  * p[2] + m[13]);
    const float cz = (float)(m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]);
    const float cw = (float)(m[3] * p[0] + m[7] * p[1] + m[11] * p[2] + m[15]);
    if (cw <= 1e-9f) return false;
    const float inv = 1.0f / cw;
    const float nx = cx * inv;
    const float ny = cy * inv;
    if (sx) *sx = (nx * 0.5f + 0.5f) * (float)vw;
    if (sy) *sy = (1.0f - (ny * 0.5f + 0.5f)) * (float)vh;
    if (depth) *depth = cz * inv;
    return true;
}

bool ViewerWidget::pick_box(int px, int py, PickResult* out) {
    if (!loaded_) return false;
    const int vw = width();
    const int vh = height();
    if (vw <= 0 || vh <= 0) return false;

    // 相机射线：与 begin_id_pass 的射线-块筛选共用一份构造
    double eye[3], dir[3];
    camera_ray(px, py, eye, dir);

    PickResult best;
    const int mask = opt_.pick_mask;

    struct Cand {
        int   kind;
        u32   entity;
        u32   block;
        double t;
    };
    std::vector<Cand> cands;

    // 块（需求 §二 5：块优先）
    if (mask & kPickBlock) {
        for (size_t b = 0; b < block_box_.size(); ++b) {
            const BBox3d& bb = block_box_[b];
            if (bb.empty()) continue;
            const u32 ent = (b < block_entity_.size()) ? block_entity_[b] : 0;
            if (ent < entity_visible_.size() && entity_visible_[(size_t)ent] == 0) continue;
            const double mn[3] = { bb.mn.x, bb.mn.y, bb.mn.z };
            const double mx[3] = { bb.mx.x, bb.mx.y, bb.mx.z };
            double t = 0.0;
            if (ray_box(eye, dir, mn, mx, t)) {
                Cand c = { kPickBlock, ent, (u32)b, t };
                cands.push_back(c);
            }
        }
    }

    // 面 / 线 / 点不再用实体包围盒兜底。
    // 原因：surface/edges/nodes 这些实体的 bbox 就是整个块，拿它当命中会把
    // 整块算作“选中了一个面”，线框模式下就变成“点哪里都选中面”，
    // 把“透过线框面拾取”的语义破坏掉了。几何级拾取交给 GPU ID 缓冲。

    // 先按距离排，再让同深度的高优先级胜出
    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b) { return a.t < b.t; });

    for (size_t i = 0; i < cands.size(); ++i) {
        if (!best.hit) {
            best.hit = true;
            best.kind = cands[i].kind;
            best.entity_id = cands[i].entity;
            best.block_id = cands[i].block;
            best.t = cands[i].t;
            continue;
        }
        if (same_depth(cands[i].t, best.t)
            && pick_priority(cands[i].kind) < pick_priority(best.kind)) {
            best.kind = cands[i].kind;
            best.entity_id = cands[i].entity;
            best.block_id = cands[i].block;
            best.t = cands[i].t;
        }
    }

    if (best.hit) {
        best.point[0] = eye[0] + dir[0] * best.t;
        best.point[1] = eye[1] + dir[1] * best.t;
        best.point[2] = eye[2] + dir[2] * best.t;
    }
    if (out) *out = best;
    return best.hit;
}

// 块边框拾取（需求 §二 5）：块没有面，不参与 ID 缓冲，所以单独把包围盒的
// 12 条棱投影到屏幕做 2D 距离判断。深度取视空间 z（与 pick_gpu 的 t 同一口径），
// 比同像素上的几何更远的棱按“被遮挡”丢弃，保证只拾到看得见的块框。
bool ViewerWidget::pick_block_edge(int px, int py, PickResult* out) {
    if (!loaded_) return false;
    const int vw = width();
    const int vh = height();
    if (vw <= 0 || vh <= 0) return false;

    // 投影矩阵现算。picker_ 里存的是上一次 ID 渲染的状态，相机转过后未必同步。
    const Mat4 vp = current_vp();
    const float thr = block_pick_px();
    float best_d2 = thr * thr;

    // 相机基：与 camera_ray 同一套公式
    const float cp = std::cos(pitch_), sp = std::sin(pitch_);
    const double eye[3] = {
        (double)target_[0] + (double)dist_ * cp * std::cos(yaw_),
        (double)target_[1] + (double)dist_ * sp,
        (double)target_[2] + (double)dist_ * cp * std::sin(yaw_)
    };
    double fwd[3] = { (double)target_[0] - eye[0],
                      (double)target_[1] - eye[1],
                      (double)target_[2] - eye[2] };
    v3_norm(fwd);

    static const int kEdges[12][2] = {
        {0,1},{1,3},{3,2},{2,0},
        {4,5},{5,7},{7,6},{6,4},
        {0,4},{1,5},{2,6},{3,7}
    };

    // 块数特别多时先用射线筛一遍。盒子按“该深度下阈值对应的世界长度”放大，
    // 否则轮廓线附近的块会被射线-盒判定误杀（光标的射线本来就在盒外）。
    const bool prefilter = block_box_.size() > 5000;
    double eyeRay[3] = { 0, 0, 0 }, dirRay[3] = { 0, 0, 1 };
    if (prefilter) camera_ray(px, py, eyeRay, dirRay);

    bool found = false;
    double best_t = 0.0;
    double best_p[3] = { 0, 0, 0 };
    u32 best_ent = 0;
    u32 best_block = 0;

    for (size_t b = 0; b < block_box_.size(); ++b) {
        const BBox3d& bb = block_box_[b];
        if (bb.empty()) continue;
        const u32 ent = (b < block_entity_.size()) ? block_entity_[b] : 0;
        if (ent < entity_visible_.size() && entity_visible_[(size_t)ent] == 0) continue;

        if (prefilter) {
            const double mn[3] = { bb.mn.x, bb.mn.y, bb.mn.z };
            const double mx[3] = { bb.mx.x, bb.mx.y, bb.mx.z };
            const double c[3] = { (mn[0] + mx[0]) * 0.5,
                                  (mn[1] + mx[1]) * 0.5,
                                  (mn[2] + mx[2]) * 0.5 };
            double dc[3] = { c[0] - eyeRay[0], c[1] - eyeRay[1], c[2] - eyeRay[2] };
            const double d = std::sqrt(v3_dot(dc, dc));
            const double world_per_px = 2.0 * d * (double)kTanHalf / (double)vh;
            const double m = (double)thr * world_per_px * 2.0;
            const double emn[3] = { mn[0] - m, mn[1] - m, mn[2] - m };
            const double emx[3] = { mx[0] + m, mx[1] + m, mx[2] + m };
            double thit = 0.0;
            if (!ray_box(eyeRay, dirRay, emn, emx, thit)) continue;
        }

        double corner[8][3];
        float sx[8], sy[8];
        bool ok[8];
        for (int c = 0; c < 8; ++c) {
            corner[c][0] = (c & 1) ? bb.mx.x : bb.mn.x;
            corner[c][1] = (c & 2) ? bb.mx.y : bb.mn.y;
            corner[c][2] = (c & 4) ? bb.mx.z : bb.mn.z;
            ok[c] = project_to_screen(corner[c], vp, vw, vh, &sx[c], &sy[c], 0);
        }

        for (int e = 0; e < 12; ++e) {
            const int ia = kEdges[e][0];
            const int ib = kEdges[e][1];
            if (!ok[ia] || !ok[ib]) continue;
            const float s = seg_nearest_t(sx[ia], sy[ia], sx[ib], sy[ib],
                                          (float)px, (float)py);
            const float dx = (sx[ia] + (sx[ib] - sx[ia]) * s) - (float)px;
            const float dy = (sy[ia] + (sy[ib] - sy[ia]) * s) - (float)py;
            const float d2 = dx * dx + dy * dy;
            if (d2 > best_d2) continue;

            double p[3];
            for (int k = 0; k < 3; ++k)
                p[k] = corner[ia][k] + (corner[ib][k] - corner[ia][k]) * (double)s;
            const double t = (p[0] - eye[0]) * fwd[0]
                           + (p[1] - eye[1]) * fwd[1]
                           + (p[2] - eye[2]) * fwd[2];
            if (t <= 1e-6) continue;
            // 同像素上已有更近的几何：这块框在它后面，看不见就不该被拾到
            if (pick_geom_t_ >= 0.0 && t > pick_geom_t_ * 1.001 + 1e-6) continue;

            best_d2 = d2;
            best_t = t;
            best_p[0] = p[0]; best_p[1] = p[1]; best_p[2] = p[2];
            best_ent = ent;
            best_block = (u32)b;
            found = true;
        }
    }

    if (!found) return false;
    PickResult r;
    r.hit = true;
    r.kind = kPickBlock;
    r.entity_id = best_ent;
    r.block_id = best_block;
    r.t = best_t;
    r.point[0] = best_p[0];
    r.point[1] = best_p[1];
    r.point[2] = best_p[2];
    if (out) *out = r;
    return true;
}

// ---------------------------------------------------------------------------
// 抽稀级别
// ---------------------------------------------------------------------------
// 绘制与拾取必须用同一级，否则拾到的是另一批图元，ID 与画面对不上。
int ViewerWidget::compute_edge_lod() const {
    const char* kForce = std::getenv("MVW_EDGE_LOD");
    if (kForce) {
        int k = std::atoi(kForce);
        if (k < 0) k = 0;
        if (k > 4) k = 4;
        return k;
    }

    int edge_lod_k = 0;
    const float cp0 = std::cos(pitch_), sp0 = std::sin(pitch_);
    const float ex0 = target_[0] + dist_ * cp0 * std::cos(yaw_);
    const float ey0 = target_[1] + dist_ * sp0;
    const float ez0 = target_[2] + dist_ * cp0 * std::sin(yaw_);
    const int hh0 = height() * devicePixelRatio();

    for (size_t i = 0; i < last_reqs_.size(); ++i) {
        const u32 b = last_reqs_[i].block;
        if (b >= geoms_.size() || quads_[b] <= 0) continue;
        const u32 ent = (b < block_entity_.size()) ? block_entity_[b] : 0;
        if (ent < entity_visible_.size() && entity_visible_[(size_t)ent] == 0) continue;
        const GeomSet& g = geoms_[b];
        if (!g.edge[0].vao) continue;
        const float cx = g.edge[0].origin.x + g.edge[0].extent.x * 0.5f;
        const float cy = g.edge[0].origin.y + g.edge[0].extent.y * 0.5f;
        const float cz = g.edge[0].origin.z + g.edge[0].extent.z * 0.5f;
        const float dx = ex0 - cx, dy = ey0 - cy, dz = ez0 - cz;
        const float dblk = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float pxRadius = block_radius_[b] / (dblk > 1e-6f ? dblk : 1e-6f)
                               * ((float)hh0 * 0.5f) / kTanHalf;
        float linesPerSide = std::sqrt((float)quads_[b]);
        if (linesPerSide < 1.0f) linesPerSide = 1.0f;
        const float pxSpacing = (2.0f * pxRadius) / linesPerSide;
        int k = 0;
        while (k < 4 && pxSpacing * (float)(1 << k) < 10.0f) ++k;
        if (k > edge_lod_k) edge_lod_k = k;
    }
    return edge_lod_k;
}

// ---------------------------------------------------------------------------
// GPU 拾取
// ---------------------------------------------------------------------------
void ViewerWidget::submit_for_pick(u32 b, const GeomSet& g, int face_lod, int edge_lod, int pass) {
    const int mask = opt_.pick_mask;
    auto vis = [this](u32 e) -> bool {
        if (e >= entity_visible_.size()) return true;
        return entity_visible_[(size_t)e] != 0;
    };
    // 「单元的边 / 单元的点」不再借用整块网格的边点通道：它们表示“点中一个单元，
    // 再看它的棱与角点”，所以这两种掩码也走面拾取，拿到单元号。
    const bool face_mask = (mask & (kPickFace | kPickCell | kPickCellEdge | kPickCellPoint)) != 0;
    // 线被画出来的条件：全局 show_edges，或全局/该边实体自己的有效模式是线框。
    // 逐实体线框之后不能只看全局 face_mode，否则“看得见但拾不到”。
    const EntityStyle eeff = effective_entity_style(g.ent_edge);
    const bool want_edges = (mask & kPickEdge)
                            && (opt_.show_edges || opt_.face_mode == kFaceWire
                                || eeff.face_mode == kFaceWire) && vis(g.ent_edge);
    const bool want_points = (mask & kPickPoint) && opt_.show_points
                             && vis(g.ent_point);

    if (pass == 0) {
        if (!face_mask) return;
        for (size_t fi = 0; fi < g.faces.size(); ++fi) {
            const FaceGroup& fg = g.faces[fi];
            if (!vis(fg.ent)) continue;
            // 按该实体的有效模式决定面进不进 ID 缓冲，和主渲染逐组对齐：
            //   Lit/Flat/SolidWire + 面开关 → 画面，提交；
            //   显式 Wire → 面几何按三角形线框画（pass 1），也提交；
            //   全局 Wire 且没有实体覆盖 → 只在非结构回退（面几何就是线）时提交。
            const EntityStyle ceff = effective_entity_style(fg.ent);
            const int mode = (ceff.face_mode >= 0) ? ceff.face_mode : opt_.face_mode;
            const bool solid_drawn = (mode != kFaceWire) && opt_.show_faces;
            const bool wire_drawn = (ceff.face_mode == kFaceWire)
                                    || (mode == kFaceWire && ceff.face_mode < 0
                                        && edge_geom_missing_
                                        && (opt_.show_faces || opt_.face_alpha >= 0.999f));
            if (!solid_drawn && !wire_drawn) continue;
            int fl = face_lod;
            while (fl > 0 && fg.h[fl].vao == 0) --fl;
            if (!fg.h[fl].vao) continue;
            // 块号字段里编上 BC 组号，反查时才能定位到具体 patch
            const u32 code = pick_bc_encode_ ? (b * kPickGroupsPerBlock + (u32)fi) : b;
            picker_.submit(fg.h[fl], kPrimTriangles, kPickGeomFace, code,
                           dev_.index_offset_of(fg.h[fl]));
        }
        return;
    }

    if (want_edges) {
        int el = edge_lod;
        while (el > 0 && g.edge[el].vao == 0) --el;
        if (g.edge[el].vao)
            picker_.submit(g.edge[el], kPrimLines, kPickGeomEdge, b,
                           dev_.index_offset_of(g.edge[el]));
    }
    if (want_points && g.point.vao)
        picker_.submit(g.point, kPrimPoints, kPickGeomPoint, b,
                       dev_.index_offset_of(g.point));
}

bool ViewerWidget::begin_id_pass(int px, int py) {
    if (!picker_.ready() || !loaded_ || last_reqs_.empty()) return false;

    const int vw = width() * devicePixelRatio();
    const int vh = height() * devicePixelRatio();
    if (vw <= 0 || vh <= 0) return false;

    // 拾取在鼠标事件里调，此时上下文不一定 current，必须自己绑定
    makeCurrent();

    const Mat4 vp = current_vp();
    // 拾取与主渲染保持同一套剔除口径，否则“看得见的面拾不到”
    picker_.set_cull_faces(cull_faces_);
    if (picker_.begin(vw, vh, vp) != kOk) {
        doneCurrent();
        return false;
    }

    // 射线-块筛选：只画光标射线能穿过的块。
    double eye[3] = { 0.0, 0.0, 0.0 }, dir[3] = { 0.0, 0.0, 1.0 };
    const bool filter = (px >= 0 && py >= 0);
    if (filter) camera_ray(px, py, eye, dir);

    for (int pass = 0; pass < 2; ++pass) {
        for (size_t i = 0; i < last_reqs_.size(); ++i) {
            const u32 b = last_reqs_[i].block;
            if (b >= geoms_.size()) continue;
            if (filter) {
                if (b >= block_box_.size()) continue;
                const BBox3d& bb = block_box_[b];
                if (!bb.empty()) {
                    const double mn[3] = { bb.mn.x, bb.mn.y, bb.mn.z };
                    const double mx[3] = { bb.mx.x, bb.mx.y, bb.mx.z };
                    double thit = 0.0;
                    if (!ray_box(eye, dir, mn, mx, thit)) continue;
                }
            }
            int lod = 2 - (int)last_reqs_[i].lod;
            if (lod > 2) lod = 2;
            if (lod < 0) lod = 0;
            while (lod > 0 && face_lod_available(b, lod) == false) --lod;
            submit_for_pick(b, geoms_[b], lod, last_edge_lod_, pass);
        }
    }

    // 切片面（开着的时候）也参与拾取：它代表的是内部单元的截面
    if (slice_on_ && slice_geom_.vao &&
        (opt_.pick_mask & (kPickCell | kPickCellEdge | kPickCellPoint))) {
        picker_.submit(slice_geom_, kPrimTriangles, kPickGeomFace, kPickSliceBlock,
                       dev_.index_offset_of(slice_geom_));
    }
    return true;
}

// 屏幕点 → 世界射线。与 pick_box 里的构造完全一致，两处不能各写一份，
// 否则射线-块筛选会把真正命中的块筛掉。
void ViewerWidget::camera_ray(int px, int py, double eye[3], double dir[3]) const {
    const int vw = width();
    const int vh = height() ? height() : 1;
    const float cp = std::cos(pitch_), sp = std::sin(pitch_);
    eye[0] = target_[0] + dist_ * cp * std::cos(yaw_);
    eye[1] = target_[1] + dist_ * sp;
    eye[2] = target_[2] + dist_ * cp * std::sin(yaw_);

    double fwd[3] = { target_[0] - eye[0], target_[1] - eye[1], target_[2] - eye[2] };
    v3_norm(fwd);
    double right[3], upv[3];
    const double worldUp[3] = { 0.0, 1.0, 0.0 };
    v3_cross(fwd, worldUp, right);
    if (std::sqrt(v3_dot(right, right)) < 1e-9) { right[0] = 1; right[1] = 0; right[2] = 0; }
    v3_norm(right);
    v3_cross(right, fwd, upv);
    v3_norm(upv);

    const double aspect = (double)vw / (double)vh;
    const double nx = (2.0 * (double)px / (double)vw - 1.0) * aspect * kTanHalf;
    const double ny = (1.0 - 2.0 * (double)py / (double)vh) * kTanHalf;
    dir[0] = fwd[0] + right[0] * nx + upv[0] * ny;
    dir[1] = fwd[1] + right[1] * nx + upv[1] * ny;
    dir[2] = fwd[2] + right[2] * nx + upv[2] * ny;
    v3_norm(dir);
}

void ViewerWidget::pick_scan(int px, int py, int r) {
    if ((opt_.pick_mask & ~kPickBlock) == 0) {
        std::fprintf(stderr, "[scan] 拾取掩码只有块，不产生 ID 缓冲\n");
        return;
    }
    if (!begin_id_pass(px, py)) {
        std::fprintf(stderr, "[scan] ID 渲染启动失败\n");
        return;
    }
    const int dpr = devicePixelRatio();
    const int cx = px * dpr, cy = py * dpr, rr = r * dpr;
    std::vector<u64> ids;
    const bool ok = picker_.read_region(cx - rr, cy - rr, rr * 2 + 1, rr * 2 + 1, ids);
    doneCurrent();
    if (!ok) {
        std::fprintf(stderr, "[scan] 读回失败\n");
        return;
    }
    int cnt[4] = { 0, 0, 0, 0 };
    for (size_t i = 0; i < ids.size(); ++i) cnt[((u32)ids[i] >> 30) & 3u]++;
    std::fprintf(stderr, "[scan] 中心(%d,%d) r=%d 非空像素=%d 面=%d 线=%d 点=%d\n",
                 px, py, r, (int)ids.size(), cnt[1], cnt[2], cnt[3]);
}

bool ViewerWidget::pick_gpu(int px, int py, PickResult* out) {
    // 只勾网格块时不需要渲 ID 缓冲：块不参与 GPU 拾取（只有包围盒射线）。
    // 没这个短路，1 亿图元下每次点击都会白白重渲一遍。
    if ((opt_.pick_mask & ~kPickBlock) == 0) return false;
    if (!begin_id_pass(px, py)) return false;


    mvw::PickHitId hit;
    const int dpr = devicePixelRatio();
    // 容差按目标类型分档：面本身好点中，2 像素就够；
    // 线与点在 ID 缓冲里都是 1 像素宽的点阵，需要更大的吸附半径。
    // 只选线/点时才放大，与面混选时保持小半径，否则点面会被旁边的线抢走。
    const int mask = opt_.pick_mask;
    int tol = 2;
    if ((mask & (kPickEdge | kPickPoint)) && (mask & kPickFace) == 0) tol = 6;
    const bool got = picker_.end_near(px * dpr, py * dpr, tol * dpr, hit);
    doneCurrent();

    if (!got || !out) return got;

    // 切片面的块号是保留值 0xFFF，三角形号查截面表得到所属单元
    if (hit.block == kPickSliceBlock) {
        u32 cell = slice_cell_of_tri(hit.prim);
        if (cell == 0xFFFFFFFFu) {
            // 旧包/旧路径的回退：结构化轴向切片按 n1×n2 格反推
            const u32 quad = hit.prim / 2;
            if (slice_n1_ > 0 && slice_n2_ > 0 && quad < slice_n1_ * slice_n2_) {
                const u32 i = quad % slice_n1_;
                const u32 j = quad / slice_n1_;
                const FileHeader& h = pack_.header();
                u32 ci[3];
                ci[(u32)slice_axis_] = slice_layer_;
                ci[((u32)slice_axis_ + 1) % 3] = i;
                ci[((u32)slice_axis_ + 2) % 3] = j;
                if (ci[0] < h.dim[0] && ci[1] < h.dim[1] && ci[2] < h.dim[2])
                    cell = (ci[2] * h.dim[1] + ci[1]) * h.dim[0] + ci[0];
            }
        }
        if (cell != 0xFFFFFFFFu) {
            PickResult rr;
            rr.hit = true;
            rr.kind = kPickCell;
            rr.block_id = 0xFFFFFFFFu;
            rr.prim = hit.prim;
            rr.face_nv = 0;
            rr.cell_id = cell;
            const double zn = (double)znear_, zf = (double)zfar_;
            const double zndc = (double)hit.depth * 2.0 - 1.0;
            const double denom = zf + zn - zndc * (zf - zn);
            rr.t = (denom > 1e-12) ? (2.0 * zn * zf) / denom : 1e9;
            if (out) *out = rr;
            return true;
        }
    }

    PickResult r;
    r.hit = true;
    // 面组的块号字段里可能编了 BC 组号（块号 * 16 + 组号），先拆回来
    u32 blk = hit.block;
    u32 bcg = 0xFFFFFFFFu;
    if (pick_bc_encode_) {
        blk = hit.block / kPickGroupsPerBlock;
        bcg = hit.block % kPickGroupsPerBlock;
    }
    r.block_id = blk;
    r.prim = hit.prim;
    r.entity_id = (blk < block_entity_.size()) ? block_entity_[blk] : 0;
    // 面拾取命中到具体 BC 时，实体取那个 patch
    if (hit.kind == kPickGeomFace && pick_bc_encode_ && blk < geoms_.size()
        && bcg < geoms_[blk].faces.size()) {
        r.entity_id = geoms_[blk].faces[bcg].ent;
    }
    if (hit.kind == kPickGeomFace) {
        // 只勾“小单元”时，面拾取的结果就是单元；两者都勾时优先报面
        const bool want_face = (opt_.pick_mask & kPickFace) != 0;
        r.kind = want_face ? kPickFace : kPickCell;
        const u32 quad = hit.prim / 2;      // 每四边形 2 个三角形
        if (blk < block_quad_cell_count_.size()
            && block_quad_cell_[blk]
            && block_quad_cell_count_[blk] > quad) {
            const u32 raw = block_quad_cell_[blk][quad];
            r.cell_id = raw & 0x0FFFFFFFu;
            r.face_nv = raw >> 28;          // 0 表示老数据（没存顶点数）
        }
    }
    else if (hit.kind == kPickGeomEdge) {
        r.kind = kPickEdge;
        r.entity_id = (blk < geoms_.size()) ? geoms_[blk].ent_edge : r.entity_id;
    }
    else {
        r.kind = kPickPoint;
        r.entity_id = (blk < geoms_.size()) ? geoms_[blk].ent_point : r.entity_id;
    }

    // 深度换成长度：透视投影的窗口深度是非线性的，这里按 z_view 反解
    const double zn = (double)znear_, zf = (double)zfar_;
    const double zndc = (double)hit.depth * 2.0 - 1.0;
    const double denom = zf + zn - zndc * (zf - zn);
    r.t = (denom > 1e-12) ? (2.0 * zn * zf) / denom : 1e9;
    r.point[0] = r.point[1] = r.point[2] = 0.0;
    *out = r;
    return true;
}

// ---------------------------------------------------------------------------
// 合并两条拾取通路
// ---------------------------------------------------------------------------
// 几何级用 ID 缓冲：它命中就是用户真正看到的那个像素。
// “线优先于面”在 ID 缓冲里靠绘制顺序实现（先面、后线、再点，后画者胜）。
// 块不参与 ID 渲染，但需求 §二 5 要求“同一像素”上块 > 线 > 面：
// 所以几何拾取之后再看块框（pick_block_edge），块框棱不比几何更远时块胜出；
// 否则维持 几何 > CAD > pick_box 兜底 的顺序。
bool ViewerWidget::pick_at(int px, int py, PickResult* out) {
    PickResult geomHit;
    const bool geomOk = pick_gpu(px, py, &geomHit) && geomHit.hit;

    // 块框拾取要知道同一像素上几何有多远：更远的块框算被遮挡。
    pick_geom_t_ = geomOk ? geomHit.t : -1.0;
    PickResult blockHit;
    if ((opt_.pick_mask & kPickBlock) && pick_block_edge(px, py, &blockHit)) {
        if (out) *out = blockHit;
        return true;
    }

    // 数模走 CPU 射线，与 ID 缓冲的结果比远近。
    // 不能走 ID 缓冲：block 字段被网格块号和切片占满了，再塞 CAD 序号会撞车。
    PickResult cadHit;
    bool cadOk = false;
    if (!cad_geom_.empty() && (opt_.pick_mask & kPickFace)) {
        double eye[3] = { 0, 0, 0 }, dir[3] = { 0, 0, 1 };
        camera_ray(px, py, eye, dir);
        cadOk = pick_cad(eye, dir, &cadHit);
    }

    if (geomOk && cadOk) {
        if (out) *out = (cadHit.t < geomHit.t) ? cadHit : geomHit;
        return true;
    }
    if (geomOk) { if (out) *out = geomHit; return true; }
    if (cadOk)  { if (out) *out = cadHit;  return true; }

    PickResult boxHit;
    if (pick_box(px, py, &boxHit) && boxHit.hit) {
        if (out) *out = boxHit;
        return true;
    }

    if (out) *out = PickResult();
    return false;
}

// 拾取自测（需求 §二 5）：块框与面/线落在同一像素时，块必须优先。
// 做法：把可见块的 12 条包围盒棱投影到屏幕，取每条棱的中点像素；
// 对每个候选点先用“线+面”掩码确认这里本来有几何（否则不算同像素），
// 再用“块+线+面”掩码确认块把几何抢了过来。找到一对就算通过。
bool ViewerWidget::self_test_block_priority(bool* covered_out) {
    if (!loaded_ || block_box_.empty()) {
        if (covered_out) *covered_out = false;
        std::fprintf(stderr, "[pick] --- block_over_edge 0,0 kind=0 FAIL（没有块）\n");
        return false;
    }
    const DisplayOptions saved = opt_;
    opt_.pick_mask = kPickBlock | kPickEdge | kPickFace;
    opt_.face_mode = kFaceSolidWire;
    opt_.show_faces = true;
    opt_.show_edges = true;
    opt_.show_points = false;
    render_once();     // last_reqs_ 要是这一组显示状态的，ID 缓冲才和画面对应

    const int vw = width();
    const int vh = height();
    const Mat4 vp = current_vp();

    static const int kEdges[12][2] = {
        {0,1},{1,3},{3,2},{2,0},
        {4,5},{5,7},{7,6},{6,4},
        {0,4},{1,5},{2,6},{3,7}
    };

    struct Cand {
        int px, py;
        u32 block;
        int edge;
    };
    std::vector<Cand> cands;
    for (size_t b = 0; b < block_box_.size() && cands.size() < 256; ++b) {
        const BBox3d& bb = block_box_[b];
        if (bb.empty()) continue;
        const u32 ent = (b < block_entity_.size()) ? block_entity_[b] : 0;
        if (ent < entity_visible_.size() && entity_visible_[(size_t)ent] == 0) continue;

        float sx[8], sy[8];
        bool ok[8];
        for (int c = 0; c < 8; ++c) {
            const double p[3] = {
                (c & 1) ? bb.mx.x : bb.mn.x,
                (c & 2) ? bb.mx.y : bb.mn.y,
                (c & 4) ? bb.mx.z : bb.mn.z
            };
            ok[c] = project_to_screen(p, vp, vw, vh, &sx[c], &sy[c], 0);
        }
        for (int e = 0; e < 12; ++e) {
            const int ia = kEdges[e][0];
            const int ib = kEdges[e][1];
            if (!ok[ia] || !ok[ib]) continue;
            const int px = (int)std::floor(0.5f * (sx[ia] + sx[ib]) + 0.5f);
            const int py = (int)std::floor(0.5f * (sy[ia] + sy[ib]) + 0.5f);
            if (px < 0 || px >= vw || py < 0 || py >= vh) continue;
            Cand cand = { px, py, (u32)b, e };
            cands.push_back(cand);
            if (cands.size() >= 256) break;
        }
    }

    int got_px = 0, got_py = 0, got_kind = 0;
    u32 got_block = 0xFFFFFFFFu;
    int got_edge = -1, geom_kind = 0;
    bool geom_nofilter = false;
    bool covered = false;    // 真的找到了“块框棱与几何同像素”的样本
    bool block_ok = false;   // 该像素上块确实抢在几何前面
    for (size_t i = 0; i < cands.size(); ++i) {
        // 这个像素本来有没有线/面？没有就不是“同像素”，换下一条棱。
        // 注意：pick_at 的 ID 渲染带“射线-块预筛”，块轮廓线上的点正好是
        // 擦边的射线，会被筛掉；所以 miss 时再用不预筛的 pick_gpu 复核一次。
        // 像素上确实画着几何，才叫“块框与几何同像素”。
        opt_.pick_mask = kPickEdge | kPickFace;
        PickResult g;
        bool gh = pick_at(cands[i].px, cands[i].py, &g) && g.hit;
        bool nofilter = false;
        if (!gh) {
            PickResult g2;
            if (pick_gpu(-1, -1, &g2) && g2.hit) {
                g = g2;
                gh = true;
                nofilter = true;
            }
        }
        if (!gh) continue;

        // 必须是“块框棱”真命中，而不是 pick_box 的包围盒兜底：
        // 直接调一次 pick_block_edge 核对像素与块号，顺便把它当“块胜出”的证据。
        pick_geom_t_ = g.t;
        PickResult be;
        if (!pick_block_edge(cands[i].px, cands[i].py, &be) || !be.hit) continue;

        opt_.pick_mask = kPickBlock | kPickEdge | kPickFace;
        PickResult r;
        const bool rh = pick_at(cands[i].px, cands[i].py, &r) && r.hit;
        if (!rh || r.kind != kPickBlock || r.block_id != be.block_id) continue;
        // 复核路径没经过 pick_block_edge 的遮挡判定，这里补上同样的深度比较
        if (r.t > g.t * 1.001 + 1e-6) continue;

        got_px = cands[i].px; got_py = cands[i].py;
        got_kind = r.kind; got_block = r.block_id;
        got_edge = cands[i].edge; geom_kind = g.kind;
        geom_nofilter = nofilter;
        covered = true;
        block_ok = true;
        break;
    }
    if (!block_ok) {
        // 一条“几何同像素”的棱都没找到（例如块框悬空）：退一步只验证块框本身。
        // 这不等于通过——covered 仍为 false，返回值与打印都会明确标成 SKIP。
        for (size_t i = 0; i < cands.size(); ++i) {
            pick_geom_t_ = -1.0;
            PickResult be;
            if (!pick_block_edge(cands[i].px, cands[i].py, &be) || !be.hit) continue;
            opt_.pick_mask = kPickBlock | kPickEdge | kPickFace;
            PickResult r;
            const bool rh = pick_at(cands[i].px, cands[i].py, &r) && r.hit;
            if (rh && r.kind == kPickBlock && r.block_id == be.block_id) {
                got_px = cands[i].px; got_py = cands[i].py;
                got_kind = r.kind; got_block = r.block_id;
                got_edge = cands[i].edge;
                block_ok = true;
                break;
            }
        }
    }

    if (covered) {
        std::fprintf(stderr, "[pick] --- block_over_edge %d,%d kind=%d %s\n",
                     got_px, got_py, got_kind, block_ok ? "PASS" : "FAIL");
        if (got_edge >= 0) {
            std::fprintf(stderr,
                         "[pick]  block_over_edge 块=%u 棱=%d 几何=%d%s（0=无）候选=%d\n",
                         got_block, got_edge, geom_kind,
                         geom_nofilter ? "（免预筛复核）" : "", (int)cands.size());
        }
    } else {
        // 没找到重叠样本就不能算通过：以前这里会假 PASS，验收脚本被误导。
        std::fprintf(stderr,
                     "[pick] --- block_over_edge SKIP 未找到块框与几何同像素的样本\n");
        std::fprintf(stderr, "[pick]  block_over_edge 候选=%d（仅验证块框）\n",
                     (int)cands.size());
    }

    if (covered_out) *covered_out = covered;
    opt_ = saved;
    update();
    return covered && block_ok;
}

void ViewerWidget::update_hover(int px, int py) {
    PickResult r;
    pick_at(px, py, &r);
    const bool changed = (r.hit != hover_.hit) || (r.entity_id != hover_.entity_id)
                      || (r.block_id != hover_.block_id) || (r.kind != hover_.kind)
                      || (r.cell_id != hover_.cell_id);
    hover_ = r;

    QString text;
    if (r.hit) {
        if (r.kind == kPickCell && r.block_id == 0xFFFFFFFFu) {
            // 切片上的单元：报单元号，顺手给出当前变量的值
            text = QString::fromUtf8("切片单元 %1").arg(r.cell_id);
            const float t = field_t_for_cell(r.cell_id);
            if (t >= 0.0f && field_valid_) {
                const double v = (double)field_min_
                               + (double)t * ((double)field_max_ - (double)field_min_);
                text += QString::fromUtf8("  %1=%2")
                            .arg(field_name_).arg(v, 0, 'g', 5);
            }
        } else {
        const char* kind = pick_kind_name(r.kind);
        const EntityRecord* e = (r.entity_id < pack_.entity_count())
                                ? pack_.entity(r.entity_id) : 0;
        text = QString::fromUtf8("%1  ID=%2  %3")
                   .arg(QString::fromUtf8(kind))
                   .arg(r.entity_id)
                   .arg(e ? QString::fromUtf8(e->name) : QString("-"));
        if (r.kind != kPickBlock) {
            if (r.kind == kPickFace || r.kind == kPickCell) {
                // 顶点数在附加表高位；老数据没有这个信息，回退到“有没有独立边几何”
                u32 nv = r.face_nv;
                if (nv == 0) nv = edge_geom_missing_ ? 3u : 4u;
                const char* gname = (nv == 4) ? "四边形" : ((nv == 3) ? "三角形" : "面片");
                const mvw::u32 gid = (nv == 4) ? (r.prim / 2) : r.prim;
                text += QString::fromUtf8("  %1=%2")
                           .arg(QString::fromUtf8(gname)).arg(gid);
            } else {
                text += QString::fromUtf8("  图元=%1").arg(r.prim);
            }
            text += QString::fromUtf8("  块=%1").arg(r.block_id);
            if ((r.kind == kPickFace || r.kind == kPickCell)
                && r.block_id < block_quad_cell_count_.size()
                && block_quad_cell_[r.block_id]) {
                text += QString::fromUtf8("  单元=%1").arg(r.cell_id);
            } else if (r.block_id == 0xFFFFFFFFu) {
                text += QString::fromUtf8("  切片 单元=%1").arg(r.cell_id);
            }
        } else {
            text += QString::fromUtf8("  块=%1").arg(r.block_id);
        }
        }
    } else {
        text = QString::fromUtf8("无对象");
    }

    if (changed) {
        hover_text_ = text;
        emit hover_changed(text);
        update();
    }
}

// 需求 §二 7：框选。像素级：把矩形区域内的 ID 缓冲读回来，真正被框住的像素才算命中。
// 包围盒相交的问题在于“框住空白也算选中”，尤其斜面上大片空区域。
int ViewerWidget::box_select(int x0, int y0, int x1, int y1) {
    if (!loaded_) return 0;
    if (x0 > x1) std::swap(x0, x1);
    if (y0 > y1) std::swap(y0, y1);

    std::vector<u32> ents;
    std::vector<u32> slice_cells;
    if (begin_id_pass()) {
        std::vector<u64> ids;
        const int dpr = devicePixelRatio();
        picker_.read_region(x0 * dpr, y0 * dpr,
                            (x1 - x0) * dpr, (y1 - y0) * dpr, ids);
        doneCurrent();
        for (size_t i = 0; i < ids.size(); ++i) {
            const u32 low = (u32)ids[i];
            const u32 kind = (low >> 30) & 0x3u;
            const u32 code = (u32)(ids[i] >> 32);
            u32 blk = code;
            u32 bcg = 0xFFFFFFFFu;
            if (pick_bc_encode_) { blk = code / kPickGroupsPerBlock; bcg = code % kPickGroupsPerBlock; }
            // 切片面：三角形号查截面表，收集单元号。
            // 注意先判保留块号，再做 BC 解码。
            if (code == kPickSliceBlock) {
                const u32 cell = slice_cell_of_tri(low & 0x3FFFFFFFu);
                if (cell != 0xFFFFFFFFu) slice_cells.push_back(cell);
                continue;
            }
            if (blk >= geoms_.size()) continue;
            u32 e = 0xFFFFFFFFu;
            if (kind == kPickGeomFace) {
                // 命中到具体 BC 时取那个 patch 的实体
                if (bcg != 0xFFFFFFFFu && bcg < geoms_[blk].faces.size())
                    e = geoms_[blk].faces[bcg].ent;
                else
                    e = geoms_[blk].ent_face;
            }
            else if (kind == kPickGeomEdge)  e = geoms_[blk].ent_edge;
            else if (kind == kPickGeomPoint) e = geoms_[blk].ent_point;
            if (e != 0xFFFFFFFFu) ents.push_back(e);
        }
        std::sort(ents.begin(), ents.end());
        ents.erase(std::unique(ents.begin(), ents.end()), ents.end());
    }

    if (!slice_cells.empty()) {
        const mvw::u64 ncell = pack_.header().cell_count;
        if (ncell && cell_sel_.size() != ncell) cell_sel_.reset(ncell);
        std::sort(slice_cells.begin(), slice_cells.end());
        slice_cells.erase(std::unique(slice_cells.begin(), slice_cells.end()), slice_cells.end());
        for (size_t i = 0; i < slice_cells.size(); ++i)
            cell_sel_.set(slice_cells[i], true);
        if (gl_ok_) {
            makeCurrent();
            rebuild_slice_aux_geometry();
            doneCurrent();
        }
        emit selection_changed((int)cell_sel_.count());
        update();
        return (int)slice_cells.size();
    }

    if (!ents.empty()) {
        for (size_t i = 0; i < ents.size(); ++i) selected_.insert((unsigned)ents[i]);
        link_dirty_ = true; emit selection_changed(selected_.size());
        update();
        return (int)ents.size();
    }

    // 像素级没命中（比如只勾了网格块，它没有像素），回退到包围盒
    return box_select_box(x0, y0, x1, y1);
}

int ViewerWidget::box_select_box(int x0, int y0, int x1, int y1) {
    if (!loaded_) return 0;
    const int vw = width();
    const int vh = height();
    const Mat4 vp = current_vp();

    if (x0 > x1) std::swap(x0, x1);
    if (y0 > y1) std::swap(y0, y1);

    int hits = 0;
    const int mask = opt_.pick_mask;

    for (u32 i = 0; i < pack_.entity_count(); ++i) {
        const EntityRecord* e = pack_.entity(i);
        if (!e) continue;
        if (!entity_visible(i)) continue;

        // 按拾取类别过滤
        int kind = 0;
        if (e->type == kEntityBlock) kind = kPickBlock;
        else if (e->type == kEntityMeshSurface) kind = kPickFace;
        else if (e->type == kEntityCadLine) kind = kPickEdge;
        else if (e->type == kEntityCadSurface) kind = kPickFace;
        else if (e->type == kEntityCadPoint) kind = kPickPoint;
        else continue;
        if (!(mask & kind)) continue;

        BBox3d bb;
        bb.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
        bb.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
        if (bb.empty()) continue;

        // 8 角投影，取屏幕 AABB
        float sxmin = 1e30f, symin = 1e30f, sxmax = -1e30f, symax = -1e30f;
        bool any = false;
        for (int c = 0; c < 8; ++c) {
            const double p[3] = {
                (c & 1) ? bb.mx.x : bb.mn.x,
                (c & 2) ? bb.mx.y : bb.mn.y,
                (c & 4) ? bb.mx.z : bb.mn.z
            };
            float sx = 0.0f, sy = 0.0f;
            if (!project_to_screen(p, vp, vw, vh, &sx, &sy, 0)) continue;
            any = true;
            if (sx < sxmin) sxmin = sx;
            if (sx > sxmax) sxmax = sx;
            if (sy < symin) symin = sy;
            if (sy > symax) symax = sy;
        }
        if (!any) continue;
        const bool overlap = !(sxmax < x0 || sxmin > x1 || symax < y0 || symin > y1);
        if (overlap) {
            selected_.insert((unsigned)i);
            ++hits;
        }
    }
    link_dirty_ = true; emit selection_changed(selected_.size());
    update();
    return hits;
}

void ViewerWidget::select_all() {
    selected_.clear();
    for (u32 i = 0; i < pack_.entity_count(); ++i) {
        const EntityRecord* e = pack_.entity(i);
        if (!e) continue;
        if (e->type == kEntityRoot) continue;
        if (!entity_visible(i)) continue;
        selected_.insert((unsigned)i);
    }
    link_dirty_ = true; emit selection_changed(selected_.size());
    update();
}

void ViewerWidget::clear_selection() {
    selected_.clear();
    cad_highlight_blocks_.clear();
    link_dirty_ = true; emit selection_changed(0);
    update();
}

void ViewerWidget::select_entity(u32 id, bool on) {
    if (on) selected_.insert((unsigned)id);
    else    selected_.remove((unsigned)id);
    link_dirty_ = true;
    // 选中的是数模面时，把它的关联块找出来标亮
    update_cad_highlight();
    emit selection_changed(selected_.size());
    update();
}

// ---------------------------------------------------------------------------
// 视图
// ---------------------------------------------------------------------------
void ViewerWidget::reset_view() {
    if (scene_box_.empty()) return;
    const Vec3d c = scene_box_.center();
    target_[0] = (float)c.x;
    target_[1] = (float)c.y;
    target_[2] = (float)c.z;
    dist_ = (float)(scene_box_.radius() * 3.2);
    if (dist_ < 1e-3f) dist_ = 1.0f;
    yaw_ = 0.7f;
    pitch_ = 0.5f;
    update();
}

// 标准视角：把相机搬到指定轴的某一侧看回来。
// 相机位置 = target + dist * (cos(pitch)cos(yaw), sin(pitch), cos(pitch)sin(yaw))；
// up 固定在 +Y，所以看向 ±Y 的两个视角不能正好 ±90°，否则视线与 up 平行会退化。
void ViewerWidget::set_standard_view(int v) {
    const float kPi = 3.14159265f;
    const float kTilt = 1.5f;          // ≈86°，留一点偏角避免 up 退化
    yaw_ = 0.0f;
    pitch_ = 0.0f;
    switch (v) {
    case 0: yaw_ = 0.0f;      pitch_ = 0.0f;   break;  // 从 +X 看
    case 1: yaw_ = kPi;       pitch_ = 0.0f;   break;  // 从 -X 看
    case 2: yaw_ = 0.0f;      pitch_ = kTilt;  break;  // 从 +Y 看
    case 3: yaw_ = 0.0f;      pitch_ = -kTilt; break;  // 从 -Y 看
    case 4: yaw_ = kPi * 0.5f; pitch_ = 0.0f;  break;  // 从 +Z 看（俯视）
    case 5: yaw_ = -kPi * 0.5f; pitch_ = 0.0f; break;  // 从 -Z 看
    default: yaw_ = 0.7f;     pitch_ = 0.5f;   break;  // 等轴测（默认）
    }
    update();
}

void ViewerWidget::set_pivot(double x, double y, double z) {
    target_[0] = (float)x;
    target_[1] = (float)y;
    target_[2] = (float)z;
    emit pivot_changed(target_[0], target_[1], target_[2]);
    update();
}

// 把坐标原点搬到屏幕上点中的那个位置。
// 拾取拿到的是深度（沿视线中心方向的距离），把它乘回视线方向就是世界坐标；
// 屏幕边缘会有少量偏差（透视下真实距离略大于深度），设置原点够用。
bool ViewerWidget::pivot_at_screen(int px, int py) {
    PickResult r;
    if (!pick_at(px, py, &r) || !r.hit) return false;

    // 用真实射线。以前这里是拿 target-eye 当方向，那只是屏幕中心的朝向：
    // 点在屏幕中心时看着对，一点边缘坐标原点就飞到别处。
    double eye[3], dir[3];
    camera_ray(px, py, eye, dir);

    // r.t 是视空间深度（沿光轴），沿射线的欧氏距离要除以 dir 与前向夹角的余弦。
    const double fwd[3] = { (double)target_[0] - eye[0],
                            (double)target_[1] - eye[1],
                            (double)target_[2] - eye[2] };
    const double fl = std::sqrt(fwd[0] * fwd[0] + fwd[1] * fwd[1] + fwd[2] * fwd[2]);
    if (fl < 1e-12) return false;
    const double cosang = (dir[0] * fwd[0] + dir[1] * fwd[1] + dir[2] * fwd[2]) / fl;
    if (cosang < 1e-6) return false;
    const double t = (double)r.t / cosang;
    if (!(t > 0.0) || t > 1e12) return false;   // 深度异常就不动，别把原点甩飞

    const double nx = eye[0] + dir[0] * t;
    const double ny = eye[1] + dir[1] * t;
    const double nz = eye[2] + dir[2] * t;
    set_pivot(nx, ny, nz);
    std::fprintf(stderr, "[cfdviewer] 坐标原点 -> (%.4f, %.4f, %.4f)\n", nx, ny, nz);
    return true;
}

void ViewerWidget::get_scene_center(double* xyz) const {
    xyz[0] = target_[0];
    xyz[1] = target_[1];
    xyz[2] = target_[2];
    if (scene_box_.empty()) return;
    const Vec3d c = scene_box_.center();
    xyz[0] = c.x;
    xyz[1] = c.y;
    xyz[2] = c.z;
}

void ViewerWidget::set_camera_distance_scale(float s) {
    if (s <= 0.0f) return;
    dist_ *= s;
    update();
}

void ViewerWidget::render_once() {
    // 必须先让 Qt 把 QOpenGLWidget 的 FBO 绑好，才轮得到我们的 paintGL。
    // grabFramebuffer 是这个类里唯一能强制完成一次完整渲染的公开入口
    // （内部含一次 glReadPixels，所以绝对值略高于真实帧时间）。
    if (!gl_ok_) return;
    grabFramebuffer();
}

void ViewerWidget::get_pivot(double* xyz) const {
    xyz[0] = target_[0];
    xyz[1] = target_[1];
    xyz[2] = target_[2];
}

void ViewerWidget::get_selected_center(double* xyz) const {
    xyz[0] = target_[0];
    xyz[1] = target_[1];
    xyz[2] = target_[2];
    if (selected_.isEmpty()) return;
    BBox3d b;
    for (QSet<unsigned>::const_iterator it = selected_.begin(); it != selected_.end(); ++it) {
        const EntityRecord* e = (*it < pack_.entity_count()) ? pack_.entity((u32)(*it)) : 0;
        if (!e) continue;
        b.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
        b.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
    }
    if (b.empty()) return;
    const Vec3d c = b.center();
    xyz[0] = c.x;
    xyz[1] = c.y;
    xyz[2] = c.z;
}

void ViewerWidget::zoom_to_selection() {
    if (selected_.isEmpty()) { reset_view(); return; }
    BBox3d b;
    for (QSet<unsigned>::const_iterator it = selected_.begin(); it != selected_.end(); ++it) {
        const EntityRecord* e = (*it < pack_.entity_count()) ? pack_.entity((u32)(*it)) : 0;
        if (!e) continue;
        b.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
        b.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
    }
    if (b.empty()) return;
    const Vec3d c = b.center();
    target_[0] = (float)c.x;
    target_[1] = (float)c.y;
    target_[2] = (float)c.z;
    dist_ = (float)(b.radius() * 2.6);
    if (dist_ < 1e-4f) dist_ = 1e-3f;
    update();
}

// 缩放到选中单元的包围盒（需求 §二 8）。
// 单元不是实体，没有现成的 bbox：逐个单元取节点坐标累加。
// cell_sel_ 为空时退回“单元高亮”（--cell 或点选单元），两者都没有就全景复位。
void ViewerWidget::zoom_to_selected_cells() {
    if (!pack_.valid() || scene_box_.empty()) {
        std::fprintf(stderr, "[zoom] cells=0 -> reset（场景未加载）\n");
        reset_view();
        return;
    }

    BBox3d b;
    u64 ncell = 0;
    u64 nskip = 0;
    // 单元号在包内是 u32（cell_node_positions 的入参），选择集下标可能按 u64 存
    auto add_cell = [this, &b, &ncell, &nskip](u64 cell) {
        std::vector<double> xyz;
        if (cell_node_positions((u32)cell, xyz) < 1) { ++nskip; return; }
        for (size_t k = 0; k + 2 < xyz.size(); k += 3)
            b.expand(Vec3d(xyz[k], xyz[k + 1], xyz[k + 2]));
        ++ncell;
    };

    if (cell_sel_.count() == 0 || cell_sel_.size() != pack_.header().cell_count) {
        // 没有单元选择，或者选择集还留在上一个包上（尺寸对不上）时，
        // 退回“单元高亮”（--cell / 点选单个单元）。
        if (link_cell_ == 0xFFFFFFFFu) {
            std::fprintf(stderr, "[zoom] cells=0 -> reset\n");
            reset_view();
            return;
        }
        add_cell(link_cell_);
    } else {
        const u32* w = cell_sel_.words();
        const u64 nw = cell_sel_.word_count();
        for (u64 wi = 0; wi < nw; ++wi) {
            u32 bits = w[wi];
            while (bits) {
                // 找最低置位：只遍历真正选中的单元，1 亿单元的位图也不用全扫
                int bit = 0;
                u32 t = bits;
                while (!(t & 1u)) { t >>= 1; ++bit; }
                const u64 cell = wi * 32u + (u64)bit;
                if (cell < cell_sel_.size()) add_cell(cell);
                bits &= bits - 1u;
            }
        }
    }

    if (b.empty() || ncell == 0) {
        std::fprintf(stderr, "[zoom] cells=%llu 找不到单元几何 -> reset\n",
                     (unsigned long long)ncell);
        reset_view();
        return;
    }

    const Vec3d c = b.center();
    target_[0] = (float)c.x;
    target_[1] = (float)c.y;
    target_[2] = (float)c.z;
    dist_ = (float)(b.radius() * 2.6);
    if (dist_ < 1e-4f) dist_ = 1e-4f;
    update();
    std::fprintf(stderr,
                 "[zoom] cells=%llu bbox=[%.4f %.4f %.4f]-[%.4f %.4f %.4f] dist=%.4f%s\n",
                 (unsigned long long)ncell,
                 b.mn.x, b.mn.y, b.mn.z, b.mx.x, b.mx.y, b.mx.z, (double)dist_,
                 nskip ? "（部分单元无拓扑，已跳过）" : "");
}

// 缩放到指定实体：相机搬到它的包围盒中心，距离按半径算，同时选中高亮。
void ViewerWidget::zoom_to_entity(u32 id) {
    if (!pack_.valid() || id >= pack_.entity_count()) return;
    const EntityRecord* e = pack_.entity(id);
    if (!e) return;
    BBox3d b;
    b.expand(Vec3d(e->bbox[0], e->bbox[1], e->bbox[2]));
    b.expand(Vec3d(e->bbox[3], e->bbox[4], e->bbox[5]));
    if (b.empty()) return;
    const Vec3d c = b.center();
    target_[0] = (float)c.x;
    target_[1] = (float)c.y;
    target_[2] = (float)c.z;
    dist_ = (float)(b.radius() * 2.6);
    if (dist_ < 1e-4f) dist_ = 1e-3f;
    selected_.clear();
    selected_.insert((unsigned)id);
    link_dirty_ = true;
    emit selection_changed(selected_.size());
    update();
}

// 每个实体的图元统计。一次遍历记录后按实体号累加，
// 树里才能看出“这个节点到底是什么、有多少东西”，而不是只有个英文名。
void ViewerWidget::entity_summaries(std::vector<QString>& out) const {
    const u32 n = pack_.valid() ? pack_.entity_count() : 0u;
    out.assign(n, QString());
    if (!n) return;
    std::vector<u64> nq(n, 0), ni(n, 0), nl(n, 0), np(n, 0);
    for (u32 i = 0; i < pack_.block_count(); ++i) {
        const BlockRecord* r = pack_.block(i);
        if (!r || r->entity_id >= n) continue;
        const u32 esz = (r->index_type == kIndexU16) ? 2u : 4u;
        const u64 nidx = r->index_bytes / esz;
        if (r->kind == kGeomFace) {
            nq[r->entity_id] += nidx / 6;              // 每四边形 2 个三角形
        } else if (r->kind == kGeomFaceInner) {
            if (r->lod == 0) ni[r->entity_id] += nidx / 6;
        } else if (r->kind == kGeomEdge) {
            if (r->lod == 0) nl[r->entity_id] += nidx / 2;
        } else if (r->kind == kGeomPoint) {
            np[r->entity_id] += r->vertex_bytes / 8;
        }
    }
    const QString sep = QString::fromUtf8(" · ");
    for (u32 e = 0; e < n; ++e) {
        QStringList parts;
        if (nq[e]) parts << QString::fromUtf8("%1 四边形").arg((qulonglong)nq[e]);
        if (ni[e]) parts << QString::fromUtf8("%1 内部面").arg((qulonglong)ni[e]);
        if (nl[e]) parts << QString::fromUtf8("%1 段线").arg((qulonglong)nl[e]);
        if (np[e]) parts << QString::fromUtf8("%1 点").arg((qulonglong)np[e]);
        if (!parts.isEmpty()) out[e] = parts.join(sep);
    }
}

QString ViewerWidget::scene_text() const {
    if (!pack_.valid()) return QString::fromUtf8("未加载");
    const FileHeader& h = pack_.header();
    QString s = QString::fromUtf8("单元 %1 · 节点 %2 · 面 %3 · 块 %4 · 实体 %5")
                    .arg((qulonglong)h.cell_count)
                    .arg((qulonglong)h.node_count)
                    .arg((qulonglong)h.face_count)
                    .arg(h.max_block_id)
                    .arg(h.entity_count);
    return s;
}

// ---------------------------------------------------------------------------
// 交互
// ---------------------------------------------------------------------------
void ViewerWidget::mousePressEvent(QMouseEvent* e) {
    last_pos_ = e->pos();
    press_pos_ = e->pos();
    dragging_ = true;
    box_selecting_ = (e->modifiers() & Qt::ControlModifier) && e->button() == Qt::LeftButton;
    box_cur_ = e->pos();
    box_visible_ = false;
    setFocus();
}

void ViewerWidget::mouseMoveEvent(QMouseEvent* e) {
    if (!dragging_) {
        // 只记位置，真正拾取交给节流定时器
        hover_pending_ = e->pos();
        if (!hover_timer_.isActive()) hover_timer_.start();
        return;
    }
    const QPoint d = e->pos() - last_pos_;
    last_pos_ = e->pos();

    if (e->buttons() & Qt::MiddleButton) {
        // 平移：拖拽方向 = 物体移动方向。
        // 屏幕右向量 right=(sin y, 0, -cos y)，上向量 up = right × forward。
        // 按住往右拖，物体跟着往右，所以 target 要往反方向（左）移。
        const float sy = std::sin(yaw_), cy = std::cos(yaw_);
        const float sp = std::sin(pitch_), cp = std::cos(pitch_);
        const float rx = sy, ry = 0.0f, rz = -cy;
        const float fx = -cp * cy, fy = -sp, fz = -cp * sy;
        const float ux = ry * fz - rz * fy;
        const float uy = rz * fx - rx * fz;
        const float uz = rx * fy - ry * fx;
        const float scale = dist_ * 0.0015f;
        target_[0] += (-rx * d.x() + ux * d.y()) * scale;
        target_[1] += (-ry * d.x() + uy * d.y()) * scale;
        target_[2] += (-rz * d.x() + uz * d.y()) * scale;
        update();
        return;
    }

    if (box_selecting_) {
        box_cur_ = e->pos();
        box_visible_ = (std::abs(e->pos().x() - press_pos_.x()) > 4
                        || std::abs(e->pos().y() - press_pos_.y()) > 4);
        update();
        return;
    }

    // 旋转：pitch 原本是 -=，即下拖时相机往下跑、物体往上跑，和手相反。
    // 改成 += 之后：下拖 → 相机上升 → 物体跟着向下。
    yaw_   += d.x() * 0.01f;
    pitch_ += d.y() * 0.01f;
    if (pitch_ >  1.55f) pitch_ =  1.55f;
    if (pitch_ < -1.55f) pitch_ = -1.55f;
    update();
}

void ViewerWidget::mouseReleaseEvent(QMouseEvent* e) {
    const QPoint d = e->pos() - press_pos_;
    const bool moved = (std::abs(d.x()) > 4 || std::abs(d.y()) > 4);

    if (box_selecting_ && moved) {
        box_select(press_pos_.x(), press_pos_.y(), e->pos().x(), e->pos().y());
    } else if (e->button() == Qt::LeftButton && !moved) {
        // 单击拾取：Ctrl 加选，Shift 减选
        PickResult r;
        if (pick_at(e->pos().x(), e->pos().y(), &r) && r.hit) {
            // 切片上的单元是“临时数据”，不进实体选择集，走单元选择集
            if (r.kind == kPickCell && r.block_id == 0xFFFFFFFFu) {
                const mvw::u64 ncell = pack_.header().cell_count;
                if (ncell && cell_sel_.size() != ncell) cell_sel_.reset(ncell);
                if (cell_sel_.size() > r.cell_id) {
                    const bool on = !cell_sel_.test(r.cell_id);
                    cell_sel_.set(r.cell_id, on);
                    if (gl_ok_) {
                        makeCurrent();
                        rebuild_slice_aux_geometry();
                        doneCurrent();
                    }
                    emit selection_changed((int)cell_sel_.count());
                    update();
                }
                return;
            }
            const unsigned id = (unsigned)r.entity_id;
            if (e->modifiers() & Qt::ShiftModifier) {
                selected_.remove(id);
            } else if (e->modifiers() & Qt::ControlModifier) {
                if (selected_.contains(id)) selected_.remove(id);
                else selected_.insert(id);
            } else {
                selected_.clear();
                selected_.insert(id);
            }
            link_dirty_ = true; emit selection_changed(selected_.size());
        } else if (!(e->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier))) {
            selected_.clear();
            link_dirty_ = true; emit selection_changed(0);
        }
    }

    // Alt + 左键单击：把坐标原点（旋转中心）搬到点中的位置。
    // 与 Ctrl（加选）/ Shift（减选）/ 双击（缩放到对象）都不冲突。
    if (e->button() == Qt::LeftButton && !moved && (e->modifiers() & Qt::AltModifier))
        pivot_at_screen(e->pos().x(), e->pos().y());
    dragging_ = false;
    box_selecting_ = false;
    box_visible_ = false;
    update();
}

void ViewerWidget::mouseDoubleClickEvent(QMouseEvent* e) {
    PickResult r;
    if (pick_at(e->pos().x(), e->pos().y(), &r) && r.hit) {
        selected_.clear();
        selected_.insert((unsigned)r.entity_id);
        link_dirty_ = true; emit selection_changed(1);
        zoom_to_selection();
    }
}

void ViewerWidget::wheelEvent(QWheelEvent* e) {
    const int steps = e->angleDelta().y() / 120;
    dist_ *= std::pow(1.15f, -steps);
    if (dist_ < 1e-4f) dist_ = 1e-4f;
    update();
}

void ViewerWidget::keyPressEvent(QKeyEvent* e) {
    if (e->key() == Qt::Key_R) { reset_view(); return; }
    if (e->key() == Qt::Key_A && (e->modifiers() & Qt::ControlModifier)) { select_all(); return; }
    if (e->key() == Qt::Key_Escape) { clear_selection(); return; }
    if (e->key() == Qt::Key_F) { zoom_to_selection(); return; }
    QOpenGLWidget::keyPressEvent(e);
}

