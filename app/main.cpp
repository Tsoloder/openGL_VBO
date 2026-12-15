// 入口：Qt 5.12 宿主
#include <QApplication>
#include <QMainWindow>
#include <QMenuBar>
#include <QToolBar>
#include <QFileDialog>
#include <QStatusBar>
#include <QSurfaceFormat>
#include <QLabel>
#include <QMessageBox>
#include <QDockWidget>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QTreeWidgetItemIterator>
#include <QTimer>
#include <QAction>
#include <QColorDialog>
#include <QInputDialog>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QEventLoop>
#include <QDateTime>

#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  include <windows.h>
#  include <io.h>
#  include <fcntl.h>
#endif

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <functional>

#include "viewer_widget.h"
#include "display_panel.h"
#include "meshview/import_cgns.h"    // 直接把 .cgns 丢进来时用它转包
#include "meshview/pack_format.h"

using namespace mvw;

// 验收截图模式：--shot=<目录> 依次应用几组显示状态并存 PNG。
// 这不是产品功能，是为了每次改完能自动出一组对照图，省得手动点。
struct ShotStep {
    const char* name;
    int   face_mode;
    bool  faces;
    bool  edges;
    bool  points;
    bool  blocks;
    int   point_shape;
    float alpha;
    int   grad_face;
    int   grad_edge;
    float dist_scale;
    bool  colormap;
    int   axes;          // -1 = 不动，0 = 关，1 = 开
};

static void add_step(std::vector<ShotStep>& v, const char* name, int face_mode,
                     bool faces, bool edges, bool points, bool blocks,
                     int shape, float alpha, int grad_face, int grad_edge,
                     float dist_scale) {
    ShotStep s;
    s.name = name;
    s.face_mode = face_mode;
    s.faces = faces;
    s.edges = edges;
    s.points = points;
    s.blocks = blocks;
    s.point_shape = shape;
    s.alpha = alpha;
    s.grad_face = grad_face;
    s.grad_edge = grad_edge;
    s.dist_scale = dist_scale;
    s.colormap = false;
    s.axes = -1;
    v.push_back(s);
}

static void run_shot_mode(ViewerWidget* view, const QString& dir, int stdView,
                          const double* pivot, bool zoomCells) {
    QDir().mkpath(dir);

    std::vector<ShotStep> steps;
    add_step(steps, "01_blocks_only",    kFaceWire,      false, false, false, true,  kPointDot,     1.0f,  0, 0, 1.0f);
    add_step(steps, "02_edges_only",     kFaceWire,      false, true,  false, false, kPointDot,     1.0f,  0, 0, 1.0f);
    add_step(steps, "03_points_only",    kFaceWire,      false, false, true,  false, kPointDot,     1.0f,  0, 0, 0.30f);
    add_step(steps, "04_faces_lit",      kFaceLit,       true,  false, false, false, kPointDot,     1.0f,  0, 0, 1.0f);
    add_step(steps, "05_points_ring",    kFaceWire,      false, false, true,  false, kPointRing,    1.0f,  0, 0, 0.20f);
    add_step(steps, "06_points_cross",   kFaceWire,      false, false, true,  false, kPointCross,   1.0f,  0, 0, 0.20f);
    add_step(steps, "07_grad_face_y",    kFaceFlat,      true,  true,  false, false, kPointDot,     1.0f,  kGradientY, 0, 1.0f);
    add_step(steps, "08_transparent",    kFaceSolidWire, true,  true,  false, false, kPointDot,     0.35f, 0, 0, 1.0f);
    add_step(steps, "09_solid_wire",     kFaceSolidWire, true,  true,  false, false, kPointDot,     1.0f,  0, 0, 1.0f);
    {
        ShotStep s;
        s.name = "10_colormap";
        s.face_mode = kFaceLit;
        s.faces = true;
        s.edges = false;
        s.points = false;
        s.blocks = false;
        s.point_shape = kPointDot;
        s.alpha = 1.0f;
        s.grad_face = 0;
        s.grad_edge = 0;
        s.dist_scale = 1.0f;
        s.colormap = true;
        s.axes = -1;
        steps.push_back(s);
    }
    // 坐标系（gizmo）开关：11 关、12 开。用它确认面板上的「屏幕坐标系」到底能不能切
    {
        ShotStep s;
        s.name = "11_axes_off";
        s.face_mode = kFaceSolidWire;
        s.faces = true;
        s.edges = true;
        s.points = false;
        s.blocks = false;
        s.point_shape = kPointDot;
        s.alpha = 1.0f;
        s.grad_face = 0;
        s.grad_edge = 0;
        s.dist_scale = 1.0f;
        s.colormap = false;
        s.axes = 0;
        steps.push_back(s);
        s.name = "12_axes_on";
        s.axes = 1;
        steps.push_back(s);
    }

    // runner 必须在堆上：run_shot_mode 会在 app.exec() 之前返回，栈上对象不能用。
    std::function<void(size_t)>* runner = new std::function<void(size_t)>();
    *runner = [view, dir, steps, runner, stdView, pivot, zoomCells](size_t i) {
        if (i >= steps.size()) {
            view->print_pool_report();
            qApp->quit();
            return;
        }
        DisplayOptions o = view->options();
        o.face_mode  = steps[i].face_mode;
        o.show_faces = steps[i].faces;
        o.show_edges = steps[i].edges;
        o.show_points = steps[i].points;
        o.show_blocks = steps[i].blocks;
        o.point_shape = steps[i].point_shape;
        o.face_alpha  = steps[i].alpha;
        o.grad_face   = steps[i].grad_face;
        o.grad_edge   = steps[i].grad_edge;
        o.colormap    = steps[i].colormap;
        if (steps[i].axes >= 0) o.show_axes = (steps[i].axes != 0);
        view->set_options(o);
        view->reset_view();
        // reset_view 会把视角拉回等轴测、把原点拉回场景中心；
        // 命令行指定了标准视角 / 坐标原点时，每步都要重新应用
        if (stdView >= 0) view->set_standard_view(stdView);
        if (pivot) view->set_pivot(pivot[0], pivot[1], pivot[2]);
        // reset_view 会把相机拉回全景：单元缩放要在每步复位之后重新应用，
        // 否则 --zoom-cells 的截图又被打回全景。
        if (zoomCells) view->zoom_to_selected_cells();
        if (steps[i].dist_scale != 1.0f) view->set_camera_distance_scale(steps[i].dist_scale);
        view->update();
        // 先同步渲染一次：第一帧的调度结果还没填，抽稀级别会算错，
        // 截图拍到的就是“全量线糊成一片”。渲染两帧再用第二帧的结果。
        view->render_once();
        view->render_once();

        const QString path = dir + "/" + QString::fromLatin1(steps[i].name) + ".png";
        QTimer::singleShot(350, [view, path, i, runner]() {
            const QImage img = view->grabFramebuffer();
            const bool ok = img.save(path);
            std::fprintf(stderr, "[shot] %s -> %s (%dx%d)\n",
                         path.toUtf8().constData(), ok ? "ok" : "fail",
                         img.width(), img.height());
            // 中心像素拾取：验证 picking 路径
            PickResult pr;
            if (view->pick_at(view->width() / 2, view->height() / 2, &pr) && pr.hit) {
                std::fprintf(stderr, "[shot] center pick: kind=%d entity=%u block=%u t=%.3f\n",
                             pr.kind, pr.entity_id, pr.block_id, pr.t);
            } else {
                std::fprintf(stderr, "[shot] center pick: none\n");
            }
            (*runner)(i + 1);
        });
    };

    QTimer::singleShot(1200, [runner]() { (*runner)(0); });
}

// 帧时间实测：连续同步重绘 N 帧，量的是渲染侧的真实开销。
static void measure_frames(ViewerWidget* view, const char* label, int frames) {
    QElapsedTimer t;
    t.start();
    for (int i = 0; i < frames; ++i) view->render_once();
    const double total = (double)t.elapsed();
    const double ms = total / (double)(frames > 0 ? frames : 1);
    const SchedulerStats& st = view->last_stats();
    std::fprintf(stderr,
                 "[bench] %-6s avg %.2f ms/frame (%.1f fps)  visible=%u culled=%u lod=[%u %u %u]\n",
                 label, ms, ms > 0.0 ? 1000.0 / ms : 0.0,
                 st.visible, st.culled, st.lod_counts[0], st.lod_counts[1], st.lod_counts[2]);
}

static void run_bench(ViewerWidget* view, int frames) {
    QTimer::singleShot(1500, [view, frames]() {
        std::fprintf(stderr, "[bench] scene: %s\n", view->scene_text().toUtf8().constData());
        view->reset_view();
        view->render_once();
        measure_frames(view, "far", frames);
        // 贴近看局部：右侧控制面板的“缩放到选中”后的典型视角
        view->set_camera_distance_scale(0.10f);
        view->render_once();
        measure_frames(view, "near", frames);
        view->print_pool_report();
        qApp->quit();
    });
}

// 拾取验收：按不同「可选择对象」组合，在同一批屏幕点上拾一遍，打印结果。
// 重点验证需求 §二 4：只勾网格线时，拾取应该穿过面拿到线。
static void run_pick_test(ViewerWidget* view) {
    QTimer::singleShot(1500, [view]() {
        struct Case {
            const char* name;
            int  mask;
            bool faces;
            bool edges;
            bool points;
            int  face_mode;
        };
        std::vector<Case> cases;
        {
            Case c;
            c.name = "only_face";  c.mask = kPickFace;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            c.name = "only_edge";  c.mask = kPickEdge;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            c.name = "only_point"; c.mask = kPickPoint;
            c.faces = true;  c.edges = true;  c.points = true;  c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            c.name = "face+edge";  c.mask = kPickFace | kPickEdge;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            c.name = "only_block"; c.mask = kPickBlock;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            c.name = "only_cell";  c.mask = kPickCell;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceSolidWire;
            cases.push_back(c);
            // 线框模式下非结构的三角面片还应该能选（结构网格这里应该穿透到线）
            c.name = "wire_face";  c.mask = kPickFace;
            c.faces = true;  c.edges = true;  c.points = false; c.face_mode = kFaceWire;
            cases.push_back(c);
        }

        for (size_t i = 0; i < cases.size(); ++i) {
            DisplayOptions o = view->options();
            o.pick_mask = cases[i].mask;
            o.show_faces = cases[i].faces;
            o.show_edges = cases[i].edges;
            o.show_points = cases[i].points;
            o.face_mode = cases[i].face_mode;
            view->set_options(o);
            view->reset_view();
            view->render_once();          // 同步描一帧，last_reqs_ 才是最新的

            std::fprintf(stderr, "[pick] --- %s (mask=%d) ---\n", cases[i].name, cases[i].mask);
            const int w = view->width();
            const int h = view->height();
            const int pts[5][2] = {
                { w / 2, h / 2 },
                { w / 2 + w / 6, h / 2 },
                { w / 2 - w / 6, h / 2 + h / 8 },
                { w / 2, h / 2 - h / 6 },
                { w / 8, h / 8 }
            };
            for (int k = 0; k < 5; ++k) {
                PickResult r;
                QElapsedTimer t;
                t.start();
                const bool hit = view->pick_at(pts[k][0], pts[k][1], &r);
                const double cost = (double)t.elapsed();
                if (hit && r.hit) {
                    std::fprintf(stderr,
                                 "[pick]  (%4d,%4d) kind=%d block=%u prim=%u cell=%u nv=%u t=%.2f  [%.1f ms]\n",
                                 pts[k][0], pts[k][1], r.kind, r.block_id, r.prim, r.cell_id,
                                 r.face_nv, r.t, cost);
                } else {
                    std::fprintf(stderr, "[pick]  (%4d,%4d) miss  [%.1f ms]\n",
                                 pts[k][0], pts[k][1], cost);
                }
            }
        }
        // 切片上的单元：单独一组，外壳必须关掉（否则 ID 缓冲里先被外壳占住）
        if (view->slice_enabled()) {
            DisplayOptions o = view->options();
            o.pick_mask = kPickCell;
            o.show_faces = false;
            o.show_edges = false;
            o.show_points = false;
            view->set_options(o);
            view->reset_view();
            view->render_once();
            std::fprintf(stderr, "[pick] --- slice_cell ---\n");
            const int w = view->width();
            const int h = view->height();
            PickResult r;
            if (view->pick_at(w / 2, h / 2, &r) && r.hit) {
                std::fprintf(stderr,
                             "[pick]  (%4d,%4d) kind=%d block=%u prim=%u cell=%u t=%.2f\n",
                             w / 2, h / 2, r.kind, r.block_id, r.prim, r.cell_id, r.t);
            } else {
                std::fprintf(stderr, "[pick]  (%4d,%4d) miss\n", w / 2, h / 2);
            }

            // 切片单元框选：验证“截面表 → 单元集 → 高亮几何”这条链
            const int n = view->box_select(w / 2 - 24, h / 2 - 24,
                                           w / 2 + 24, h / 2 + 24);
            std::fprintf(stderr, "[pick] --- box_select_slice_cells ---\n");
            std::fprintf(stderr, "[pick]  hits=%d cell_sel=%llu\n",
                         n, (unsigned long long)view->cell_selection_count());
            // 切片 + 单元棱 + 选中高亮三段都应该在临时池里活着
            view->print_pool_report();
        }

        // 框选（像素级）：中心框一个矩形，看命中多少个实体
        {
            view->clear_selection();
            const int w3 = view->width();
            const int h3 = view->height();
            DisplayOptions o3 = view->options();
            o3.pick_mask = kPickFace | kPickEdge;
            o3.show_faces = true;
            o3.face_mode = kFaceSolidWire;
            view->set_options(o3);
            view->render_once();
            const int n = view->box_select(w3 / 2 - w3 / 8, h3 / 2 - h3 / 8,
                                           w3 / 2 + w3 / 8, h3 / 2 + h3 / 8);
            std::fprintf(stderr, "[pick] --- box_select ---\n");
            std::fprintf(stderr, "[pick]  box hits=%d selected=%d\n",
                         n, (int)view->selection().size());
        }

        // 切片面拾取：剖面代表内部单元的截面，开了切片并把面关掉才看得到
        if (view->slice_available()) {
            view->set_slice(2, 0.5f, true);
            DisplayOptions o2 = view->options();
            o2.pick_mask = kPickCell;
            o2.show_faces = false;
            view->set_options(o2);
            view->render_once();
            std::fprintf(stderr, "[pick] --- slice_cell ---\n");
            const int w2 = view->width();
            const int h2 = view->height();
            for (int k = 0; k < 3; ++k) {
                const int px = w2 / 2 + (k - 1) * (w2 / 8);
                PickResult r2;
                if (view->pick_at(px, h2 / 2, &r2) && r2.hit) {
                    std::fprintf(stderr, "[pick]  (%4d,%4d) slice kind=%d cell=%u nv=%u t=%.2f\n",
                                 px, h2 / 2, r2.kind, r2.cell_id, r2.face_nv, r2.t);
                } else {
                    std::fprintf(stderr, "[pick]  (%4d,%4d) slice miss\n", px, h2 / 2);
                }
            }
            view->set_slice(2, 0.5f, false);
        }

        // 需求 §二 5：块框与线/面同像素时块优先。
        // 投影是 private，自测逻辑放在 ViewerWidget 里，这里只调公开入口。
        bool covered = false;
        const bool block_ok = view->self_test_block_priority(&covered);
        // 未覆盖重叠场景时明确写 SKIP，不再伪装成 PASS；进程退出码保持 0
        // （既有脚本按文本判定，改退出码会误伤）。
        std::fprintf(stderr, "[pick] --- block_priority selftest: %s ---\n",
                     block_ok ? "PASS" : (covered ? "FAIL" : "SKIP"));
        qApp->quit();
    });
}

// ---------------------------------------------------------------------------
// 控制台代码页：Windows 控制台默认 936（GBK），而日志与源文件都是 UTF-8。
// 进程序把控制台切到 UTF-8，退出时再恢复原值（不把父控制台改坏）。
// ---------------------------------------------------------------------------
#if defined(_WIN32)
static UINT g_saved_cp = 0;
static void restore_console_cp() {
    if (g_saved_cp) ::SetConsoleOutputCP(g_saved_cp);
}
#endif

// ---------------------------------------------------------------------------
// CGNS → 包：直接把 .cgns 丢给查看器时，在临时目录里转一份缓存。
// 缓存名带源文件大小与修改时间，源文件一改就换成新缓存，不会读到旧数据。
// 返回空串表示失败，原因写在 error 里。
// ---------------------------------------------------------------------------
static QString cgns_to_cached_pack(const QString& cgnsPath, QString* error) {
    const QFileInfo fi(cgnsPath);
    if (!fi.exists()) {
        if (error) *error = QString::fromUtf8("找不到文件：%1").arg(cgnsPath);
        return QString();
    }
    const QString dir = QDir(QDir::tempPath()).filePath(QStringLiteral("mvview-cache"));
    QDir().mkpath(dir);
    const QString out = QDir(dir).filePath(
        QStringLiteral("%1-%2-%3-v%4.mvpack")
            .arg(fi.completeBaseName())
            .arg((qulonglong)fi.size())
            .arg(fi.lastModified().toSecsSinceEpoch())
            // 包格式版本必须进缓存名：否则升级格式后还会命中旧缓存，
            // 打开时就报“不是当前格式”，看起来像 CGNS 本身读不了。
            .arg((uint)mvw::kPackVersion));
    if (QFileInfo::exists(out)) return out;

    std::fprintf(stderr, "[cfdviewer] 正在转换 CGNS：%s\n", cgnsPath.toUtf8().constData());
    mvw::OpenFoamPackOptions opt;
    opt.max_cells_per_block = 500000;
    opt.verbose = true;
    const mvw::Status st = mvw::pack_cgns_to_mvpack(
        cgnsPath.toUtf8().constData(), out.toUtf8().constData(), opt);
    if (st != mvw::kOk) {
        QFile::remove(out);
        if (error) {
            if (st == mvw::kUnsupported)
                *error = QString::fromUtf8(
                             "%1\n\n这个 CGNS 的 Zone 形态暂不支持：\n"
                             "2D 结构化、带 Rind 的结构化、只有 NGON_n 没有 NFACE_n 的面文件。")
                             .arg(cgnsPath);
            else
                *error = QString::fromUtf8("转换 CGNS 失败：%1 (%2)")
                             .arg(cgnsPath)
                             .arg(QString::fromLatin1(mvw::status_name(st)));
        }
        return QString();
    }
    return out;
}

int main(int argc, char** argv) {
#if defined(_WIN32)
    g_saved_cp = ::GetConsoleOutputCP();
    ::SetConsoleOutputCP(CP_UTF8);
    std::atexit(restore_console_cp);
#endif

    // 必须在 QApplication 构造之前设置，否则已创建的上下文不会生效
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    fmt.setSamples(4);          // 4x MSAA：网格线在斜面上不断成虚线
    fmt.setSwapInterval(1);
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);

    QMainWindow win;
    win.setWindowTitle(QString::fromUtf8("CFD 网格查看器"));
    win.resize(1500, 900);

    ViewerWidget* view = new ViewerWidget(&win);
    win.setCentralWidget(view);

    // --notbo 要在窗口显示（initializeGL / build_scene）之前生效，
    // 所以先扫一遍 argv，不能等后面的参数解析循环。
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--notbo") == 0) {
            view->set_tbo_enabled(false);
            break;
        }
    }

    // ---- 实体树 ----
    QDockWidget* dock = new QDockWidget(QString::fromUtf8("实体"), &win);
    dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    QTreeWidget* tree = new QTreeWidget(dock);
    tree->setHeaderHidden(true);
    tree->setColumnCount(1);
    dock->setWidget(tree);
    win.addDockWidget(Qt::LeftDockWidgetArea, dock);

    // ---- 控制面板 ----
    QDockWidget* ctrlDock = new QDockWidget(QString::fromUtf8("显示与选择"), &win);
    ctrlDock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
    DisplayPanel* panel = new DisplayPanel(view, ctrlDock);
    ctrlDock->setWidget(panel);
    ctrlDock->setMinimumWidth(280);
    win.addDockWidget(Qt::RightDockWidgetArea, ctrlDock);

    bool building_tree = false;

    // 实体类型的中文名（树里显示用）
    auto zh_entity_type = [](mvw::u32 t) -> QString {
        switch (t) {
        case mvw::kEntityRoot:        return QString::fromUtf8("根");
        case mvw::kEntityGroup:       return QString::fromUtf8("分组");
        case mvw::kEntityCadPoint:    return QString::fromUtf8("点");
        case mvw::kEntityCadLine:     return QString::fromUtf8("线");
        case mvw::kEntityCadSurface:  return QString::fromUtf8("曲面");
        case mvw::kEntityMeshSurface: return QString::fromUtf8("网格面");
        case mvw::kEntityBlock:       return QString::fromUtf8("网格块");
        default:                      return QString::fromUtf8("未知");
        }
    };

    auto rebuild_tree = [&]() {
        building_tree = true;
        tree->clear();

        const unsigned n = view->entity_count();
        std::vector<QTreeWidgetItem*> items(n, (QTreeWidgetItem*)0);

        // 每个实体的图元统计：节点上直接写出“多少个四边形 / 多少段线”，
        // 否则树里只有 x+、edges 这种内部名字，看不出到底是什么、有多少东西。
        std::vector<QString> sums;
        view->entity_summaries(sums);

        for (unsigned i = 0; i < n; ++i) {
            const mvw::EntityRecord* e = view->entity(i);
            if (!e) continue;
            QString label = QString::fromUtf8(e->name);
            label += QString::fromUtf8("   [%1]").arg(zh_entity_type(e->type));
            if (i < sums.size() && !sums[i].isEmpty())
                label += QString::fromUtf8("   ") + sums[i];
            QTreeWidgetItem* it = new QTreeWidgetItem();
            it->setText(0, label);
            it->setFlags(it->flags() | Qt::ItemIsUserCheckable);
            it->setCheckState(0, Qt::Checked);
            it->setData(0, Qt::UserRole, (int)e->id);
            items[e->id] = it;
        }

        for (unsigned i = 0; i < n; ++i) {
            const mvw::EntityRecord* e = view->entity(i);
            if (!e || !items[e->id]) continue;
            const mvw::u32 p = e->parent;
            if (p != mvw::kNoEntity && p < n && items[p])
                items[p]->addChild(items[e->id]);
            else
                tree->addTopLevelItem(items[e->id]);
        }

        tree->expandAll();
        building_tree = false;
    };

    // 勾/取消一个节点时级联到它下面的所有子节点（块 → 面/线/点）
    std::function<void(QTreeWidgetItem*, bool)> apply_visible;
    apply_visible = [&](QTreeWidgetItem* node, bool on) {
        if (!node) return;
        const mvw::u32 id = (mvw::u32)node->data(0, Qt::UserRole).toInt();
        view->set_entity_visible(id, on);
        building_tree = true;                       // 自己改勾选状态会重入 itemChanged
        node->setCheckState(0, on ? Qt::Checked : Qt::Unchecked);
        building_tree = false;
        for (int i = 0; i < node->childCount(); ++i)
            apply_visible(node->child(i), on);
    };

    QObject::connect(tree, &QTreeWidget::itemChanged,
                     [&](QTreeWidgetItem* it, int) {
        if (building_tree) return;
        apply_visible(it, it->checkState(0) == Qt::Checked);
    });

    // ---- 树右键菜单：缩放 / 选中 / 显隐 / 按 ID 的显示属性 ----
    // “缩放到对象”用实体自己的 bbox 算相机位置和距离，
    // 面的 bbox 已经贴到对应侧面，所以缩到 x+ 面不会变成缩到整块。
    // 样式菜单写的是 ViewerWidget 里的“原始覆盖”，继承状态由绘制时展开。
    tree->setContextMenuPolicy(Qt::CustomContextMenu);
    QObject::connect(tree, &QTreeWidget::customContextMenuRequested,
                     [&](const QPoint& pos) {
        QTreeWidgetItem* item = tree->itemAt(pos);
        if (!item) return;
        const mvw::u32 id = (mvw::u32)item->data(0, Qt::UserRole).toInt();
        const bool visible = item->checkState(0) == Qt::Checked;
        const EntityStyle cur = view->entity_style(id);

        QMenu menu(&win);
        QAction* actZoom  = menu.addAction(QString::fromUtf8("缩放到此对象"));
        QAction* actSel   = menu.addAction(QString::fromUtf8("选中并高亮"));
        menu.addSeparator();
        QAction* actVis   = menu.addAction(visible ? QString::fromUtf8("隐藏")
                                                  : QString::fromUtf8("显示"));
        menu.addSeparator();
        QAction* actColor = menu.addAction(QString::fromUtf8("设置颜色…"));
        QAction* actAlpha = menu.addAction(QString::fromUtf8("透明度…"));
        QMenu* modeMenu = menu.addMenu(QString::fromUtf8("面模式"));
        QAction* actModeInherit = modeMenu->addAction(QString::fromUtf8("继承"));
        QAction* actModeLit     = modeMenu->addAction(QString::fromUtf8("光照"));
        QAction* actModeFlat    = modeMenu->addAction(QString::fromUtf8("非光照"));
        QAction* actModeWire    = modeMenu->addAction(QString::fromUtf8("线框"));
        QAction* actModeSolid   = modeMenu->addAction(QString::fromUtf8("实体线框"));
        actModeInherit->setCheckable(true);
        actModeInherit->setChecked(cur.face_mode < 0);
        QAction* modeActs[4] = { actModeLit, actModeFlat, actModeWire, actModeSolid };
        for (int m = 0; m < 4; ++m) {
            modeActs[m]->setCheckable(true);
            modeActs[m]->setChecked(cur.face_mode == m);
        }
        QAction* actStyleClear = menu.addAction(QString::fromUtf8("清除样式"));

        QAction* chosen = menu.exec(tree->viewport()->mapToGlobal(pos));
        if (chosen == actZoom) {
            view->zoom_to_entity(id);
        } else if (chosen == actSel) {
            view->select_entity(id, true);
        } else if (chosen == actVis) {
            apply_visible(item, !visible);
        } else if (chosen == actColor) {
            QColor init(160, 185, 210);
            if (cur.color_on) init = QColor::fromRgbF(cur.rgb[0], cur.rgb[1], cur.rgb[2]);
            const QColor c = QColorDialog::getColor(init, &win,
                                                    QString::fromUtf8("设置实体颜色"));
            if (c.isValid())
                view->set_entity_color(id, true, (float)c.redF(), (float)c.greenF(),
                                       (float)c.blueF());
        } else if (chosen == actAlpha) {
            bool ok = false;
            const int curpct = cur.alpha_on ? (int)(cur.alpha * 100.0f + 0.5f) : 100;
            const int v = QInputDialog::getInt(
                &win, QString::fromUtf8("设置透明度"),
                QString::fromUtf8("不透明度 0-100（100 = 清除覆盖）:"),
                curpct, 0, 100, 5, &ok);
            if (ok) {
                if (v >= 100) view->set_entity_alpha(id, false, 1.0f);
                else          view->set_entity_alpha(id, true, (float)v / 100.0f);
            }
        } else if (chosen == actModeInherit) {
            view->set_entity_face_mode(id, -1);
        } else if (chosen == actModeLit) {
            view->set_entity_face_mode(id, kFaceLit);
        } else if (chosen == actModeFlat) {
            view->set_entity_face_mode(id, kFaceFlat);
        } else if (chosen == actModeWire) {
            view->set_entity_face_mode(id, kFaceWire);
        } else if (chosen == actModeSolid) {
            view->set_entity_face_mode(id, kFaceSolidWire);
        } else if (chosen == actStyleClear) {
            view->clear_entity_style(id);
        }
    });

    // ---- 命令行按实体 ID 的显示属性（需求 §一 14、§一 20）----
    // 解析阶段只记录：load_pack 成功会清空旧样式，早写会被抹掉。
    struct EntityStyleCmd {
        enum Kind { kColor, kAlpha, kMode };
        Kind     kind;
        mvw::u32 id;
        float    r, g, b;
        float    alpha;
        int      mode;
        EntityStyleCmd() : kind(kColor), id(0), r(1.0f), g(1.0f), b(1.0f),
                           alpha(1.0f), mode(-1) {}
    };
    std::vector<EntityStyleCmd> entStyleCmds;
    auto apply_entity_styles = [&]() {
        for (size_t i = 0; i < entStyleCmds.size(); ++i) {
            const EntityStyleCmd& c = entStyleCmds[i];
            if (c.id >= view->entity_count()) {
                std::fprintf(stderr, "[style] skip id=%u（实体不存在，共 %u 个）\n",
                             (unsigned)c.id, view->entity_count());
                continue;
            }
            if (c.kind == EntityStyleCmd::kColor) {
                view->set_entity_color(c.id, true, c.r, c.g, c.b);
                std::fprintf(stderr, "[style] id=%u color=#%02X%02X%02X\n", (unsigned)c.id,
                             (int)(c.r * 255.0f + 0.5f), (int)(c.g * 255.0f + 0.5f),
                             (int)(c.b * 255.0f + 0.5f));
            } else if (c.kind == EntityStyleCmd::kAlpha) {
                view->set_entity_alpha(c.id, true, c.alpha);
                std::fprintf(stderr, "[style] id=%u alpha=%.2f\n", (unsigned)c.id,
                             (double)c.alpha);
            } else {
                view->set_entity_face_mode(c.id, c.mode);
                const char* mn = c.mode == kFaceLit ? "lit"
                               : c.mode == kFaceFlat ? "flat"
                               : c.mode == kFaceWire ? "wire" : "solid";
                std::fprintf(stderr, "[style] id=%u mode=%s\n", (unsigned)c.id, mn);
            }
        }
    };

    // ---- 状态栏 ----
    QLabel* statScene = new QLabel(QString::fromUtf8("未加载"));
    QLabel* statHover = new QLabel(QString::fromUtf8("无对象"));
    QLabel* statFps   = new QLabel(QString("-"));
    statHover->setMinimumWidth(320);
    win.statusBar()->addWidget(statScene, 1);
    win.statusBar()->addPermanentWidget(statHover);
    win.statusBar()->addPermanentWidget(statFps);

    QObject::connect(view, &ViewerWidget::hover_changed, statHover, &QLabel::setText);
    QObject::connect(view, &ViewerWidget::scene_loaded, [&]() {
        statScene->setText(view->scene_text());
        panel->sync_from_viewer();
    });

    QTimer* fpsTimer = new QTimer(&win);
    QObject::connect(fpsTimer, &QTimer::timeout, [&]() {
        statFps->setText(QString::fromUtf8("%1 FPS").arg(view->fps(), 0, 'f', 1));
    });
    fpsTimer->start(500);

    // ---- 打开文件（.cgns 与 .mvpack 都接）----
    auto load_file = [&](const QString& path) -> bool {
        // 大包的 mmap + 建场景、CGNS 的转换都要阻塞主线程，先把话说出去：
        // 状态栏提示 + 沙漏光标，否则“点了没动静”和“正在读”分不出来。
        win.statusBar()->showMessage(QString::fromUtf8("正在加载 %1 …").arg(path));
        QApplication::setOverrideCursor(Qt::WaitCursor);
        // 这里只刷绘制，不管用户输入：菜单回调里处理输入事件会重入
        QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

        QString err;
        QString packPath = path;
        if (path.endsWith(QStringLiteral(".cgns"), Qt::CaseInsensitive)) {
            packPath = cgns_to_cached_pack(path, &err);
            if (packPath.isEmpty()) {
                QApplication::restoreOverrideCursor();
                win.statusBar()->clearMessage();
                QMessageBox::warning(&win, QString::fromUtf8("打开失败"), err);
                return false;
            }
        }
        const bool ok = view->load_pack(packPath, &err);
        QApplication::restoreOverrideCursor();
        if (!ok) {
            win.statusBar()->clearMessage();
            QMessageBox::warning(&win, QString::fromUtf8("打开失败"), err);
            return false;
        }
        rebuild_tree();
        // 换包之后必须复位视图并同步右侧面板：否则相机还停在上一个包的位置，
        // 面板上的色标/切片/场名也还是旧的，看起来就像“打开没反应”。
        view->reset_view();
        panel->sync_from_viewer();
        win.setWindowTitle(QString::fromUtf8("CFD 网格查看器 - %1").arg(path));
        win.statusBar()->showMessage(view->scene_text(), 8000);
        std::fprintf(stderr, "[cfdviewer] loaded %s  entities=%u  %s\n",
                     path.toUtf8().constData(), view->entity_count(),
                     view->scene_text().toUtf8().constData());
        return true;
    };

    QMenu* fileMenu = win.menuBar()->addMenu(QString::fromUtf8("文件"));
    QAction* openAct = fileMenu->addAction(QString::fromUtf8("打开 CGNS / 网格包…"));
    QObject::connect(openAct, &QAction::triggered, [&]() {
        const QString path = QFileDialog::getOpenFileName(
            &win, QString::fromUtf8("打开 CGNS 或网格包"), QString(),
            QString::fromUtf8("CGNS 与网格包 (*.cgns *.mvpack);;CGNS 文件 (*.cgns);;"
                              "网格包 (*.mvpack);;所有文件 (*)"));
        if (path.isEmpty()) return;
        // 对话框刚关就在它的返回栈里转 CGNS、建场景，会让 QOpenGLWidget 的上下文
        // 状态错乱（表现就是“点了没反应”）。推到事件循环下一轮，等栈退干净再做。
        QTimer::singleShot(0, [load_file, path]() { load_file(path); });
    });
    // ---- 显示预设（需求 §一 20）：菜单与面板按钮共用同一组回调 ----
    // 对话框返回栈里直接做 load_preset（含 GL 重建）会踩 QOpenGLWidget 的
    // 上下文状态，和「打开包」一样推到事件循环下一轮。
    auto do_save_preset = [&]() {
        QString path = QFileDialog::getSaveFileName(
            &win, QString::fromUtf8("保存显示预设"), QString(),
            QString::fromUtf8("显示预设 (*.mvpreset);;所有文件 (*)"));
        if (path.isEmpty()) return;
        if (!path.endsWith(QStringLiteral(".mvpreset"), Qt::CaseInsensitive))
            path += QStringLiteral(".mvpreset");
        QString err;
        if (!view->save_preset(path, true, &err)) {
            QMessageBox::warning(&win, QString::fromUtf8("保存预设失败"), err);
            return;
        }
        win.statusBar()->showMessage(
            QString::fromUtf8("已保存显示预设 %1").arg(path), 5000);
    };
    auto do_load_preset = [&]() {
        const QString path = QFileDialog::getOpenFileName(
            &win, QString::fromUtf8("加载显示预设"), QString(),
            QString::fromUtf8("显示预设 (*.mvpreset);;所有文件 (*)"));
        if (path.isEmpty()) return;
        QString err;
        if (!view->load_preset(path, &err)) {
            QMessageBox::warning(&win, QString::fromUtf8("加载预设失败"), err);
            return;
        }
        panel->sync_from_viewer();
        if (!err.isEmpty())
            QMessageBox::warning(&win, QString::fromUtf8("预设部分内容被跳过"), err);
        win.statusBar()->showMessage(
            QString::fromUtf8("已加载显示预设 %1").arg(path), 5000);
    };
    QAction* presetSaveAct = fileMenu->addAction(QString::fromUtf8("保存显示预设…"));
    QObject::connect(presetSaveAct, &QAction::triggered,
                     [do_save_preset]() { QTimer::singleShot(0, do_save_preset); });
    QAction* presetLoadAct = fileMenu->addAction(QString::fromUtf8("加载显示预设…"));
    QObject::connect(presetLoadAct, &QAction::triggered,
                     [do_load_preset]() { QTimer::singleShot(0, do_load_preset); });
    QObject::connect(panel, &DisplayPanel::preset_save_requested,
                     [do_save_preset]() { QTimer::singleShot(0, do_save_preset); });
    QObject::connect(panel, &DisplayPanel::preset_load_requested,
                     [do_load_preset]() { QTimer::singleShot(0, do_load_preset); });
    fileMenu->addSeparator();
    QAction* quitAct = fileMenu->addAction(QString::fromUtf8("退出"));
    QObject::connect(quitAct, &QAction::triggered, &win, &QWidget::close);

    QMenu* viewMenu = win.menuBar()->addMenu(QString::fromUtf8("视图"));
    QAction* resetAct = viewMenu->addAction(QString::fromUtf8("全景复位"));
    resetAct->setShortcut(QKeySequence(Qt::Key_R));
    QObject::connect(resetAct, &QAction::triggered, [&]() { view->reset_view(); });

    // 标准视角：把相机搬到某个轴的某一侧看回来，不需要拖鼠标也能回到正交视角
    QMenu* stdView = viewMenu->addMenu(QString::fromUtf8("标准视角"));
    const char* stdNames[7] = { "从 +X 看", "从 -X 看", "从 +Y 看", "从 -Y 看",
                                "从 +Z 看（俯视）", "从 -Z 看（仰视）", "等轴测（默认）" };
    for (int v = 0; v < 7; ++v) {
        QAction* a = stdView->addAction(QString::fromUtf8(stdNames[v]));
        QObject::connect(a, &QAction::triggered, [&, v]() { view->set_standard_view(v); });
    }

    QAction* zoomAct = viewMenu->addAction(QString::fromUtf8("缩放到选中"));
    QObject::connect(zoomAct, &QAction::triggered, [&]() { view->zoom_to_selection(); });

    QAction* allAct = viewMenu->addAction(QString::fromUtf8("全选"));
    allAct->setShortcut(QKeySequence::SelectAll);
    QObject::connect(allAct, &QAction::triggered, [&]() { view->select_all(); });

    QAction* clearAct = viewMenu->addAction(QString::fromUtf8("清空选择"));
    QObject::connect(clearAct, &QAction::triggered, [&]() { view->clear_selection(); });

    // ---- 工具栏：面显示模式快捷切换 ----
    QToolBar* tb = win.addToolBar(QString::fromUtf8("显示模式"));
    const char* modeNames[4] = { "光照", "非光照", "线框", "实体线框" };
    for (int m = 0; m < 4; ++m) {
        QAction* a = tb->addAction(QString::fromUtf8(modeNames[m]));
        a->setCheckable(true);
        a->setData(m);
        QObject::connect(a, &QAction::triggered, [&, m]() {
            DisplayOptions o = view->options();
            o.face_mode = m;
            o.show_faces = (m != 2);
            o.show_edges = true;
            view->set_options(o);
            panel->sync_from_viewer();
            // 单选态同步
            QList<QAction*> acts = tb->actions();
            for (int i = 0; i < acts.size(); ++i) acts[i]->setChecked(acts[i]->data().toInt() == m);
        });
        if (m == 3) a->setChecked(true);
    }

    win.show();

    // 命令行直接给一个包
    QString shotDir;
    int benchFrames = 0;
    bool pickTest = false;
    bool wantColormap = false;
    QString fieldName;          // --field=名字：切换云图变量
    // ---- 场数据局部更新（需求 §一 16）：--field-set=NAME:ID:VALUE，可重复 ----
    // 解析阶段只记录：load_pack 会重建变量列表与 TBO，早写会被冲掉。
    struct FieldSetCmd {
        QString name;
        std::vector<mvw::u32>   cells;
        std::vector<float>      values;   // 与 cells 对齐；单个值会复制到每一项
        FieldSetCmd() {}
    };
    std::vector<FieldSetCmd> fieldSetCmds;
    int  switchBench = 0;       // --switchbench=N：变量切换耗时
    bool wantSlice = false;
    bool wantSliceEdges = true;
    bool wantWire = false;
    bool wantPoles = false;
    bool wantNormals = false;
    bool wantDotted = false;    // --line-dotted[=px]：网格线以离散点显示（需求 §一 7）
    int  dottedPx = 4;          // 点阵周期（像素），无值时按 4
    bool wantFilter = false;
    float filterLo = 0.0f, filterHi = 1.0f;
    bool wantPlane = false;
    float planeN[3] = { 1.0f, 1.0f, 1.0f };
    float planeD = 0.0f;
    QString hideName;
    QString selectName;     // --select=<名字>：选中所有同名实体（验证拓扑联动用）
    bool wantCell = false;  // --cell=<n>：高亮某个表面单元的 12 条边
    unsigned wantCellId = 0;
    bool wantCellPts = false; // --cellpts：连同角点一起画（对应「单元的点」勾选框）
    QString openAfter;      // 运行期加载：等 GL 就绪后再 load，模拟菜单打开
    QString cadPath;        // --cad=<path>：数模 STL，运行时挂到实体树上
    int wantView = -1;      // 标准视角（-1 = 不改）
    bool wantPivot = false; // --pivot=x,y,z：把坐标原点直接放到指定位置
    bool wantInterior = false; // --interior：展开体网格内部面（亿级图元）
    bool wantPivotAt = false;  // --pivot-at=x,y：模拟 Alt+左键把原点搬到鼠标处
    int wantDrop = -1;         // --drop=<块号|起-止>：把该范围块的几何从显存里撤掉
    int wantDropTo = -1;
    bool wantReload = false;   // --reload：把上一步删掉的块重新上传
    bool wantDefrag = false;   // --defrag：整理静态池碎片（全释放后重传）
    bool wantCompact = false;  // --compact：段级紧凑（搬段，不重传）
    bool wantScan = false;     // --pickscan=px,py,r：数一块 ID 缓冲里各类像素的占比
    bool zoomCells = false;    // --zoom-cells：缩放到选中单元（或 --cell 指定的单元）
    // ---- 显示预设（需求 §一 20）----
    QString presetSave;        // --preset-save=PATH
    QString presetLoad;        // --preset-load=PATH
    QString presetDump;        // --preset-dump=PATH：只写文件，不弹窗
    bool presetDumpStdout = false;   // --preset-dump（无 path）：打到 stdout
    int scanPx = 0, scanPy = 0, scanR = 6;
    int pivotAtPx = 0, pivotAtPy = 0;
    double pivotXYZ[3] = { 0.0, 0.0, 0.0 };
    for (int i = 1; i < argc; ++i) {
        const QString a = QString::fromLocal8Bit(argv[i]);
        if (a.startsWith("--shot=")) { shotDir = a.mid(7); continue; }
        if (a.startsWith("--bench=")) { benchFrames = a.mid(8).toInt(); continue; }
        if (a == "--picktest") { pickTest = true; continue; }
        if (a == "--colormap") { wantColormap = true; continue; }
        if (a == "--notbo") { view->set_tbo_enabled(false); continue; }
        if (a.startsWith("--switchbench=")) { switchBench = a.mid(14).toInt(); continue; }
        if (a.startsWith("--field=")) { fieldName = a.mid(8); continue; }
        if (a.startsWith("--field-set=")) {
            // 字段名可能含空格：按第一个 ':' 分 NAME、最后一个 ':' 分 VALUE。
            // 中间是 ID 列表：单个、逗号分隔或 a-b 范围（批量验收一次写 10 个单元）。
            const QString v = a.mid(12);
            const int first = v.indexOf(':');
            const int last = v.lastIndexOf(':');
            if (first <= 0 || last <= first) {
                std::fprintf(stderr, "[field-set] %s skip: 格式应为 NAME:ID:VALUE\n",
                             a.toUtf8().constData());
                continue;
            }
            FieldSetCmd c;
            c.name = v.left(first);
            const QString idtxt = v.mid(first + 1, last - first - 1);
            // VALUE 可以是一个数（批量同值）或逗号分隔的逐单元值。
            const QStringList vparts = v.mid(last + 1).split(',');
            bool vok = true;
            for (int vi = 0; vi < vparts.size() && vok; ++vi) {
                const QByteArray vb = vparts[vi].trimmed().toUtf8();
                char* vend = 0;
                const double dv = std::strtod(vb.constData(), &vend);
                if (!vend || vend == vb.constData() || *vend != '\0') vok = false;
                else c.values.push_back((float)dv);
            }
            if (!vok || c.values.empty()) {
                std::fprintf(stderr, "[field-set] %s skip: VALUE 不是数字\n",
                             a.toUtf8().constData());
                continue;
            }
            bool idok = true;
            const QStringList parts = idtxt.split(',', QString::SkipEmptyParts);
            for (int pi = 0; pi < parts.size() && idok; ++pi) {
                const QString s = parts[pi].trimmed();
                const int dash = s.indexOf('-');
                if (dash > 0) {
                    bool aok = false, bok = false;
                    const uint id0 = s.left(dash).trimmed().toUInt(&aok);
                    const uint id1 = s.mid(dash + 1).trimmed().toUInt(&bok);
                    if (!aok || !bok || id1 < id0 || (mvw::u64)(id1 - id0) > 1000000ull)
                        idok = false;
                    else
                        for (uint q = id0; q <= id1; ++q) c.cells.push_back((mvw::u32)q);
                } else {
                    bool aok = false;
                    const uint id0 = s.toUInt(&aok);
                    if (!aok) idok = false;
                    else      c.cells.push_back((mvw::u32)id0);
                }
            }
            if (!idok || c.cells.empty()) {
                std::fprintf(stderr, "[field-set] %s skip: ID 列表无效\n",
                             a.toUtf8().constData());
                continue;
            }
            // 单值 = 所有单元同一个值；多于一个值就按顺序一一对应（长度不等由
            // update_cell_field 判为非法并 skip，方便验收“长度不匹配”）
            if (c.values.size() == 1)
                c.values.assign(c.cells.size(), c.values[0]);
            fieldSetCmds.push_back(c);
            continue;
        }
        if (a == "--slice") { wantSlice = true; continue; }
        if (a == "--nosliceedges") { wantSliceEdges = false; continue; }
        if (a == "--wire") { wantWire = true; continue; }
        if (a == "--poles") { wantPoles = true; continue; }
        if (a == "--normals") { wantNormals = true; continue; }
        if (a == "--line-dotted") { wantDotted = true; continue; }
        if (a.startsWith("--line-dotted=")) {
            bool ok = false;
            const int px = a.mid(14).toInt(&ok);
            if (!ok || px < 2) {
                std::fprintf(stderr, "[line-dotted] skip %s（周期应为 >=2 的像素数）\n",
                             a.toUtf8().constData());
                continue;
            }
            wantDotted = true;
            dottedPx = px;
            continue;
        }
        if (a == "--interior") { wantInterior = true; continue; }
        if (a.startsWith("--sliceplane=")) {
            const QStringList ab = a.mid(13).split(',');
            if (ab.size() == 4) {
                wantPlane = true;
                planeN[0] = ab[0].toFloat();
                planeN[1] = ab[1].toFloat();
                planeN[2] = ab[2].toFloat();
                planeD = ab[3].toFloat();
            }
            continue;
        }
        if (a.startsWith("--filter=")) {
            const QStringList ab = a.mid(9).split(',');
            if (ab.size() == 2) {
                wantFilter = true;
                filterLo = ab[0].toFloat();
                filterHi = ab[1].toFloat();
            }
            continue;
        }
        if (a.startsWith("--select=")) { selectName = a.mid(9); continue; }
        if (a.startsWith("--cell=")) {
            wantCellId = (unsigned)a.mid(7).toUInt();
            wantCell = true;
            continue;
        }
        if (a == "--zoom-cells") { zoomCells = true; continue; }
        // ---- 按实体 ID 的显示属性（可重复；非法格式打印 skip 后继续启动）----
        if (a.startsWith("--ent-color=")) {
            const QString v = a.mid(12);
            const int colon = v.indexOf(':');
            bool ok = false, hok = false;
            const uint id = (colon > 0) ? v.left(colon).toUInt(&ok) : 0u;
            const QString hex = (colon > 0) ? v.mid(colon + 1) : QString();
            const uint rgb = hex.toUInt(&hok, 16);
            if (!ok || !hok || hex.size() != 6) {
                std::fprintf(stderr, "[style] skip %s（格式应为 ID:RRGGBB）\n",
                             a.toUtf8().constData());
                continue;
            }
            EntityStyleCmd c;
            c.kind = EntityStyleCmd::kColor;
            c.id = (mvw::u32)id;
            c.r = (float)((rgb >> 16) & 0xFFu) / 255.0f;
            c.g = (float)((rgb >> 8) & 0xFFu) / 255.0f;
            c.b = (float)(rgb & 0xFFu) / 255.0f;
            entStyleCmds.push_back(c);
            continue;
        }
        if (a.startsWith("--ent-alpha=")) {
            const QString v = a.mid(12);
            const int colon = v.indexOf(':');
            bool ok = false, aok = false;
            const uint id = (colon > 0) ? v.left(colon).toUInt(&ok) : 0u;
            const double al = (colon > 0) ? v.mid(colon + 1).toDouble(&aok) : 0.0;
            if (!ok || !aok || !(al >= 0.0) || !(al <= 1.0)) {
                std::fprintf(stderr, "[style] skip %s（格式应为 ID:0..1）\n",
                             a.toUtf8().constData());
                continue;
            }
            EntityStyleCmd c;
            c.kind = EntityStyleCmd::kAlpha;
            c.id = (mvw::u32)id;
            c.alpha = (float)al;
            entStyleCmds.push_back(c);
            continue;
        }
        if (a.startsWith("--ent-mode=")) {
            const QString v = a.mid(11);
            const int colon = v.indexOf(':');
            bool ok = false;
            const uint id = (colon > 0) ? v.left(colon).toUInt(&ok) : 0u;
            const QString m = (colon > 0) ? v.mid(colon + 1).toLower() : QString();
            int mode = -1;
            if (m == QStringLiteral("lit"))        mode = kFaceLit;
            else if (m == QStringLiteral("flat"))  mode = kFaceFlat;
            else if (m == QStringLiteral("wire"))  mode = kFaceWire;
            else if (m == QStringLiteral("solid")) mode = kFaceSolidWire;
            if (!ok || mode < 0) {
                std::fprintf(stderr, "[style] skip %s（格式应为 ID:lit|flat|wire|solid）\n",
                             a.toUtf8().constData());
                continue;
            }
            EntityStyleCmd c;
            c.kind = EntityStyleCmd::kMode;
            c.id = (mvw::u32)id;
            c.mode = mode;
            entStyleCmds.push_back(c);
            continue;
        }
        if (a == "--cellpts") { wantCellPts = true; continue; }
        if (a.startsWith("--hide=")) { hideName = a.mid(7); continue; }
        if (a.startsWith("--open-after=")) { openAfter = a.mid(13); continue; }
        if (a.startsWith("--cad=")) { cadPath = a.mid(6); continue; }
        if (a.startsWith("--view=")) { wantView = a.mid(7).toInt(); continue; }
        if (a.startsWith("--drop=")) {
            // 支持单块（32）与范围（24-63），范围用于验证批量删除
            const QString v = a.mid(7);
            const int dash = v.indexOf('-');
            if (dash > 0) { wantDrop = v.left(dash).toInt(); wantDropTo = v.mid(dash + 1).toInt(); }
            else          { wantDrop = v.toInt(); wantDropTo = wantDrop; }
            continue;
        }
        if (a == "--reload") { wantReload = true; continue; }
        if (a == "--defrag") { wantDefrag = true; continue; }
        if (a == "--compact") { wantCompact = true; continue; }
        if (a.startsWith("--pickscan=")) {
            const QStringList ab = a.mid(11).split(',');
            if (ab.size() >= 2) {
                scanPx = ab[0].toInt();
                scanPy = ab[1].toInt();
                if (ab.size() >= 3) scanR = ab[2].toInt();
                wantScan = true;
            }
            continue;
        }
        if (a.startsWith("--pivot-at=")) {
            const QStringList ab = a.mid(11).split(',');
            if (ab.size() == 2) {
                pivotAtPx = ab[0].toInt();
                pivotAtPy = ab[1].toInt();
                wantPivotAt = true;
            }
            continue;
        }
        if (a.startsWith("--pivot=")) {
            const QStringList ab = a.mid(8).split(',');
            if (ab.size() == 3) {
                wantPivot = true;
                for (int k = 0; k < 3; ++k) pivotXYZ[k] = ab[k].toDouble();
            }
            continue;
        }
        // ---- 显示预设：纯文件操作，不弹窗 ----
        if (a.startsWith("--preset-save=")) { presetSave = a.mid(14); continue; }
        if (a.startsWith("--preset-load=")) { presetLoad = a.mid(14); continue; }
        if (a.startsWith("--preset-dump=")) { presetDump = a.mid(14); continue; }
        if (a == "--preset-dump") { presetDumpStdout = true; continue; }
        if (!a.startsWith("--")) load_file(a);
    }
    if (wantColormap) {
        DisplayOptions o = view->options();
        o.colormap = true;
        o.face_mode = kFaceLit;
        o.show_edges = false;
        view->set_options(o);
        view->reset_view();          // 确保相机在包加载后的正确距离上
        panel->sync_from_viewer();
    }
    // 变量切换（命令行验收用）：--field=名字（子串匹配）
    if (!fieldName.isEmpty()) {
        for (int i = 0; i < view->field_count(); ++i) {
            if (view->field_name(i).contains(fieldName)) {
                view->set_active_field(i);
                panel->sync_from_viewer();
                break;
            }
        }
    }
    // ---- 场数据局部更新（需求 §一 16）----
    // 加载成功、截图/基准之前按命令行顺序逐条执行；单条失败打印 skip 后继续。
    auto apply_field_sets = [&]() {
        for (size_t i = 0; i < fieldSetCmds.size(); ++i) {
            const FieldSetCmd& c = fieldSetCmds[i];
            const QByteArray nm = c.name.toUtf8();
            if (view->update_cell_field(nm.constData(), c.cells, c.values)) {
                bool same = true;
                for (size_t k = 1; k < c.values.size(); ++k)
                    if (c.values[k] != c.values[0]) { same = false; break; }
                if (same) {
                    std::fprintf(stderr, "[field-set] %s cells=%zu value=%g ok\n",
                                 nm.constData(), c.cells.size(),
                                 c.values.empty() ? 0.0 : (double)c.values[0]);
                } else {
                    std::fprintf(stderr, "[field-set] %s cells=%zu values=%zu ok\n",
                                 nm.constData(), c.cells.size(), c.values.size());
                }
            } else {
                std::fprintf(stderr, "[field-set] %s cells=%zu skip: 见上一条 [field-update] 原因\n",
                             nm.constData(), c.cells.size());
            }
        }
    };
    if (!fieldSetCmds.empty()) apply_field_sets();
    if (!wantSliceEdges) {
        DisplayOptions o = view->options();
        o.slice_cell_edges = false;
        view->set_options(o);
    }
    // 变量切换耗时：必须等 GL 起来、场景建好之后再量，所以推到事件循环里
    if (switchBench > 0) {
        const int n = switchBench;
        QTimer::singleShot(1500, [view, n]() {
            const int nf = view->field_count();
            if (nf > 1) {
                QElapsedTimer t;
                t.start();
                for (int i = 0; i < n; ++i) view->set_active_field(i % nf);
                const double ms = (double)t.elapsed();
                std::fprintf(stderr, "[switch] %d 次切换 %.1f ms，平均 %.2f ms（TBO=%s）\n",
                             n, ms, ms / (double)n,
                             view->tbo_enabled() ? "on" : "off");
            } else {
                std::fprintf(stderr, "[switch] 只有 %d 个变量，跳过\n", nf);
            }
            QCoreApplication::quit();
        });
    }

    if (wantSlice) {
        // 切片在内部，不剖开外壳就看不见
        DisplayOptions o = view->options();
        o.show_faces = false;
        view->set_options(o);
        view->set_slice(2, 0.5f, true);
        panel->sync_from_viewer();
    }
    if (wantWire) {
        DisplayOptions o = view->options();
        o.face_mode = kFaceWire;
        view->set_options(o);
        panel->sync_from_viewer();
    }
    if (wantPoles) {
        DisplayOptions o = view->options();
        o.show_poles = true;
        o.show_points = false;      // 普通节点关掉，只留极性点
        view->set_options(o);
        panel->sync_from_viewer();
    }
    if (wantNormals) {
        DisplayOptions o = view->options();
        o.show_normals = true;
        view->set_options(o);
        panel->sync_from_viewer();
    }
    if (wantDotted) {
        DisplayOptions o = view->options();
        o.line_dotted = true;
        o.line_dot_px = dottedPx;
        view->set_options(o);
        panel->sync_from_viewer();
    }
    if (wantFilter) {
        DisplayOptions o = view->options();
        o.colormap = true;
        o.filter_on = true;
        o.filter_lo = filterLo;
        o.filter_hi = filterHi;
        o.face_mode = kFaceLit;
        o.show_edges = false;
        view->set_options(o);
        view->reset_view();
        // 切片开着才能看到“选中单元”的高亮（剖面上才有 per-cell 的面）
        o.show_faces = false;
        view->set_options(o);
        view->set_slice(2, 0.5f, true);
        view->select_cells_in_filter();      // 演示用：过滤同时把范围内的单元选上
        panel->sync_from_viewer();
    }
    if (wantPlane) {
        DisplayOptions o = view->options();
        o.show_faces = false;
        o.colormap = true;
        o.face_mode = kFaceLit;
        view->set_options(o);
        view->reset_view();
        view->set_slice_plane(planeN[0], planeN[1], planeN[2], planeD, true);
        panel->sync_from_viewer();
    }
    if (!hideName.isEmpty()) {
        // 走树的勾选框改，界面与后端才一致（勾选框变化会自动级联到子节点）
        for (QTreeWidgetItemIterator it(tree); *it; ++it) {
            QTreeWidgetItem* item = *it;
            const mvw::u32 id = (mvw::u32)item->data(0, Qt::UserRole).toInt();
            const mvw::EntityRecord* ent = view->entity(id);
            if (ent && hideName.toUtf8() == QByteArray(ent->name))
                item->setCheckState(0, Qt::Unchecked);
        }
    }
    // 数模先入场景、再重建实体树：树里才能看到数模节点，后面的 --select 也才能选中它
    if (!cadPath.isEmpty()) {
        QString err;
        const bool ok = view->load_cad_stl(cadPath, &err);
        std::fprintf(stderr, "[cad] %s -> %s%s%s\n", cadPath.toUtf8().constData(),
                     ok ? "ok" : "fail",
                     ok ? "" : " : ", ok ? "" : err.toUtf8().constData());
        if (ok) {
            rebuild_tree();
            view->print_pool_report();
        }
    }
    // 包与数模都进场景之后再应用一次：CAD 实体 id 接在包实体之后。
    // 还没有场景（例如 --open-after 的延迟加载）时先跳过，加载成功后再应用。
    if (view->entity_count() > 0) apply_entity_styles();
    if (!selectName.isEmpty()) {
        // 拓扑联动验证：把名字匹配的实体都选上，看高亮边是不是沿面展开
        const QByteArray want = selectName.toUtf8();
        for (QTreeWidgetItemIterator it(tree); *it; ++it) {
            QTreeWidgetItem* item = *it;
            const mvw::u32 id = (mvw::u32)item->data(0, Qt::UserRole).toInt();
            const mvw::EntityRecord* ent = view->entity(id);
            if (ent && want == QByteArray(ent->name))
                view->select_entity(id, true);
        }
    }
    if (wantPivot) view->set_pivot(pivotXYZ[0], pivotXYZ[1], pivotXYZ[2]);
    if (wantInterior) view->set_show_interior(true);
    if (wantPivotAt) {
        const bool ok = view->pivot_at_screen(pivotAtPx, pivotAtPy);
        std::fprintf(stderr, "[pivot-at] (%d,%d) -> %s\n",
                     pivotAtPx, pivotAtPy, ok ? "ok" : "miss");
    }
    if (wantCell) view->set_link_cell(wantCellId);
    if (wantCellPts) {
        DisplayOptions o = view->options();
        o.pick_mask |= kPickCellEdge | kPickCellPoint;
        view->set_options(o);
    }
    if (wantDrop >= 0) {
        const int to = (wantDropTo >= wantDrop) ? wantDropTo : wantDrop;
        int okn = 0;
        for (int b = wantDrop; b <= to; ++b)
            if (view->drop_block((u32)b)) ++okn;
        std::fprintf(stderr, "[drop] block=%d..%d -> %d ok\n", wantDrop, to, okn);
        view->print_pool_report();
        if (wantReload) {
            int rkn = 0;
            for (int b = wantDrop; b <= to; ++b)
                if (view->reload_block((u32)b)) ++rkn;
            std::fprintf(stderr, "[reload] block=%d..%d -> %d ok\n", wantDrop, to, rkn);
            view->print_pool_report();
        }
    }
    if (wantCompact) {
        const bool ok = view->compact_pool();
        std::fprintf(stderr, "[compact] -> %s\n", ok ? "ok" : "fail");
        view->print_pool_report();
    }
    if (wantDefrag) {
        const bool ok = view->defrag();
        std::fprintf(stderr, "[defrag] -> %s\n", ok ? "ok" : "fail");
        view->print_pool_report();
    }
    // 拾取类命令必须等 GL 起来之后再跑：picker 在 initializeGL 里创建，
    // 早于窗口显示时 pick_at / pick_scan 一律返回失败（早期版本这里一直是
    // “全 miss”，看起来像拾取坏了，其实是时序问题）。丢到事件循环里跑即可。
    if (wantScan) {
        QTimer::singleShot(800, [view, scanPx, scanPy, scanR]() {
            // 同一位置扫两遍：只选线，与面+线。对比就能看出线到底进没进 ID 缓冲。
            const int masks[2] = { kPickEdge, kPickFace | kPickEdge };
            for (int m = 0; m < 2; ++m) {
                DisplayOptions o = view->options();
                o.pick_mask = masks[m];
                o.show_faces = true;
                o.show_edges = true;
                o.face_mode = kFaceSolidWire;
                view->set_options(o);
                view->reset_view();
                view->render_once();   // last_reqs_ 要有值，否则 ID 渲染不提交任何块
                std::fprintf(stderr, "[scan] mask=%d\n", masks[m]);
                view->pick_scan(scanPx, scanPy, scanR);
            }
        });
    }
    if (wantView >= 0) view->set_standard_view(wantView);
    // 单元缩放在 --cell / 框选之后执行；--shot 模式下由 run_shot_mode 在每步
    // reset_view 之后重新应用（否则第一帧就被复位覆盖）。
    if (zoomCells && shotDir.isEmpty()) view->zoom_to_selected_cells();

    // ---- 显示预设（需求 §一 20）----
    // 固定顺序：加载包 → --ent-* / --field* → --preset-load → --preset-save
    //            → --preset-dump → --shot。全部是文件操作，不弹窗。
    if (!presetLoad.isEmpty()) {
        QString perr;
        // 坏行已由 load_preset 逐条打印；这里只补一条“继续启动”的说明
        if (!view->load_preset(presetLoad, &perr))
            std::fprintf(stderr, "[preset] load fail，忽略该预设继续启动: %s\n",
                         presetLoad.toUtf8().constData());
        panel->sync_from_viewer();
    }
    if (!presetSave.isEmpty()) {
        QString perr;
        if (!view->save_preset(presetSave, true, &perr))
            std::fprintf(stderr, "[preset] save fail: %s\n", perr.toUtf8().constData());
    }
    if (!presetDump.isEmpty() || presetDumpStdout) {
        const QString text = view->preset_dump(true);
        const QByteArray bytes = text.toUtf8();
        if (!presetDump.isEmpty()) {
            QFile f(presetDump);
            if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
                f.write(bytes);
                f.close();
                std::fprintf(stderr, "[preset] dump -> %s (%d 字节)\n",
                             presetDump.toUtf8().constData(), (int)bytes.size());
            } else {
                std::fprintf(stderr, "[preset] dump skip: 打不开 %s\n",
                             presetDump.toUtf8().constData());
            }
        }
        if (presetDumpStdout) {
            // stdout 默认是文本模式，会把 \n 翻成 \r\n，和文件版就不是逐字节同一份了
#if defined(_WIN32)
            _setmode(_fileno(stdout), _O_BINARY);
#endif
            std::fwrite(bytes.constData(), 1, (size_t)bytes.size(), stdout);
            std::fflush(stdout);
        }
    }

    if (!shotDir.isEmpty()) run_shot_mode(view, shotDir, wantView, wantPivot ? pivotXYZ : 0, zoomCells);
    else if (benchFrames > 0) run_bench(view, benchFrames);
    else if (pickTest) QTimer::singleShot(400, [view]() { run_pick_test(view); });

    // 运行期加载（与菜单“打开 .mvpack…”同一条路径）：GL 初始化完成后再 load，
    // 走 makeCurrent / build_scene / update 那一支，用来回归这个分支。
    if (!openAfter.isEmpty()) {
        const QString p = openAfter;
        QTimer::singleShot(600, [load_file, p, apply_entity_styles, apply_field_sets]() {
            std::fprintf(stderr, "[cfdviewer] open-after: %s\n", p.toUtf8().constData());
            // 延迟加载走的是同一条 load 路径；加载成功（旧样式已被清空）后再套 CLI 样式
            if (load_file(p)) {
                apply_entity_styles();
                apply_field_sets();
            }
        });
    }

    return app.exec();
}