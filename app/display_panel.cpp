#include "display_panel.h"
#include "viewer_widget.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QCheckBox>
#include <QComboBox>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QPushButton>
#include <QScrollArea>
#include <QList>

DisplayPanel::DisplayPanel(ViewerWidget* view, QWidget* parent)
    : QWidget(parent), view_(view), updating_(false) {
    for (int i = 0; i < 3; ++i) sp_pivot_[i] = 0;
    build_ui();
    pull_options();

    if (view_) {
        connect(view_, &ViewerWidget::selection_changed, this, [this](int n) {
            if (lab_sel_) lab_sel_->setText(QString::fromUtf8("已选 %1 个").arg(n));
        });
        // 原点被别处改了（Alt+点击拾取、命令行 --pivot、缩放到选中），输入框要跟上
        connect(view_, &ViewerWidget::pivot_changed, this, [this](double, double, double) {
            pull_options();
        });
    }
}

// ---------------------------------------------------------------------------
void DisplayPanel::build_ui() {
    QVBoxLayout* outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);

    QScrollArea* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    QWidget* body = new QWidget(scroll);
    QVBoxLayout* lay = new QVBoxLayout(body);
    lay->setContentsMargins(8, 8, 8, 8);
    lay->setSpacing(8);
    scroll->setWidget(body);
    outer->addWidget(scroll);

    // ---- 显示对象（需求 §一 2）----
    QGroupBox* gObj = new QGroupBox(QString::fromUtf8("显示对象"), body);
    QVBoxLayout* lObj = new QVBoxLayout(gObj);
    cb_faces_  = new QCheckBox(QString::fromUtf8("网格面"), gObj);
    cb_edges_  = new QCheckBox(QString::fromUtf8("网格线"), gObj);
    cb_points_ = new QCheckBox(QString::fromUtf8("网格点"), gObj);
    cb_blocks_ = new QCheckBox(QString::fromUtf8("网格块（边界框）"), gObj);
    cb_axes_   = new QCheckBox(QString::fromUtf8("屏幕坐标系"), gObj);
    cb_entity_color_ = new QCheckBox(QString::fromUtf8("按实体配色"), gObj);
    cb_colormap_     = new QCheckBox(QString::fromUtf8("云图（场值配色）"), gObj);
    // 变量切换：包里每个标量一条（cell / node 关联都支持）。切换时只重烘
    // 顶点标量，不重建几何、不重打包。
    com_field_       = new QComboBox(gObj);
    com_field_->setToolTip(QString::fromUtf8("云图变量：单元场与节点场都在这里切"));
    cb_poles_        = new QCheckBox(QString::fromUtf8("极性点（短边画圈）"), gObj);
    cb_normals_      = new QCheckBox(QString::fromUtf8("面法向量"), gObj);
    lObj->addWidget(cb_faces_);
    lObj->addWidget(cb_edges_);
    lObj->addWidget(cb_points_);
    lObj->addWidget(cb_blocks_);
    lObj->addWidget(cb_axes_);
    lObj->addWidget(cb_entity_color_);
    lObj->addWidget(cb_colormap_);
    lObj->addWidget(com_field_);
    lObj->addWidget(cb_poles_);
    lObj->addWidget(cb_normals_);
    lay->addWidget(gObj);

    // ---- 面模式（需求 §一 4、15、6）----
    QGroupBox* gFace = new QGroupBox(QString::fromUtf8("网格面"), body);
    QFormLayout* lFace = new QFormLayout(gFace);
    com_face_mode_ = new QComboBox(gFace);
    com_face_mode_->addItem(QString::fromUtf8("光照模式"));
    com_face_mode_->addItem(QString::fromUtf8("非光照模式"));
    com_face_mode_->addItem(QString::fromUtf8("线框模式"));
    com_face_mode_->addItem(QString::fromUtf8("实体线框模式"));
    lFace->addRow(QString::fromUtf8("面显示模式"), com_face_mode_);

    sl_alpha_ = new QSlider(Qt::Horizontal, gFace);
    sl_alpha_->setRange(10, 100);
    lab_alpha_ = new QLabel(gFace);
    QHBoxLayout* rowA = new QHBoxLayout();
    rowA->addWidget(sl_alpha_, 1);
    rowA->addWidget(lab_alpha_);
    lFace->addRow(QString::fromUtf8("不透明度"), rowA);

    com_grad_face_ = new QComboBox(gFace);
    com_grad_face_->addItem(QString::fromUtf8("无渐变"));
    com_grad_face_->addItem(QString::fromUtf8("沿 X 渐变"));
    com_grad_face_->addItem(QString::fromUtf8("沿 Y 渐变"));
    com_grad_face_->addItem(QString::fromUtf8("沿 Z 渐变"));
    lFace->addRow(QString::fromUtf8("面渐变"), com_grad_face_);

    // 值域过滤（需求 §二 6）：把检查区间突出，其他单元压灰
    cb_filter_ = new QCheckBox(QString::fromUtf8("只突出所选值域"), gFace);
    sl_filter_lo_ = new QSlider(Qt::Horizontal, gFace);
    sl_filter_lo_->setRange(0, 100);
    sl_filter_lo_->setValue(0);
    sl_filter_hi_ = new QSlider(Qt::Horizontal, gFace);
    sl_filter_hi_->setRange(0, 100);
    sl_filter_hi_->setValue(100);
    lab_filter_ = new QLabel(QString::fromUtf8("0% ~ 100%"), gFace);
    QHBoxLayout* rowF = new QHBoxLayout();
    rowF->addWidget(sl_filter_lo_, 1);
    rowF->addWidget(sl_filter_hi_, 1);
    lFace->addRow(cb_filter_);
    lFace->addRow(QString::fromUtf8("值域"), rowF);
    lFace->addRow(lab_filter_);
    QHBoxLayout* rowFB = new QHBoxLayout();
    QPushButton* bt_sel_cells = new QPushButton(QString::fromUtf8("选中范围内单元"), gFace);
    QPushButton* bt_sel_clear = new QPushButton(QString::fromUtf8("清空单元选择"), gFace);
    rowFB->addWidget(bt_sel_cells);
    rowFB->addWidget(bt_sel_clear);
    lFace->addRow(rowFB);
    connect(bt_sel_cells, &QPushButton::clicked, this, [this]() {
        if (!view_) return;
        push_options();                      // 先把当前值域同步过去
        const int n = view_->select_cells_in_filter();
        if (lab_sel_) lab_sel_->setText(QString::fromUtf8("单元选中 %1 个").arg(n));
    });
    connect(bt_sel_clear, &QPushButton::clicked, this, [this]() {
        if (!view_) return;
        view_->clear_cell_selection();
        if (lab_sel_) lab_sel_->setText(QString::fromUtf8("已选 0 个"));
    });
    lay->addWidget(gFace);

    // ---- 网格线与网格点（需求 §一 3、5、7）----
    QGroupBox* gEdge = new QGroupBox(QString::fromUtf8("网格线 / 网格点"), body);
    QFormLayout* lEdge = new QFormLayout(gEdge);
    com_grad_edge_ = new QComboBox(gEdge);
    com_grad_edge_->addItem(QString::fromUtf8("无渐变"));
    com_grad_edge_->addItem(QString::fromUtf8("沿 X 渐变"));
    com_grad_edge_->addItem(QString::fromUtf8("沿 Y 渐变"));
    com_grad_edge_->addItem(QString::fromUtf8("沿 Z 渐变"));
    lEdge->addRow(QString::fromUtf8("线渐变"), com_grad_edge_);

    com_point_shape_ = new QComboBox(gEdge);
    com_point_shape_->addItem(QString::fromUtf8("圆点"));
    com_point_shape_->addItem(QString::fromUtf8("三角形"));
    com_point_shape_->addItem(QString::fromUtf8("四边形"));
    com_point_shape_->addItem(QString::fromUtf8("圆环"));
    com_point_shape_->addItem(QString::fromUtf8("十字"));
    com_point_shape_->addItem(QString::fromUtf8("菱形"));
    lEdge->addRow(QString::fromUtf8("点形状"), com_point_shape_);

    sl_point_size_ = new QSlider(Qt::Horizontal, gEdge);
    sl_point_size_->setRange(2, 20);
    lab_point_size_ = new QLabel(gEdge);
    QHBoxLayout* rowP = new QHBoxLayout();
    rowP->addWidget(sl_point_size_, 1);
    rowP->addWidget(lab_point_size_);
    lEdge->addRow(QString::fromUtf8("点大小"), rowP);

    cb_line_dotted_ = new QCheckBox(QString::fromUtf8("网格线离散点"), gEdge);
    cb_line_dotted_->setToolTip(QString::fromUtf8(
        "线按 4×4 屏幕像素为周期画成点列（只影响网格线，不影响面与点）。"));
    lEdge->addWidget(cb_line_dotted_);
    lay->addWidget(gEdge);

    // ---- 显示预设（需求 §一 20）----
    QGroupBox* gPreset = new QGroupBox(QString::fromUtf8("显示预设"), body);
    QVBoxLayout* lPreset = new QVBoxLayout(gPreset);
    QPushButton* bt_preset_save = new QPushButton(QString::fromUtf8("保存显示预设…"), gPreset);
    QPushButton* bt_preset_load = new QPushButton(QString::fromUtf8("加载显示预设…"), gPreset);
    lPreset->addWidget(bt_preset_save);
    lPreset->addWidget(bt_preset_load);
    QLabel* presetHint = new QLabel(QString::fromUtf8(
        "预设保存显示选项、实体样式、当前变量与相机（.mvpreset 文本）。"), gPreset);
    presetHint->setWordWrap(true);
    presetHint->setStyleSheet("color:#888;");
    lPreset->addWidget(presetHint);
    connect(bt_preset_save, &QPushButton::clicked, this, [this]() {
        emit preset_save_requested();
    });
    connect(bt_preset_load, &QPushButton::clicked, this, [this]() {
        emit preset_load_requested();
    });
    lay->addWidget(gPreset);

    // ---- 拾取类别（需求 §二 1、2）----
    QGroupBox* gPick = new QGroupBox(QString::fromUtf8("可选择对象"), body);
    QVBoxLayout* lPick = new QVBoxLayout(gPick);
    pk_block_      = new QCheckBox(QString::fromUtf8("网格块"), gPick);
    pk_edge_       = new QCheckBox(QString::fromUtf8("网格线"), gPick);
    pk_face_       = new QCheckBox(QString::fromUtf8("网格面"), gPick);
    pk_point_      = new QCheckBox(QString::fromUtf8("网格点"), gPick);
    pk_cell_       = new QCheckBox(QString::fromUtf8("小单元"), gPick);
    pk_cell_edge_  = new QCheckBox(QString::fromUtf8("单元的边"), gPick);
    pk_cell_point_ = new QCheckBox(QString::fromUtf8("单元的点"), gPick);
    QList<QCheckBox*> picks;
    picks << pk_block_ << pk_edge_ << pk_face_ << pk_point_
          << pk_cell_ << pk_cell_edge_ << pk_cell_point_;
    for (int i = 0; i < picks.size(); ++i) {
        lPick->addWidget(picks[i]);
        // 逐个勾选也要生效：不接 toggled 的话只有下面两个“全选/全不选”按钮有反应，
        // 单项勾选不会推到 viewer，表现出来就是“开关无效”。
        connect(picks[i], &QCheckBox::toggled, this, [this]() { push_options(); });
    }
    // 快捷：一次全开/全关，不用逐项点
    QHBoxLayout* pickBtns = new QHBoxLayout();
    QPushButton* bt_pick_all  = new QPushButton(QString::fromUtf8("全选"), gPick);
    QPushButton* bt_pick_none = new QPushButton(QString::fromUtf8("全不选"), gPick);
    pickBtns->addWidget(bt_pick_all);
    pickBtns->addWidget(bt_pick_none);
    lPick->addLayout(pickBtns);
    connect(bt_pick_all, &QPushButton::clicked, this, [this, picks]() {
        for (int i = 0; i < picks.size(); ++i) picks[i]->setChecked(true);
        push_options();
    });
    connect(bt_pick_none, &QPushButton::clicked, this, [this, picks]() {
        for (int i = 0; i < picks.size(); ++i) picks[i]->setChecked(false);
        push_options();
    });
    QLabel* hint = new QLabel(QString::fromUtf8(
        "面 / 线 / 点走 GPU ID 缓冲，拾到单条线、单个四边形；只勾线时会穿过面拾到线。"
        "勾「小单元」可点选或框选切片上的内部单元；"
        "勾「单元的边 / 单元的点」后，点中一个单元会高亮它的棱或角点。"), gPick);
    hint->setWordWrap(true);
    hint->setStyleSheet("color:#888;");
    lPick->addWidget(hint);
    lay->addWidget(gPick);

    // ---- 切片 ----
    QGroupBox* gSlice = new QGroupBox(QString::fromUtf8("切片（结构 / 非结构网格）"), body);
    QVBoxLayout* lSlice = new QVBoxLayout(gSlice);
    cb_slice_ = new QCheckBox(QString::fromUtf8("开启切片"), gSlice);
    lSlice->addWidget(cb_slice_);
    cb_slice_edges_ = new QCheckBox(QString::fromUtf8("切片上画单元棱"), gSlice);
    cb_slice_edges_->setToolTip(QString::fromUtf8("在截面上画出每个单元的多边形边界"));
    lSlice->addWidget(cb_slice_edges_);
    QFormLayout* lSliceForm = new QFormLayout();
    com_slice_axis_ = new QComboBox(gSlice);
    com_slice_axis_->addItem(QString::fromUtf8("垂直于 X"));
    com_slice_axis_->addItem(QString::fromUtf8("垂直于 Y"));
    com_slice_axis_->addItem(QString::fromUtf8("垂直于 Z"));
    com_slice_axis_->setCurrentIndex(2);
    lSliceForm->addRow(QString::fromUtf8("方向"), com_slice_axis_);
    sl_slice_pos_ = new QSlider(Qt::Horizontal, gSlice);
    sl_slice_pos_->setRange(0, 100);
    sl_slice_pos_->setValue(50);
    lab_slice_ = new QLabel(QString::fromUtf8("50%"), gSlice);
    QHBoxLayout* rowS = new QHBoxLayout();
    rowS->addWidget(sl_slice_pos_, 1);
    rowS->addWidget(lab_slice_);
    lSliceForm->addRow(QString::fromUtf8("位置"), rowS);
    lSlice->addLayout(lSliceForm);
    lay->addWidget(gSlice);

    // ---- 视图（需求 §一 12、§二 8、9）----
    QGroupBox* gView = new QGroupBox(QString::fromUtf8("视图"), body);
    QVBoxLayout* lView = new QVBoxLayout(gView);
    QPushButton* bt_reset = new QPushButton(QString::fromUtf8("全景复位 (R)"), gView);
    QPushButton* bt_zoom  = new QPushButton(QString::fromUtf8("缩放到选中 (F)"), gView);
    QPushButton* bt_zoom_cells = new QPushButton(QString::fromUtf8("缩放到选中单元"), gView);
    QPushButton* bt_all   = new QPushButton(QString::fromUtf8("全选 (Ctrl+A)"), gView);
    QPushButton* bt_clear = new QPushButton(QString::fromUtf8("清空选择 (Esc)"), gView);
    QPushButton* bt_pivot = new QPushButton(QString::fromUtf8("原点 = 选中中心"), gView);
    QPushButton* bt_pivot_center = new QPushButton(QString::fromUtf8("原点 = 场景中心"), gView);
    lView->addWidget(bt_reset);
    lView->addWidget(bt_zoom);
    lView->addWidget(bt_zoom_cells);
    lView->addWidget(bt_all);
    lView->addWidget(bt_clear);
    lView->addWidget(bt_pivot);
    lView->addWidget(bt_pivot_center);

    QFormLayout* lPivot = new QFormLayout();
    const char* axis_name[3] = { "X", "Y", "Z" };
    for (int i = 0; i < 3; ++i) {
        sp_pivot_[i] = new QDoubleSpinBox(gView);
        sp_pivot_[i]->setRange(-1e9, 1e9);
        sp_pivot_[i]->setDecimals(3);
        sp_pivot_[i]->setSingleStep(1.0);
        lPivot->addRow(QString::fromUtf8("坐标原点 %1").arg(QString::fromLatin1(axis_name[i])),
                       sp_pivot_[i]);
    }
    lView->addLayout(lPivot);
    {
        QLabel* hint = new QLabel(QString::fromUtf8(
            "坐标轴画在原点处，旋转也绕它。Alt + 左键点网格可直接把原点放到拾取点。"), gView);
        hint->setWordWrap(true);
        hint->setStyleSheet("color:#8a93a6;");
        lView->addWidget(hint);
    }
    lab_sel_ = new QLabel(QString::fromUtf8("已选 0 个"), gView);
    lab_sel_->setStyleSheet("color:#c8a45a;");
    lView->addWidget(lab_sel_);
    lay->addWidget(gView);

    lay->addStretch(1);

    // ---- 连接 ----
    QList<QCheckBox*> allChecks;
    allChecks << cb_faces_ << cb_edges_ << cb_points_ << cb_blocks_
              << cb_axes_ << cb_entity_color_ << cb_colormap_ << cb_poles_ << cb_normals_
              << cb_slice_edges_ << cb_line_dotted_ << picks;
    for (int i = 0; i < allChecks.size(); ++i)
        connect(allChecks[i], &QCheckBox::toggled, this, [this](bool) { push_options(); });

    connect(com_face_mode_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { push_options(); });
    connect(com_point_shape_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { push_options(); });
    connect(com_grad_face_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { push_options(); });
    connect(com_grad_edge_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int) { push_options(); });
    connect(com_field_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [this](int idx) {
        if (updating_ || !view_) return;
        view_->set_active_field(idx);
    });
    connect(sl_point_size_, &QSlider::valueChanged, this, [this](int) { push_options(); });
    connect(sl_alpha_, &QSlider::valueChanged, this, [this](int) { push_options(); });
    connect(sl_filter_lo_, &QSlider::valueChanged, this, [this](int) { push_options(); });
    connect(sl_filter_hi_, &QSlider::valueChanged, this, [this](int) { push_options(); });
    connect(cb_filter_, &QCheckBox::toggled, this, [this](bool) { push_options(); });

    connect(bt_reset, &QPushButton::clicked, this, [this]() {
        if (view_) view_->reset_view();
    });
    connect(bt_zoom, &QPushButton::clicked, this, [this]() {
        if (view_) view_->zoom_to_selection();
    });
    connect(bt_zoom_cells, &QPushButton::clicked, this, [this]() {
        if (view_) view_->zoom_to_selected_cells();
    });
    connect(bt_all, &QPushButton::clicked, this, [this]() {
        if (view_) view_->select_all();
    });
    connect(bt_clear, &QPushButton::clicked, this, [this]() {
        if (view_) view_->clear_selection();
    });
    connect(bt_pivot, &QPushButton::clicked, this, [this]() {
        if (!view_) return;
        double c[3];
        view_->get_selected_center(c);
        view_->set_pivot(c[0], c[1], c[2]);
        for (int i = 0; i < 3; ++i) {
            if (sp_pivot_[i]) {
                updating_ = true;
                sp_pivot_[i]->setValue(c[i]);
                updating_ = false;
            }
        }
    });
    connect(bt_pivot_center, &QPushButton::clicked, this, [this]() {
        if (!view_) return;
        double c[3];
        view_->get_scene_center(c);
        view_->set_pivot(c[0], c[1], c[2]);
    });
    for (int i = 0; i < 3; ++i) {
        connect(sp_pivot_[i], QOverload<double>::of(&QDoubleSpinBox::valueChanged),
                this, [this](double) {
            if (updating_ || !view_) return;
            view_->set_pivot(sp_pivot_[0]->value(), sp_pivot_[1]->value(), sp_pivot_[2]->value());
        });
    }

    // ---- 切片 ----
    auto apply_slice = [this]() {
        if (!view_) return;
        lab_slice_->setText(QString("%1%").arg(sl_slice_pos_->value()));
        view_->set_slice(com_slice_axis_->currentIndex(),
                         (float)sl_slice_pos_->value() / 100.0f,
                         cb_slice_->isChecked());
    };
    connect(cb_slice_, &QCheckBox::toggled, this, [apply_slice](bool) { apply_slice(); });
    connect(com_slice_axis_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [apply_slice](int) { apply_slice(); });
    // 拖动中不重建（一层切片可能是几十万个 quad），松手才算
    connect(sl_slice_pos_, &QSlider::sliderReleased, this, [apply_slice]() { apply_slice(); });
}

// ---------------------------------------------------------------------------
void DisplayPanel::pull_options() {
    if (!view_) return;
    updating_ = true;
    const DisplayOptions& o = view_->options();
    cb_faces_->setChecked(o.show_faces);
    cb_edges_->setChecked(o.show_edges);
    cb_points_->setChecked(o.show_points);
    cb_blocks_->setChecked(o.show_blocks);
    cb_axes_->setChecked(o.show_axes);
    cb_entity_color_->setChecked(o.color_by_entity);
    cb_colormap_->setChecked(o.colormap);
    cb_poles_->setChecked(o.show_poles);
    cb_normals_->setChecked(o.show_normals);
    com_face_mode_->setCurrentIndex(o.face_mode);
    com_point_shape_->setCurrentIndex(o.point_shape);
    com_grad_face_->setCurrentIndex(o.grad_face);
    com_grad_edge_->setCurrentIndex(o.grad_edge);
    sl_point_size_->setValue((int)(o.point_size + 0.5f));
    sl_alpha_->setValue((int)(o.face_alpha * 100.0f + 0.5f));
    cb_filter_->setChecked(o.filter_on);
    cb_slice_edges_->setChecked(o.slice_cell_edges);
    cb_line_dotted_->setChecked(o.line_dotted);
    cb_line_dotted_->setToolTip(
        QString::fromUtf8("线按 %1×%1 屏幕像素为周期画成点列（只影响网格线）。")
            .arg(o.line_dot_px > 0 ? o.line_dot_px : 4));
    sl_filter_lo_->setValue((int)(o.filter_lo * 100.0f + 0.5f));
    sl_filter_hi_->setValue((int)(o.filter_hi * 100.0f + 0.5f));
    lab_filter_->setText(QString("%1% ~ %2%").arg(sl_filter_lo_->value()).arg(sl_filter_hi_->value()));
    lab_point_size_->setText(QString::number(sl_point_size_->value()));
    lab_alpha_->setText(QString("%1%").arg(sl_alpha_->value()));

    pk_block_->setChecked((o.pick_mask & kPickBlock) != 0);
    pk_edge_->setChecked((o.pick_mask & kPickEdge) != 0);
    pk_face_->setChecked((o.pick_mask & kPickFace) != 0);
    pk_point_->setChecked((o.pick_mask & kPickPoint) != 0);
    pk_cell_->setChecked((o.pick_mask & kPickCell) != 0);
    pk_cell_edge_->setChecked((o.pick_mask & kPickCellEdge) != 0);
    pk_cell_point_->setChecked((o.pick_mask & kPickCellPoint) != 0);

    double piv[3];
    view_->get_pivot(piv);
    for (int i = 0; i < 3; ++i) sp_pivot_[i]->setValue(piv[i]);
    // 变量列表随包变化：重建后按当前活跃变量选中
    if (com_field_) {
        const int n = view_->field_count();
        com_field_->clear();
        for (int i = 0; i < n; ++i) com_field_->addItem(view_->field_name(i));
        if (n > 0) com_field_->setCurrentIndex(view_->active_field());
    }
    updating_ = false;
}

void DisplayPanel::push_options() {
    if (!view_ || updating_) return;
    DisplayOptions o = view_->options();
    o.show_faces      = cb_faces_->isChecked();
    o.show_edges      = cb_edges_->isChecked();
    o.show_points     = cb_points_->isChecked();
    o.show_blocks     = cb_blocks_->isChecked();
    o.show_axes       = cb_axes_->isChecked();
    o.color_by_entity = cb_entity_color_->isChecked();
    o.colormap        = cb_colormap_->isChecked();
    o.show_poles      = cb_poles_->isChecked();
    o.show_normals    = cb_normals_->isChecked();
    // 云图配网格线看不太清，勾云图时如果还是「实体线框」就自动切到光照
    if (o.colormap && o.face_mode == kFaceSolidWire) {
        o.face_mode = kFaceLit;
        o.show_edges = false;
        com_face_mode_->setCurrentIndex(kFaceLit);
        cb_edges_->setChecked(false);
    }
    o.face_mode       = com_face_mode_->currentIndex();
    o.point_shape     = com_point_shape_->currentIndex();
    o.grad_face       = com_grad_face_->currentIndex();
    o.grad_edge       = com_grad_edge_->currentIndex();
    o.point_size      = (float)sl_point_size_->value();
    o.face_alpha      = (float)sl_alpha_->value() / 100.0f;
    o.filter_on       = cb_filter_->isChecked();
    o.filter_lo       = (float)sl_filter_lo_->value() / 100.0f;
    o.filter_hi       = (float)sl_filter_hi_->value() / 100.0f;
    o.slice_cell_edges = cb_slice_edges_->isChecked();
    o.line_dotted      = cb_line_dotted_->isChecked();
    if (o.filter_hi < o.filter_lo) o.filter_hi = o.filter_lo;
    lab_filter_->setText(QString("%1% ~ %2%").arg(sl_filter_lo_->value()).arg(sl_filter_hi_->value()));

    int mask = 0;
    if (pk_block_->isChecked())      mask |= kPickBlock;
    if (pk_edge_->isChecked())       mask |= kPickEdge;
    if (pk_face_->isChecked())       mask |= kPickFace;
    if (pk_point_->isChecked())      mask |= kPickPoint;
    if (pk_cell_->isChecked())       mask |= kPickCell;
    if (pk_cell_edge_->isChecked())  mask |= kPickCellEdge;
    if (pk_cell_point_->isChecked()) mask |= kPickCellPoint;
    o.pick_mask = mask;

    lab_point_size_->setText(QString::number(sl_point_size_->value()));
    lab_alpha_->setText(QString("%1%").arg(sl_alpha_->value()));

    view_->set_options(o);
}

void DisplayPanel::sync_from_viewer() {
    pull_options();
}