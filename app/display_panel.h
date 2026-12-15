// 右侧控制面板：显示状态、拾取类别、视图操作
//
// 面板不持有业务数据，所有状态变化直接写回 ViewerWidget，
// 这样面板可以随时重建而不会丢状态。
#pragma once

#include <QWidget>
#include <QString>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QSlider;
class ViewerWidget;

class DisplayPanel : public QWidget {
    Q_OBJECT

public:
    explicit DisplayPanel(ViewerWidget* view, QWidget* parent = 0);

    void sync_from_viewer();     // 载入新包后刷新可交互状态

signals:
    // 显示预设（需求 §一 20）：对话框开在宿主窗口里，
    // 面板只发请求，避免面板持有文件路径状态。
    void preset_save_requested();
    void preset_load_requested();

private:
    void build_ui();
    void push_options();         // 面板 -> ViewerWidget
    void pull_options();         // ViewerWidget -> 面板

    ViewerWidget* view_;
    bool  updating_;

    QCheckBox* cb_faces_;
    QCheckBox* cb_edges_;
    QCheckBox* cb_points_;
    QCheckBox* cb_blocks_;
    QCheckBox* cb_axes_;
    QCheckBox* cb_entity_color_;
    QCheckBox* cb_colormap_;
    QComboBox* com_field_;      // 云图变量（cell / node 关联都在这里切）
    QCheckBox* cb_poles_;
    QCheckBox* cb_normals_;
    QCheckBox* cb_filter_;
    QSlider*   sl_filter_lo_;
    QSlider*   sl_filter_hi_;
    QLabel*    lab_filter_;
    QCheckBox* cb_slice_;
    QCheckBox* cb_line_dotted_;   // 网格线以离散点显示（需求 §一 7）
    QCheckBox* cb_slice_edges_;   // 切片上画单元棱
    QComboBox* com_slice_axis_;
    QSlider*   sl_slice_pos_;
    QLabel*    lab_slice_;
    QComboBox* com_face_mode_;
    QComboBox* com_point_shape_;
    QSlider*   sl_point_size_;
    QSlider*   sl_alpha_;
    QComboBox* com_grad_face_;
    QComboBox* com_grad_edge_;
    QLabel*    lab_point_size_;
    QLabel*    lab_alpha_;

    QCheckBox* pk_block_;
    QCheckBox* pk_edge_;
    QCheckBox* pk_face_;
    QCheckBox* pk_point_;
    QCheckBox* pk_cell_;
    QCheckBox* pk_cell_edge_;
    QCheckBox* pk_cell_point_;

    QDoubleSpinBox* sp_pivot_[3];
    QLabel*         lab_sel_;
};