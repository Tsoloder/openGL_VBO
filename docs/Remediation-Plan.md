# 可视化需求缺口修复方案（Remediation Plan）

- 版本：2026-12-14
- 依据：[`docs/Requirements-Coverage.md`](Requirements-Coverage.md) 与 `可视化需求说明.docx`
- 目标：按优先级补齐上一轮评估中确认的缺口，并在本机完成构建、单测与截图验收。
- 行号说明：文中的 `file:line` 以基线 `ff56698` 为准；P3/P1 改动后行号会整体下移，**以符号名和函数名为准**，不要按旧行号定位。

---

## 0. 全局约束

1. **不改包格式版本**：保持 `kPackVersion = 11`（`include/meshview/pack_format.h:27`）。任何需要新字段的方案一律推迟到 v12，本轮只做兼容性改动。
2. **不破坏既有 CLI 语义**：`--shot / --bench / --picktest / --cell / --cellpts / --normals / --poles / --pivot-at / --slice / --filter / --field / --notbo` 的行为必须保持。
3. **构建与测试**（Windows，VS generator）：
   - 构建：`cmake --build build --config Release`
   - 单测：`build\Release\mvw_tests.exe`，基线 `pass=280 fail=0`，新增用例后只增不减。
   - 截图：`build\Release\cfdviewer.exe <pack> --shot=build\shots_<task>`（`build/` 已被 gitignore）。
4. **数据**：`*.mvpack` 全部被 gitignore，验收用的包现生成，不进仓库；`demo.mvpack` 同理。
5. **提交**：本轮不要求 git commit。改完保持工作区可构建即可。
6. **改动纪律**：只改本任务列出的文件；发现相邻 bug 只记录，不顺手修。
7. **失败处理**：任一项达不到验收标准时，保留可构建状态并在结果里写明失败点、复现命令、已尝试方案；禁止用“看起来对”的截图冒充通过。

### 0.1 环境事实（已核实）

| 项 | 值 |
|---|---|
| 构建目录 | `build/`，Visual Studio 18 2026 generator，Release |
| Qt | `D:/Application/Qt/Qt5.12.2/5.12.2/msvc2017_64` |
| 可执行 | `build/Release/{cfdviewer,preprocess,dump_pack,mvw_tests}.exe` |
| 可用样例包 | `test_struct_curv.mvpack`（576 单元，结构化）、`test_cgns_poly.mvpack`（多面体，fields=5）、`test_cgns_struct.mvpack` |
| 样例 CGNS | `cgns_data/struct_curv.cgns`、`cgns_data/poly_ngon.cgns`、`cgns_data/mixed_struct_poly.cgns` |
| 截图基线 | 12 张固定状态图（`01_blocks_only` … `12_axes_on`），`run_shot_mode` 见 `app/main.cpp:81` |

---

## 1. 任务总览

| 序 | 任务 | 对应需求 | 类型 | 主要文件 | 执行波次 |
|---|---|---|---|---|---|
| P1 | 按 ID 设置显示属性 + 单元级缩放 | §一 14、§一 20、§二 8 | 代码（app） | `app/viewer_widget.h/.cpp`、`app/main.cpp` | 波次 4（串行） |
| P2 | 场数据局部更新 | §一 16 | 代码（core + app） | `include/meshview/render_device.h`、`src/render/gl33_device.cpp`、`app/viewer_widget.h/.cpp`、`app/main.cpp` | 波次 5（串行） |
| P3 | 同像素拾取优先级：块 > 线 > 面 | §二 5 | 代码（app） | `app/viewer_widget.h/.cpp`、`app/main.cpp` | 波次 3（串行） |
| P4 | 检查指标覆盖结构化路径 | §二 6 | 代码（core + tools） | `include/meshview/quality.h`、`src/geom/quality.cpp`、`src/preprocess/openfoam_pack.cpp`、`tools/preprocess/main.cpp`、`tests/test_main.cpp` | 波次 1 |
| P5 | 非结构千万级实测与基准记录 | §三、§四 | 文档 + 脚本 | `docs/Benchmark.md`、`tools/bench/**` | 波次 2（与 P6 并行） |
| P6 | `demo.mvpack` 重新生成 + README | 演示资产 | 脚本 + 文档 | `tools/make_demo.ps1`、`README.md` | 波次 2（与 P5 并行） |

**为什么这个顺序**：P4/P5/P6 不碰 `app/viewer_widget.*`，可以先并行落地；P3、P1、P2 都要改同一个渲染/拾取文件，必须串行，且 P3 改动最小、先做能尽早暴露拾取回归。

### 1.1 文件所有权（并发安全）

- 波次 1：P4 独占 `src/`、`include/meshview/quality.h`、`tools/preprocess/`、`tests/`。
- 波次 2：P5 独占 `docs/Benchmark.md`、`tools/bench/`；P6 独占 `README.md`、`tools/make_demo.ps1`、`demo.mvpack`。两者都不改源码、不构建。
- 波次 3–5：P3 → P1 → P2 依次独占 `app/`。
- 后续任务不得修改前一波次已验收的文件（除本任务明确列出的）。

---

## 2. P3：同像素拾取优先级（块 > 线 > 面）

### 2.1 现状（已核实）

- 优先级表本身是对的：`pick_priority()` 返回 块=0、线=1、面=2（`app/viewer_widget.cpp:113`），同深度比较用 `same_depth()`（`:107`，相对容差 2%）。
- 但 **块不参与 ID 渲染**：`begin_id_pass()` 只提交面（pass 0）、线和点（pass 1），块只在 `pick_box()` 里用射线-AABB 兜底（`app/viewer_widget.cpp:3402`）。
- `pick_at()` 的合并顺序是：几何命中 > CAD > 块兜底（`:3787`）。因此“块框与面/线在同一像素”时永远返回线/面，与需求 §二 5 相反。
- 另外 `pick_box()` 的 ray-AABB 会在“光标落在块体积内部、但没点到任何几何”时返回块；这是有用的兜底，保留。

### 2.2 目标行为

1. 光标落在**块包围盒线框**上（屏幕距离 ≤ 3 px），且该处块框没有被更近的几何遮挡时，返回 `kPickBlock`。
2. 光标落在面内部、块框之外时，行为完全不变（面/线/点）。
3. `pick_mask` 未勾选 `kPickBlock` 时，行为完全不变。
4. 不改变 `--picktest` 现有用例的 kind 结果（除新增用例外）。

### 2.3 实现建议

新增 `bool pick_block_edge(int px, int py, PickResult* out)`：

1. 用现有 `project_to_screen()`（`app/viewer_widget.cpp:3384`，private 成员可直接调用）把每个**可见**块（`entity_visible_[block_entity_[b]]`）的 12 条包围盒边投影到屏幕。
2. 光标到线段的 2D 距离取最小值；阈值默认 3 px，环境变量 `MVW_BLOCK_PICK_PX` 可覆盖。
3. 对最近点求世界坐标与相机距离 `t`；如果本次已有几何命中且 `t > geomT * 1.001 + 1e-6`，视为被遮挡，不返回块（保持“看得见才拾得到”）。
4. 命中时填 `kind=kPickBlock, entity_id=block_entity_[b], block_id=b, t, point`。
5. 在 `pick_at()` 里，几何拾取之后调用它；块命中且深度不落后时优先返回块，否则走原有顺序。投影用的 VP 要现算（`current_vp()`），不要复用 `picker_` 的内部状态。

性能：块数 = `block_box_.size()`，1 亿结构化算例 64 块、每块 12 条边，单击成本可忽略；若块数 > 5000，先用现有 `camera_ray` + `ray_box` 预筛。

### 2.4 验收

1. `cmake --build build --config Release` 通过。
2. `build\Release\mvw_tests.exe` 仍为 `fail=0`。
3. 在 `--picktest` 中新增用例 `block_over_edge`：为避开 `project_to_screen` 是 private，新增 public 自测入口
   `bool self_test_block_priority();`
   - 内部用 `project_to_screen()` 取一条可见块包围盒边的两个端点，算中点像素；
   - 用 `mask = kPickBlock|kPickEdge|kPickFace`、`kFaceSolidWire` 调 `pick_at()`；
   - 断言 `kind == kPickBlock`，打印 `[pick] --- block_over_edge`、命中像素与 `PASS/FAIL`；
   - `--picktest` 只调用这个入口，不直接碰 private 成员。
4. 运行 `build\Release\cfdviewer.exe test_struct_curv.mvpack --picktest 2>&1`：
   - 出现 `block_over_edge ... PASS`；
   - `only_face / only_edge / only_point / only_block / only_cell / wire_face` 的结果与改动前日志逐项一致（改动前先存一份 `build\pick_before.txt` 对比）。
5. `--shot` 12 张图字节级不变或视觉一致（拾取不影响渲染）。

### 2.5 风险

- 投影误差导致边界抖动：阈值可调，且只在“几何本来也会命中”的像素上改变结果。
- 透明/隐藏实体：只考虑可见块，隐藏块不参与。

---

## 3. P1：按 ID 显示属性 + 单元级缩放

### 3.1 现状（已核实）

- 实体显隐已有：`set_entity_visible()`（`app/viewer_widget.cpp:264`），树里勾选级联（`app/main.cpp:539`）。
- 颜色是固定调色板 `entity_color(id, rgb)`（`:140`），只在全局 `opt_.color_by_entity` 打开时使用（`:3195`）；没有按 ID 指定颜色的 API。
- 面模式、透明度是全局 `DisplayOptions` 字段（`app/viewer_widget.h:43`）。
- 缩放到选择只认实体选择集 `selected_`：`zoom_to_selection()`（`:4171`）、`get_selected_center()`（`:4152`）。
- 单元选择集是独立的 `cell_sel_`（`BitSet`，`app/viewer_widget.cpp:2017`），不参与缩放。
- `cell_node_positions(cell, xyz)`（`:1949`）能取任意单元的节点世界坐标（结构化 + 显式拓扑都覆盖），可直接算包围盒。

### 3.2 目标行为

1. 任意实体 ID 可单独设置：颜色、透明度、面模式；未设置的属性继承父实体，再继承全局。
2. 树右键菜单可设置/清除这些属性；CLI 可设置，便于自动验收。
3. 选中若干单元后，可把相机缩放到这批单元的包围盒（有选择才生效；没有选择但有“单元高亮”（`link_cell_`）时缩放到该单元；两者都没有则回退 `reset_view()`）。

### 3.3 API 设计（`app/viewer_widget.h`）

```cpp
struct EntityStyle {
    bool  color_on;
    float rgb[3];
    bool  alpha_on;
    float alpha;
    int   face_mode;   // -1 = 继承；否则 FaceMode
    EntityStyle();
};

void set_entity_color(mvw::u32 id, bool on, float r, float g, float b);
void set_entity_alpha(mvw::u32 id, bool on, float a);
void set_entity_face_mode(mvw::u32 id, int mode);   // -1 清除覆盖
void clear_entity_style(mvw::u32 id);
void clear_all_entity_styles();
EntityStyle entity_style(mvw::u32 id) const;        // 原始覆盖，不展开继承
void zoom_to_selected_cells();
```

存储：`std::map<mvw::u32, EntityStyle> entity_styles_;`

生命周期：加载新包成功后清空 `entity_styles_`（避免旧 ID 串到新包）；CLI 的 `--ent-*` 只解析记录，**加载完成后再应用**，不能在被清空之前写入。

继承：`effective_entity_style(u32 ent)` 沿 `EntityRecord::parent`（`include/meshview/pack_format.h:109`）向上走，**颜色、alpha、face_mode 三个属性各自独立**取最近一层有设置的实体；到根都没有则用全局。

### 3.4 绘制改造（`draw_frame`，`app/viewer_widget.cpp:3072`）

- 面组：`eff.face_mode` 决定该组按实体面（Lit/Flat）还是三角形线框（Wire）绘制；`eff.alpha` 决定是否走现有透明通道；`eff.color_on` 时用它替换 `entity_color()` 的结果，优先级：选中高亮 > 实体指定色 > 按实体配色 > 普通底色。
- **逐实体线框**：`eff.face_mode == kFaceWire` 时，除了跳过该实体的面，还要把它的边几何画出来；该块没有独立边几何（非结构）时用三角形线框（`wire_tri`）。不能只跳过面——否则全局关闭 `show_edges` 时该实体会直接消失。颜色/alpha 同样应用。
- **混合透明度**：全局 `opt_.face_alpha == 1` 但某实体 `eff.alpha < 1` 时，该实体组必须延后到透明队列绘制（先不透明、后混合），不能只看全局 `transparent` 标志。验收里的 `04_faces_lit.png` 就是这种混合场景。
- 线/点：应用实体的颜色与 alpha；`face_mode` 只对面有效。
- 全局 `want_faces` 是统一门（`:3081`）。改造后 pass 0 的门槛改为“存在需要画面的实体”，逐组判断该组自己的模式；全局 `kFaceWire` 且某实体覆盖为 Lit/Flat 时，该组要画实体面。
- **拾取必须同步**：`submit_for_pick()`（`:3523`）目前按全局 `opt_.face_mode` 决定是否提交面。逐实体模式生效后，这里也要按“该实体的有效模式”决定是否提交，否则会出现“看得见但拾不到”。
- 不改造透明排序；透明实体沿用现有 transparent 分支（§一 21 的排序问题不在本轮）。

### 3.5 单元级缩放

`zoom_to_selected_cells()`：

1. `cell_sel_.count() == 0`：
   - 若 `link_cell_ != 0xFFFFFFFFu`（`--cell=N` 或点选单元设置，`app/main.cpp:969`），按单单元包围盒缩放；
   - 否则 `reset_view()`，打印 `[zoom] cells=0 -> reset`。
2. 遍历 `cell_sel_.words()`（`include/meshview/selection.h:43`）置位位，对每个单元调用 `cell_node_positions()` 累加 bbox；失败的单元跳过并计数。
3. `target_ = center`，`dist_ = radius * 2.6`，下限 `1e-4`；`update()`。
4. 日志：`[zoom] cells=N bbox=[...] dist=...`（走 `link_cell_` 时 `cells=1`）。

### 3.6 UI 与 CLI

- 树右键菜单（`app/main.cpp:560`）新增：
  - `设置颜色…`（`QColorDialog`）
  - `透明度…`（`QInputDialog`，0–100，输入 100 视为清除）
  - `面模式` 子菜单：继承 / 光照 / 非光照 / 线框 / 实体线框
  - `清除样式`
- 显示面板（`app/display_panel.cpp`）可加一个“缩放到选中单元”按钮；不加也不影响验收。
- CLI（`app/main.cpp` 参数循环，`:745`）：
  - `--ent-color=ID:RRGGBB`（可重复）
  - `--ent-alpha=ID:0.35`
  - `--ent-mode=ID:lit|flat|wire|solid`
  - `--zoom-cells`（在 `--cell` / 框选之后执行；`cell_sel_` 为空时用 `--cell` 设的 `link_cell_`；两者都没有时打印并跳过）
  - 解析阶段只记录到局部变量，加载成功后再统一应用（见 §3.3 生命周期）。
- CLI 解析失败要打印明确原因并继续启动（不静默吞掉）。

### 3.7 验收

1. 构建 + 单测通过。
2. 颜色/模式/透明度（**用默认视角可见的 i-max/j-max/k-max，实体 5/6/7**；实体 2/3/4 是背面，默认视角看不到，容易误判）：
   ```
   build\Release\cfdviewer.exe test_struct_curv.mvpack ^
     --ent-color=5:FF0000 --ent-color=6:00FF00 --ent-alpha=5:0.35 --ent-mode=6:wire ^
     --shot=build\shots_p1
   ```
   判据：
   - `04_faces_lit.png`：`i-max`（实体 5）为红色且半透明；`j-max`（实体 6）为绿色线框；
   - `09_solid_wire.png`：实体 5 红色、实体 6 绿色线框仍在；
   - 未设置颜色的实体（如 `k-max`，实体 7）保持原调色板颜色。
3. 单元缩放：
   ```
   build\Release\cfdviewer.exe test_struct_curv.mvpack --cell=233 --cellpts --zoom-cells --shot=build\shots_p1zoom
   ```
   - 日志含 `[zoom] cells=1 bbox=... dist=...`；
   - 与不加 `--zoom-cells` 的同一张图对比，单元明显放大并居中。
4. 继承：`--ent-mode=1:wire`（实体 1 是块）应让其子面实体全部变线框；截图对比 `09_solid_wire.png`。
5. 清除/非法 ID：`--ent-color=999:FF0000` 不崩溃、打印跳过。

### 3.8 风险

- `draw_frame` 的两遍结构对顺序敏感（面全部画完再画线），逐实体模式改造时不得把线插进面之间。
- 实体 alpha < 1 时深度写关闭（现有 `depth_write = alpha>=0.999`），多个透明实体可能互相遮挡顺序错误；本轮只保证单实体透明正确。

---

## 4. P4：检查指标覆盖结构化路径

### 4.1 现状（已核实）

- 质量场定义：`__volume / __aspect / __skew / __jacobian`，实现 `compute_cell_quality()`（`src/geom/quality.cpp:247`，声明 `include/meshview/quality.h:41`），要求显式 `cell_offsets + cell_nodes`，且节点按 CGNS 局部顺序排列。
- 写入点在 `src/preprocess/openfoam_pack.cpp:1042-1068`，条件：`want_quality && !sgrid && extras->cell_offsets && extras->cell_nodes`。
- `sgrid`（结构化索引空间）没有显式单元表 → 直接跳过。实测 `test_struct_curv.mvpack` 只有 1 条场（Pressure），没有 4 条质量场。
- CGNS 非结构 / 多面体走显式单元表 → 有质量场；实测 `test_cgns_poly.mvpack` `fields=5`。
- `preprocess` 合成网格（`tools/preprocess/main.cpp`）只写 `--field` 指定的物理场，没有质量场。
- OpenFOAM：`pack_openfoam_to_mvpack` 不提供 `cell_offsets/cell_nodes`（`src/io/openfoam.cpp` 只产出 points/faces/owner/neighbour），实测 `--openfoam of_test` 的包 `fields=0`。
- 多面体的**全局网格线**显示正常：`test_cgns_poly.mvpack` 的 `--shot` 里斜面棱完整（本轮已用截图确认），需求 §一 11 的显示部分不缺。
- 多面体的**单元级高亮**（`rebuild_link_geometry()`，`app/viewer_widget.cpp:1851`）只支持 4/5/6/8 节点模板，>8 节点单元只画角点；根因是包内没有“每个面的节点数”表。这需要 pack v12，**本轮不改**，只在文档标注。

### 4.2 目标

1. 结构化包（CGNS structured、`preprocess` 合成 hex）也生成 4 条质量场，命名与现有完全一致。
2. 定义与数值口径和非结构路径保持一致（同一 `compute_cell_quality` 公式）。
3. 大算例可控：默认单元数超过 2000 万时跳过并告警；`MVW_QUALITY=0` 仍可关闭。
4. 不改包版本，不改查看器读取逻辑（质量场就是普通单元场）。

### 4.3 实现

1. `include/meshview/quality.h` + `src/geom/quality.cpp` 新增：
   ```cpp
   Status compute_structured_quality(u32 nx, u32 ny, u32 nz,
                                     const f64* points, u32 stride,
                                     CellQualityFlags flags, CellQuality& out);
   ```
   - 角点顺序必须与 `cell_node_positions()` 的结构化分支一致：
     `l0, l0+1, l0+1+nx, l0+nx, l0+nx*ny, ...`（`app/viewer_widget.cpp:1982-1990`）。
   - 内部可复用 `compute_cell_quality()` 的单单元计算函数（若存在），避免复制公式。
   - 输出向量长度 = `nx*ny*nz`。
2. `src/preprocess/openfoam_pack.cpp`：在 `sgrid` 分支调用新函数，写 4 条场；沿用 `MVW_QUALITY` 开关与 `ncell` 上限（建议常量 `kQualityMaxCells = 20'000'000`，env `MVW_QUALITY_MAX_CELLS` 覆盖），超限 `log_warn` 并跳过。质量字段是**整条场**（长度 = 该 zone 的全局单元数 `snx*sny*snz`），按全局 dim 计算一次；块划分只影响几何记录，不能按块分别算/分别写。
3. `tools/preprocess/main.cpp`：合成 hex 直接用 `HexGridData` 的节点/单元索引生成 4 条场；同样受开关与上限控制。注意 `--field` 是物理场，质量场独立追加。
4. `tests/test_main.cpp` 增加：
   - 3×3×2 弯曲结构化网格：`compute_structured_quality` 的 `__volume` 与“逐单元显式 8 节点表 + `compute_cell_quality`”一致，相对误差 < 1e-9；
   - 输出长度正确、无非有限值；
   - 4 节点/6 节点结构化退化情形不产生 NaN（质量函数对不支持类型写 0 的约定）；
   - 开关与 2000 万上限走 CLI 验收（`MVW_QUALITY=0` / `MVW_QUALITY_MAX_CELLS=1`），不在单测里改全局环境变量。

### 4.4 验收

1. 构建 + 单测通过（新增断言计入 pass）。
2. 合成网格：
   ```
   build\Release\preprocess.exe --nx 8 --ny 8 --nz 8 --out build\q_hex.mvpack --verify
   build\Release\dump_pack.exe build\q_hex.mvpack
   ```
   判据：`fields = 4 + 已有物理场数量`（`preprocess` 默认会写 pressure/temperature 两条，实测 `fields=6`；只关心是否包含 4 条 `__*`）。
3. CGNS 结构化：
   ```
   build\Release\preprocess.exe --cgns cgns_data\struct_curv.cgns --out build\q_struct.mvpack
   build\Release\dump_pack.exe build\q_struct.mvpack
   ```
   判据：`fields` 比改动前多 4。
4. 查看器：
   ```
   build\Release\cfdviewer.exe build\q_struct.mvpack --field=__volume --colormap --shot=build\shots_p4
   ```
   `10_colormap.png` 有可见梯度；日志 `[field] 变量 ... __volume`。
5. 上限：`MVW_QUALITY_MAX_CELLS=1` 重新打小包，日志出现跳过告警，`fields` 不增加。
6. 非结构回归：`preprocess --cgns cgns_data\poly_ngon.cgns` 的包仍是 `fields=5`，数值与改动前一致。

### 4.5 OpenFOAM 路径（本轮不做，记录原因）

OpenFOAM polyMesh 没有单元节点表，也没有 CGNS 局部顺序；`derive_cell_faces` 得到的节点串没有固定角点顺序，直接套模板公式会算错。正确做法是为 hex 单元从 6 个面反推 8 角点顺序（或让 OpenFOAM 读取器输出显式单元表），这是独立任务。本轮在 `docs/Requirements-Coverage.md` 标注，避免给出错误数字。

### 4.6 附带修复：CGNS 1 基连接越界（P5 实测发现）

- 现象：非结构 tet 包最后 6 个单元的节点号变成 0，`__volume` 出现 117/6。
- 根因：`src/io/cgns.cpp` 旧代码 `if (v < 0 || (u64)v >= npt)` 把合法的最后一个节点
  `v == npt` 错杀，且 `v == 0` 会走 `v-1` 下溢。
- 修复：抽出 `cgns_node_index(v, npt)`，合法区间 1..npt；标准单元段与 NGON 段共用。
- 回归：`tests/test_main.cpp` 覆盖 1 / npt / npt+1 / 0 / -1；n=8 tet 包修复后
  `__volume` min=max=1/6、异常单元 6→0；`poly_ngon` 包 SHA-256 与修复前一致。

---

## 5. P5：非结构千万级实测与基准记录

### 5.1 现状

- 已有结构化实测：t10m（1008 万）、t100m（9989 万），帧时间与内存见 `docs/Requirements-Coverage.md:92-100`；文档已声明“规则六面体不代表真实非结构”（`:105`）。
- 有非结构 tet CGNS 生成器：`tools/make_cgns_tet_big.py`（Kuhn 分解，`n³×6` 个 TETRA_4）。
- 有内存采样脚本：`tools/mem_probe.ps1`（输出 `WORKINGSET_MB / PEAK_MB / PRIVATE_MB`）。
- 查看器一键基准：`--bench=N`（`app/main.cpp:203`，打印 `[bench] far/near`）。

### 5.2 目标

产出一个**真实非结构**千万级实测，并把方法、命令、机器、原始数据写进 `docs/Benchmark.md`，脚本放 `tools/bench/`，供后续复现。不伪造 1 亿非结构结论。

### 5.3 步骤

1. 生成 tet CGNS（n=118 → 9,858,192 单元；先确认磁盘余量 > 8 GB）：
   ```
   python tools\make_cgns_tet_big.py build\bench\t10m_tet.cgns --n 118 --layer 8
   ```
2. 打包：
   ```
   build\Release\preprocess.exe --cgns build\bench\t10m_tet.cgns --out build\bench\t10m_tet.mvpack --verify
   ```
3. 内存与帧时间：
   ```
   powershell -File tools\mem_probe.ps1 -Pack build\bench\t10m_tet.mvpack -WaitSec 25
   build\Release\cfdviewer.exe build\bench\t10m_tet.mvpack --bench=60
   ```
4. 抽一组 `--shot` 图确认显示正常（不提交）。
5. 写 `docs/Benchmark.md`：
   - 机器/OS/Qt/构建类型；
   - 生成、打包、导入耗时；
   - CGNS 大小、mvpack 大小、单元/节点/边界面数；
   - `far/near` 帧时间、WorkingSet/Private；
   - 与结构化 t10m 的对比；
   - 明确写出：**1 亿非结构未实测**，给出容量估算（tet 连接 1.6 GB、显式单元表约 2.0 GB、每 4 条质量场 1.6 GB），并说明为什么不能把规则六面体数字直接外推。
6. `tools/bench/run_unstructured_bench.ps1`：参数 `-N`、`-WorkDir`，串联 1–4 步并把结果追加成 Markdown 表行；不得写死 `D:\HanaAgent_project\VBO`。

### 5.4 验收

1. `docs/Benchmark.md` 存在，含至少一组 tet 实测（9.85M 或降级后的 3.07M）与原始日志摘录。
2. 脚本可重复运行；路径参数化。
3. 若 9.85M 在当前机器上 15 分钟内跑不完或 OOM：降到 `--n 80`（307 万），在文档里写明失败边界与所需资源，禁止把 307 万说成千万级。
4. 不修改任何 C++ 源码。

---

## 6. P6：`demo.mvpack` 重新生成 + README

### 6.1 现状

- 本地 `demo.mvpack` 头 `version=9`，当前代码只接受 11（`include/meshview/pack_format.h:27`、`src/pack/pack_io.cpp:309`），`dump_pack` 报 `Unsupported`，查看器打不开。
- `demo.mvpack` 被 `.gitignore` 的 `*.mvpack` 忽略（未跟踪），所以只需要在本机重新生成 + 提供生成脚本。
- `README.md` 把 `demo.mvpack` 当示例。

### 6.2 目标

1. 提供 `tools/make_demo.ps1`，一条命令生成当前格式的 demo 包。
2. 本机 `demo.mvpack` 重新生成为 v11，`cfdviewer demo.mvpack` 能打开并有内容。
3. README 写清楚：demo 包是本地生成、当前格式 v11、旧包会报 `Unsupported`。

### 6.3 步骤

1. 新建 `tools/make_demo.ps1`：
   ```powershell
   param([string]$Out = "demo.mvpack", [int]$N = 96)
   & "$PSScriptRoot\..\build\Release\preprocess.exe" --nx $N --ny $N --nz $N `
       --cell 0.02 --field 1 --out $Out --verify
   ```
   （路径相对脚本，不写死盘符。）
2. 先试 `N=96` 生成，检查文件 < 60 MB；若过大降 `N`。
3. `build\Release\dump_pack.exe demo.mvpack`：`version=11`、`fields>=1`、`entities>0`。
4. `build\Release\cfdviewer.exe demo.mvpack --shot=build\shots_demo`：12 张图；`04_faces_lit.png`、`10_colormap.png` 非空（文件 > 5 KB）。
5. README：
   - “快速开始”里加 `powershell -File tools\make_demo.ps1`；
   - 说明包格式 v11 与旧包不兼容；
   - 链接 `docs/Benchmark.md`（P5 产出）和 `docs/Remediation-Plan.md`。

### 6.4 验收

1. `tools/make_demo.ps1` 从仓库根目录执行成功。
2. `dump_pack demo.mvpack` 输出 `version=11`。
3. 截图非空；`demo.mvpack` 不被 git 跟踪（`git status` 不出现）。
4. README 命令逐字可执行（在干净 shell 里验证一次）。

---

## 7. P2：场数据局部更新

### 7.1 现状（已核实）

- 场列表在加载时建立：`build_field_list()`（`app/viewer_widget.cpp:1186`），范围只扫一次；`active_field_` 切换只换 TBO/顶点标量。
- TBO 直接从 mmap 只读数据创建：`ensure_field_tbo()`（`:1668`）→ `dev_.create_tbo(data, need, GL_R32F, s.tbo)`（`src/render/gl33_device.cpp:425`）。
- 无任何写场 API；`pack_` 是只读映射。
- 顶点标量回退路径 `apply_field_to_vertices()`（`:1392`）也直接读 mmap。
- 渲染设备已有 `BufferSubData`（`include/meshview/gl_api.h:390`），但没有暴露 `update_tbo`。

### 7.2 目标

1. 运行时修改指定单元（未来也可节点）的标量值，当前云图立即反映，无需重新加载包。
2. 支持批量更新；非法输入不崩溃。
3. 明示内存代价，并在日志里打印。

### 7.3 API 设计

```cpp
// render_device.h
bool update_tbo(Tbo& t, const void* data, u64 bytes, u64 offset);

// viewer_widget.h
bool update_cell_field(const char* name,
                       const std::vector<mvw::u32>& cells,
                       const std::vector<float>& values);
```

实现要点：

1. `RenderDevice::update_tbo`：`glBindBuffer(GL_TEXTURE_BUFFER, t.buf); glBufferSubData(..., offset, bytes, data);`；`t.buf==0 || offset+bytes > t.bytes` 返回 false。
   - 注意 `create_tbo` 之后缓冲已解绑（`src/render/gl33_device.cpp:425-444`），update 必须自己重新绑定。
   - Widget 侧所有 GL 调用（update_tbo、重建 TBO、重烘）必须用 `makeCurrent()/doneCurrent()` 包裹。
2. `FieldInfo` 增加 `std::vector<float> edit;`（空 = 未编辑）。首次更新时整条拷贝：
   - `edit.assign(pack_data, pack_data + fr->count)`；
   - 打印 `[field-update] 建立编辑副本 name=%s count=%llu %.1f MB`。
3. 所有读场点统一走 `const float* field_values(const FieldInfo&)`（`edit` 非空则用 `edit.data()`，否则 mmap）。用 `rg "pack_.field_data\\(" app/viewer_widget.cpp` 找全，至少覆盖：
   - `ensure_field_range()`、`field_t_for_cell()`（`:1331`）、`apply_field_to_vertices()`、`ensure_field_tbo()`、`select_cells_in_filter()`（`:2025`）、切片/悬停取值；
   - 原则：`rg "pack_\\.field_data\\(" app/viewer_widget.cpp` 出来的每一处都必须改走 `field_values()`，不能漏一处（否则会出现“云图变了、悬停数值没变”）。
4. 更新流程：
   - 校验 name 存在、`assoc==kAssocCell`、`values.size()==cells.size()`、每个 cell < count；
   - 建副本 → 写入 → 更新 `lo/hi`（只与旧范围比较取 min/max，不重扫全表）；
   - 若是当前变量：`field_min_/field_max_` 同步；TBO 已就绪则按连续区间合并后 `update_tbo`；TBO 未就绪则 `ensure_field_tbo`（此时必须从 `field_values()` 读副本，不能读 mmap 原数据）；`field_source_==0` 时重烘顶点标量（全量，日志注明）；
   - `rebuild_slice()`、`update()`；
   - 日志 `[field-update] name=%s cells=%zu range=[%g,%g] ok`。
5. CLI：`--field-set=NAME:ID:VALUE`（可重复），在加载后、`--shot/--bench` 之前执行；失败打印 `[field-set] ... skip: 原因` 并继续。实现额外支持 ID 列表 `1-10` / `1,3,5` 与逐单元值列表（便于批量验收）；节点场按“写该单元的 8 个角点”处理。

### 7.4 验收

1. 构建 + 单测通过。
2. TBO 路径：
   ```
   build\Release\cfdviewer.exe test_struct_curv.mvpack --field=Pressure --colormap ^
     --cell=233 --field-set=Pressure:233:1e6 --shot=build\shots_p2
   ```
   - 日志：`[field-update] ... cells=1 ... ok`、`[field] 范围 ... 1e6`；
   - `10_colormap.png`：233 号单元为色标最高端（红），其余单元仍接近低端（蓝/青）。
3. 批量：连续 10 个单元设成同一极值，日志一次 `cells=10`，截图中 10 个单元同色。
4. 回退路径：加 `--notbo`，日志出现“重烘顶点标量”，截图仍有变化。
5. 非法输入：错误变量名、越界 cell、长度不匹配 → 打印 skip，进程不崩溃、退出码 0。
6. 内存日志：`--field-set` 后出现编辑副本大小（576 单元应 < 1 MB）。

### 7.5 风险

- 1 亿单元首次更新会多占约 400 MB；文档和日志必须写明；不做整场增量压缩。
- 值域扩展会改变整张云图配色，这是预期；若需固定色标，另开 `set_field_range`（本轮不做）。

---

## 8. 文档自检记录

| 检查项 | 结果 |
|---|---|
| 所有引用行号与符号在代码中存在 | 已检：修正 `run_shot_mode`→81、`apply_visible`→539、右键菜单→560、CLI 循环→745、`build_field_list`→1186、`want_faces`→3081、结构化角点→1982-1990、`pack_io` 版本检查→309 |
| 新增 CLI 不与现有参数冲突 | 已检：`--ent-color / --ent-alpha / --ent-mode / --zoom-cells / --field-set` 均未被占用 |
| `FaceMode` 取值与覆盖语义可实现 | 已检：`kFaceLit=0 … kFaceSolidWire=3`（`app/viewer_widget.h:35-39`） |
| `BitSet` 可按 word 遍历 | 已检：`words()/word_count()`（`include/meshview/selection.h:43-46`） |
| `preprocess` CGNS 参数写法正确（`--cgns`） | 已检：`tools/preprocess/main.cpp:102` |
| 并发任务无文件重叠 | 已检：波次 1 只碰 `src/`+`tests/`；波次 2 只碰 `docs/Benchmark.md`、`tools/bench/`、`README.md`、`tools/make_demo.ps1`；波次 3–5 串行改 `app/` |
| 验收命令可执行（路径/参数存在） | 已检：`--shot/--bench/--picktest/--cell/--field/--notbo`、`mem_probe.ps1`、CGNS 样例路径均存在 |
| 结论未夸大（OpenFOAM 质量、非结构 1 亿不在本轮） | 已检：P4 §4.5 明示 OpenFOAM 缺单元顺序；P5 明示 1 亿非结构未实测 |

---

## 9. 结果汇总（执行后填写）

| 任务 | 状态 | 构建 | 单测 | 验收证据 |
|---|---|---|---|---|
| P3 | 完成 | 通过 | pass=300 | `block_over_edge 548,546 kind=1 PASS`；35 个既有拾取点与基线一致；12 张无样式截图哈希不变 |
| P1 | 完成 | 通过 | pass=300 | `--ent-color=5/6`、`--ent-alpha=5`、`--ent-mode=6:wire` 截图红/绿正确；`--ent-mode=5:solid` 补线；`--zoom-cells` 日志 `cells=1 bbox=...`；无样式截图哈希不变 |
| P2 | 完成 | 通过 | pass=300 | `--field-set=Pressure:11,23,...:1e6` 右面出现红色带；`__volume:84-93` 一次 TBO 段更新；`--notbo` 重烘；非法输入 skip 且退出码 0 |
| P4 | 完成 | 通过 | pass=300（+15 结构化质量、+5 CGNS 边界） | `q_struct` fields 1→5；`q_hex` fields=6；`MVW_QUALITY_MAX_CELLS=1` 跳过；`poly_ngon` SHA 不变；CGNS 最后节点修复后 `__volume` min=max=1/6 |
| P5 | 完成 | 未改源码 | — | [`Benchmark.md`](Benchmark.md)：9,858,192 tets，CGNS 190.9 MiB，mvpack 406.2 MiB，Private 457.1 MB，far 3.65 ms / near 2.05 ms |
| P6 | 完成 | — | — | `tools/make_demo.ps1`；`demo.mvpack` v11 / 96³ / 34 MB；12 张截图非空 |

### 9.1 仍未覆盖的限制

1. **OpenFOAM 质量场**：polyMesh 没有单元角点顺序，本轮不算 `__*`；需要先为 hex 反推 8 角点（或让读取器输出显式单元表）。
2. **多面体单元级高亮**：>8 节点单元只画角点；包内没有面环大小表，需 pack v12。
3. **逐实体线框**：用面组三角形边，含三角划分对角线；显式 Wire 实体在 ID 缓冲里按面提交，内部点击会返回面而不是线。
4. **透明排序**：多透明实体未按深度排序（§3.8 已知项）。
5. **1 亿非结构**：未实测，只有容量估算；默认质量场 2000 万、单元拓扑 2 GiB 上限会改变亿级包内容。
6. **`preprocess --verify`**：CGNS/OpenFOAM 分支尚未接入校验（P5 文档已记录）。
7. **常量场显示**：`ensure_field_range` 对 `max==min` 的场把显示上限设为 `lo+1`（仅为显示/日志，不影响真实数据）。
