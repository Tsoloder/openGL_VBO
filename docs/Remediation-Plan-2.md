# 缺口修复方案（第二轮：R1–R8）

- 版本：2026-12-15
- 依据：第一轮验收后仍存在的缺陷与未覆盖需求（见 [`Remediation-Plan.md`](Remediation-Plan.md) §9.1、`Requirements-Coverage.md`）
- 基线：`main @ 5729b06`（已推送），单测 `pass=300 fail=0`

## 0. 全局约束

1. **不改包格式版本**，保持 `kPackVersion = 11`。任何需要新字段的改动推迟到 v12 并在此文档登记。
2. **不破坏既有 CLI/截图基线**：无样式时 12 步 `--shot` 必须与 `build/shots_p1_nostyle` 逐文件 SHA-256 一致（新功能一律默认关闭）。
3. 构建 `cmake --build build --config Release`；单测 `build\Release\mvw_tests.exe` 只增不减。
4. 每个任务结束必须实际跑验收命令，不许只写代码。失败时保留可构建状态并如实报告。
5. 文件所有权：同一波次内不得有重叠文件；跨波次串行。
6. 不 commit。

### 0.1 波次与文件归属

同一文件只能由一个执行者持有；跨波次串行。

| 波次 | 执行者 | 任务 | 独占文件 | 实际结果 |
|---|---|---|---|---|
| W1 | A1 | R1 打包校验接通 | `tools/preprocess/main.cpp` | 完成，三入口 `[verify] OK` |
| W1 | A2 | R2 多面体体积 + R6 OpenFOAM 质量场 | `include/meshview/import_cgns.h`、`include/meshview/import_openfoam.h`、`include/meshview/quality.h`、`src/io/cgns.cpp`、`src/io/openfoam.cpp`、`src/geom/quality.cpp`、`src/preprocess/openfoam_pack.cpp`、`tests/test_main.cpp` | 完成，poly 体积 1.1875、OF hex 体积 1、单测 354 |
| W2 | A3 | R3 自测语义 + 常量场、R4 透明排序、R5 全 LOD 点 | `app/viewer_widget.h`、`app/viewer_widget.cpp`、`app/main.cpp`、`include/meshview/render_device.h`、`src/render/gl33_device.cpp` | 完成；R5 迭代 3 次才解决糊屏 |
| W3 | A4 | R7 线离散点、R8 显示预设 | `app/viewer_widget.h`、`app/viewer_widget.cpp`、`app/display_panel.h`、`app/display_panel.cpp`、`app/main.cpp`、`include/meshview/render_device.h`、`src/render/gl33_device.cpp` | 进行中 |

W2 与 W3 都改 `app/`，串行执行；A3 实际也改了 `render_device.h` / `gl33_device.cpp`（`point_stride`），已在 A4 之前完成，无冲突。

---

## R1：`--verify` 对 CGNS / OpenFOAM 分支接通

**现状（已复现）**：`tools/preprocess/main.cpp` 的 CGNS 分支（约 `:99`）与 OpenFOAM 分支（约 `:113`）打包成功后直接 `return 0`，走不到 `:896` 的校验块。`--cgns … --verify` 只打印「完成」，没有任何 `[verify]` 行。

**目标**：三条入口（合成网格 / CGNS / OpenFOAM）都执行同一套校验；`--verify` 变为可信护栏。

**实现**
1. 把 `:896` 起的校验代码抽成 `static int verify_pack(const char* path, u64 expect_cells)`；`expect_cells == 0` 表示「不校验覆盖数」（CGNS/OpenFOAM 用）。
2. 合成网格分支传 `grid.cell_count()`；CGNS/OpenFOAM 分支传 `0`（它们的真实单元数只能从包头读，`rd.header().cell_count`）。
3. CGNS/OpenFOAM 分支在打包成功后，若 `verify` 为真则调用它，失败返回 1。
4. 校验项调整：
   - `pressure` 硬编码检查改为「若 `field_count > 0`，检查第一条场记录能取到 `field_data`」；
   - 覆盖单元统计保留，但只在 `expect_cells != 0` 时与期望值比较；
   - `face_l0 != max_block_id` 的检查对非结构包不成立（一个块可能有多个 BC 面组），改为「`face_l0 >= max_block_id`」或只在 `expect_cells != 0` 时检查。
5. 打印统一为 `[verify] ...`，最后一行固定 `[verify] OK` 或 `[verify] FAIL: 原因`。

**验收**
```
preprocess.exe --nx 8 --ny 8 --nz 8 --out build\r1_hex.mvpack --verify        → 有 [verify] … OK
preprocess.exe --cgns cgns_data\struct_curv.cgns --out build\r1_struct.mvpack --verify → 有 [verify] … OK
preprocess.exe --cgus 不存在 → 报错（回归）
preprocess.exe --openfoam of_test --out build\r1_of.mvpack --verify           → 有 [verify] … OK
```
三者都必须出现 `[verify] version=11` 与 `[verify] OK`；不带 `--verify` 时行为不变。

**风险**：`of_test` 只有 1 个单元且没有场；校验里的场检查要能跳过而不是失败。

---

## R2：多面体单元体积（面环散度）+ N/A 语义

**现状（已复现）**：`compute_cell_quality` 只认 npe=4/5/6/8。`test_cgns_poly.mvpack` 的 10 节点多面体单元 `__volume=0`，与「体积真的是 0」无法区分；`__skew` 全 0。

**目标**：多面体单元算出**正确的体积**；其余三项明确标为「该类单元不适用」，并在打包日志里给出计数。

**实现**
1. `include/meshview/import_cgns.h` 的 `CgnsMesh` 增加可选面环拓扑（只对 NFACE_n 单元填充，其余为空）：
   ```cpp
   std::vector<u32> cell_face_offsets;  // cell_count + 1，空 = 没有
   std::vector<u32> cell_face_ids;      // 全局面号
   std::vector<u32> poly_face_offsets;  // face_count + 1
   std::vector<u32> poly_face_verts;    // 展平节点号
   ```
   在 `src/io/cgns.cpp` 的 NFACE_n 循环里按最终单元号填（注意 vol_secs 的单元先占号）。
2. `include/meshview/quality.h` 增加：
   ```cpp
   struct PolyFaceTopology {
       const std::vector<u32>* cell_face_offsets;
       const std::vector<u32>* cell_face_ids;
       const std::vector<u32>* face_offsets;
       const std::vector<u32>* face_verts;
   };
   Status compute_cell_quality(const std::vector<u32>& cell_offsets,
                               const std::vector<u32>& cell_nodes,
                               const std::vector<f64>& points,
                               const CellQualityFlags& flags,
                               const PolyFaceTopology* poly,   // 可为 0
                               CellQuality& out);
   ```
   保留旧签名为内联重载（`poly = 0`），避免改调用点以外的代码。
3. 多面体体积：对每个面环做扇形三角化，按散度定理累加 `a·(b×c)`，取 `|Σ|/6`。三角形面退化为普通四面体体积，结果应与模板路径一致（测试覆盖）。
4. `aspect/skew/jacobian` 对非 4/5/6/8 节点单元仍写 0；在 `src/preprocess/openfoam_pack.cpp` 写场后打印一行：
   `[quality] 多面体单元 N 个：仅 __volume 有效（长宽比/畸变/雅可比不适用）`。
5. `tests/test_main.cpp` 增加：
   - 单位立方体用 6 个四边形面描述 → 体积 1（误差 <1e-9）；
   - 用 4 个三角形面描述的正四面体 → 体积与模板路径一致；
   - `poly=nullptr` 时多面体体积仍为 0（旧行为）；
   - 面环越界/空表返回 `kCorrupt` 而不是崩溃。

**验收**
```
preprocess.exe --cgns cgns_data\poly_ngon.cgns --out build\r2_poly.mvpack
python - << 解析包内 __volume >>   → 多面体单元体积 > 0
preprocess.exe --cgns cgns_data\mixed_struct_poly.cgns --out build\r2_mixed.mvpack → 六面体数值不变
mvw_tests.exe → fail=0
```
`poly_ngon` 的两个单元（10 节点多面体 + 8 节点六面体）体积都应 > 0。

**风险**：面环顺序/朝向不一致时散度求和会抵消；用「按面质心相对单元质心定向」保证符号一致（`cell_volume` 已有同样做法，可复用）。

---

## R3：拾取自测语义 + 常量场标注

**现状（已复现）**
- `self_test_block_priority()` 找不到「块框与几何同像素」时退化成只验块框，仍返回 PASS，打印「未覆盖几何重叠」。
- `ensure_field_range()` 对 `hi <= lo` 的场写 `hi = lo + 1`，`n8_tet_fixed` 显示成 `0.1667 .. 1.167`。

**目标**
1. 自测在未覆盖重叠场景时返回**失败**（或明确的 SKIP 且 `--picktest` 退出码非 0），不再假 PASS。
2. 常量场不再伪造上限：`field_min_ == field_max_` 时标记 `field_constant_ = true`，色标只显示一个刻度值，日志打印 `[field] 常量场 name=v`。

**实现**
1. `self_test_block_priority()`：把 `pass` 拆成 `covered`（找到了几何重叠）与 `block_ok`；返回 `covered && block_ok`；未覆盖时打印 `SKIP 未找到块框与几何同像素的样本`。
2. `main.cpp` 里 `--picktest` 用它决定退出码？保持进程退出 0（避免破坏既有脚本），但打印 `FAIL`/`SKIP` 清楚区分。**验收脚本用文本判定**。
3. `ensure_field_range()`：删除 `hi = lo + 1`，改为保持 `hi = lo` 并置 `field_constant_ = true`；`apply_field_to_vertices` 与 `DrawStyle.field_span` 用 `span = max(hi-lo, 1e-30)` 防除零；色标绘制在常量场时改画单色条 + 单值文本。
4. `set_active_field` / `update_cell_field` 同步维护 `field_constant_`（更新后若范围重新拉开则清 false）。

**验收**
```
cfdviewer.exe build\bench\n8_tet_fixed.mvpack --field=__volume --bench=1
  → 日志 [field] 常量场 __volume = 0.166667（不再出现 1.167）
  → 截图 10_colormap.png 色标只有一个刻度
cfdviewer.exe test_pack.mvpack --picktest
  → [pick] --- block_over_edge ... SKIP 未找到块框与几何同像素的样本
cfdviewer.exe test_struct_curv.mvpack --picktest
  → 仍为 PASS（该包有真实重叠）
mvw_tests.exe → fail=0
```

**风险**：`field_span` 除零会整块变黑；必须逐一检查所有使用 `field_max_ - field_min_` 的位置。

---

## R4：透明对象按视深排序

**现状**：透明面在末尾统一绘制，顺序是「块 → 面组」，没有按深度排序。两个半透明实体前后穿插时关系错误。

**目标**：透明面按「面组中心到相机的距离」从远到近绘制；同一面组内部不排序（保持稳定）。

**实现**
1. 收集 `(distance², block, faceGroupIndex)` 列表（只收集 `eff_alpha < 0.999` 的组）。
2. 按距离**降序**排序（远 → 近），距离相同用 `(block, fi)` 升序作稳定 tiebreak，避免帧间抖动。
3. 距离用块 bbox 中心到相机的距离（`FaceGroup` 没有独立 bbox，逐面组求质心要扫顶点，代价大）；同一块内的组靠 tiebreak 保持稳定顺序。
4. 组数 > 20000 时退回原顺序并打印一次 `[transparent] 组数过多（%zu），跳过排序`。

**验收**
```
cfdviewer.exe test_struct_curv.mvpack --ent-alpha=5:0.35 --ent-alpha=6:0.35 --shot=build\r4
  → 两张半透明面交叉处顺序稳定（同一命令连跑两次哈希一致）
  → 与改动前对比：仅透明帧变化，其余 11 张哈希不变
```

**风险**：排序键抖动会引入闪烁；用 bbox 中心而不是逐三角形，保证稳定性。

---

## R5：网格点在所有 LOD 可见

**现状（已复现）**：`if (opt_.show_points && lod == 2 && …)`。注意 `reqs[i].lod` 是**质量级**（`kLodCoarse=0 / kLodMedium=1 / kLodFull=2`，见 `include/meshview/scheduler.h:20`），绘制侧 `lod = 2 - reqs[i].lod` 才是几何索引（0 = 最细）。所以旧条件 `lod == 2` 等价于 `reqs.lod == 0`——**只在最粗一级画点**，方向是反的：拉近到全 Full LOD 时一个点都看不到。

**目标**：任何 LOD 都能看到点；同时不能把百万级节点全画成 4px 点（实测 demo 会糊成 91.9% 橙色整屏）。

**实现（最终）**
1. 去掉 `lod == 2` 条件。
2. GPU 端抽样：`DrawStyle.point_stride` + 顶点着色器
   ```glsl
   if (uPointStride > 1 && (gl_VertexID % uPointStride) != 0) {
       gl_Position = vec4(2.0, 2.0, 2.0, 1.0);   // 推出裁剪空间
       gl_PointSize = 0.0;
       return;
   }
   ```
   CPU 数据与点大小都不动。
3. 全局预算：统计所有可见块的 `g.point.index_count` 总和 `total`，`stride = ceil(total / budget)`，所有块统一使用。
4. `budget`：环境变量 `MVW_POINT_BUDGET`（正整数）> 常量 `kPointBudget = 20000`。
5. `MVW_POINT_DEBUG=1` 时打印 `[points] total=… stride=… budget=…`。

**为什么不按 LOD 豁免**：曾试过「`reqs.lod == kLodFull` 用 stride 1、其余抽样」，结果 `demo.mvpack --shot` 的 `03_points_only` 在 dist_scale=0.30 下几乎全是 Full 块，重新糊成 91.86% 橙色。近距离看全量点在百万节点规模下不可行，统一预算更可预测。

**验收**
```
cfdviewer.exe demo.mvpack --shot=build\r5
  → 03_points_only.png 点橙色 < 40%、背景 > 60%
MVW_POINT_BUDGET=2000000 + 同命令 → 点橙色升到 ~95%（证明预算可调）
cfdviewer.exe test_struct_curv.mvpack --shot=build\r5b
  → 与基线比只允许 03/05/06 变化，其余 8 张哈希一致
```

**已知限制**
- `gl_VertexID % stride` 不是空间均匀采样，结构网格上会出现斜向条纹/摩尔纹。
- 可见点集与可拾取点集不一致：picker 仍提交完整点几何。
- 近景不再全量；要全量需调大 `MVW_POINT_BUDGET`。

---

## R6：OpenFOAM polyMesh 的 hex 角点顺序 → 质量场

**现状（已复现）**：`preprocess --openfoam of_test` 的包 `fields=0`；因为 polyMesh 没有单元节点表，`want_quality` 分支直接跳过。

**目标**：对**六面体单元**（6 个面、每个面 4 节点）从面表反推 CGNS 顺序的 8 个角点，写出 4 条质量场；非 hex 单元跳过并在日志里计数。

**实现**
1. 在 `src/io/openfoam.cpp` 增加：
   ```cpp
   Status openfoam_hex_cells(const OpenFoamMesh& mesh,
                             std::vector<u32>& cell_offsets,   // 只含可处理的单元？
                             std::vector<u32>& cell_nodes,
                             std::vector<u32>& cell_ids,       // 对应的全局单元号
                             u64& hex_count, u64& skipped);
   ```
   算法：对每个单元收集其面（owner/neighbour 两向），要求 6 个面 × 4 节点；
   - 取第一个面 4 节点按环序（用面法向与该面质心相对单元质心定向）；
   - 找与它不相邻的对面（节点集合不交），把对面 4 节点按同一环序对齐（最近点匹配）；
   - 得到 `[f0b0..3, f1b0..3]` 的 CGNS hex 顺序（底面 0-3，顶面 4-7 一一对应）。
2. `src/preprocess/openfoam_pack.cpp`：当存在该表时，按 `cell_ids` 把体积/长宽比等**写回全局单元号对应的位置**（其余单元写 0），仍受 `MVW_QUALITY` / `MVW_QUALITY_MAX_CELLS` 控制。
3. `tests/test_main.cpp`：单位立方体的 6 个面输入，断言反推出的 8 角点顺序与 CGNS 模板一致（体积=1）；随机打乱面顺序仍能得到同样结果。

**验收**
```
preprocess.exe --openfoam of_test --out build\r6_of.mvpack
dump_pack → fields=4（1 个 hex 单元）
python 解析 __volume → 1.0
preprocess.exe --openfoam <混合单元目录>（若没有则跳过）→ 日志报 skipped 计数，不崩溃
mvw_tests.exe → fail=0
```
`of_test` 是 1 个 cube，体积应为 1。

**风险**：面顺序/朝向不统一；必须用「质心定向 + 最近点匹配」而不是假设输入顺序。`face_owner` 为空（neighbour 缺失且无 owner）时无法确定单元，直接 `skipped += cell_count` 并返回空表，不报错。

---

## R7：网格线离散点显示模式（需求 §一 7）

**现状**：只能整体开关网格点，没有「线以离散点显示」的模式。

**目标**：新增线渲染模式「离散点」——线在屏幕上呈现为等间距点列；默认关闭，不影响现有截图。

**实现**
1. `DisplayOptions` 增加 `bool line_dotted; int dot_px;`（默认 `false` / 4，表示点阵周期像素）。
2. `DrawStyle` 增加 `int dotted; float dot_period;`；`gl33_device.cpp` 的片元着色器增加 `uniform int uDotted; uniform float uDotPeriod;`，在**非点图元**分支做二维点阵裁剪（真正的圆点感，不是斜条纹）：
   ```glsl
   if (uDotted > 0) {
       float p = max(uDotPeriod, 2.0);
       vec2 m = mod(floor(gl_FragCoord.xy), p);
       if (m.x > 1.0 || m.y > 1.0) discard;   // 只在每个 p×p 格子的左上角 2×2 保留
   }
   ```
   只对 `kPrimLines` 生效（`draw_styled` 里按 `prim` 传 uniform）。
3. `draw_frame` 中 `edgeSt.dotted = opt_.line_dotted ? 1 : 0; edgeSt.dot_period = (float)opt_.dot_px;`。
4. `DisplayPanel` 加复选框「网格线离散点」；CLI `--line-dotted[=px]`。
5. 拾取不受影响（ID 缓冲走 picker 自己的着色器，不读这些 uniform）。

**验收**
```
cfdviewer.exe test_struct_curv.mvpack --line-dotted --shot=build\r7
  → 02_edges_only.png 中网格线呈规则点列（同一行/列方向有周期间隙）
  → 04_faces_lit.png 不受影响（该步不画线）
  → 不加 --line-dotted 时 12 张与基线哈希一致
```

**风险**：`gl_FragCoord` 的模运算与线方向无关，斜线上会呈斜向点列；这是可接受的「离散点」近似，需在文档写明。

---

## R8：显示预设（需求 §一 20）

**现状**：显示状态只能临时设置，不能保存/复用。

**目标**：把当前 `DisplayOptions` + 所有实体样式 + 相机（可选）保存成文本预设，可加载还原。

**实现**
1. 纯文本格式（不引入 JSON 库），扩展名 `.mvpreset`：
   ```
   version=1
   opt.show_faces=1
   opt.face_mode=3
   ...
   cam.yaw=0.7
   cam.pitch=0.5
   cam.dist=1.6
   cam.target=0.1,0.2,0.3
   style.id=5 color=1,0,0 alpha=0.35 mode=3
   ```
2. `ViewerWidget::save_preset(path, bool with_camera, QString* err)` / `load_preset(path, QString* err)`：
   - 解析失败逐行跳过并汇总错误，不崩溃；
   - `load_preset` 后 `apply`（重建切片/法向量、`update()`）。
3. 菜单：文件 → 保存显示预设 / 加载显示预设；`DisplayPanel` 两个按钮。
4. CLI：`--preset-save=path`（在 `--shot/--bench` 之前执行保存）、`--preset-load=path`（加载完成后应用）。

**验收**
```
# 保存
cfdviewer.exe test_struct_curv.mvpack --ent-color=5:FF0000 --ent-mode=6:wire \
  --field=Pressure --colormap --preset-save=build\r8.mvpreset --shot=build\r8_a
# 用预设还原
cfdviewer.exe test_struct_curv.mvpack --preset-load=build\r8.mvpreset --shot=build\r8_b
→ r8_a 与 r8_b 的 12 张图逐文件 SHA-256 一致
# 非法预设
cfdviewer.exe test_struct_curv.mvpack --preset-load=build\nope.mvpreset --shot=build\r8_c
→ 打印 skip 原因，正常出图
```

**风险**：字段名/版本不匹配时要给出清晰提示；`std::map` 顺序天然稳定，无需额外排序。

---

## 9. 本轮明确不做（登记原因）

| 项 | 原因 |
|---|---|
| 等值线（§二 6 剩余部分） | 需要 marching squares + 场采样，工作量与本轮其余项之和相当 |
| 内部单元直接拾取（§二 1） | 需要单元 ID 缓冲或 CPU 射线，属渲染架构改动 |
| 多面体单元级棱（§一 11 剩余） | 需要包内面环大小表，必须升 pack v12 |
| 装配层级（§一 18） | 现有实体树 + 按 ID 样式已能单独设置对象；真正的装配语义需要读取 CAD 装配结构 |
| 片元级描边/节点方框（§一 21） | 需要后处理描边或几何着色器，收益低于成本 |
| 球单元（§一 11） | CGNS 无对应 ElementType，输入侧无从表达 |
| 1 亿非结构实测 | 需要 ≥16 GB 内存与数小时；本轮只保留容量估算 |
| 顶点 8→6 字节压缩（§四） | 需要 pack v12 与 stride 变更，影响全部几何通路 |
| 按图元类型统计/过滤（§一 10 之外的附加能力） | 需求原文只要求"可显示任意图元组合面"，该条已满足 |

## 10. 结果汇总（执行后填写）

| 任务 | 状态 | 构建 | 单测 | 验收证据 |
|---|---|---|---|---|
| R1 | 完成 | 通过 | 354 | 三条入口 `[verify] version=11 … [verify] OK`；`--verify` 关闭时零 `[verify]` 行；`--cgns` 不存在仍返回 1 |
| R2 | 完成 | 通过 | 354 | `poly_ngon` 多面体 `__volume` 0→1.1875（独立 Python 复核）；`mixed_struct_poly` 仅该单元变，576 hex 逐值不变 |
| R3 | 完成 | 通过 | 354 | `test_pack --picktest` → `block_priority SKIP`；`n8_tet_fixed` → `[field] 常量场 __volume = 0.166667` |
| R4 | 完成 | 通过 | 354 | 透明组降序排序；两次运行 12 张截图逐字节一致；`08_transparent` 与基线一致（单块场景顺序不变） |
| R5 | 完成 | 通过 | 354 | demo 03：背景 76.5% / 点色 11.4%；`MVW_POINT_BUDGET=2000000` → 点色 95.5%；8 张非点截图哈希不变 |
| R6 | 完成 | 通过 | 354 | `of_test` `fields=0`→`4`，`__volume=1`；日志 `hex 反推: 1 个六面体单元，0 个跳过` |
| R7 | 完成 | 通过 | 354 | `--line-dotted`：02 线像素 37693→9259（p=4）→2289（p=8）；04 逐字节不变 |
| R8 | 完成 | 通过 | 354 | `.mvpreset` 往返 dump 逐字节相同；26 项生效 0 跳过；坏行/缺失文件只告警不崩 |

### 10.1 仍未覆盖/已知限制

1. **等值线**（§二 6 剩余）：未做，需 marching squares。
2. **内部单元直接拾取**（§二 1）：仍需先开切片。
3. **多面体单元级棱**（§一 11）：>8 节点单元只画角点，需 pack v12 存面环大小。
4. **装配层级**（§一 18）：仍是实体树 + 按 ID 样式，没有 CAD 装配语义。
5. **片元级描边/节点方框**（§一 21）：只到包围盒高亮。
6. **球单元**（§一 11）：CGNS 无对应 ElementType。
7. **1 亿非结构**：未实测，仅容量估算。
8. **点抽样副作用**：`gl_VertexID % stride` 会在结构网格上产生斜向条纹；可见点集与可拾取点集不一致（picker 提交全量）。
9. **OpenFOAM 质量场**只覆盖 6 面×4 节点 hex；tet/poly 写 0 并计数。
10. **预设内容**不含实体显隐、切片开关/位置、选择集。
11. **`--shot` 首次运行抖动**：重建后的第一次 `--shot` 曾出现 `10_colormap` 与后续运行不同（第二次起稳定），属既有行为，未定位。
