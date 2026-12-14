# CFD 网格查看器（meshview）

面向工业 CFD 网格的桌面查看器：Qt 5.12 + OpenGL 3.3 Core + 自研 `.mvpack` 包格式。
读取 CGNS 与 OpenFOAM polyMesh，按块调度、量化压缩、分层显示，目标是在亿级可操作图元下仍然能拖得动。

## 构建

依赖：CMake ≥ 3.15、Qt 5.12（msvc2017_64）、支持 C++11 的 MSVC。

```
cmake -S . -B build -DCMAKE_PREFIX_PATH=D:/Application/Qt/Qt5.12.2/5.12.2/msvc2017_64
cmake --build build --config Release
```

产物在 `build/Release/`：`cfdviewer.exe`（查看器）、`preprocess.exe`（数据转换）、`mvw_tests.exe`（单元测试）。

Qt 运行库需要用 windeployqt 部署到 `build/Release`，否则直接双击 exe 会找不到 DLL：

```
D:/Application/Qt/Qt5.12.2/5.12.2/msvc2017_64/bin/windeployqt.exe --release build/Release/cfdviewer.exe
```

## 运行

- 双击 `启动查看器.cmd`：打开空窗口，之后用菜单「文件 → 打开 CGNS / 网格包」
- 把 `.cgns` 或 `.mvpack` 拖到该脚本上：直接带文件启动

## 示例数据

仓库不包含网格包（`*.mvpack` 被 gitignore）。在仓库根目录生成一个 96³ 单元的 demo 包：

```
powershell -File tools\make_demo.ps1
```

默认输出 `demo.mvpack`（约 34 MB）；要换规模用 `-N 64`，要换路径用 `-Out other.mvpack`。

当前包格式是 v11，旧版本生成的包（例如 v9 的 `demo.mvpack`）打开会报 `Unsupported`，
必须在当前版本下重新生成，不能跨版本复用。

性能基准见 [`docs/Benchmark.md`](docs/Benchmark.md)，缺口修复方案见 [`docs/Remediation-Plan.md`](docs/Remediation-Plan.md)。

## 数据转换

合成结构网格（用于压力测试）：

```
build/Release/preprocess.exe --nx 256 --ny 256 --nz 256 --interior --out big.mvpack
```

- `--interior`：同时导出单元之间的内部面。这是「亿级图元」的来源：边界面随 N² 增长，内部面随 N³。
- 每块顶点少于 65536 时自动用 u16 索引（体积减半）

CGNS 与 OpenFOAM 由查看器在打开时转换并缓存到 `%TEMP%\mvview-cache`，缓存名带文件大小、修改时间和包格式版本。

## 数据结构

包内是五层：

```
实体树       Mesh → Block → { x- x+ y- y+ z- z+ | interior | edges | nodes }
几何记录     kind × lod 多条，顶点共享
拓扑表       面 → 边 → 点，附在每个方向面记录的附加区
坐标         每块独立量化：u16 × 3 + u16 场值，origin/scale 在记录头里
场数据       每个标量一条 FieldRecord，cell / node 关联都支持
```

`TopoAux` 里存六张表：`quad->cell`、`face_edge`、`edge_node`、`edge_face`、
`cell_nodes`（只对六面体成立）、`vertex->node`（变量重烘用）。
布局见 `include/meshview/pack_format.h`。

v10 起多了一层 `kGeomCellTopo` 记录：块内全部节点坐标（u16 × 3，6 字节一个）
加单元连通性（`CellTopoAux`：单元 → 局部节点号 + 全局单元号）。
它不参与绘制，只给任意方向切片与体内查询用。
v11 起结构化网格改成索引空间描述：拓扑记录只存块内节点坐标与
`sdim/sbase/snode/nbase/gcell/gnode`，连接与全局号由 `(i,j,k)` 算术推出；
均匀轴对齐格靠 header 的 `dim/grid_cell` 隐式生成，不写这一份。
非结构网格的单元拓扑按 46 字节/单元估体积，超过 2 GB 默认跳过
（`MVW_CELL_TOPO=1` 强制、`=0` 关闭），反推走 CSR 面邻接，没有 500 万硬上限。

包格式当前是 v11，版本号写在文件头，不匹配会直接拒绝打开。

## 当前能力

- 结构 / 非结构 / 混合网格；多边形与多面体
- CGNS 多 Base、多 Zone、2D 结构化 Zone（按面网格显示）
- 六个方向面各自独立显隐与拾取（按 BC 分组的网格则按 patch）
- 面级拾取、选面高亮自身、选单元高亮棱
- 网格面四种显示模式、网格线渐变与抽稀、点形状自定义
- 内部面展开与三级 LOD
- 切片（轴向与任意方向）、云图、框选、极性点、法向量
- 多变量云图：cell-centered 解直接进包；TBO 采样后切换变量只换纹理，不重烘顶点
  （表不完整或 `MVW_NO_TBO=1` 时退回顶点重烘）
- 任意网格的轴向 / 任意方向切片：有单元拓扑的走逐单元求截面，均匀结构网格走索引参数
- 切片交互：截面上画单元棱，单元可点选 / 框选 / 高亮，悬停给出单元号与当前变量值
- 体单元级显示：选中单元后按其节点数画出棱（tet 6 / pyra 8 / penta 9 / hex 12）
  与角点，节点坐标取自包内单元拓扑的量化顶点区，显式连接与结构化索引空间两条路径都覆盖
- 检查指标：打包时算出 `__volume / __aspect / __skew / __jacobian` 四条单元场，
  作为普通变量参与云图、色标与「按过滤区间选单元」（`MVW_QUALITY=0` 关闭）

## 已知限制

- 选单元画棱依赖节点局部顺序符合 CGNS 模板。结构化索引空间与 CGNS 显式连接满足；
  OpenFOAM 按面表反推的节点顺序只保证去重与完整，不保证顺序，hex 的棱可能连到对角线
- 跨块的边和面拓扑不连通，靠量化坐标对齐
- 多面体单元（节点数不在四类模板里）的“高亮棱”未实现，只画角点
- 检查指标只对显式单元表计算：结构化索引空间没有单元表，OpenFOAM 反推没有固定顺序；
  2D Zone 的四边形伪单元在 CSR 里与四面体同形，体积判为 0，长宽比一并写 0
- 拾取的块号字段只有 12 位，最多 512 块 × 7 个面组
- 非结构单元拓扑仍是显式连接，亿级真实非结构需要压缩，当前靠体积预算跳过

## 许可

MIT，见 `LICENSE`。
