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

## 数据转换

合成结构网格（用于压力测试）：

```
build/Release/preprocess.exe --nx 256 --ny 256 --nz 256 --interior --out big.mvpack
```

- `--interior`：同时导出单元之间的内部面。这是「亿级图元」的来源：边界面随 N² 增长，内部面随 N³。
- 每块顶点少于 65536 时自动用 u16 索引（体积减半）

CGNS 与 OpenFOAM 由查看器在打开时转换并缓存到 `%TEMP%\mvview-cache`，缓存名带文件大小、修改时间和包格式版本。

## 数据结构

包内是四层：

```
实体树       Mesh → Block → { x- x+ y- y+ z- z+ | interior | edges | nodes }
几何记录     kind × lod 多条，顶点共享
拓扑表       面 → 边 → 点，附在每个方向面记录的附加区
坐标         每块独立量化：u16 × 3 + u16 场值，origin/scale 在记录头里
```

`TopoAux` 里存五张表：`quad->cell`、`face_edge`、`edge_node`、`edge_face`、`cell_nodes`
（最后一张只对六面体成立）。布局见 `include/meshview/pack_format.h`。

包格式当前是 v9，版本号写在文件头，不匹配会直接拒绝打开。

## 当前能力

- 结构 / 非结构 / 混合网格；多边形与多面体
- 六个方向面各自独立显隐与拾取（按 BC 分组的网格则按 patch）
- 面级拾取、选面高亮自身、选单元高亮棱
- 网格面四种显示模式、网格线渐变与抽稀、点形状自定义
- 内部面展开与三级 LOD
- 切片（轴向与任意方向）、云图、框选、极性点、法向量

## 已知限制

- 坐标还原（单元 8 点表）只对轴对齐均匀结构网格成立，弯曲/非均匀网格不画
- 跨块的边和面拓扑不连通，靠量化坐标对齐
- 非结构网格没有单元 8 点表，多面体单元的「高亮棱」未实现
- 拾取的块号字段只有 12 位，最多 512 块 × 7 个面组

## 许可

MIT，见 `LICENSE`。
