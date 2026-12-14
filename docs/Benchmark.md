# 非结构四面体千万级实测（P5）

- 日期：2026-12-14
- 结论：**n=118 一次跑通，9,858,192 个 TETRA_4，没有触发降级**；生成 + 打包 + 内存 + 帧时间 + 截图端到端约 77 s（不含人工操作）。
- 对应任务：[`docs/Remediation-Plan.md`](Remediation-Plan.md) §5（P5）。
- 本文只记录实测与复现方法，不修改任何源码/包格式。

> 这是**非结构四面体连接**（每个六面体按 Kuhn 分解切成 6 个 TETRA_4，内部面天然一致），
> 几何域仍是规则立方体，不是工业 CFD 的贴体/边界层网格。边界只写 TRI_3 段，
> 内部面不入包，正好对应查看器的“边界面显示”路径。不要把下面的帧时间当成任意真实
> 非结构网格的保证值。

---

## 1. 机器与构建

| 项 | 值 |
|---|---|
| 机器 | MSI MS-7C37，AMD Ryzen 7 3700X（8C/16T，3.6 GHz），16 GB RAM |
| OS | Windows 11 家庭版 10.0.22631 |
| GPU / OpenGL | NVIDIA GeForce RTX 3080（`nvidia-smi` 621.47），GL 3.3.0 |
| Qt | 5.12.2，`msvc2017_64` |
| 构建 | Visual Studio 18 2026 generator，Release（`build/Release`） |
| 源码基线 | `git HEAD ff56698`（工作区有未提交改动；本文只测 Release 二进制） |
| 磁盘 | 实测开始前 D: 余量 193.5 GB |

说明：WMI 同时枚举到 RTX 5090 与两个虚拟显示适配器；查看器 GL 上下文和 `nvidia-smi`
都报告 RTX 3080，本文按实际渲染设备记录。帧时间只适合同机同方法的横向比较。

---

## 2. 算例与生成

生成器：`tools/make_cgns_tet_big.py`，输出 HDF5 CGNS：

- `/Base/Zone 1/GridCoordinates`：`(N+1)^3` 个节点；
- `/TetraElements`：`TETRA_4`，`N^3 × 6` 个单元；
- `/BndTri`：`TRI_3` 边界面，`6 × N^2 × 2` 个三角形。

n=118：

- 节点 `119^3 = 1,685,159`
- 单元 `118^3 × 6 = 9,858,192`
- 边界面 `6 × 118^2 × 2 = 167,088`

实际命令（仓库根执行）：

```powershell
python tools\make_cgns_tet_big.py build\bench\t10m_tet.cgns --n 118 --layer 8
```

结果：**2.2 s**，生成 `build\bench\t10m_tet.cgns` = **200,201,128 B（190.93 MiB）**。

> 生成时间短是因为写的是无压缩 HDF5 连续/分块数组，2.2 s 是实测墙钟，不是估算。

---

## 3. 打包与包内容

命令：

```powershell
build\Release\preprocess.exe --cgns build\bench\t10m_tet.cgns `
    --out build\bench\t10m_tet.mvpack --verify
```

结果：**33.1 s**，`build\bench\t10m_tet.mvpack` = **425,976,384 B（406.24 MiB）**，
约 **43.2 B/单元**（含 4 条派生质量场与显式单元表）。

> **`--verify` 在 CGNS 入口没有生效**：`tools/preprocess/main.cpp` 的 CGNS 分支直接
> `pack_cgns_to_mvpack` 后返回，没有走后面的 verify 代码，日志里也没有 `[verify]` 行。
> 本次完整性证据改用：`dump_pack` 成功读出头部/实体、`cfdviewer` 打印
> `[cfdviewer] loaded ... 单元 9858192 ...`、以及 `--shot` 正常出图。该问题只记录，P5 不改源码。

`dump_pack` 头部：

```text
version=11 grid_type=0 cells=9858192 nodes=1685159 faces=167088
blocks(records)=2587 max_block_id=512 fields=4 entities=1834 root=0
bbox=[0.0000 0.0000 0.0000] - [118.0000 118.0000 118.0000] unit_scale=1
```

| 项 | 值 | 说明 |
|---|---:|---|
| 单元 cells | 9,858,192 | TETRA_4 |
| 节点 nodes | 1,685,159 | `119^3` |
| 边界面 faces | 167,088 | TRI_3（只含边界，不含内部面） |
| 逻辑块 blocks | 512 | 8×8×8 分块；`max_block_id=512` |
| 记录 records | 2,587 | 每块的 LOD/附加区记录总数 |
| 场 fields | 4 | CGNS 本身 `fields=0`；打包时追加 `__volume/__aspect/__skew/__jacobian` |
| 实体 entities | 1,834 | 1 root + 512 block + 297 mesh_surface + 512 cad_line + 512 cad_point |

原始日志：

```text
[info] CGNS: zone=Zone 1 type=Unstructured nodes=1685159 cells=9858192 faces=167088
[info] CGNS 合计: zones=1 nodes=1685159 cells=9858192 faces=167088 bcs=1 fields=0 default=无
[info] 分块完成: 512 块
[info] 写出 build\bench\t10m_tet.mvpack：块 297 / 记录 2587，顶点 1.5 MB 索引 5.8 MB，单元拓扑 9858192 单元 238.1 MB
完成: build\bench\t10m_tet.mvpack
```

297 个块带边界面（其余 215 个是内部块，仍有 block/edges/nodes 实体）；所以实体树里
`mesh_surface=297`，不是 512。

打包器日志里的 **238.1 MB 单元拓扑** 是 v11 的 `CellTopoAux`：每块
`cell_off[ncell+1] + cell_node[total] + cell_global[ncell] + node_global[nnode]`，
用于单元拾取/切片等，按单元计约 25.3 B（238.1 MiB / 9,858,192；与后面“显式单元表”估算对应）。

---

## 4. 各阶段耗时

| 阶段 | 命令 | 墙钟 |
|---|---|---:|
| 生成 CGNS | `python tools\make_cgns_tet_big.py ... --n 118 --layer 8` | 2.2 s |
| 打包（命令带 `--verify`，CGNS 分支未校验） | `preprocess.exe --cgns ... --out ... --verify` | 33.1 s |
| 导入（进程启动 → `[cfdviewer] loaded`） | `cfdviewer.exe <pack> --bench=2`，轮询 stderr | 2.47 s |
| 内存采样 | `tools\mem_probe.ps1 -WaitSec 25` | 26.6 s（含固定 25 s 等待） |
| 帧时间 | `cfdviewer.exe <pack> --bench=60` | 4.3 s |
| 截图 | `cfdviewer.exe <pack> --shot=build\shots_p5` | 8.7 s |
| **合计（不含人工）** | | **≈ 77 s** |

15 分钟降级门槛远未触及；没有降级到 n=80。

---

## 5. 内存

命令（按 P5 原文）：

```powershell
powershell -NoProfile -File tools\mem_probe.ps1 `
    -Pack build\bench\t10m_tet.mvpack -WaitSec 25
```

原始输出：

```text
WORKINGSET_MB=262.2  PEAK_MB=299.2  PRIVATE_MB=457.1
[info] GL ready: NVIDIA GeForce RTX 3080/PCIe/SSE2 | 3.3.0 NVIDIA 621.47
[cfdviewer] records=2587 geom_built=2075 blocks=512 edge_geom=ok
```

| 指标 | MB |
|---|---:|
| WorkingSet | 262.2 |
| PeakWorkingSet | 299.2 |
| Private | 457.1 |

查看器自己的分解（同一进程，`--bench` 日志）：

```text
[mem] 顶点: 面=0.7 内部面=0.0 边=0.0 点=0.7 单元拓扑=12.4 MB
[mem] 索引: 面=1.9 内部面=0.0 边=3.9 点=0.0 MB
[mem] 附加区=229.7 场=150.4 表=0.6 MB
[mem] 包内几何合计=400.4 MB
[mem] 42.6 字节/单元（9858192 单元）
```

解读：

- **Private 457.1 MB** 才是本进程独占的提交量；WorkingSet 反而更小，是因为包文件通过
  mmap 映射，文件页在 WorkingSet 里按共享页统计，且并非全部常驻。
- 包内几何 400.4 MiB / 9,858,192 = **42.6 B/单元**；大头是：
  - 显式单元表（附加区）229.7 MiB ≈ **24.4 B/单元**；
  - 4 条质量场 150.4 MiB ≈ **16.0 B/单元**；
  - 单元拓扑辅助 12.4 MiB、显示顶点/索引 7.2 MiB、块表 0.6 MiB。
- 帧时间与内存采样是两次独立启动，导入耗时有 2.4~2.9 s 的波动。

---

## 6. 帧时间

命令：

```powershell
build\Release\cfdviewer.exe build\bench\t10m_tet.mvpack --bench=60
```

原始输出（节选）：

```text
[bench] scene: 单元 9858192 · 节点 1685159 · 面 167088 · 块 512 · 实体 1834
[bench] far    avg 3.65 ms/frame (274.0 fps)  visible=512 culled=0 lod=[349 162 1]
[bench] near   avg 2.05 ms/frame (487.8 fps)  visible=164 culled=348 lod=[0 77 87]
[pool] static  slabs=2 live=2587 used=7.77MB wasted=0.00MB
```

| 视角 | ms/frame | fps | visible / culled | LOD [0/1/2] |
|---|---:|---:|---|---|
| far（重置视角） | **3.65** | **274.0** | 512 / 0 | 349 / 162 / 1 |
| near（`distance_scale=0.10`） | **2.05** | **487.8** | 164 / 348 | 0 / 77 / 87 |

注意：

- `--bench` 用 `render_once()` 连续同步重绘，每帧包含一次 `grabFramebuffer()` 读回，
  绝对值比真实交互帧时间偏高；只适合同方法比较。
- 远景 512 个块全部可见（2,587 条记录）的提交/LOD 开销明显；近景剔除了 348 个块，
  LOD 也切到更粗的两级，所以反而更快。
- 重复跑 `--bench=10` 得到 far 3.40 ms / near 1.80 ms，说明有约 5~12% 的机时波动。

---

## 7. 截图确认

命令：

```powershell
build\Release\cfdviewer.exe build\bench\t10m_tet.mvpack --shot=build\shots_p5
```

12 张全部生成（956×833，目录在 `build/`，已被 gitignore，不提交）：

| 文件 | 字节 | 目视 |
|---|---:|---|
| `04_faces_lit.png` | 11,788 | 实心光照立方体，面明暗正常 |
| `09_solid_wire.png` | 97,571 | 实心 + 边框，边界三角形网格可见 |
| `10_colormap.png` | 11,427 | 云图状态可渲染；本次无物理场，默认 `__volume` 被少量大值拉到 0.1667..19.5，边界画面接近深蓝单色 |

`04` / `09` 确认光照、面片、线框、LOD 都正常；`10` 非空且能出图，但颜色分布不适合
作为质量结论（该包没有物理场，4 条场是打包器派生的质量场）。

> 质量场日志：`[field] 变量 4 个，默认=__volume（单元）范围 0.1667 .. 19.5`。
> 规则单位立方体的 tet 体积应为 1/6≈0.1667；19.5 = 117/6，根因是 CGNS 连接转换把
> **1 基的最后一个节点 npt 误判为越界并写成 0**，只有用到最后一个全局节点的 6 个单元
> 受影响。该 bug 已在 P4 中修复（`src/io/cgns.cpp` 统一 `cgns_node_index()`，合法区间
> 1..npt）；**本 10M 包生成于修复前**，所以这里保留当时测到的数值。修复后 n=8 复测：
> `__volume` min=max=0.1666667、异常单元 6→0。该 bug 只影响这 6 个单元的质量值/连接，
> 不影响边界显示、帧时间与内存结论。

---

## 8. 与结构化 t10m 的对比

结构化数据来自 [`docs/Requirements-Coverage.md`](Requirements-Coverage.md) 的
“实测数据（本机 RTX 3080 / GL 3.3，2026-12-10）”，同一台机器/同一 `--bench` 方法。

| 指标 | 结构化 t10m | 非结构 tet t10m（本文） |
|---|---:|---:|
| 单元 | 10,077,696 | 9,858,192 |
| 网格形态 | 规则六面体，v11 惰性索引空间 | TETRA_4 + TRI_3 边界面，显式单元表 |
| 逻辑块 | 8 | 512 |
| 包大小 | 131 MB | **406.2 MiB** |
| far | 1.53 ms（654 fps） | **3.65 ms（274 fps）** |
| near | 1.53 ms（654 fps） | **2.05 ms（488 fps）** |
| WorkingSet | 330.6 MB | **262.2 MB** |
| Private | 441.4 MB | **457.1 MB** |

分析：

1. 单元数只差 2.2%，包却大约 **3.1×**。原因不是顶点（只有 1.5 MiB 级），而是：
   - `CellTopoAux` 显式单元表 238.1 MiB；
   - 4 条质量场 150.4 MiB；
   - 结构化 v11 路径按索引空间惰性生成，不落这两块。
2. far 慢 2.4×，主要来自 **512 块 / 2,587 条记录** 的提交与 LOD 调度开销，而不是屏幕
   三角形数（边界面只有 167,088 个三角形）。近景剔除后差距缩到 1.34×。
3. Private 只高 3.6%，WorkingSet 反而低，说明“包大”不等于“独占内存大”；mmap 文件页
   的统计口径会把差异放大或缩小。做内存对标时应以 Private 为主。
4. 结构化 t10m 的 131 MB 与本包的 406 MB 不能直接当成格式效率结论：两者存的东西不同
   （前者惰性索引空间，后者显式单元表 + 派生场）。

---

## 9. 1 亿非结构：**未实测**，只做容量估算

**本轮没有跑 1 亿非结构算例，也没有从 9.86M 的帧时间外推 1 亿帧时间。** 下面只是按
单元数线性推算的容量账，用于判断下一步需要多少资源。

### 9.1 三项硬成本（1 亿单元，十进制 GB）

| 项 | 单位成本 | 1 亿单元 | 备注 |
|---|---:|---:|---|
| tet 连接（4 × u32） | 16 B/单元 | **1.6 GB** | CGNS 里的 `TETRA_4` 连接 |
| 显式单元表（4 × u32 节点 + 4 B 偏移） | 20 B/单元 | **约 2.0 GB** | 最小布局；v11 `CellTopoAux` 加载态实测 24.4 B/单元 → 约 **2.44 GB**（打包日志 238.1 MiB≈25.3 B/单元） |
| 4 条质量场（4 × f32） | 16 B/单元 | **1.6 GB** | 默认 `kQualityMaxCells = 20,000,000`，1 亿会**跳过**；需显式调高 `MVW_QUALITY_MAX_CELLS` |
| **合计（最小口径）** | 52 B/单元 | **约 5.2 GB** | 不含坐标、边界面、块表、对齐 |

补充：

- 按本次实测 **42.6 B/单元**（含单元表 + 4 条场 + 显示几何）线性外推，1 亿单元的
  包内几何约 **4.3 GB**；若默认跳过质量场，则约 **2.7 GB**。
- 预处理阶段 CGNS 连接、CSR 偏移、单元节点表和 4 条场可能同时驻留，峰值会高于
  mvpack 常驻值；按最小口径三项相加 **5.2 GB**，按实测单元表 24.4 B 则约 **5.6 GB**，
  加坐标/临时数组/对齐后更接近 **6 GB**。
- 磁盘：CGNS 约 2 GB（坐标 + 连接），mvpack 约 4 GB，合计需要 ≥ 8~10 GB 余量。
- 本机 16 GB RAM 理论上能容纳，但**没有实测**；如果要跑 1 亿，建议至少 16 GB 物理内存，
  并预留 10 GB 以上磁盘和更长的打包时间（脚本的打包步骤是同步等待，不设超时）。

### 9.2 为什么不能把 9.86M 的帧时间乘 10

- 块数会从 512 涨到约 18³≈5,832（同样 14.75 单位块长），提交/LOD 开销不是线性；
- 1 亿 tet 的边界三角形随表面积增长约 4.7×，远景/近景的像素与剔除行为都会变；
- 显式单元表在 1 亿处约 2.4 GB，超过 v11 的 2 GiB 单元拓扑预算默认阈值
  （`src/preprocess/openfoam_pack.cpp`：预计 >2 GiB 默认跳过，`MVW_CELL_TOPO=1` 可强制）；
  也就是说 1 亿的默认包会**不写**单元表，切片/单元拾取能力随之改变；要保留这些功能，
  需强制打开并按约 2.4 GB 计容量；
- 质量场默认在 2,000 万单元处截断，1 亿的包与 9.86M 的包不是同一组内容；
- 同理，结构化 t10m 的 1.53 ms / 131 MB 也不能直接乘 10 得到 1 亿非结构：结构化包
  不含显式单元表/派生场，块数只有 8，边界面是四边形，和 tet 包不是同一类负载。

因此本文只声明：**9.86M 非结构实测通过；1 亿非结构未实测，不能给帧时间/内存结论。**

---

## 10. 复现

### 10.1 一键脚本

```powershell
powershell -NoProfile -File tools\bench\run_unstructured_bench.ps1
```

默认 `-N 118 -WorkDir build\bench -WaitSec 25 -BenchFrames 60`，串联：

1. 生成 `t10m_tet.cgns`（N=118 时用 `t10m_tet` 命名，其它 N 用 `t<N>_tet`）；
2. `preprocess --cgns ... --out ... --verify`；
3. `dump_pack` 解析 cells/nodes/faces/fields/blocks；
4. 启动查看器等 `[cfdviewer] loaded` 后采样 WorkingSet/Peak/Private；
5. `--bench=60` 解析 far/near，输出 Markdown 表行或 CSV。

常用参数：

```powershell
# 降级到 307 万，CSV 追加，保留独立工作目录
powershell -NoProfile -File tools\bench\run_unstructured_bench.ps1 `
    -N 80 -WorkDir build\bench_n80 -Format csv -OutFile build\bench_n80\results.csv

# 复用已有生成物，只重测内存/帧时间，并出截图
powershell -NoProfile -File tools\bench\run_unstructured_bench.ps1 `
    -SkipGen -SkipPack -Shots
```

脚本约束：

- 仓库根由 `$PSScriptRoot\..\..` 解析，`WorkDir` 相对仓库根；不写死 `D:\...` 盘符；
- 运行前检查工作目录所在盘余量（默认 ≥8 GB）；
- 生成/打包/截图用 `Start-Process -Wait` 取可靠 ExitCode；内存/帧时间用日志标记
  `[cfdviewer] loaded` / `[bench] far|near` 判断，避免 Windows PowerShell 5.1
  `-PassThru` 进程退出后 `ExitCode` 为空的问题；
- 内存采样是 `tools/mem_probe.ps1` 的等价内联实现（同样输出三个 MB 值）。没有直接调用
  `mem_probe.ps1`，因为该脚本内部写死了仓库路径，换机器会失效；
- `-Shots` 会额外检查 `04_faces_lit.png / 09_solid_wire.png / 10_colormap.png` 存在且非空。

### 10.2 本次实际执行的原始命令

```powershell
python tools\make_cgns_tet_big.py build\bench\t10m_tet.cgns --n 118 --layer 8
build\Release\preprocess.exe --cgns build\bench\t10m_tet.cgns --out build\bench\t10m_tet.mvpack --verify
powershell -NoProfile -File tools\mem_probe.ps1 -Pack build\bench\t10m_tet.mvpack -WaitSec 25
build\Release\cfdviewer.exe build\bench\t10m_tet.mvpack --bench=60
build\Release\cfdviewer.exe build\bench\t10m_tet.mvpack --shot=build\shots_p5
build\Release\dump_pack.exe build\bench\t10m_tet.mvpack
```

原始日志保存在 `build\bench\{gen,pack,dump,mem,bench,shot}.log` 与
`build\bench\load_err.txt`（都在 gitignore 的 `build/` 下）。

### 10.3 文件校验（本次生成物）

| 文件 | 字节 | SHA-256 |
|---|---:|---|
| `t10m_tet.cgns` | 200,201,128 | `C4599323D578AB4C9CE06B549AA8EAECD7524C3F8D666633AF0E3042F1E8944B` |
| `t10m_tet.mvpack` | 425,976,384 | `D6AC2913E309CB02A5D59C83720913ECD3375F2A75BD2E0B8853573874BC8F5D` |

---

## 11. 失败、降级与限制

- **没有降级**：n=118 在 15 分钟内完成，未 OOM，未被杀进程；不需要 n=80。
- 脚本在开发中修过两个 Windows PowerShell 5.1 兼容问题：
  1. 生成命令最初漏了输出路径参数，Python argparse 报 `the following arguments are required: out`，补上 `$cgnsPath` 后通过；
  2. `Start-Process -PassThru` 不加 `-Wait` 时，5.1 的 `ExitCode` 为 `$null`；CLI 步骤改为 `-Wait`，轮询步骤改为以日志标记判定。
- **`--verify` 对 CGNS 入口无效**（`tools/preprocess/main.cpp` 的 CGNS 分支未执行校验），
  所以本次没有 `[verify] OK` 行；改用 `dump_pack` + 查看器加载 + 截图做完整性证据。
- `tools/mem_probe.ps1` 内部写死 `D:\HanaAgent_project\VBO`；本文按 P5 原文用它取值，
  但一键脚本不依赖它。
- 帧时间包含同步读回，且是单次 60 帧采样；重复运行有 5~12% 波动，不能当作硬实时指标。
- 几何是规则立方体域的 Kuhn 分解；真实工业非结构网格（贴体、边界层、各向异性、更多
  边界面）会改变顶点/边界面数量和 LOD 行为，结论不能直接外推。
- `__volume` 全局范围 0.1667..19.5 的异常值已定位：CGNS 1 基连接把最后一个节点
  （npt）误判越界成 0，只有 6 个单元格受影响；P4 已修复（`cgns_node_index()`），
  修复后 n=8 复测 min=max=1/6。本文的 10M 包生成于修复前，未重生成（帧时间/内存不受影响）。
- 1 亿非结构未实测；容量估算见 §9，禁止把 9.86M 说成 1 亿，也禁止把 307 万说成千万级。
