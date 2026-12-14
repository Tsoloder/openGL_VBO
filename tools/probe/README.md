# meshview_probe —— 国产平台图形能力探针

在写第一行渲染代码之前，用一天时间把四件事测死：

1. MTT 驱动真实的 GL 版本与 profile（core / compat 分别报）
2. 本项目依赖的每一项 GL 能力在本驱动上到底有没有
3. 共享上下文 + 异步上传这条路通不通（决定 Streamer 架构）
4. 5.88 ms 内能提交多少三角形、多少个 draw call（决定 LOD 压缩比）

## 为什么零依赖

只用 `libX11 + libGL`，不用 glbinding / glad / GLFW。理由很实际：探针的任务是排除不确定性，如果它本身依赖一堆需要编译的第三方库，那就变成了"探针跑不起来"的新问题。GL 函数指针全部用 `glXGetProcAddressARB` 自己取。

同理，它不依赖 Qt。所以 Qt 还没在麒麟上编过的时候，这个探针就能跑。

## 依赖

```bash
# 银河麒麟 / 统信 / Ubuntu 通用
sudo apt install build-essential cmake libx11-dev libgl1-mesa-dev libxrandr-dev
```

`libxrandr-dev` 是可选的，缺了只是不上报刷新率。

## 构建

```bash
cd tools/probe
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

产物：`build/meshview_probe`

## 运行

```bash
# 桌面会话里，按你的显示器分辨率跑
./build/meshview_probe --res 2560x1440 --json caps.json

# 对照组：强制兼容 profile，看它报的版本和 core 是否一致
./build/meshview_probe --compat --json caps_compat.json

# 只探测能力，不跑吞吐基准（几秒钟出结果）
./build/meshview_probe --no-bench
```

注意分辨率参数要和实际显示器一致，因为填充率随像素数线性变化。170Hz 的机器大概跑 2560×1440 或 1920×1080。

没有图形会话的服务器上会失败在 `XOpenDisplay`。那种场景需要 EGL 离屏路径，本版没做。

## 输出怎么读

### 第一组：版本

```
vendor   : ...
renderer : MTT ...
version  : 4.1 MTT ...   (core)
glsl     : 4.10
core 上下文: 4.1 ...
```

**关键看 `core 上下文` 那一行。** 国产驱动常见现象是兼容 profile 报 4.1、core profile 掉到 3.3 甚至 3.1。我们的代码按 3.3 Core 写，起作用的是 core 那个数字。

### 第二组：能力矩阵

```
VAO 1 | FBO 1 | TBO 1 | instanced 1 | divisor 1 | sampler 1
multidrawBV 0 | PBO 1 | fenceSync 1 | persistentMap 0 | geomShader 0
```

通过线：

| 能力 | 要求 | 不达标意味着 |
|---|---|---|
| VAO / FBO | 必须 1 | 整个分块渲染方案不成立 |
| TBO | 必须 1 | 场数据存不进显存，云图要换方案 |
| divisor | 必须 1 | 线宽 quad 展开不能用，退回 `GL_LINES` |
| multidrawBV | 可选 | 用逐块 draw，draw call 增多 |
| fenceSync | 建议 1 | 异步上传退化为分帧上传 |
| persistentMap | 预期 0 | GL 4.4 才有，MTT 是 4.1，本来就不该有 |

### 第三组：共享上下文

```
共享上下文: 可用 (verified write-in-ctx2/read-in-ctx1)
```

这一行是整个 Streamer 架构的地基。探针的做法是在 ctx2 里写一个 VBO，回到 ctx1 读回并逐字节比对，所以 `可用` 是真的可用，不是"接口存在"。

如果报 `不可用`，方案 B 是主线程分帧上传（每帧 1.5 MB），170Hz 的加载速度会明显变慢，需要重新评估块大小。

### 第四组：显示模式

```
当前模式 : 2560x1440 @ 170.0 Hz
```

直接回答"170Hz 能不能锁"。如果这里只有 60 或 120，那 170Hz 的前提在驱动这一层就不成立，得先解决显示模式。

`caps.json` 里的 `modes` 数组列出了驱动支持的全部模式，可以看 1440p 下最高能到多少。

### 第五组：吞吐基准

```
[bench] 2560x1440  rep=64  tris/frame=2097152  ms/frame=4.921  tris/s=426000000
[bench] 5.88 ms 预算内可提交约 209.7 万三角形
[bench] 单次 draw call 提交成本 ≈ 8.30 us
170Hz 可提交三角形: 209.7 万（目标 200 万）: 达标
```

三个数字各有用途：

- `tris_at_budget` 直接对上文档里"交互态 ≤200 万三角形"的假设。低于 200 万就说明 LOD 压缩比要再提高，或者动态分辨率下探到 0.5×。
- `drawcall_us` 对上"draw call ≤120"的假设。8 µs × 120 = 0.96 ms，还在预算内；如果超过 15 µs，draw call 预算要砍到 60 以内。
- `tri_per_sec` 是原始吞吐，用来替换文档 A2 里"GTX 1050~1650 量级"这个猜的假设。

## 常见失败

| 现象 | 原因 | 处理 |
|---|---|---|
| `无法创建 GLX 上下文` | DISPLAY 没设 / 驱动没装 / 没权限 | 先跑 `glxinfo -B`，确认能出 renderer 字符串 |
| 版本报 2.1 | 老 `glXCreateNewContext` 兜底生效，`glXCreateContextAttribsARB` 没取到 | 说明驱动不支持 3.3 core，直接判定不达标 |
| bench 段 shader 编译失败 | 驱动 GLSL 编译器严格 | 把 `--no-bench` 先跑完，把日志发我，改 shader 版本号 |
| 共享上下文 mismatch | 驱动共享实现有 bug | 记下来，切分帧上传方案 |
| 段错误 | 某个函数指针为空仍被调用 | 用 `--no-bench` 定位是哪一段 |

## arm64 说明

源码无架构假设，麒麟 aarch64 上直接原生编译：

```bash
cmake -B build-arm64 -DCMAKE_BUILD_TYPE=Release && cmake --build build-arm64 -j
```

不需要交叉编译。如果目标机只有 x86 那份 Qt，探针照样能跑，因为它不依赖 Qt。

## 跑完做什么

把 `caps.json` 发我。里面的 `verdict` 两项直接决定设计文档里哪些参数作废：

- `supports_3_3_core` 为 false：整个基线要退到 3.1，代价是多一堆兼容分支
- `meets_2m_tris_170hz` 为 false：交互态的三角形预算要下调，"三档质量环"的阈值全部重算

这两项之外，`shared_context` 决定 Streamer 走哪条路，`refresh_hz` 决定 170Hz 这个目标本身成不成立。