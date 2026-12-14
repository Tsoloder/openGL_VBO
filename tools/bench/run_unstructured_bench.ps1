<#
.SYNOPSIS
    非结构四面体网格基准：生成 CGNS -> 打包 mvpack -> 内存采样 -> 帧时间，输出 Markdown 表行或 CSV。

.DESCRIPTION
    串联 P5 的四步实测，所有路径都相对本脚本/仓库根解析，不写死盘符：
      1. tools/make_cgns_tet_big.py 生成 TETRA_4 + TRI_3 边界面 CGNS（单元数 = N^3 * 6）
      2. build/Release/preprocess.exe --cgns ... --out ... --verify
      3. 启动 cfdviewer 加载 mvpack，等 [cfdviewer] loaded 后采样 WorkingSet/Peak/Private
      4. cfdviewer --bench=N 跑远景/近景帧时间

    内存采样逻辑与 tools/mem_probe.ps1 一致（采集同样的 WorkingSet / Peak / Private 三个值），
    但可执行文件与输出目录都由参数解析，便于换机器复现。脚本不修改任何源码或包。

.PARAMETER N
    每方向六面体格数，默认 118（9,858,192 个四面体）。降到 80 得 3,072,000 个。

.PARAMETER WorkDir
    生成物与日志目录，相对路径按仓库根解析，默认 build\bench（已被 .gitignore 忽略）。

.PARAMETER WaitSec
    进程启动后到采样内存的等待秒数，默认 25（与 mem_probe.ps1 相同）。加载更慢时会
    等 [cfdviewer] loaded 出来后再采样，不会在加载中途量。

.PARAMETER BenchFrames
    --bench 的帧数，默认 60（远景 60 帧 + 近景 60 帧）。

.PARAMETER Format
    markdown（默认）或 csv。

.PARAMETER OutFile
    可选；把表头/表行追加到该文件。省略时打印到控制台。

.PARAMETER SkipGen
    复用已有 CGNS，不重新生成。

.PARAMETER SkipPack
    复用已有 mvpack，不重新打包（仍会 dump_pack 取统计）。

.PARAMETER Shots
    额外跑一次 --shot，生成 12 张验收图，并检查 04/09/10 存在且非空。

.PARAMETER MinFreeGB
    生成前要求的最小磁盘余量，默认 8 GB。

.EXAMPLE
    powershell -NoProfile -File tools\bench\run_unstructured_bench.ps1

.EXAMPLE
    powershell -NoProfile -File tools\bench\run_unstructured_bench.ps1 -N 80 -WorkDir build\bench_n80 -Format csv -OutFile build\bench_n80\results.csv
#>
[CmdletBinding()]
param(
    [int]$N = 118,
    [string]$WorkDir = 'build\bench',
    [int]$WaitSec = 25,
    [int]$BenchFrames = 60,
    [ValidateSet('markdown', 'csv')]
    [string]$Format = 'markdown',
    [string]$OutFile = '',
    [switch]$SkipGen,
    [switch]$SkipPack,
    [switch]$Shots,
    [double]$MinFreeGB = 8
)

$ErrorActionPreference = 'Stop'

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path

function Resolve-RepoPath([string]$Path) {
    if ([System.IO.Path]::IsPathRooted($Path)) {
        return [System.IO.Path]::GetFullPath($Path)
    }
    return [System.IO.Path]::GetFullPath((Join-Path $RepoRoot $Path))
}

function Format-Invariant([string]$Fmt, [object[]]$Values) {
    return [string]::Format([System.Globalization.CultureInfo]::InvariantCulture, $Fmt, $Values)
}

function Get-LogTail([string]$Path, [int]$Lines = 20) {
    if (-not (Test-Path $Path)) { return '' }
    return ((Get-Content -Path $Path -Tail $Lines -ErrorAction SilentlyContinue) -join "`n")
}

function Invoke-Tool {
    param(
        [string]$Exe,
        [string]$Arguments,
        [string]$Name
    )
    $out = Join-Path $WorkDir "$Name.out.log"
    $err = Join-Path $WorkDir "$Name.err.log"
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    # Windows PowerShell 5.1 只有带 -Wait 时 ExitCode 才可靠；CLI 步骤一次性等完即可。
    $p = Start-Process -FilePath $Exe -ArgumentList $Arguments -WorkingDirectory $RepoRoot `
        -Wait -PassThru -RedirectStandardOutput $out -RedirectStandardError $err
    $sw.Stop()
    if ($p.ExitCode -ne 0) {
        throw "$Name 失败（exit=$($p.ExitCode)）：`n$(Get-LogTail $err)"
    }
    return [pscustomobject]@{
        Seconds = $sw.Elapsed.TotalSeconds
        Out     = $out
        Err     = $err
    }
}

function Test-LogPattern([string]$Path, [string]$Pattern) {
    if (-not (Test-Path $Path)) { return $false }
    return [bool](Select-String -Path $Path -Pattern $Pattern -Quiet -ErrorAction SilentlyContinue)
}

function Measure-ViewerMemory {
    param(
        [string]$Exe,
        [string]$Pack,
        [int]$WaitSec,
        [string]$Name
    )
    $out = Join-Path $WorkDir "$Name.mem.out.log"
    $err = Join-Path $WorkDir "$Name.mem.err.log"
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p = Start-Process -FilePath $Exe -ArgumentList ('"{0}"' -f $Pack) -WorkingDirectory $RepoRoot `
        -PassThru -RedirectStandardOutput $out -RedirectStandardError $err

    $loaded = $false
    $loadSec = $null
    $deadline = $WaitSec + 180
    while (-not $p.HasExited -and $sw.Elapsed.TotalSeconds -lt $deadline) {
        Start-Sleep -Milliseconds 200
        if (-not $loaded -and (Test-LogPattern $err '\[cfdviewer\] loaded')) {
            $loaded = $true
            $loadSec = $sw.Elapsed.TotalSeconds
        }
        if ($loaded -and $sw.Elapsed.TotalSeconds -ge $WaitSec) { break }
    }

    if ($p.HasExited) {
        throw "cfdviewer 在采样前退出：`n$(Get-LogTail $err)"
    }
    if (-not $loaded) {
        throw "等待 ${deadline}s 仍未看到 [cfdviewer] loaded，无法确认加载完成：`n$(Get-LogTail $err)"
    }

    $p.Refresh()
    $ws = [math]::Round($p.WorkingSet64 / 1MB, 1)
    $peak = [math]::Round($p.PeakWorkingSet64 / 1MB, 1)
    $priv = [math]::Round($p.PrivateMemorySize64 / 1MB, 1)
    try { Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue } catch { }
    $p.WaitForExit()

    return [pscustomobject]@{
        WorkingSetMB = $ws
        PeakMB       = $peak
        PrivateMB    = $priv
        LoadSeconds  = $loadSec
        Out          = $out
        Err          = $err
    }
}

function Invoke-Bench {
    param(
        [string]$Exe,
        [string]$Pack,
        [int]$Frames,
        [string]$Name
    )
    $out = Join-Path $WorkDir "$Name.bench.out.log"
    $err = Join-Path $WorkDir "$Name.bench.err.log"
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $p = Start-Process -FilePath $Exe -ArgumentList ('"{0}" --bench={1}' -f $Pack, $Frames) `
        -WorkingDirectory $RepoRoot -PassThru -RedirectStandardOutput $out -RedirectStandardError $err

    $loaded = $false
    $loadSec = $null
    $deadline = 600
    while (-not $p.HasExited -and $sw.Elapsed.TotalSeconds -lt $deadline) {
        Start-Sleep -Milliseconds 100
        if (-not $loaded -and (Test-LogPattern $err '\[cfdviewer\] loaded')) {
            $loaded = $true
            $loadSec = $sw.Elapsed.TotalSeconds
        }
    }
    if (-not $p.HasExited) {
        try { Stop-Process -Id $p.Id -Force -ErrorAction SilentlyContinue } catch { }
        throw "cfdviewer --bench 超过 ${deadline}s 未结束，已终止（$err）"
    }
    $p.WaitForExit()
    $sw.Stop()

    # 5.1 的 -PassThru 进程退出后 ExitCode 不可靠，以日志里的 [bench] far/near 为准。
    $text = if (Test-Path $err) { Get-Content -Path $err -Raw } else { '' }
    $farMs = $null; $farFps = $null; $nearMs = $null; $nearFps = $null
    $m = [regex]::Match($text, '\[bench\] far\s+avg ([\d.]+) ms/frame \(([\d.]+) fps\)')
    if ($m.Success) {
        $farMs = [double]::Parse($m.Groups[1].Value, [System.Globalization.CultureInfo]::InvariantCulture)
        $farFps = [double]::Parse($m.Groups[2].Value, [System.Globalization.CultureInfo]::InvariantCulture)
    }
    $m = [regex]::Match($text, '\[bench\] near\s+avg ([\d.]+) ms/frame \(([\d.]+) fps\)')
    if ($m.Success) {
        $nearMs = [double]::Parse($m.Groups[1].Value, [System.Globalization.CultureInfo]::InvariantCulture)
        $nearFps = [double]::Parse($m.Groups[2].Value, [System.Globalization.CultureInfo]::InvariantCulture)
    }
    if ($null -eq $farMs -or $null -eq $nearMs) {
        throw "未能从日志解析 [bench] far/near：$err"
    }

    return [pscustomobject]@{
        FarMs       = $farMs
        FarFps      = $farFps
        NearMs      = $nearMs
        NearFps     = $nearFps
        LoadSeconds = $loadSec
        WallSeconds = $sw.Elapsed.TotalSeconds
        Out         = $out
        Err         = $err
    }
}

# ---- 参数与路径 ----
if ($N -lt 1) { throw "-N 必须 >= 1" }
$WorkDir = Resolve-RepoPath $WorkDir
New-Item -ItemType Directory -Force -Path $WorkDir | Out-Null
$WorkDir = (Resolve-Path $WorkDir).Path

$baseTag = if ($N -eq 118) { 't10m_tet' } else { "t${N}_tet" }
$cgnsPath = Join-Path $WorkDir "$baseTag.cgns"
$packPath = Join-Path $WorkDir "$baseTag.mvpack"
$genScript = Join-Path $RepoRoot 'tools\make_cgns_tet_big.py'
$preprocess = Join-Path $RepoRoot 'build\Release\preprocess.exe'
$dumpExe = Join-Path $RepoRoot 'build\Release\dump_pack.exe'
$viewer = Join-Path $RepoRoot 'build\Release\cfdviewer.exe'

foreach ($p in @($genScript, $preprocess, $dumpExe, $viewer)) {
    if (-not (Test-Path $p)) { throw "缺少可执行文件/脚本：$p（先构建 Release）" }
}
$python = Get-Command python -ErrorAction SilentlyContinue
if (-not $python) { throw "PATH 中找不到 python" }

# 磁盘余量：按工作目录所在盘检查
$driveRoot = [System.IO.Path]::GetPathRoot($WorkDir)
$driveName = $driveRoot.Substring(0, 1)
$freeGB = [math]::Round((Get-PSDrive -Name $driveName).Free / 1GB, 1)
if ($freeGB -lt $MinFreeGB) {
    throw "磁盘余量不足：$driveRoot 仅 $freeGB GB，要求至少 $MinFreeGB GB"
}

Write-Host "仓库: $RepoRoot"
Write-Host "工作目录: $WorkDir"
Write-Host "N=$N  预计单元=$([int64]$N * $N * $N * 6)  磁盘余量=$freeGB GB"

$genSec = 0.0
$packSec = 0.0
$shotSec = 0.0

# ---- 1. 生成 CGNS ----
if (-not $SkipGen) {
    Write-Host "[1/4] 生成 CGNS ..."
    $r = Invoke-Tool -Exe $python.Source `
        -Arguments ('"{0}" "{1}" --n {2} --layer 8' -f $genScript, $cgnsPath, $N) `
        -Name "$baseTag.gen"
    $genSec = $r.Seconds
    Write-Host ("      完成 {0:N1}s -> {1}" -f $genSec, $cgnsPath)
} else {
    if (-not (Test-Path $cgnsPath)) { throw "-SkipGen 但文件不存在：$cgnsPath" }
    Write-Host "[1/4] 跳过生成，复用 $cgnsPath"
}

# ---- 2. 打包 ----
if (-not $SkipPack) {
    Write-Host "[2/4] 打包 mvpack ..."
    # 按 P5 原文带 --verify；注意 CGNS 分支当前不会执行 verify（见 docs/Benchmark.md §3）。
    $r = Invoke-Tool -Exe $preprocess `
        -Arguments ('--cgns "{0}" --out "{1}" --verify' -f $cgnsPath, $packPath) `
        -Name "$baseTag.pack"
    $packSec = $r.Seconds
    Write-Host ("      完成 {0:N1}s -> {1}" -f $packSec, $packPath)
} else {
    if (-not (Test-Path $packPath)) { throw "-SkipPack 但文件不存在：$packPath" }
    Write-Host "[2/4] 跳过打包，复用 $packPath"
}

# ---- dump_pack 统计 ----
$dump = Invoke-Tool -Exe $dumpExe -Arguments ('"{0}"' -f $packPath) `
    -Name "$baseTag.dump"
$headerLines = Get-Content -Path $dump.Out -TotalCount 3
$headerText = $headerLines -join "`n"
$m1 = [regex]::Match($headerText, 'cells=(\d+) nodes=(\d+) faces=(\d+)')
$m2 = [regex]::Match($headerText, 'blocks\(records\)=(\d+) max_block_id=(\d+) fields=(\d+) entities=(\d+)')
if (-not $m1.Success -or -not $m2.Success) {
    throw "无法解析 dump_pack 头部：$($dump.Out)"
}
$cells = [int64]$m1.Groups[1].Value
$nodes = [int64]$m1.Groups[2].Value
$bndFaces = [int64]$m1.Groups[3].Value
$records = [int64]$m2.Groups[1].Value
$blocks = [int64]$m2.Groups[2].Value
$fields = [int64]$m2.Groups[3].Value
$entities = [int64]$m2.Groups[4].Value

$expected = [int64]$N * $N * $N * 6
if ($cells -ne $expected) {
    Write-Warning "dump_pack 单元数 $cells 与 N^3*6=$expected 不一致"
}

$cgnsMB = [math]::Round((Get-Item $cgnsPath).Length / 1MB, 1)
$packMB = [math]::Round((Get-Item $packPath).Length / 1MB, 1)

# ---- 3. 内存 ----
Write-Host "[3/4] 采样内存（等待 ${WaitSec}s）..."
$mem = Measure-ViewerMemory -Exe $viewer -Pack $packPath -WaitSec $WaitSec -Name $baseTag
Write-Host ("      WS={0} MB  Peak={1} MB  Private={2} MB  加载={3:N2}s" -f `
    $mem.WorkingSetMB, $mem.PeakMB, $mem.PrivateMB, $mem.LoadSeconds)

# ---- 4. 帧时间 ----
Write-Host "[4/4] 帧时间（--bench=$BenchFrames）..."
$bench = Invoke-Bench -Exe $viewer -Pack $packPath -Frames $BenchFrames -Name $baseTag
Write-Host ("      far={0:N2} ms ({1:N1} fps)  near={2:N2} ms ({3:N1} fps)" -f `
    $bench.FarMs, $bench.FarFps, $bench.NearMs, $bench.NearFps)

# ---- 可选截图 ----
if ($Shots) {
    $shotDir = Join-Path $WorkDir 'shots'
    Write-Host "附加：截图 -> $shotDir"
    $r = Invoke-Tool -Exe $viewer -Arguments ('"{0}" --shot="{1}"' -f $packPath, $shotDir) `
        -Name "$baseTag.shot"
    $shotSec = $r.Seconds
    foreach ($name in @('04_faces_lit.png', '09_solid_wire.png', '10_colormap.png')) {
        $img = Join-Path $shotDir $name
        if (-not (Test-Path $img) -or (Get-Item $img).Length -le 0) {
            throw "截图缺失或为空：$img"
        }
    }
}

# ---- 输出 ----
$timestamp = Get-Date -Format 'yyyy-MM-dd HH:mm:ss'
$loadSec = if ($null -ne $bench.LoadSeconds) { $bench.LoadSeconds } else { $mem.LoadSeconds }

$values = [ordered]@{
    timestamp   = $timestamp
    N           = $N
    cells       = $cells
    nodes       = $nodes
    bnd_faces   = $bndFaces
    cgns_mb     = $cgnsMB
    pack_mb     = $packMB
    gen_s       = [math]::Round($genSec, 1)
    pack_s      = [math]::Round($packSec, 1)
    load_s      = [math]::Round([double]$loadSec, 2)
    far_ms      = [math]::Round($bench.FarMs, 2)
    far_fps     = [math]::Round($bench.FarFps, 1)
    near_ms     = [math]::Round($bench.NearMs, 2)
    near_fps    = [math]::Round($bench.NearFps, 1)
    ws_mb       = $mem.WorkingSetMB
    peak_mb     = $mem.PeakMB
    private_mb  = $mem.PrivateMB
    fields      = $fields
    blocks      = $blocks
    records     = $records
    entities    = $entities
}

$headers = @(
    'timestamp', 'N', 'cells', 'nodes', 'bnd_faces', 'cgns_mb', 'pack_mb',
    'gen_s', 'pack_s', 'load_s', 'far_ms', 'far_fps', 'near_ms', 'near_fps',
    'ws_mb', 'peak_mb', 'private_mb', 'fields', 'blocks', 'records', 'entities'
)

if ($Format -eq 'csv') {
    if ($Shots) {
        $headers += 'shot_s'
        $values['shot_s'] = [math]::Round($shotSec, 1)
    }
    $headerLine = $headers -join ','
    $rowLine = ($headers | ForEach-Object {
        $v = $values[$_]
        if ($v -is [double]) { Format-Invariant '{0:F2}' @($v) }
        elseif ($v -is [int] -or $v -is [int64]) { [string]$v }
        else { [string]$v }
    }) -join ','
} else {
    $mdHeaders = @(
        '时间', 'N', '单元', '节点', '边界面', 'CGNS MB', 'mvpack MB',
        '生成 s', '打包 s', '导入 s', 'far ms', 'far fps', 'near ms', 'near fps',
        'WS MB', 'Peak MB', 'Private MB', '场', '块', '记录', '实体'
    )
    $headerLine = '| ' + ($mdHeaders -join ' | ') + ' |'
    $sepLine = '|' + (($mdHeaders | ForEach-Object { '---' }) -join '|') + '|'
    $rowLine = '| {0} | {1} | {2:N0} | {3:N0} | {4:N0} | {5:N1} | {6:N1} | {7:N1} | {8:N1} | {9:N2} | {10:N2} | {11:N1} | {12:N2} | {13:N1} | {14:N1} | {15:N1} | {16:N1} | {17} | {18:N0} | {19:N0} | {20:N0} |' -f `
        $values.timestamp, $values.N, $values.cells, $values.nodes, $values.bnd_faces,
        $values.cgns_mb, $values.pack_mb, $values.gen_s, $values.pack_s, $values.load_s,
        $values.far_ms, $values.far_fps, $values.near_ms, $values.near_fps,
        $values.ws_mb, $values.peak_mb, $values.private_mb,
        $values.fields, $values.blocks, $values.records, $values.entities
}

if ($OutFile) {
    $OutFile = Resolve-RepoPath $OutFile
    $parent = Split-Path -Parent $OutFile
    if ($parent -and -not (Test-Path $parent)) {
        New-Item -ItemType Directory -Force -Path $parent | Out-Null
    }
    $isNew = -not (Test-Path $OutFile) -or (Get-Item $OutFile).Length -eq 0
    if ($isNew) {
        Add-Content -Path $OutFile -Value $headerLine -Encoding UTF8
        if ($Format -eq 'markdown') { Add-Content -Path $OutFile -Value $sepLine -Encoding UTF8 }
    }
    Add-Content -Path $OutFile -Value $rowLine -Encoding UTF8
    Write-Host "已追加：$OutFile"
} else {
    Write-Host ''
    Write-Host $headerLine
    if ($Format -eq 'markdown') { Write-Host $sepLine }
    Write-Host $rowLine
}

Write-Host ''
Write-Host "日志：$WorkDir"
Write-Host ("      生成 {0:N1}s | 打包 {1:N1}s | 导入 {2:N2}s | far {3:N2} ms | near {4:N2} ms" -f `
    $genSec, $packSec, [double]$loadSec, $bench.FarMs, $bench.NearMs)

