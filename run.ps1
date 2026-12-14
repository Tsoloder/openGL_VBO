<#
.SYNOPSIS
    CFD 网格查看器 快捷启动（带参数）

.EXAMPLE
    .\run.ps1                      # 默认 t10m + 云图
    .\run.ps1 hybrid -Wire         # 混合算例，线框模式
    .\run.ps1 t100m                # 1 亿单元
    .\run.ps1 tet -PickTest        # 纯四面体，跑拾取验收
    .\run.ps1 t10m -Bench 20       # 量帧时间
    .\run.ps1 t10m -Hide surface   # 隐藏所有网格面

.NOTES
    包名可写简写（t10m / t100m / hybrid / tet），也可以直接给完整路径。
    参数与 cfdviewer.exe 一致，见文件末尾。
#>
param(
    [string]$Pack = "t10m",
    [switch]$Colormap,
    [switch]$Wire,
    [switch]$Slice,
    [switch]$PickTest,
    [int]$Bench = 0,
    [string]$Hide = ""
)

$ErrorActionPreference = "Stop"
$Root   = Split-Path -Parent $MyInvocation.MyCommand.Path
$QtBin  = "D:\Application\Qt\Qt5.12.2\5.12.2\msvc2017_64\bin"
$Exe    = Join-Path $Root "build\Release\cfdviewer.exe"

if (-not (Test-Path $Exe)) {
    Write-Host "[错误] 找不到 $Exe，先编译：cmake --build build --config Release" -ForegroundColor Red
    exit 1
}

# 包名解析：既有 build\<name>.mvpack 就用它，否则当成路径
$PackPath = $Pack
if (-not (Test-Path $PackPath)) {
    $candidate = Join-Path $Root ("build\" + $Pack + ".mvpack")
    if (Test-Path $candidate) {
        $PackPath = $candidate
    } else {
        Write-Host "[错误] 找不到包：$Pack，也不是 build\$Pack.mvpack" -ForegroundColor Red
        Write-Host "        现有包：" -ForegroundColor Yellow
        Get-ChildItem (Join-Path $Root "build\*.mvpack") -ErrorAction SilentlyContinue |
            ForEach-Object { Write-Host ("          " + $_.BaseName + "   " + [math]::Round($_.Length/1MB,1) + " MB") }
        exit 1
    }
}

$env:PATH = "$QtBin;$env:PATH"

$argList = @($PackPath)
if ($Colormap) { $argList += "--colormap" }
if ($Wire)     { $argList += "--wire" }
if ($Slice)    { $argList += "--slice" }
if ($PickTest) { $argList += "--picktest" }
if ($Bench -gt 0) { $argList += ("--bench=" + $Bench) }
if ($Hide -ne "") { $argList += ("--hide=" + $Hide) }
if ($argList.Count -eq 1) { $argList += "--colormap" }   # 什么都没给就开云图

Write-Host ("启动 " + (Split-Path -Leaf $PackPath) + "  " + ($argList[1..($argList.Count-1)] -join " ")) -ForegroundColor Cyan
Start-Process -FilePath $Exe -ArgumentList $argList

# 可选参数速查（传给 cfdviewer.exe）：
#   --colormap        云图配色
#   --wire            线框模式
#   --slice           开切片（自动剖开外壳）
#   --hide=<name>     隐藏某类实体（surface / edges / nodes / Block 0001）
#   --picktest        拾取验收：五种组合各打五个点
#   --bench=<N>       渲 N 帧量时间
#   --shot=<dir>      出一组对照图