@echo off
rem ============================================================
rem  1 亿图元压力测试：1677 万单元，全部单元面展开 = 1.01 亿三角形
rem
rem  双击运行即可。带 --interior 直接展开内部面。
rem  想看外形就把 --interior 去掉；想手动控制就在实体树里勾 interior 节点。
rem ============================================================
setlocal

set "ROOT=%~dp0"
set "QT_BIN=D:\Application\Qt\Qt5.12.2\5.12.2\msvc2017_64\bin"
set "EXE=%ROOT%build\Release\cfdviewer.exe"
set "PACK=%ROOT%build\int_256_v9.mvpack"

if not exist "%QT_BIN%" (
    echo [ERROR] Qt runtime not found: %QT_BIN%
    pause
    exit /b 1
)
if not exist "%EXE%" (
    echo [ERROR] cfdviewer.exe not found: %EXE%
    echo         build first: cmake --build build --config Release
    pause
    exit /b 1
)
if not exist "%PACK%" (
    echo [ERROR] pack not found: %PACK%
    echo         generate: build\Release\preprocess.exe --nx 256 --ny 256 --nz 256 --interior --out build\int_256.mvpack
    pause
    exit /b 1
)

set "PATH=%QT_BIN%;%PATH%"

echo pack : %PACK%
echo note : 1677 万单元 / 1.01 亿三角形，u16 索引 + 内部面三级 LOD，加载约 8 秒
start "" "%EXE%" "%PACK%" --interior %*

endlocal



