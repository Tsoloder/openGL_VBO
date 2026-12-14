@echo off
rem ============================================================
rem  CFD Mesh Viewer - quick launch
rem
rem  double click        : open default build\t10m.mvpack (colormap)
rem  drop a .mvpack here : open that pack
rem  run.cmd <pack> ...  : open <pack> with extra flags
rem ============================================================
setlocal

set "ROOT=%~dp0"
set "QT_BIN=D:\Application\Qt\Qt5.12.2\5.12.2\msvc2017_64\bin"
set "EXE=%ROOT%build\Release\cfdviewer.exe"

if not exist "%EXE%" (
    echo [ERROR] cfdviewer.exe not found: %EXE%
    echo         build first: cmake --build build --config Release
    pause
    exit /b 1
)

if not exist "%QT_BIN%" (
    echo [WARN] Qt runtime dir missing: %QT_BIN%
)
set "PATH=%QT_BIN%;%PATH%"

set "PACK=%~1"
if "%PACK%"=="" set "PACK=%ROOT%build\t10m.mvpack"

if not exist "%PACK%" (
    echo [ERROR] pack not found: %PACK%
    pause
    exit /b 1
)

rem default to colormap when no extra flag is given
set "EXTRA=%2"
if "%EXTRA%"=="" set "EXTRA=--colormap"

echo packing : %PACK%
echo flags   : %EXTRA% %3 %4 %5
start "" "%EXE%" "%PACK%" %EXTRA% %3 %4 %5

endlocal