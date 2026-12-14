@echo off
rem ============================================================
rem  CFD 网格查看器 - 启动脚本
rem
rem  双击           ：打开空窗口，之后用菜单「打开」或直接拖文件进窗口
rem  拖文件到本脚本 ：用该文件启动（.mvpack / .cgns / .foam 都行）
rem  命令行带参数   ：原样透传，例如  启动查看器.cmd D:\xx\a.cgns
rem
rem  注：Qt 运行库已经部署在 build\Release 下，脚本本身不改 PATH，
rem      只负责找到 exe 并把参数传过去。
rem ============================================================
setlocal

set "ROOT=%~dp0"
set "EXE=%ROOT%build\Release\cfdviewer.exe"

if not exist "%EXE%" (
    echo [错误] 找不到程序: %EXE%
    echo        先编译: cmake --build build --config Release
    pause
    exit /b 1
)

if "%~1"=="" (
    start "" "%EXE%"
) else (
    start "" "%EXE%" %*
)

endlocal
