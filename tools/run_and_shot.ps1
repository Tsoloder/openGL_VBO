param(
    [string]$Pack = "D:\HanaAgent_project\VBO\build\t160.mvpack",
    [string]$Out = "D:\HanaAgent_project\VBO\build\shot.png",
    [int]$WaitSec = 8,
    [string]$Extra = ""
)
$ErrorActionPreference = "Stop"
$env:PATH = "D:\Application\Qt\Qt5.12.2\5.12.2\msvc2017_64\bin;$env:PATH"
$exe = "D:\HanaAgent_project\VBO\build\Release\cfdviewer.exe"
$errFile = "D:\HanaAgent_project\VBO\build\run_err_$([guid]::NewGuid().ToString('N').Substring(0,6)).txt"
$argList = @($Pack)
if ($Extra -ne "") { $argList += $Extra }
$p = Start-Process -FilePath $exe -ArgumentList $argList -PassThru -RedirectStandardError $errFile
Start-Sleep -Seconds $WaitSec

Add-Type -AssemblyName System.Drawing
$sig = @"
using System;
using System.Runtime.InteropServices;
public class W32 {
    [DllImport("user32.dll")] public static extern bool PrintWindow(IntPtr hwnd, IntPtr hdc, uint flags);
    [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr hwnd, out RECT r);
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr hwnd);
    [StructLayout(LayoutKind.Sequential)] public struct RECT { public int Left, Top, Right, Bottom; }
}
"@
Add-Type -TypeDefinition $sig

$p.Refresh()
$h = $p.MainWindowHandle
Write-Output "PID=$($p.Id) HWND=$h"
if ($h -eq [IntPtr]::Zero) {
    Write-Output "NO_WINDOW (可能启动失败或窗口未就绪)"
    if (Test-Path $errFile) { Get-Content $errFile | Select-Object -Last 40 }
    exit 1
}
[void][W32]::SetForegroundWindow($h)
Start-Sleep -Milliseconds 600
$r = New-Object W32+RECT
[void][W32]::GetWindowRect($h, [ref]$r)
$w = $r.Right - $r.Left; $ht = $r.Bottom - $r.Top
Write-Output "SIZE=${w}x${ht}"
$bmp = New-Object System.Drawing.Bitmap($w, $ht)
$g = [System.Drawing.Graphics]::FromImage($bmp)
$hdc = $g.GetHdc()
$ok = [W32]::PrintWindow($h, $hdc, 2)
$g.ReleaseHdc($hdc)
$g.Dispose()
$bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png)
$bmp.Dispose()
Write-Output "PRINTWINDOW=$ok SAVED=$Out"
if (Test-Path $errFile) { Get-Content $errFile | Select-Object -Last 40 }