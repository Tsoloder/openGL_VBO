param(
    [string]$Pack = "D:\HanaAgent_project\VBO\build\t160.mvpack",
    [int]$WaitSec = 12
)
$ErrorActionPreference = "Stop"
$env:PATH = "D:\Application\Qt\Qt5.12.2\5.12.2\msvc2017_64\bin;$env:PATH"
$exe = "D:\HanaAgent_project\VBO\build\Release\cfdviewer.exe"
$errFile = "D:\HanaAgent_project\VBO\build\mem_err_$([guid]::NewGuid().ToString('N').Substring(0,6)).txt"

$p = Start-Process -FilePath $exe -ArgumentList $Pack -PassThru -RedirectStandardError $errFile
Start-Sleep -Seconds $WaitSec
$p.Refresh()
if ($p.HasExited) {
    Write-Output "PROCESS_EXITED"
    if (Test-Path $errFile) { Get-Content $errFile | Select-Object -Last 20 }
    exit 1
}
$ws  = [math]::Round($p.WorkingSet64 / 1MB, 1)
$peak = [math]::Round($p.PeakWorkingSet64 / 1MB, 1)
$priv = [math]::Round($p.PrivateMemorySize64 / 1MB, 1)
Write-Output ("WORKINGSET_MB={0}  PEAK_MB={1}  PRIVATE_MB={2}" -f $ws, $peak, $priv)
if (Test-Path $errFile) { Get-Content $errFile | Select-String -Pattern 'records|GL ready' | ForEach-Object { $_.Line } }
Stop-Process -Id $p.Id -Force