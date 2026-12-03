# mpc_test/tools/run.ps1 —— 运行 PC 仿真（日志同时写入 output/run.log，可直接喂给 plot_mpc.py）
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File tools\run.ps1
#   powershell -ExecutionPolicy Bypass -File tools\run.ps1 --steps 200 --amp 80
#   powershell -ExecutionPolicy Bypass -File tools\run.ps1 --csv output\run.csv
#   powershell -ExecutionPolicy Bypass -File tools\run.ps1 2>&1 | Tee-Object output\run.log
[CmdletBinding()]
param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs = @()
)

$ErrorActionPreference = 'Stop'
$Source = Split-Path -Parent $PSScriptRoot
$exe = Join-Path $Source 'output\bin\tiny_test.exe'
if (-not (Test-Path $exe)) {
    throw "找不到 $exe ，请先运行 tools\build.ps1"
}

$logPath = Join-Path $Source 'output\run.log'
Write-Host "[run] $exe $($ExtraArgs -join ' ')"
& $exe @ExtraArgs 2>&1 | Tee-Object -FilePath $logPath
exit $LASTEXITCODE
