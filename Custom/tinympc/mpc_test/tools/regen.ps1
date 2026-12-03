# mpc_test/tools/regen.ps1 —— 重新生成 PC 数据工作区（codegen.py），并提示重编
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File tools\regen.ps1
#   powershell -ExecutionPolicy Bypass -File tools\regen.ps1 --rho 0.2 --N 10
#   powershell -ExecutionPolicy Bypass -File tools\regen.ps1 --print     # 只打印不落盘
[CmdletBinding()]
param(
    [string]$Python = 'python',
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs = @()
)

$ErrorActionPreference = 'Stop'
$Here = $PSScriptRoot
$Source = Split-Path -Parent $Here
$OutPath = Join-Path $Source 'generated\tiny_data_workspace_pc.cpp'

Write-Host "[regen] python = $Python"
Write-Host "[regen] 输出   = $OutPath"

& $Python (Join-Path $Here 'codegen.py') --out $OutPath @ExtraArgs
if ($LASTEXITCODE -ne 0) { throw 'codegen.py 运行失败' }

Write-Host ''
Write-Host '[regen] 完成。请重新编译：'
Write-Host '        powershell -ExecutionPolicy Bypass -File tools\build.ps1'
