# mpc_test/tools/build.ps1 —— 一键配置 + 编译 PC 仿真（不碰固件工程）
#
# 用法示例：
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1 -Config Release
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1 -Generator "MinGW Makefiles"
#   powershell -ExecutionPolicy Bypass -File tools\build.ps1 -CMakeArgs "-DCMAKE_C_COMPILER=D:/Program Files/mingw64/bin/gcc.exe","-DCMAKE_CXX_COMPILER=D:/Program Files/mingw64/bin/g++.exe"
[CmdletBinding()]
param(
    [ValidateSet('Debug', 'Release')][string]$Config = 'Debug',
    [string]$BuildDir = '',
    [string]$Generator = '',
    [string[]]$CMakeArgs = @()
)

$ErrorActionPreference = 'Stop'
$Here = $PSScriptRoot
$Source = Split-Path -Parent $Here

if (-not $BuildDir) { $BuildDir = Join-Path $Source 'build' }
if (-not $Generator) { $Generator = 'Ninja' }

Write-Host "[build] source    : $Source"
Write-Host "[build] build dir  : $BuildDir"
Write-Host "[build] generator  : $Generator / $Config"

$configureArgs = @('-S', $Source, '-B', $BuildDir, '-G', $Generator, "-DCMAKE_BUILD_TYPE=$Config")
if ($CMakeArgs.Count -gt 0) { $configureArgs += $CMakeArgs }

& cmake @configureArgs
if ($LASTEXITCODE -ne 0) { throw 'cmake configure 失败' }

& cmake --build $BuildDir
if ($LASTEXITCODE -ne 0) { throw 'cmake build 失败' }

$exe = Join-Path $Source 'output\bin\tiny_test.exe'
Write-Host ''
Write-Host "[build] 完成 ✅  $exe"
Write-Host "[build] 运行：powershell -ExecutionPolicy Bypass -File tools\run.ps1"
