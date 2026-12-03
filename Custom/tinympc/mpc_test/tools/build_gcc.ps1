# mpc_test/tools/build_gcc.ps1 —— 不依赖 CMake 的直连编译（MinGW g++ 备用方案）
#
# 适用场景：CMake 在受限环境里卡在 "Detecting CXX compiler ABI info"（子进程管道被限制）时，
#           用本脚本可以完全绕过 cmake，得到同样的 tiny_test.exe。
# 注意：优先用 tools\build.ps1（CMake 方案）；本脚本只是兜底，编译选项与 CMakeLists 保持一致。
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File tools\build_gcc.ps1
#   powershell -ExecutionPolicy Bypass -File tools\build_gcc.ps1 -CXXCompiler "D:\Program Files\mingw64\bin\g++.exe" -CCompiler "D:\Program Files\mingw64\bin\gcc.exe"
[CmdletBinding()]
param(
    [string]$CXXCompiler = '',
    [string]$CCompiler = '',
    [ValidateSet('Debug', 'Release')][string]$Config = 'Debug'
)

$ErrorActionPreference = 'Stop'
$Here = $PSScriptRoot
$Source = Split-Path -Parent $Here                 # mpc_test
$TinyMpcDir = Split-Path -Parent $Source            # 算法源码目录（admm.cpp 所在）
$IncludeRoot = Split-Path -Parent $TinyMpcDir       # <tinympc/...> 的上级
$OutputDir = Join-Path $Source 'output'
$ObjDir = Join-Path $Source 'build\obj'
New-Item -ItemType Directory -Force -Path (Join-Path $OutputDir 'bin'), $ObjDir | Out-Null

function Resolve-Tool([string]$Explicit, [string]$Name) {
    if ($Explicit -and (Test-Path $Explicit)) { return (Resolve-Path $Explicit).Path }
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    throw "找不到 $Name，请用 -CXXCompiler/-CCompiler 指定完整路径"
}
$CXX = Resolve-Tool $CXXCompiler 'g++'
$CC = Resolve-Tool $CCompiler 'gcc'

# --- Eigen：两种布局自动探测（与 CMakeLists 相同候选） ---
$EigenRoot = ''
foreach ($candidate in @(
        (Join-Path $IncludeRoot 'serialleg2027\Custom\include'),  # 合并前
        (Join-Path $IncludeRoot 'include')                        # 合并后（Custom/include）
    )) {
    if ((Test-Path (Join-Path $candidate 'Eigen\Eigen.h')) -and (Test-Path (Join-Path $candidate 'Eigen\Eigen\Core'))) {
        $EigenRoot = (Resolve-Path $candidate).Path
        break
    }
}
if (-not $EigenRoot) { throw '找不到 Eigen（需要 Eigen/Eigen.h + Eigen/Eigen/Core）' }

# --- 固件真 bsp_dwt.h：两种布局自动探测 ---
$DwtDir = ''
foreach ($candidate in @(
        (Join-Path $IncludeRoot 'serialleg2027\Custom\Drivers\DWT'),  # 合并前
        (Join-Path $IncludeRoot 'Drivers\DWT')                         # 合并后
    )) {
    if (Test-Path (Join-Path $candidate 'bsp_dwt.h')) {
        $DwtDir = (Resolve-Path $candidate).Path
        break
    }
}
if (-not $DwtDir) { throw '找不到固件 bsp_dwt.h' }

Write-Host "[build_gcc] CXX     : $CXX"
Write-Host "[build_gcc] CC      : $CC"
Write-Host "[build_gcc] 算法源码: $TinyMpcDir"
Write-Host "[build_gcc] Eigen   : $EigenRoot"
Write-Host "[build_gcc] DWT 头  : $DwtDir"

$commonCxx = @(
    '-std=c++17', '-Wall', '-Wextra', '-Wno-unused-parameter',
    '-I', (Join-Path $Source 'port'),
    '-I', $DwtDir,
    '-I', $TinyMpcDir,
    '-I', $IncludeRoot,
    '-I', $EigenRoot,
    '-I', (Join-Path $EigenRoot 'Eigen')
)
if ($Config -eq 'Debug') { $commonCxx += @('-O0', '-g') } else { $commonCxx += @('-O2') }

# --- 增量判断：头文件/源码都比 .o 旧就跳过，重复调用 go.bat 几乎无感 ---
$depFiles = @()
$depFiles += Get-ChildItem $TinyMpcDir -Filter '*.hpp' -File -ErrorAction SilentlyContinue
$depFiles += Get-ChildItem (Join-Path $Source 'port') -Recurse -File -ErrorAction SilentlyContinue
$depFiles += Get-ChildItem $Source -Filter '*.cpp' -File -ErrorAction SilentlyContinue
$depFiles += Get-ChildItem (Join-Path $Source 'generated') -File -ErrorAction SilentlyContinue
$newestDep = ($depFiles | Sort-Object LastWriteTime -Descending | Select-Object -First 1).LastWriteTime

$objects = @()
$sources = @(
    @{ src = (Join-Path $Source 'tiny_test.cpp'); obj = 'tiny_test.o' },
    @{ src = (Join-Path $TinyMpcDir 'admm.cpp'); obj = 'admm.o' },
    @{ src = (Join-Path $TinyMpcDir 'tiny_wrapper.cpp'); obj = 'tiny_wrapper.o' },
    @{ src = (Join-Path $Source 'generated\tiny_data_workspace_pc.cpp'); obj = 'tiny_data_workspace_pc.o' }
)
foreach ($item in $sources) {
    $obj = Join-Path $ObjDir $item.obj
    $objTime = if (Test-Path $obj) { (Get-Item $obj).LastWriteTime } else { [datetime]::MinValue }
    $srcTime = (Get-Item $item.src).LastWriteTime
    if ($objTime -ge $srcTime -and $objTime -ge $newestDep) {
        Write-Host "[build_gcc] 跳过 $($item.src)（已是最新）"
    } else {
        Write-Host "[build_gcc] 编译 $($item.src)"
        & $CXX @commonCxx -c $item.src -o $obj
        if ($LASTEXITCODE -ne 0) { throw "编译失败: $($item.src)" }
    }
    $objects += $obj
}

$dwtObj = Join-Path $ObjDir 'dwt_pc.o'
$commonC = @('-std=c11', '-I', (Join-Path $Source 'port'), '-I', $DwtDir)
if ($Config -eq 'Debug') { $commonC += @('-O0', '-g') } else { $commonC += @('-O2') }
$dwtSrc = Join-Path $Source 'port\dwt_pc.c'
$dwtObjTime = if (Test-Path $dwtObj) { (Get-Item $dwtObj).LastWriteTime } else { [datetime]::MinValue }
if ($dwtObjTime -ge (Get-Item $dwtSrc).LastWriteTime -and $dwtObjTime -ge $newestDep) {
    Write-Host '[build_gcc] 跳过 port\dwt_pc.c（已是最新）'
} else {
    Write-Host '[build_gcc] 编译 port\dwt_pc.c'
    & $CC @commonC -c $dwtSrc -o $dwtObj
    if ($LASTEXITCODE -ne 0) { throw '编译失败: port/dwt_pc.c' }
}
$objects += $dwtObj

$exe = Join-Path $OutputDir 'bin\tiny_test.exe'
$exeTime = if (Test-Path $exe) { (Get-Item $exe).LastWriteTime } else { [datetime]::MinValue }
$newestObj = ($objects | ForEach-Object { (Get-Item $_).LastWriteTime } | Sort-Object -Descending | Select-Object -First 1)
if ($exeTime -ge $newestObj) {
    Write-Host "[build_gcc] 跳过链接（$exe 已是最新）"
} else {
    Write-Host "[build_gcc] 链接 $exe"
    & $CXX $objects -o $exe
    if ($LASTEXITCODE -ne 0) { throw '链接失败' }
}

Write-Host ''
Write-Host "[build_gcc] 完成 ✅  $exe"
Write-Host '[build_gcc] 运行：powershell -ExecutionPolicy Bypass -File tools\run.ps1'
