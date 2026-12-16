param(
    [switch]$Cuda,
    [switch]$Test,
    [switch]$Install,
    [string]$ToolchainRoot,
    [string]$CudaArch = '86',
    [string]$BuildDirectory
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
if (!$BuildDirectory) {
    $BuildDirectory = Join-Path $project $(if($Cuda) { 'build/cuda' } else { 'build/release' })
}
$BuildDirectory = (New-Item -ItemType Directory -Force $BuildDirectory).FullName

if ($ToolchainRoot) {
    $tools = (Resolve-Path -LiteralPath $ToolchainRoot).Path
    $vs = Join-Path $tools 'msvc'
    $vc = Get-ChildItem -LiteralPath (Join-Path $vs 'VC/Tools/MSVC') -Directory | Sort-Object Name -Descending |
        Where-Object { Test-Path -LiteralPath (Join-Path $_.FullName 'bin/Hostx64/x64/cl.exe') } | Select-Object -First 1
    if (!$vc) { throw 'The supplied toolchain lacks the x64 MSVC compiler.' }
    $kit = Join-Path ${env:ProgramFiles(x86)} 'Windows Kits/10'
    $sdk = Get-ChildItem -LiteralPath (Join-Path $kit 'Lib') -Directory | Sort-Object Name -Descending |
        Where-Object { Test-Path -LiteralPath (Join-Path $_.FullName 'um/x64/kernel32.lib') } | Select-Object -First 1
    if (!$sdk) { throw 'The Windows SDK x64 libraries are missing.' }
    $version = $sdk.Name
    $native = $vc.FullName
    $sdkBin = Join-Path $kit "bin/$version/x64"
    $cmakeTools = Join-Path $vs 'Common7/IDE/CommonExtensions/Microsoft/CMake'
    $env:Path = "$native/bin/Hostx64/x64;$sdkBin;$cmakeTools/CMake/bin;$cmakeTools/Ninja;$env:Path"
    $env:INCLUDE = "$native/include;$kit/Include/$version/ucrt;$kit/Include/$version/shared;$kit/Include/$version/um;$kit/Include/$version/winrt"
    $env:LIB = "$native/lib/x64;$kit/Lib/$version/ucrt/x64;$kit/Lib/$version/um/x64"
    $env:VCToolsInstallDir = "$native/"
    $env:VSCMD_VER = '17.14.0'
    $env:VSCMD_ARG_TGT_ARCH = 'x64'
    $env:VSCMD_ARG_HOST_ARCH = 'x64'
    if (Test-Path -LiteralPath (Join-Path $tools 'cuda/bin/nvcc.exe')) { $env:CUDA_PATH = Join-Path $tools 'cuda' }
}

$compiler = (Get-Command cl.exe -ErrorAction Stop).Source
$cmake = (Get-Command cmake.exe -ErrorAction Stop).Source
$ctest = Join-Path (Split-Path -Parent $cmake) 'ctest.exe'
Get-Command ninja.exe -ErrorAction Stop | Out-Null
$arguments = @(
    '-S', $project, '-B', $BuildDirectory, '-G', 'Ninja',
    '-DCMAKE_BUILD_TYPE=Release', '-DCMAKE_MSVC_DEBUG_INFORMATION_FORMAT=Embedded',
    '-DCMAKE_CXX_FLAGS_RELEASE=/O2 /Ob2 /DNDEBUG'
)
if ($Cuda) {
    if ($env:CUDA_PATH) {
        $nvcc = Join-Path $env:CUDA_PATH 'bin/nvcc.exe'
    } else {
        $nvcc = (Get-Command nvcc.exe -ErrorAction Stop).Source
    }
    $short = New-Object -ComObject Scripting.FileSystemObject
    $nvShort = $short.GetFile($nvcc).ShortPath
    $clShort = $short.GetFile($compiler).ShortPath
    $scratch = (New-Item -ItemType Directory -Force (Join-Path $BuildDirectory 'cuda-temp')).FullName
    $env:TEMP = $short.GetFolder($scratch).ShortPath
    $env:TMP = $env:TEMP
    $arguments += @('-DKINETRA_CUDA=ON', "-DCMAKE_CUDA_ARCHITECTURES=$CudaArch",
        "-DCMAKE_CUDA_COMPILER=$($nvShort.Replace('\','/'))",
        "-DCMAKE_CUDA_HOST_COMPILER=$($clShort.Replace('\','/'))")
} else {
    $arguments += '-DKINETRA_CUDA=OFF'
}

& $cmake @arguments
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& $cmake --build $BuildDirectory
if ($LASTEXITCODE) { exit $LASTEXITCODE }
if ($Test) {
    & $ctest --test-dir $BuildDirectory --output-on-failure
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}
if ($Install) {
    & $cmake --install $BuildDirectory --prefix (Join-Path $project 'out')
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}
