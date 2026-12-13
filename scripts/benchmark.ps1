param(
    [string]$Bin = 'out',
    [string]$Output = 'captures/benchmark',
    [switch]$Cuda,
    [int]$Threads = 4,
    [double]$Seconds = 8
)

$ErrorActionPreference = 'Stop'
$directory = (New-Item -ItemType Directory -Force $Output).FullName
$exe = (Resolve-Path -LiteralPath (Join-Path $Bin 'kinetra.exe')).Path
$cli = (Resolve-Path -LiteralPath (Join-Path $Bin 'kinetra_cli.exe')).Path
$benchmark = (Resolve-Path -LiteralPath (Join-Path $Bin 'kinetra_bench.exe')).Path
$config = (Resolve-Path -LiteralPath 'configs/v8.json').Path
$duration = $Seconds.ToString([Globalization.CultureInfo]::InvariantCulture)
$pipeArguments = @('--steps', '256')
if ($Cuda) { $pipeArguments += '--cuda' }
& $benchmark @pipeArguments | Set-Content -LiteralPath (Join-Path $directory 'pipes.csv')
if ($LASTEXITCODE) { exit $LASTEXITCODE }

foreach ($scenario in @('warm-idle', 'full-load')) {
    & $cli --config $config --scenario $scenario --threads $Threads --seconds $duration --audio |
        Set-Content -LiteralPath (Join-Path $directory "$scenario-headless.txt")
    if ($LASTEXITCODE) { exit $LASTEXITCODE }
}

$backends = if ($Cuda) { @('cpu','cuda') } else { @('cpu') }
foreach ($backend in $backends) {
    $image = Join-Path $directory "$backend-viewport.bmp"
    $log = Join-Path $directory "$backend-desktop.txt"
    $arguments = "--config `"$config`" --capture `"$image`" --log `"$log`" --threads $Threads --backend $backend --seconds $duration"
    $process = Start-Process -FilePath $exe -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
    if ($process.ExitCode) {
        Get-Content -LiteralPath $log
        exit $process.ExitCode
    }
}

$image = Join-Path $directory 'cpu-full-load-viewport.bmp'
$log = Join-Path $directory 'cpu-full-load-desktop.txt'
$arguments = "--config `"$config`" --capture `"$image`" --log `"$log`" --threads $Threads --backend cpu --scenario full-load --seconds $duration"
$process = Start-Process -FilePath $exe -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
if ($process.ExitCode) {
    Get-Content -LiteralPath $log
    exit $process.ExitCode
}
