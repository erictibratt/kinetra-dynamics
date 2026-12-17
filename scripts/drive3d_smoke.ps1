param(
    [string]$Exe = 'out/kinetra_drive.exe',
    [string]$Config = 'configs/v8.json',
    [string]$OutputDirectory = 'captures/drive3d-smoke',
    [double]$Seconds = 6,
    [int]$Threads = 10
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$exePath = if ([System.IO.Path]::IsPathRooted($Exe)) { $Exe } else { Join-Path $root $Exe }
$configPath = if ([System.IO.Path]::IsPathRooted($Config)) { $Config } else { Join-Path $root $Config }
$outPath = if ([System.IO.Path]::IsPathRooted($OutputDirectory)) { $OutputDirectory } else { Join-Path $root $OutputDirectory }
New-Item -ItemType Directory -Force $outPath | Out-Null

function Quote-Argument([string]$value) {
    if ($value -match '\s') { return '"' + $value + '"' }
    return $value
}

$failures = 0
foreach ($camera in @('chase', 'cockpit', 'orbit', 'engine')) {
    $bmp = Join-Path $outPath "drive3d-$camera.bmp"
    $log = Join-Path $outPath "drive3d-$camera.txt"
    $arguments = @((Quote-Argument $configPath), '--autopilot', '--seconds', $Seconds, '--threads', $Threads,
        '--camera', $camera, '--capture', (Quote-Argument $bmp), '--log', (Quote-Argument $log))
    $argumentLine = '--config ' + ($arguments -join ' ')
    $process = Start-Process -FilePath $exePath -ArgumentList $argumentLine -PassThru
    if (-not $process.WaitForExit([int](($Seconds + 15) * 1000))) {
        $process.Kill()
        Write-Output "$camera TIMEOUT"
        $failures++
        continue
    }
    $lines = if (Test-Path $log) { Get-Content $log } else { @() }
    $fields = @{}
    foreach ($line in $lines) {
        if ($line -match '^([^=]+)=(.*)$') { $fields[$Matches[1]] = $Matches[2] }
    }
    $errorText = if ($fields.ContainsKey('error')) { $fields['error'] } else { 'missing log' }
    $ok = ($process.ExitCode -eq 0) -and [string]::IsNullOrEmpty($errorText) -and (Test-Path $bmp)
    Write-Output ("{0}: exit={1} ok={2} fps={3} physics={4} underruns={5} laps={6} error={7}" -f `
        $camera, $process.ExitCode, $ok, $fields['fps'], $fields['physics_factor'], `
        $fields['audio_underrun_blocks'], $fields['laps'], $errorText)
    if (-not $ok) { $failures++ }
}
if ($failures -gt 0) { throw "$failures drive3d smoke case(s) failed" }
