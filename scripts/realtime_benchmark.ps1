param(
    [string]$Bin = 'out',
    [string]$Output = 'captures/realtime-benchmark',
    [ValidateRange(1,12)][int]$Threads = 10,
    [ValidateRange(32,160)][int]$AudioRingMs = 80,
    [ValidateRange(8,600)][int]$Seconds = 60,
    [ValidateSet('oval','gp','drag')][string]$Track = 'oval',
    [double]$MinimumHeadlessFactor = 1.05,
    [double]$MinimumPhysicsFactor = 0.98,
    [double]$MinimumDesktopComputeFactor = 1.05,
    [double]$MinimumFps = 55,
    [double]$MaximumLatencyMs = 120,
    [switch]$MeasureOnly
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$binPath = if ([IO.Path]::IsPathRooted($Bin)) { $Bin } else { Join-Path $root $Bin }
$outputPath = if ([IO.Path]::IsPathRooted($Output)) { $Output } else { Join-Path $root $Output }
$directory = (New-Item -ItemType Directory -Force $outputPath).FullName
$config = Join-Path $root 'configs/v8.json'
$cli = (Resolve-Path -LiteralPath (Join-Path $binPath 'kinetra_cli.exe')).Path
$drive = (Resolve-Path -LiteralPath (Join-Path $binPath 'kinetra_drive.exe')).Path

function Read-Metrics([string]$Path) {
    $metrics = @{}
    foreach ($line in Get-Content -LiteralPath $Path) {
        foreach ($match in [regex]::Matches($line, '(?:^|\s)([a-zA-Z0-9_]+)=([^\s]*)')) {
            $metrics[$match.Groups[1].Value] = $match.Groups[2].Value
        }
    }
    return $metrics
}

function Run-Headless([string]$Name, [string[]]$Arguments) {
    $log = Join-Path $directory "$Name.txt"
    & $cli --config $config --threads $Threads --audio @Arguments | Set-Content -LiteralPath $log
    if ($LASTEXITCODE -ne 0) { throw "$Name exited with $LASTEXITCODE" }
    return Read-Metrics $log
}

$fullLoad = Run-Headless 'engine-full-load' @('--scenario','full-load','--seconds','8')
$headlessDrive = Run-Headless 'drive-headless' @('--drive','--autopilot','--track',$Track,'--seconds','12')
$driveLog = Join-Path $directory 'drive-desktop.txt'
$capture = Join-Path $directory 'drive-desktop.bmp'
$arguments = '--config "{0}" --autopilot --track {1} --seconds {2} --threads {3} --audio-ring-ms {4} --quality high --camera chase --log "{5}" --capture "{6}"' -f `
    $config,$Track,$Seconds,$Threads,$AudioRingMs,$driveLog,$capture
$process = Start-Process -FilePath $drive -ArgumentList $arguments -WindowStyle Hidden -PassThru
if (-not $process.WaitForExit(($Seconds + 30) * 1000)) {
    $process.Kill()
    throw 'Desktop drive timed out'
}
if ($process.ExitCode -ne 0) { throw "Desktop drive exited with $($process.ExitCode)" }
$desktop = Read-Metrics $driveLog

$summary = [ordered]@{
    threads = $Threads
    audio_ring_ms = $AudioRingMs
    track = $Track
    desktop_seconds = $Seconds
    engine_headless_factor = [double]$fullLoad.real_time_factor
    drive_headless_factor = [double]$headlessDrive.real_time_factor
    engine_retries = [int]$fullLoad.retries
    engine_fallbacks = [int]$fullLoad.first_order_steps
    drive_retries = [int]$headlessDrive.retries
    drive_fallbacks = [int]$headlessDrive.first_order_steps
    desktop_physics_factor = [double]$desktop.physics_factor
    desktop_physics_compute_factor = [double]$desktop.physics_compute_factor
    desktop_physics_max_target_lag_ms = [double]$desktop.physics_max_target_lag_ms
    desktop_physics_priority_boosted = [int]$desktop.physics_priority_boosted
    desktop_fps = [double]$desktop.fps
    desktop_fps_1pct_low = [double]$desktop.fps_1pct_low
    desktop_render_efficiency_cores = [int]$desktop.render_efficiency_cores
    desktop_audio_device_open = [int]$desktop.audio_device_open
    desktop_audio_device_failed = [int]$desktop.audio_device_failed
    desktop_audio_clock = $desktop.audio_clock
    desktop_audio_efficiency_cores = [int]$desktop.audio_efficiency_cores
    desktop_audio_latency_mean_ms = [double]$desktop.audio_latency_mean_ms
    desktop_audio_latency_max_ms = [double]$desktop.audio_latency_max_ms
    desktop_audio_underrun_blocks = [int]$desktop.audio_underrun_blocks
    desktop_audio_device_drains = [int]$desktop.audio_device_queue_drains
    desktop_audio_late_frames = [int]$desktop.audio_late_frames_skipped
    desktop_audio_state_queue_full_waits = [int]$desktop.audio_state_queue_full_waits
    desktop_audio_state_queue_max_batches = [int]$desktop.audio_state_queue_max_batches
    desktop_post_fallback = [int]$desktop.post_fallback
}
$summary['passed'] = $summary.engine_headless_factor -ge $MinimumHeadlessFactor -and `
    $summary.drive_headless_factor -ge $MinimumHeadlessFactor -and `
    $summary.engine_retries -eq 0 -and $summary.engine_fallbacks -eq 0 -and `
    $summary.drive_retries -eq 0 -and $summary.drive_fallbacks -eq 0 -and `
    $summary.desktop_physics_factor -ge $MinimumPhysicsFactor -and `
    $summary.desktop_physics_compute_factor -ge $MinimumDesktopComputeFactor -and `
    $summary.desktop_fps -ge $MinimumFps -and $summary.desktop_post_fallback -eq 0 -and `
    $summary.desktop_audio_device_open -eq 1 -and $summary.desktop_audio_device_failed -eq 0 -and `
    $summary.desktop_audio_clock -eq 'device' -and `
    $summary.desktop_audio_underrun_blocks -eq 0 -and $summary.desktop_audio_device_drains -eq 0 -and `
    $summary.desktop_audio_late_frames -eq 0 -and `
    $summary.desktop_audio_latency_max_ms -gt 0 -and $summary.desktop_audio_latency_max_ms -le $MaximumLatencyMs -and `
    [string]::IsNullOrEmpty($desktop.error)
$summary | ConvertTo-Json | Tee-Object -FilePath (Join-Path $directory 'summary.json')
if (!$summary.passed -and !$MeasureOnly) { throw 'Real-time acceptance thresholds failed; see recorded metrics' }
