param(
    [string]$BuildDir = (Join-Path $PSScriptRoot '../build/Debug'),
    [string]$Output = 'drive-log.csv',
    [string]$DumpPath,
    [switch]$AllowActiveSnapshot
)

$ErrorActionPreference = 'Stop'
$sampleBytes = 56
$headerBytes = 32

if ($DumpPath) {
    $bytes = [IO.File]::ReadAllBytes((Resolve-Path -LiteralPath $DumpPath).Path)
} else {
    $build = (Resolve-Path -LiteralPath $BuildDir).Path
    $cache = Get-Content -LiteralPath (Join-Path $build 'CMakeCache.txt')
    $nm = ($cache -match '^CMAKE_NM:FILEPATH=') -replace '^CMAKE_NM:FILEPATH=', ''
    $openocd = ($cache -match '^OPENOCD:FILEPATH=') -replace '^OPENOCD:FILEPATH=', ''
    if (!$nm -or !$openocd -or !(Test-Path -LiteralPath $nm) -or !(Test-Path -LiteralPath $openocd)) {
        throw 'Build the firmware with the CLion ARM and OpenOCD toolchain first.'
    }

    Push-Location -LiteralPath $build
    try {
        $symbols = & $nm -S CarrotCup.elf
        if ($LASTEXITCODE -ne 0) { throw 'Could not read the ELF symbols.' }
        $symbol = $symbols | Select-String -Pattern '^([0-9a-fA-F]+) ([0-9a-fA-F]+) [Bb] drive_log$'
        if (!$symbol) { throw 'This build does not contain the recorder.' }
        $addr = '0x' + $symbol.Matches[0].Groups[1].Value
        $size = '0x' + $symbol.Matches[0].Groups[2].Value
    } finally {
        Pop-Location
    }

    $temp = [IO.Path]::GetTempFileName()
    try {
        $tclPath = $temp.Replace('\', '/')
        & $openocd -f interface/stlink.cfg -c 'transport select swd' -f target/stm32f1x.cfg `
            -c 'adapter speed 950; tcl port disabled; telnet port disabled; gdb port disabled' `
            -c "init; dump_image {$tclPath} $addr $size; shutdown"
        if ($LASTEXITCODE -ne 0) { throw 'ST-Link RAM read failed.' }
        $bytes = [IO.File]::ReadAllBytes($temp)
    } finally {
        Remove-Item -LiteralPath $temp
    }
}

if ($bytes.Length -lt $headerBytes -or [BitConverter]::ToUInt32($bytes, 0) -ne 0x444C4F47) {
    throw 'No recording was found. Use the matching firmware, enter drive mode with K3, and keep the board powered after stopping.'
}
$version = [BitConverter]::ToUInt32($bytes, 4)
$capacity = [BitConverter]::ToUInt32($bytes, 12)
$count = [BitConverter]::ToUInt32($bytes, 16)
$status = [BitConverter]::ToUInt32($bytes, 20)
$missed = [BitConverter]::ToUInt32($bytes, 24)
$duration = [BitConverter]::ToUInt32($bytes, 28)
if ($version -ne 1 -or [BitConverter]::ToUInt32($bytes, 8) -ne $sampleBytes -or
    $count -gt $capacity -or $bytes.Length -lt ($headerBytes + $count * $sampleBytes)) {
    throw 'Recording layout or size does not match this reader.'
}
if ($status -eq 1 -and !($DumpPath -and $AllowActiveSnapshot)) {
    throw 'Recording is still active. Press K6 before reading.'
}
if ($status -notin 1, 2, 3, 4 -or $count -eq 0) { throw 'No recording data is available.' }

function Read-SignedByte([int]$Offset) {
    $value = [int]$bytes[$Offset]
    if ($value -ge 128) { return $value - 256 }
    return $value
}

$motions = @('stop', 'longitudinal_pos', 'longitudinal_neg', 'lateral_pos', 'lateral_neg',
    'turn_pos', 'turn_neg', 'mixed', 'gantry_interlock', 'pid_stop')
$wheels = @('fl', 'rl', 'fr', 'rr')
$endReason = @('', 'active_snapshot', 'K6', 'mode_change', 'link_lost')[$status]
$mmPerTick4 = 2 * [Math]::PI * 26 / (1061 * 4)
$rows = for ($n = 0; $n -lt $count; $n++) {
    $p = $headerBytes + $n * $sampleBytes
    $flags = $bytes[$p + 55]
    $yaw = [BitConverter]::ToInt16($bytes, $p + 12) / 100
    $targetYaw = [BitConverter]::ToInt16($bytes, $p + 14) / 100
    $yawActive = [bool]($flags -band 4)
    $row = [ordered]@{
        elapsed_ms = [BitConverter]::ToUInt32($bytes, $p)
        end_reason = $endReason
        session_ms = $duration
        samples_missed = $missed
        motion = $motions[$bytes[$p + 54]]
        startup = [bool]($flags -band 8)
        imu_ready = [bool]($flags -band 2)
        yaw_active = $yawActive
        yaw_deg = $yaw
        yaw_target_deg = if ($yawActive) { $targetYaw }
        yaw_error_deg = if ($yawActive) { ($targetYaw - $yaw + 540) % 360 - 180 }
        yaw_rate_deg_s = [BitConverter]::ToInt16($bytes, $p + 16) / 10
        odo_x_mm = [Math]::Round([BitConverter]::ToInt32($bytes, $p + 4) * $mmPerTick4, 2)
        odo_y_mm = [Math]::Round([BitConverter]::ToInt32($bytes, $p + 8) * $mmPerTick4, 2)
    }
    for ($i = 0; $i -lt $wheels.Count; $i++) {
        $wheel = $wheels[$i]
        $row["${wheel}_rpm"] = [BitConverter]::ToInt16($bytes, $p + 18 + 2 * $i)
        $row["${wheel}_target_rpm"] = [BitConverter]::ToInt16($bytes, $p + 26 + 2 * $i)
        $row["${wheel}_base_pwm"] = Read-SignedByte ($p + 34 + $i)
        $row["${wheel}_trim_pwm"] = Read-SignedByte ($p + 38 + $i)
        $row["${wheel}_speed_pwm"] = Read-SignedByte ($p + 42 + $i)
        $row["${wheel}_yaw_pwm"] = Read-SignedByte ($p + 46 + $i)
        $row["${wheel}_output_pwm"] = Read-SignedByte ($p + 50 + $i)
    }
    if ($row.motion -in 'lateral_pos','lateral_neg') {
        $row.heading_mix_rpm = [Math]::Round(
            (-$row.fl_target_rpm - $row.rl_target_rpm + $row.fr_target_rpm + $row.rr_target_rpm) / 4, 2)
        $row.fore_aft_target_rpm = [Math]::Round(
            ($row.fl_target_rpm + $row.rl_target_rpm + $row.fr_target_rpm + $row.rr_target_rpm) / 4, 2)
    } else {
        $row.heading_mix_rpm = $null
        $row.fore_aft_target_rpm = $null
    }
    [pscustomobject]$row
}
$rows | Export-Csv -LiteralPath $Output -NoTypeInformation -Encoding UTF8
Write-Output ("{0} samples in {1} ms, stop={2}, missed={3}, CSV={4}" -f
    $count, $duration, $endReason, $missed, (Resolve-Path -LiteralPath $Output).Path)
