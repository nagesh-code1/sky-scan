# SKY-SCAN one-click recorder (Windows).
# Runs the full mission headless in WSL, then builds SKY-SCAN_demo.mp4 on the Desktop:
# overview of the building + drone POV picture-in-picture, real-time speed, 20 fps.
param([int]$TestSeconds = 0, [switch]$EncodeOnly, [switch]$NoOpen)
$ErrorActionPreference = 'Stop'
$Distro = 'Ubuntu-24.04'
$WslWs = '/home/nagesh/sky_scan_ws'
$Seq = "\\wsl.localhost\$Distro\home\nagesh\sky_scan_rec\seq"
$Desktop = [Environment]::GetFolderPath('Desktop')
$Out = Join-Path $Desktop 'SKY-SCAN_demo.mp4'
if ($TestSeconds -gt 0) { $Out = Join-Path $Desktop 'SKY-SCAN_test.mp4' }

Write-Host '=== SKY-SCAN recorder ===' -ForegroundColor Cyan
if (-not $EncodeOnly) { wsl -d $Distro -- bash "$WslWs/record.sh" $TestSeconds }
if (-not (Test-Path "$Seq\ov_00001.png")) {
    Write-Host 'No frames were recorded - see ~/sky_scan_rec/record.log in WSL.' -ForegroundColor Red
    Read-Host 'Press Enter to close'
    exit 1
}

$ffmpeg = (Get-Command ffmpeg -ErrorAction SilentlyContinue).Source
if (-not $ffmpeg) {
    Write-Host 'ffmpeg not found. Install it with:  winget install Gyan.FFmpeg' -ForegroundColor Red
    Read-Host 'Press Enter to close'
    exit 1
}

$font = "'C\:/Windows/Fonts/arialbd.ttf'"
# Layout 1920x720: overview (1280x720) on the left, side panel with POV + info on the right.
function Get-Text($t, $y, $size, $color) {
    return ",drawtext=fontfile=${font}:text='$t':x=1300:y=${y}:fontsize=${size}:fontcolor=$color"
}
$filter = "[0:v]pad=1920:720:0:0:color=0x15181e[base];" +
          "[1:v]scale=620:349[pov];" +
          "[base][pov]overlay=1290:46:shortest=1" +
          (Get-Text 'DRONE POV CAMERA' 14 22 '0x7fd3ff') +
          (Get-Text 'SKY-SCAN' 418 46 'white') +
          (Get-Text 'Autonomous indoor exploration drone' 476 26 '0xdddddd') +
          (Get-Text 'ROS 2 Jazzy  /  Gazebo Harmonic' 520 22 '0x9aa4b2') +
          (Get-Text '- 360 deg lidar obstacle avoidance' 572 22 '0xdddddd') +
          (Get-Text '- takeoff, 7 waypoints, return home, land' 606 22 '0xdddddd') +
          (Get-Text '- real rotor-thrust flight physics' 640 22 '0xdddddd') +
          ",drawtext=fontfile=${font}:text='sim time %{pts\:hms}':x=1300:y=684:fontsize=20:fontcolor=0x7fd3ff"

Write-Host "Encoding video -> $Out" -ForegroundColor Cyan
& $ffmpeg -hide_banner -loglevel error -stats -y `
    -framerate 20 -i "$Seq\ov_%05d.png" `
    -framerate 20 -i "$Seq\pov_%05d.png" `
    -filter_complex $filter -c:v libx264 -preset veryfast -crf 20 -pix_fmt yuv420p `
    -movflags +faststart $Out
if ($LASTEXITCODE -ne 0) {
    Write-Host 'ffmpeg failed.' -ForegroundColor Red
    Read-Host 'Press Enter to close'
    exit 1
}
Write-Host "Done: $Out" -ForegroundColor Green
if ($TestSeconds -eq 0 -and -not $NoOpen) { Start-Process $Out }
