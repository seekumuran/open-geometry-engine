# CEA Kinematics: record every clip, then stitch the showcase video.
#   powershell -ExecutionPolicy Bypass -File render_all.ps1 [-Out <folder>] [-Only rover,drone,field]
# Needs CeaKinematics.exe (cmake -DOGEN_BUILD_CEA_KINEMATICS=ON; build target CeaKinematics), ffmpeg and
# python on PATH. Writes <Out>\raw\<clip>.mp4 + <clip>.shots.txt and <Out>\cea_kinematics_showcase.mp4.
param(
    [string]$Out = "$PSScriptRoot\..\..\..\..\CEA-Kinematics-Video",
    [string[]]$Only = @("rover", "drone", "field")
)
# Not "Stop": Windows PowerShell treats a native program's stderr lines (the director's progress) as
# errors under it. Failures are detected from the exit codes below.
$ErrorActionPreference = "Continue"
$exe = Join-Path $PSScriptRoot "..\..\..\Build\bin-ogen\Release\CeaKinematics.exe"
if (-not (Test-Path $exe)) { throw "CeaKinematics.exe not found at $exe (build target CeaKinematics first)" }
$Out = [System.IO.Path]::GetFullPath($Out)
$raw = Join-Path $Out "raw"
New-Item -ItemType Directory -Force $raw | Out-Null

$failed = @()
foreach ($clip in $Only) {
    Write-Host "recording $clip ..."
    & $exe --clip $clip --out $raw *> (Join-Path $raw "$clip.console.log")
    if ($LASTEXITCODE -ne 0) { $failed += $clip; Write-Host "  $clip FAILED (exit $LASTEXITCODE) - see $raw\$clip.shots.txt" }
    else { Write-Host "  $clip ok" }
}
if ($failed.Count -gt 0) { throw "clips failed their checks: $($failed -join ', ')" }

python (Join-Path $PSScriptRoot "stitch.py") --raw $raw --out (Join-Path $Out "cea_kinematics_showcase.mp4")
if ($LASTEXITCODE -ne 0) { throw "stitch failed" }
