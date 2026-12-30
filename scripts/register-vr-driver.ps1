# Registers the SteamVR driver folder with SteamVR on Windows, so SteamVR
# loads it next time it starts. `-Remove` unregisters it again.
#
# Uses SteamVR's own vrpathreg.exe; SteamVR's folder comes from
# %LOCALAPPDATA%\openvr\openvrpaths.vrpath ("runtime"). Works in an unpacked
# release (oxr_camera\ next to this script) and in the repository (the driver
# DLL must be built there first). Close SteamVR first.
#
# Run: right-click > "Run with PowerShell", or
#   powershell -ExecutionPolicy Bypass -File register-vr-driver.ps1 [-Remove]
param([switch]$Remove)
$ErrorActionPreference = 'Stop'

$driver = Join-Path $PSScriptRoot 'oxr_camera'
if (-not (Test-Path $driver)) {
    $driver = Join-Path $PSScriptRoot '..\vr-driver\oxr_camera'
}
$driver = (Resolve-Path $driver).Path
if (-not (Test-Path (Join-Path $driver 'bin\win64\driver_oxr_camera.dll'))) {
    throw "Driver DLL not found in $driver\bin\win64"
}

if (Get-Process vrserver -ErrorAction SilentlyContinue) {
    throw 'SteamVR is running: close it first, then run this again.'
}

$vrpaths = Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath'
if (-not (Test-Path $vrpaths)) {
    throw "$vrpaths not found: start SteamVR once, then run this again."
}
$runtime = (Get-Content $vrpaths -Raw | ConvertFrom-Json).runtime | Select-Object -First 1
$vrpathreg = Join-Path $runtime 'bin\win64\vrpathreg.exe'
if (-not (Test-Path $vrpathreg)) {
    throw "vrpathreg.exe not found at $vrpathreg"
}

if ($Remove) {
    & $vrpathreg removedriver $driver
    Write-Host "Unregistered $driver"
} else {
    & $vrpathreg adddriver $driver
    Write-Host "Registered $driver"
}
if ($LASTEXITCODE -ne 0) { throw "vrpathreg failed ($LASTEXITCODE)" }
